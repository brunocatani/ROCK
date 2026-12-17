#include "physics-interaction/grenade/LooseGrenadeRuntime.h"
#include "physics-interaction/native/player/InventoryDropStackPolicy.h"
#include "physics-interaction/native/player/InventoryStackWear.h"

#include "RockConfig.h"

#include "RE/Bethesda/Actor.h"
#include "RE/Bethesda/BGSInventoryItem.h"
#include "RE/Bethesda/BGSMod.h"
#include "RE/Bethesda/BSExtraData.h"
#include "RE/Bethesda/BSLock.h"
#include "RE/Bethesda/PlayerCharacter.h"

#include "RE/Bethesda/TESBoundObjects.h"
#include "RE/Bethesda/TESDataHandler.h"
#include "RE/Bethesda/TESForms.h"
#include "RE/Bethesda/TESObjectREFRs.h"

#include <array>
#include <cmath>
#include <span>

namespace rock::loose_grenade_runtime
{
    namespace
    {
        constexpr std::uint32_t kInvalidStackId = 0xFFFF'FFFFu;
        // PROJ DATA flag 0x40 is the authored "Can Be Picked Up" contract.
        constexpr std::uint32_t kProjectileCanBePickedUp = 0x40u;

        [[nodiscard]] constexpr bool isSupportedThrowableType(RE::WEAPON_TYPE type) noexcept
        {
            return type == RE::WEAPON_TYPE::kGrenade || type == RE::WEAPON_TYPE::kMine;
        }

        [[nodiscard]] GrenadeDetonationMode classifyDetonationMode(RE::WEAPON_TYPE type, bool molotov,
            float projectileProximity) noexcept
        {
            if (!isSupportedThrowableType(type)) {
                return GrenadeDetonationMode::Unsupported;
            }
            if (type == RE::WEAPON_TYPE::kMine) {
                if (!std::isfinite(projectileProximity)) {
                    return GrenadeDetonationMode::Unsupported;
                }
                return projectileProximity > 0.0f ? GrenadeDetonationMode::Proximity : GrenadeDetonationMode::Impact;
            }
            return molotov ? GrenadeDetonationMode::Impact : GrenadeDetonationMode::TimedFuse;
        }

        [[nodiscard]] constexpr bool preservesReferenceAfterDetonation(GrenadeDetonationMode mode,
            std::uint32_t projectileFlags, bool explosionSpawnsPlacedObject) noexcept
        {
            return mode == GrenadeDetonationMode::Impact && (projectileFlags & kProjectileCanBePickedUp) != 0 &&
                !explosionSpawnsPlacedObject;
        }

        enum class GrenadeKind : std::uint8_t
        {
            NotGrenade,
            Generic,
            Molotov,
        };

        [[nodiscard]] RE::TESObjectWEAP::InstanceData* weaponInstanceData(RE::TESObjectWEAP* weapon,
            RE::TBO_InstanceData* instanceData) noexcept
        {
            if (instanceData) {
                return static_cast<RE::TESObjectWEAP::InstanceData*>(instanceData);
            }
            return weapon ? &weapon->weaponData : nullptr;
        }

        [[nodiscard]] RE::BGSProjectile* resolveProjectile(RE::TESObjectWEAP* weapon,
            RE::TBO_InstanceData* instanceData) noexcept
        {
            auto* data = weaponInstanceData(weapon, instanceData);
            if (!weapon || !data) {
                return nullptr;
            }

            if (data->rangedData && data->rangedData->overrideProjectile) {
                return data->rangedData->overrideProjectile;
            }
            if (weapon->weaponData.rangedData && weapon->weaponData.rangedData->overrideProjectile) {
                return weapon->weaponData.rangedData->overrideProjectile;
            }
            if (data->ammo && data->ammo->data.projectile) {
                return data->ammo->data.projectile;
            }
            if (weapon->weaponData.ammo && weapon->weaponData.ammo->data.projectile) {
                return weapon->weaponData.ammo->data.projectile;
            }
            return nullptr;
        }

        [[nodiscard]] bool playObjectPickupSoundAtReference(RE::TESObjectREFR* ref)
        {
            auto* player = RE::PlayerCharacter::GetSingleton();
            auto* object = ref ? ref->GetObjectReference() : nullptr;
            if (!player || !object) {
                return false;
            }

            player->PlayPickUpSound(object, false, true);
            return true;
        }

        [[nodiscard]] RE::BSTSmartPointer<RE::TBO_InstanceData> resolveReferenceInstanceData(
            RE::TESObjectREFR* ref) noexcept
        {
            if (!ref || !ref->extraList) {
                return {};
            }

            const auto* instanceExtra = ref->extraList->GetByType<RE::ExtraInstanceData>();
            return instanceExtra ? instanceExtra->data : RE::BSTSmartPointer<RE::TBO_InstanceData>{};
        }

        [[nodiscard]] const RE::BGSObjectInstanceExtra* resolveReferenceObjectInstanceExtra(
            RE::TESObjectREFR* ref) noexcept
        {
            if (!ref || !ref->extraList) {
                return nullptr;
            }

            return ref->extraList->GetByType<RE::BGSObjectInstanceExtra>();
        }

        [[nodiscard]] char toLowerAscii(char value) noexcept
        {
            return value >= 'A' && value <= 'Z' ? static_cast<char>(value - 'A' + 'a') : value;
        }

        [[nodiscard]] bool containsMolotovToken(const char* text) noexcept
        {
            constexpr char kMolotovToken[] = "molotov";
            if (!text || text[0] == '\0') {
                return false;
            }

            for (const char* cursor = text; *cursor != '\0'; ++cursor) {
                const char* haystack = cursor;
                const char* needle = kMolotovToken;
                while (*needle != '\0' && *haystack != '\0' && toLowerAscii(*haystack) == *needle) {
                    ++haystack;
                    ++needle;
                }
                if (*needle == '\0') {
                    return true;
                }
            }
            return false;
        }

        [[nodiscard]] bool keywordFormHasMolotovToken(const RE::BGSKeywordForm* keywordForm) noexcept
        {
            if (!keywordForm || !keywordForm->keywords) {
                return false;
            }

            for (std::uint32_t index = 0; index < keywordForm->numKeywords; ++index) {
                const auto* keyword = keywordForm->keywords[index];
                if (keyword && containsMolotovToken(keyword->formEditorID.c_str())) {
                    return true;
                }
            }
            return false;
        }

        [[nodiscard]] bool objectInstanceExtraHasMolotovOmod(
            const RE::BGSObjectInstanceExtra* objectInstanceExtra) noexcept
        {
            if (!objectInstanceExtra || !objectInstanceExtra->values) {
                return false;
            }

            for (const auto& modIndex : objectInstanceExtra->GetIndexData()) {
                if (modIndex.disabled) {
                    continue;
                }

                const auto* omod = RE::TESForm::GetFormByID<RE::BGSMod::Attachment::Mod>(modIndex.objectID);
                if (!omod) {
                    continue;
                }
                if (containsMolotovToken(omod->fullName.c_str()) || containsMolotovToken(omod->model.c_str())) {
                    return true;
                }
            }
            return false;
        }

        [[nodiscard]] bool isMolotovGrenade(RE::TESObjectWEAP* weapon, RE::TBO_InstanceData* instanceData,
            RE::BGSProjectile* projectile, const RE::BGSObjectInstanceExtra* objectInstanceExtra) noexcept
        {
            if (!weapon || weapon->weaponData.type != RE::WEAPON_TYPE::kGrenade) {
                return false;
            }

            /*
             * WEAPON_TYPE only says "grenade". Molotov identity is authored on
             * the weapon/instance records and, for modded variants, the active
             * OMOD list. Keep the check local and token-based so unknown
             * records fail closed to normal timed-fuse behavior.
             */
            if (containsMolotovToken(weapon->fullName.c_str()) || keywordFormHasMolotovToken(weapon)) {
                return true;
            }
            if (instanceData && keywordFormHasMolotovToken(instanceData->GetKeywordData())) {
                return true;
            }
            if (projectile &&
                (containsMolotovToken(projectile->fullName.c_str()) ||
                    containsMolotovToken(projectile->model.c_str()))) {
                return true;
            }
            return objectInstanceExtraHasMolotovOmod(objectInstanceExtra);
        }

        [[nodiscard]] GrenadeKind classifyGrenadeSources(RE::TESObjectWEAP* weapon, RE::TBO_InstanceData* instanceData,
            RE::BGSProjectile* projectile, const RE::BGSObjectInstanceExtra* objectInstanceExtra) noexcept
        {
            if (!weapon || weapon->weaponData.type != RE::WEAPON_TYPE::kGrenade) {
                return GrenadeKind::NotGrenade;
            }
            return isMolotovGrenade(weapon, instanceData, projectile, objectInstanceExtra) ? GrenadeKind::Molotov
                                                                                           : GrenadeKind::Generic;
        }

        [[nodiscard]] bool resolveGrenadeRuntimeDataForSources(RE::TESObjectWEAP* weapon,
            RE::TBO_InstanceData* instanceData, const RE::BGSObjectInstanceExtra* objectInstanceExtra,
            GrenadeRuntimeData& outRuntime) noexcept
        {
            outRuntime = {};
            if (!isThrowableWeapon(weapon)) {
                return false;
            }

            auto* projectile = resolveProjectile(weapon, instanceData);
            if (!projectile || !projectile->data.explosionType) {
                return false;
            }

            const auto weaponType = weapon->weaponData.type.get();
            const GrenadeKind kind = classifyGrenadeSources(weapon, instanceData, projectile, objectInstanceExtra);
            const GrenadeDetonationMode mode =
                classifyDetonationMode(weaponType, kind == GrenadeKind::Molotov, projectile->data.explosionProximity);
            if (mode == GrenadeDetonationMode::Unsupported) {
                return false;
            }

            float fuseSeconds = 0.0f;
            if (mode == GrenadeDetonationMode::TimedFuse) {
                const float configuredFuseSeconds = g_rockConfig.rockRealisticGrenadeFuseSeconds;
                fuseSeconds = std::isfinite(configuredFuseSeconds) && configuredFuseSeconds > 0.0f
                    ? configuredFuseSeconds
                    : projectile->data.explosionTimer;
            } else if (mode == GrenadeDetonationMode::Proximity) {
                // For placed mines this is an arming delay, not a detonation deadline.
                fuseSeconds = std::isfinite(projectile->data.explosionTimer) && projectile->data.explosionTimer > 0.0f
                    ? projectile->data.explosionTimer
                    : 0.0f;
            }
            if (mode == GrenadeDetonationMode::TimedFuse && (!std::isfinite(fuseSeconds) || fuseSeconds <= 0.0f)) {
                return false;
            }

            outRuntime = GrenadeRuntimeData{
                .projectile = projectile,
                .explosion = projectile->data.explosionType,
                .fuseSeconds = fuseSeconds,
                .proximityRadiusGameUnits =
                    mode == GrenadeDetonationMode::Proximity ? projectile->data.explosionProximity : 0.0f,
                .directImpactDamage = mode == GrenadeDetonationMode::Impact && weaponType == RE::WEAPON_TYPE::kMine
                    ? static_cast<float>(weaponInstanceData(weapon, instanceData)->attackDamage)
                    : 0.0f,
                .preserveReferenceAfterDetonation = preservesReferenceAfterDetonation(mode, projectile->data.flags,
                    projectile->data.explosionType->data.impactPlacedObject != nullptr),
                .molotov = kind == GrenadeKind::Molotov,
                .detonationMode = mode,
            };
            return true;
        }

        DropResult dropInventoryStackToWorld(RE::PlayerCharacter& player, RE::TESBoundObject* object,
            std::uint32_t stackId, const RE::NiPoint3& dropLocation)
        {
            DropResult result{};
            // Release the inventory read lock before the engine mutates its stacks.
            RE::TESObjectREFR::RemoveItemData removeData(object, 1);
            removeData.reason = RE::ITEM_REMOVE_REASON::KDropping;
            removeData.dropLoc = &dropLocation;
            removeData.stackData.push_back(stackId);
            result.stackId = stackId;
            result.handle = player.RemoveItem(removeData);
            result.success = static_cast<bool>(result.handle);
            const auto dropped = result.handle.get();
            result.droppedRef = dropped.get();
            result.reason = result.success ? "dropped" : "remove-item-failed";
            return result;
        }
    }

    bool isThrowableWeapon(const RE::TESObjectWEAP* weapon) noexcept
    {
        if (!weapon) {
            return false;
        }
        // WEAPON_TYPE is single-valued. Explicit equality keeps guns from aliasing thrown types.
        return isSupportedThrowableType(weapon->weaponData.type.get());
    }

    bool isThrowableRef(RE::TESObjectREFR* ref) noexcept
    {
        auto* base = ref ? ref->GetObjectReference() : nullptr;
        auto* weapon = base ? base->As<RE::TESObjectWEAP>() : nullptr;
        return isThrowableWeapon(weapon);
    }

    bool resolveGrenadeRuntimeData(RE::TESObjectWEAP* weapon, RE::TBO_InstanceData* instanceData,
        GrenadeRuntimeData& outRuntime) noexcept
    {
        return resolveGrenadeRuntimeDataForSources(weapon, instanceData, nullptr, outRuntime);
    }

    bool resolveGrenadeRuntimeDataForReference(RE::TESObjectREFR* ref, GrenadeRuntimeData& outRuntime) noexcept
    {
        outRuntime = {};
        auto* base = ref ? ref->GetObjectReference() : nullptr;
        auto* weapon = base ? base->As<RE::TESObjectWEAP>() : nullptr;
        const auto instanceData = resolveReferenceInstanceData(ref);
        const auto* objectInstanceExtra = resolveReferenceObjectInstanceExtra(ref);
        return resolveGrenadeRuntimeDataForSources(weapon, instanceData.get(), objectInstanceExtra, outRuntime);
    }

    DropResult dropInventoryItemToWorld(std::uint32_t baseFormId, const RE::NiPoint3& dropLocation)
    {
        DropResult result{};
        auto* player = RE::PlayerCharacter::GetSingleton();
        auto* form = RE::TESForm::GetFormByID(baseFormId);
        auto* object = form ? form->As<RE::TESBoundObject>() : nullptr;
        if (!player || !player->inventoryList || !object || !object->GetPlayable(object->GetBaseInstanceData()) ||
            (!object->Is(RE::ENUM_FORM_ID::kALCH) &&
                !(object->Is(RE::ENUM_FORM_ID::kWEAP) && isThrowableWeapon(static_cast<RE::TESObjectWEAP*>(object))))) {
            result.reason = "unsupported-inventory-item";
            return result;
        }
        std::uint32_t chosenStack = kInvalidStackId;
        {
            const RE::BSAutoReadLock lock{ player->inventoryList->rwLock };
            std::uint32_t scanned = 0;
            for (const auto& entry : player->inventoryList->data) {
                if (++scanned > 16384) {
                    break;
                }
                if (entry.object != object) {
                    continue;
                }
                std::uint32_t stackId = 0;
                for (auto* stack = entry.stackData.get(); stack && stackId < 4096;
                    stack = stack->nextStack.get(), ++stackId) {
                    if (stack->GetCount() > 0) {
                        chosenStack = stackId;
                        break;
                    }
                }
                break;
            }
        }
        if (chosenStack == kInvalidStackId) {
            result.reason = "item-no-longer-owned";
            return result;
        }
        return dropInventoryStackToWorld(*player, object, chosenStack, dropLocation);
    }

    DropResult dropInventoryItemStackToWorld(std::uint32_t baseFormId, std::uint16_t uniqueId,
        const RE::NiPoint3& dropLocation)
    {
        DropResult result{};
        auto* player = RE::PlayerCharacter::GetSingleton();
        auto* form = RE::TESForm::GetFormByID(baseFormId);
        auto* object = form ? form->As<RE::TESBoundObject>() : nullptr;
        auto* model = object ? object->As<RE::TESModel>() : nullptr;
        const char* modelPath = model ? model->GetModel() : nullptr;
        /*
         * Ordinary items carry their ground model as a TESModel. Armor keeps its male
         * and female ground models in its biped form instead, which is not a TESModel,
         * so armor is admitted without reading that VR-unverified layout: one without a
         * ground model gets no physics body, and the pending grab then times out and
         * returns it to inventory.
         */
        const bool hasGroundModel = (modelPath && *modelPath) || (object && object->Is(RE::ENUM_FORM_ID::kARMO));
        if (!player || !player->inventoryList || !object || !object->GetPlayable(object->GetBaseInstanceData()) ||
            !hasGroundModel) {
            result.reason = "unsupported-inventory-item";
            return result;
        }
        // inventory_drop_stack_policy: never the copy the player wears.
        constexpr std::uint32_t kMaxStacks = 64;
        std::array<inventory_drop_stack_policy::StackFacts, kMaxStacks> facts{};
        std::uint32_t factCount = 0;
        {
            const RE::BSAutoReadLock lock{ player->inventoryList->rwLock };
            std::uint32_t scanned = 0;
            for (const auto& entry : player->inventoryList->data) {
                if (++scanned > 16384) {
                    break;
                }
                if (entry.object != object) {
                    continue;
                }
                for (auto* stack = entry.stackData.get(); stack && factCount < kMaxStacks;
                    stack = stack->nextStack.get()) {
                    const auto* extra = stack->extra.get();
                    const auto* tag = extra ? extra->GetByType<RE::ExtraUniqueID>() : nullptr;
                    const auto count = stack->GetCount();
                    facts[factCount++] = { .count = count > 0 ? static_cast<std::uint32_t>(count) : 0u,
                        .wornCopies = inventory_stack_wear::wornCopies(*stack),
                        .uniqueId = tag ? tag->uniqueID : std::uint16_t{ 0 } };
                }
                break;
            }
        }
        const auto chosen =
            inventory_drop_stack_policy::choose(std::span{ facts.data(), factCount }, uniqueId);
        const std::uint32_t chosenStack = chosen ? *chosen : kInvalidStackId;
        if (chosenStack == kInvalidStackId) {
            result.reason = "item-no-longer-owned";
            return result;
        }
        return dropInventoryStackToWorld(*player, object, chosenStack, dropLocation);
    }

    DropResult dropEquippedThrowableToWorld(const RE::NiPoint3& dropLocation)
    {
        DropResult result{};
        auto* player = RE::PlayerCharacter::GetSingleton();
        if (!player || !player->inventoryList) {
            result.reason = "missing-player-inventory";
            return result;
        }
        RE::TESObjectWEAP* selected{};
        std::uint32_t selectedStack = kInvalidStackId;
        {
            const RE::BSAutoReadLock lock{ player->inventoryList->rwLock };
            std::uint32_t scanned = 0;
            for (const auto& entry : player->inventoryList->data) {
                if (++scanned > 16384) {
                    result.reason = "inventory-scan-limit";
                    return result;
                }
                auto* weapon = entry.object ? entry.object->As<RE::TESObjectWEAP>() : nullptr;
                if (!isThrowableWeapon(weapon))
                    continue;
                std::uint32_t stackId = 0;
                for (auto* stack = entry.stackData.get(); stack; stack = stack->nextStack.get(), ++stackId) {
                    if (stackId >= 4096) {
                        result.reason = "stack-scan-limit";
                        return result;
                    }
                    if (stack->GetCount() == 0 || !stack->IsEquipped())
                        continue;
                    if (selected) {
                        result.reason = "ambiguous-equipped-throwable";
                        return result;
                    }
                    const auto* instance = stack->extra ? stack->extra->GetByType<RE::ExtraInstanceData>() : nullptr;
                    const auto* extra = stack->extra ? stack->extra->GetByType<RE::BGSObjectInstanceExtra>() : nullptr;
                    GrenadeRuntimeData runtime{};
                    if (!resolveGrenadeRuntimeDataForSources(weapon, instance ? instance->data.get() : nullptr, extra,
                            runtime)) {
                        result.reason = "unsupported-equipped-throwable";
                        return result;
                    }
                    selected = weapon;
                    selectedStack = stackId;
                }
            }
        }
        if (!selected) {
            result.reason = "no-equipped-throwable";
            return result;
        }
        // Resolve and remove the exact equipped stack in this frame-thread call.
        // No cached form choice, first-owned-stack substitution or equip mutation.
        return dropInventoryStackToWorld(*player, selected, selectedStack, dropLocation);
    }

    bool createExplosionAtReference(RE::TESObjectREFR* ref, RE::BGSExplosion* explosion)
    {
        if (!ref || !explosion) {
            return false;
        }

        auto* dataHandler = RE::TESDataHandler::GetSingleton();
        auto* cell = ref->GetParentCell();
        if (!dataHandler || !cell) {
            return false;
        }

        RE::NEW_REFR_DATA data{};
        data.location = ref->Get3D() ? ref->Get3D()->world.translate : ref->data.location;
        data.direction = ref->data.angle;
        data.object = explosion;
        data.interior = cell->IsInterior() ? cell : nullptr;
        data.world = cell->IsExterior() ? cell->worldSpace : nullptr;
        data.clearStillLoadingFlag = true;
        data.initializeScripts = true;

        const auto handle = dataHandler->CreateReferenceAtLocation(data);
        return handle.get() != nullptr;
    }

    const char* detonationModeName(GrenadeDetonationMode mode) noexcept
    {
        switch (mode) {
        case GrenadeDetonationMode::Unsupported:
            return "unsupported";
        case GrenadeDetonationMode::TimedFuse:
            return "timed-fuse";
        case GrenadeDetonationMode::Impact:
            return "impact";
        case GrenadeDetonationMode::Proximity:
            return "proximity";
        default:
            return "unknown";
        }
    }

    bool playPinPulledFeedbackAtReference(RE::TESObjectREFR* ref) { return playObjectPickupSoundAtReference(ref); }

    bool returnDroppedReferenceToInventory(RE::TESObjectREFR* ref)
    {
        auto* player = RE::PlayerCharacter::GetSingleton();
        if (!player || !ref || ref->IsDeleted() || ref->IsDisabled()) {
            return false;
        }

        /*
         * Native activation is the same locally established loose-weapon
         * pickup transfer used by ROCK's equip path. It moves this exact
         * reference (including its instance data) back into player inventory.
         */
        return ref->ActivateRef(player, nullptr, 1, false, false, false);
    }

    void disableAndDeleteReference(RE::TESObjectREFR* ref)
    {
        if (!ref || ref->IsDeleted()) {
            return;
        }
        if (!ref->IsDisabled()) {
            ref->Disable();
        }
        ref->SetWantsDelete(true);
    }
}
