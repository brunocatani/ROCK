#include "physics-interaction/weapon/equip/WeaponEquipTransfer.h"
#include "physics-interaction/weapon/equip/EquipPickupScope.h"
#include "physics-interaction/weapon/equip/WeaponTransitionAnimationAcceleration.h"
#include "physics-interaction/weapon/native/NativeEquippedModelLifetime.h"
#include "physics-interaction/weapon/native/NativeHandEquipment.h"
#include "physics-interaction/weapon/native/NativeInventoryHandSlots.h"
#include "physics-interaction/weapon/native/NativePipboyWornRows.h"
#include "physics-interaction/weapon/native/TriggerEquipReadinessTrace.h"

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/native/NativeMemory.h"
#include "physics-interaction/native/player/InventoryStackWear.h"
#include "physics-interaction/stash/ShoulderStashTransfer.h"
#include "physics-interaction/weapon/native/NativeOneHandRestore.h"
#include "physics-interaction/weapon/native/NativeWeaponEquipAudio.h"

#include "RE/Bethesda/Actor.h"
#include "RE/Bethesda/BGSInventoryItem.h"
#include "RE/Bethesda/BSExtraData.h"
#include "RE/Bethesda/BSLock.h"
#include "RE/Bethesda/PlayerCharacter.h"
#include "RE/Bethesda/TESBoundObjects.h"
#include "RE/Bethesda/TESObjectREFRs.h"

#include <REL/Relocation.h>
#include "rock_support/Fo4VrRuntime.h"

#include <array>
#include <optional>
#include <utility>

namespace rock::weapon_equip_transfer
{
    namespace
    {
        using UnequipObject = bool (*)(RE::ActorEquipManager*, RE::Actor*, const RE::BGSObjectInstance*, std::uint32_t,
            const RE::BGSEquipSlot*, std::uint32_t, bool, bool, bool, bool, const RE::BGSEquipSlot*);

        [[nodiscard]] UnequipObject validatedUnequipObject() noexcept
        {
            if (!REL::Module::IsVR() || REL::Module::get().version() != F4SE::RUNTIME_VR_1_2_72)
                return nullptr;
            // FO4VR 1.2.72: 140E70280 -> 140E745F0.
            constexpr std::array<std::uint8_t, 15> expected{
                0x48,
                0x8B,
                0xC4,
                0x48,
                0x89,
                0x58,
                0x18,
                0x55,
                0x57,
                0x41,
                0x56,
                0x48,
                0x83,
                0xEC,
                0x70,
            };
            const auto target = REL::Offset(0xE70280).address();
            std::array<std::uint8_t, expected.size()> actual{};
            if (!native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(target), actual.data(),
                    actual.size()) ||
                (actual != expected && !native_inventory_hand_slots::ownsNativeUnequipEntry()))
                return nullptr;
            return reinterpret_cast<UnequipObject>(target);
        }

        struct InventoryWeaponStack
        {
            bool found = false;
            bool matchedInstanceData = false;
            std::uint32_t stackID = 0;
            std::uint32_t count = 0;
            std::uintptr_t stackAddress = 0;
            RE::BSTSmartPointer<RE::TBO_InstanceData> instanceData{};
            const RE::BGSEquipSlot* equipSlot = nullptr;
            std::uint32_t wornCopies = 0;
            std::uint16_t uniqueID = 0;
        };

        using inventory_stack_wear::hasUnwornCopy;
        using inventory_stack_wear::wornCopies;

        [[nodiscard]] std::uint16_t uniqueID(const RE::BGSInventoryItem::Stack& stack) noexcept
        {
            const auto* tag = stack.extra ? stack.extra->GetByType<RE::ExtraUniqueID>() : nullptr;
            return tag ? tag->uniqueID : 0;
        }

        // Stack merge (1401AFD00) ignores worn bits; tag split copy with ExtraUniqueID (140098880) so identical copies stay separate.
        using NextUniqueID = std::uint16_t (*)(RE::TESObjectREFR*);
        using SetUniqueID = void (*)(RE::ExtraDataList*, std::uint16_t, std::uint32_t);
        using ItemFilter = bool (*)(RE::TESBoundObject*, RE::TESBoundObject*);
        using WriteInventoryStacks = void (*)(RE::TESObjectREFR*, RE::TESBoundObject*,
            RE::BGSInventoryItem::StackDataCompareFunctor*, RE::BGSInventoryItem::StackDataWriteFunctor*, ItemFilter,
            bool);

        template <std::size_t N>
        [[nodiscard]] std::uintptr_t verifiedEntry(const std::uintptr_t rva,
            const std::array<std::uint8_t, N>& expected) noexcept
        {
            const auto address = REL::Offset(rva).address();
            std::array<std::uint8_t, N> live{};
            return native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(address), live.data(), N) &&
                    live == expected
                ? address
                : 0;
        }

        class ExactStack final : public RE::BGSInventoryItem::StackDataCompareFunctor
        {
        public:
            explicit ExactStack(const std::uintptr_t stack) noexcept : _stack(stack) {}

            bool CompareData(const RE::BGSInventoryItem::Stack& stack) override
            {
                return reinterpret_cast<std::uintptr_t>(&stack) == _stack;
            }

        private:
            std::uintptr_t _stack;
        };

        class TagSplitCopy final : public RE::BGSInventoryItem::StackDataWriteFunctor
        {
        public:
            TagSplitCopy(const SetUniqueID set, const std::uint16_t id, const std::uint32_t base) noexcept :
                _set(set), _id(id), _base(base)
            {
                shouldSplitStacks = true;
                transferEquippedToSplitStack = false;
            }

            void WriteDataImpl(RE::TESBoundObject&, RE::BGSInventoryItem::Stack& stack) override
            {
                if (stack.count != 1 || !stack.extra)
                    return;
                _set(stack.extra.get(), _id, _base);
                using Flag = RE::BGSInventoryItem::Stack::Flag;
                stack.flags.reset(Flag::kSlotIndex1, Flag::kSlotIndex2, Flag::kSlotIndex3, Flag::kInvShouldEquip);
                written = true;
            }

            bool written{ false };

        private:
            SetUniqueID _set;
            std::uint16_t _id;
            std::uint32_t _base;
        };

        // Stack write (1401B0510) skips BGSInventoryListEvent; emit manually so Pip-Boy rebuilds rows.
        void notifyStackChanged(RE::PlayerCharacter* player, RE::TESObjectWEAP* weapon, const std::uint32_t stackID,
            const std::uint32_t count) noexcept
        {
            RE::BGSInventoryListEvent::Event event{};
            event.changeType = RE::BGSInventoryListEvent::Type::kChangedStack;
            event.owner = player->inventoryList->owner;
            event.objAffected = weapon;
            event.count = count;
            event.stackID = stackID;
            player->inventoryList->Notify(event);
        }

        [[nodiscard]] InventoryWeaponStack separateWornCopy(RE::PlayerCharacter* player, RE::TESObjectWEAP* weapon,
            const InventoryWeaponStack& worn, std::uint16_t id = 0) noexcept
        {
            struct Entries
            {
                WriteInventoryStacks write;
                NextUniqueID next;
                SetUniqueID set;
            };

            static const Entries entries{
                reinterpret_cast<WriteInventoryStacks>(verifiedEntry(0x3E3700,
                    std::to_array<std::uint8_t>({ 0x48, 0x8B, 0x89, 0xF8, 0x00, 0x00, 0x00, 0x48, 0x85, 0xC9, 0x74,
                        0x0E, 0x0F, 0xB6, 0x44, 0x24, 0x30, 0x88, 0x44, 0x24, 0x30 }))),
                reinterpret_cast<NextUniqueID>(verifiedEntry(0x3E3A10,
                    std::to_array<std::uint8_t>({ 0x4C, 0x8B, 0xDC, 0x53, 0x56, 0x57, 0x48, 0x83, 0xEC, 0x60, 0x33,
                        0xF6, 0x4D, 0x89, 0x73, 0x18, 0x4C, 0x8B, 0xB1, 0xF8, 0x00, 0x00, 0x00 }))),
                reinterpret_cast<SetUniqueID>(verifiedEntry(0x098880,
                    std::to_array<std::uint8_t>({ 0x48, 0x89, 0x5C, 0x24, 0x10, 0x48, 0x89, 0x6C, 0x24, 0x18, 0x56,
                        0x41, 0x56, 0x41, 0x57, 0x48, 0x83, 0xEC, 0x20 }))),
            };
            if (!entries.write || !entries.next || !entries.set) {
                ROCK_LOG_WARN(Weapon, "Identical copy separation unavailable: stack write entry validation failed");
                return {};
            }
            if (!id)
                id = entries.next(player);
            if (!id)
                return {};
            const auto base = player->GetFormID();
            ExactStack compare(worn.stackAddress);
            TagSplitCopy write(entries.set, id, base);
            entries.write(
                player, weapon, &compare, &write,
                [](RE::TESBoundObject* item, RE::TESBoundObject* object) { return item == object; }, false);
            if (!write.written)
                return {};

            const auto split = [&]() -> InventoryWeaponStack {
                const RE::BSAutoReadLock inventoryLock{ player->inventoryList->rwLock };
                for (auto& inventoryItem : player->inventoryList->data) {
                    if (inventoryItem.object != weapon)
                        continue;
                    std::uint32_t stackID = 0;
                    for (auto* stack = inventoryItem.stackData.get(); stack;
                        stack = stack->nextStack.get(), ++stackID) {
                        const auto* tag = stack->extra ? stack->extra->GetByType<RE::ExtraUniqueID>() : nullptr;
                        if (!tag || tag->uniqueID != id || tag->baseID != base)
                            continue;
                        RE::BSTSmartPointer<RE::TBO_InstanceData> instanceData{};
                        if (const auto* instanceExtra = stack->extra->GetByType<RE::ExtraInstanceData>()) {
                            instanceData = instanceExtra->data;
                        }
                        return InventoryWeaponStack{
                            .found = true,
                            .matchedInstanceData = instanceData.get() == worn.instanceData.get(),
                            .stackID = stackID,
                            .count = stack->GetCount(),
                            .stackAddress = reinterpret_cast<std::uintptr_t>(stack),
                            .instanceData = std::move(instanceData),
                            .equipSlot = worn.equipSlot,
                            .wornCopies = wornCopies(*stack),
                            .uniqueID = id,
                        };
                    }
                }
                return {};
            }();
            // Outside the inventory lock: the Pip-Boy sink reads the list.
            if (split.found)
                notifyStackChanged(player, weapon, split.stackID, split.count);
            return split;
        }

        struct EquippedWeaponSnapshot
        {
            RE::TESObjectWEAP* weapon = nullptr;
            RE::TBO_InstanceData* instanceData = nullptr;
            std::uint32_t equipIndex = 0;
            const RE::BGSEquipSlot* equipSlot = nullptr;
        };

        struct InventoryWeaponStackSnapshot
        {
            weapon_inventory_stack_selection_policy::Snapshot witnesses{};
            std::array<InventoryWeaponStack, weapon_inventory_stack_selection_policy::kMaximumObservedStacks> stacks{};
        };

        [[nodiscard]] RE::TESObjectWEAP* asWeaponForm(RE::TESForm* form) noexcept
        {
            if (!form || form->formType != RE::ENUM_FORM_ID::kWEAP) {
                return nullptr;
            }

            return form->As<RE::TESObjectWEAP>();
        }

        [[nodiscard]] EquippedWeaponSnapshot readEquippedWeaponSnapshot(const std::uint32_t index = 0) noexcept
        {
            EquippedWeaponSnapshot snapshot{};
            auto* equipData = f4vr::getEquippedWeaponItem(index);
            auto* weaponForm = equipData ? equipData->item.object : nullptr;
            snapshot.weapon = asWeaponForm(weaponForm);
            snapshot.instanceData = equipData ? equipData->item.instanceData.get() : nullptr;
            snapshot.equipIndex = equipData ? equipData->equipIndex.index : 0;
            snapshot.equipSlot = equipData ? equipData->equipSlot : nullptr;
            return snapshot;
        }

        [[nodiscard]] RE::BSTSmartPointer<RE::TBO_InstanceData> resolveReferenceInstanceData(
            RE::TESObjectREFR* refr) noexcept
        {
            if (!refr || !refr->extraList) {
                return {};
            }

            const auto* instanceExtra = refr->extraList->GetByType<RE::ExtraInstanceData>();
            return instanceExtra ? instanceExtra->data : RE::BSTSmartPointer<RE::TBO_InstanceData>{};
        }

        [[nodiscard]] InventoryWeaponStackSnapshot captureWeaponStacks(RE::PlayerCharacter* player,
            RE::TESObjectWEAP* weapon, const bool retainRuntimeStacks) noexcept
        {
            InventoryWeaponStackSnapshot snapshot{};
            if (!player || !weapon || !player->inventoryList) {
                return snapshot;
            }

            const RE::BSAutoReadLock inventoryLock{ player->inventoryList->rwLock };
            for (auto& inventoryItem : player->inventoryList->data) {
                if (inventoryItem.object != weapon) {
                    continue;
                }

                std::uint32_t stackID = 0;
                for (auto* stack = inventoryItem.stackData.get(); stack; stack = stack->nextStack.get(), ++stackID) {
                    if (snapshot.witnesses.count >= snapshot.stacks.size()) {
                        snapshot.witnesses.complete = false;
                        return snapshot;
                    }

                    RE::TBO_InstanceData* instanceData = nullptr;
                    if (stack->extra) {
                        if (const auto* instanceExtra = stack->extra->GetByType<RE::ExtraInstanceData>()) {
                            instanceData = instanceExtra->data.get();
                        }
                    }
                    auto* equipSlot = weapon->GetEquipSlot(instanceData);
                    if (!equipSlot) {
                        equipSlot = weapon->GetEquipSlot(nullptr);
                    }
                    const auto snapshotIndex = snapshot.witnesses.count++;
                    snapshot.witnesses.stacks[snapshotIndex] = weapon_inventory_stack_selection_policy::StackWitness{
                        .stackAddress = reinterpret_cast<std::uintptr_t>(stack),
                        .instanceDataAddress = reinterpret_cast<std::uintptr_t>(instanceData),
                        .count = stack->GetCount(),
                    };
                    if (retainRuntimeStacks) {
                        snapshot.stacks[snapshotIndex] = InventoryWeaponStack{
                            .found = true,
                            .stackID = stackID,
                            .count = stack->GetCount(),
                            .stackAddress = reinterpret_cast<std::uintptr_t>(stack),
                            .instanceData = RE::BSTSmartPointer<RE::TBO_InstanceData>{ instanceData },
                            .equipSlot = equipSlot,
                            .wornCopies = wornCopies(*stack),
                        };
                    }
                }
            }
            return snapshot;
        }

        [[nodiscard]] InventoryWeaponStack findEquippedWeaponStack(RE::PlayerCharacter* player,
            RE::TESObjectWEAP* weapon, const RE::TBO_InstanceData* expectedInstanceData,
            const std::uint32_t index = 0) noexcept
        {
            InventoryWeaponStack fallback{};
            std::uint32_t equippedCandidateCount = 0;
            if (!player || !weapon || !player->inventoryList) {
                return fallback;
            }

            const auto equipped = readEquippedWeaponSnapshot(index);
            if (equipped.weapon != weapon || equipped.instanceData != expectedInstanceData || !equipped.equipSlot)
                return fallback;
            const RE::BGSObjectInstance exact(weapon, equipped.instanceData);
            const native_inventory_hand_slots::Scope inventoryOwner(player);
            using RelativeSlot = int (*)(const RE::BGSObjectInstance*, const RE::BGSEquipSlot*);
            const auto ordinal =
                reinterpret_cast<RelativeSlot>(REL::Offset(0x146340).address())(&exact, equipped.equipSlot);
            if (ordinal < 0 || ordinal > 2)
                return fallback;
            const auto worn = static_cast<RE::BGSInventoryItem::Stack::Flag>(1u << ordinal);

            const RE::BSAutoReadLock inventoryLock{ player->inventoryList->rwLock };
            for (auto& inventoryItem : player->inventoryList->data) {
                if (inventoryItem.object != weapon) {
                    continue;
                }

                std::uint32_t stackID = 0;
                for (auto* stack = inventoryItem.stackData.get(); stack; stack = stack->nextStack.get(), ++stackID) {
                    if (!stack->flags.any(worn)) {
                        continue;
                    }

                    ++equippedCandidateCount;
                    RE::BSTSmartPointer<RE::TBO_InstanceData> instanceData{};
                    if (stack->extra) {
                        if (const auto* instanceExtra = stack->extra->GetByType<RE::ExtraInstanceData>()) {
                            instanceData = instanceExtra->data;
                        }
                    }

                    InventoryWeaponStack candidate{
                        .found = true,
                        .matchedInstanceData = expectedInstanceData && instanceData.get() == expectedInstanceData,
                        .stackID = stackID,
                        .count = stack->GetCount(),
                        .stackAddress = reinterpret_cast<std::uintptr_t>(stack),
                        .instanceData = instanceData,
                        .equipSlot = equipped.equipSlot,
                        .wornCopies = wornCopies(*stack),
                        .uniqueID = uniqueID(*stack),
                    };

                    if (candidate.matchedInstanceData) {
                        return candidate;
                    }
                    if (!fallback.found) {
                        fallback = candidate;
                    }
                }
            }

            if (expectedInstanceData && equippedCandidateCount != 1u) {
                return {};
            }
            return fallback;
        }

        [[nodiscard]] std::optional<std::uint32_t> findUnwornCopy(RE::PlayerCharacter* player,
            RE::TESObjectWEAP* weapon, const RE::TBO_InstanceData* instanceData, const std::uint16_t tag) noexcept
        {
            const RE::BSAutoReadLock inventoryLock{ player->inventoryList->rwLock };
            for (auto& inventoryItem : player->inventoryList->data) {
                if (inventoryItem.object != weapon)
                    continue;
                std::uint32_t stackID = 0;
                for (auto* stack = inventoryItem.stackData.get(); stack; stack = stack->nextStack.get(), ++stackID) {
                    const auto* instanceExtra =
                        stack->extra ? stack->extra->GetByType<RE::ExtraInstanceData>() : nullptr;
                    if (hasUnwornCopy(*stack) &&
                        (instanceExtra ? instanceExtra->data.get() : nullptr) == instanceData &&
                        uniqueID(*stack) == tag) {
                        return stackID;
                    }
                }
            }
            return std::nullopt;
        }

        [[nodiscard]] PipboyRowCopies rowCopiesAt(RE::PlayerCharacter* player, RE::TESObjectWEAP* weapon,
            const std::uintptr_t reference) noexcept
        {
            PipboyRowCopies row{};
            std::array<std::uintptr_t, 2> worn{};
            for (std::uint32_t index = 0; index < worn.size(); ++index) {
                const auto equipped = readEquippedWeaponSnapshot(index);
                if (equipped.weapon == weapon)
                    worn[index] = findEquippedWeaponStack(player, weapon, equipped.instanceData, index).stackAddress;
            }
            const RE::BSAutoReadLock inventoryLock{ player->inventoryList->rwLock };
            for (auto& inventoryItem : player->inventoryList->data) {
                if (inventoryItem.object != weapon)
                    continue;
                const RE::BGSInventoryItem::Stack* pressed = nullptr;
                for (auto* stack = inventoryItem.stackData.get(); stack; stack = stack->nextStack.get())
                    if (reinterpret_cast<std::uintptr_t>(stack) == reference)
                        pressed = stack;
                if (!pressed)
                    return {};
                row.valid = true;
                std::int32_t stackID = 0;
                for (auto* stack = inventoryItem.stackData.get(); stack; stack = stack->nextStack.get(), ++stackID) {
                    if (!native_pipboy_worn_rows::sameWeaponRow(*pressed, *stack))
                        continue;
                    row.copies += stack->GetCount();
                    for (std::uint32_t index = 0; index < worn.size(); ++index)
                        if (worn[index] == reinterpret_cast<std::uintptr_t>(stack))
                            row.wornStack[index] = stackID;
                }
                return row;
            }
            return {};
        }

        EquipResult equipSelectedStack(RE::PlayerCharacter* player, RE::ActorEquipManager* equipManager,
            const InventoryWeaponStack& selected, held_weapon_instant_transition::RequestReason reason,
            EquipResult result, const bool secondary = false, const bool secondaryLeft = false) noexcept
        {
            InventoryWeaponStack separated{};
            if (selected.wornCopies) {
                if (selected.count > selected.wornCopies)
                    separated = separateWornCopy(player, result.weapon, selected);
                ROCK_LOG_INFO(Weapon,
                    "Identical copy separation weapon={:08X} wornStack={} count={} worn={} separated={} copyStack={}",
                    result.weapon->formID, selected.stackID, selected.count, selected.wornCopies, separated.found,
                    separated.stackID);
                if (!separated.found) {
                    result.reason = EquipReason::InventoryStackNotFound;
                    return result;
                }
            }
            const auto& stack = separated.found ? separated : selected;
            result.stackID = stack.stackID;
            result.requestedInstanceData = reinterpret_cast<std::uintptr_t>(stack.instanceData.get());
            RE::BGSObjectInstance objectInstance(result.weapon, stack.instanceData.get());
            const std::uint32_t index = secondary ? 1u : 0u;
            if (!native_one_hand_restore::disabled()) {
                result.reason = EquipReason::OneHandRestoreActive;
                return result;
            }

            struct ImmediateEquip
            {
                held_weapon_instant_transition::ImmediateEquipInput input;
                held_weapon_instant_transition::ImmediateEquipResult result{};
            } immediate{ .input = {
                             .manager = equipManager,
                             .player = player,
                             .object = &objectInstance,
                             .stackID = stack.stackID,
                             .equipSlot = stack.equipSlot,
                             .reason = reason,
                         } };

            if (secondary) {
                (void)native_hand_equipment::equipIntoSecondary(
                    player, result.weapon, stack.instanceData.get(), secondaryLeft,
                    [](const RE::BGSEquipSlot* slot, void* context) {
                        auto& call = *static_cast<ImmediateEquip*>(context);
                        call.input.equipSlot = slot;
                        call.result = held_weapon_instant_transition::equipImmediatelyWithoutActions(call.input);
                        return call.result.managerAccepted;
                    },
                    &immediate);
            } else {
                immediate.result = held_weapon_instant_transition::equipImmediatelyWithoutActions(immediate.input);
            }
            result.instantTransition = immediate.result;
            result.usedImmediateEquip = result.instantTransition.managerAccepted;
            if (!result.instantTransition.managerAccepted) {
                result.reason = result.instantTransition.code ==
                        held_weapon_instant_transition::ImmediateEquipCode::CapabilityUnavailable
                    ? EquipReason::InstantTransitionUnavailable
                    : EquipReason::EquipObjectFailed;
                return result;
            }
            if (!result.instantTransition.success()) {
                result.reason = EquipReason::InvalidNativeActionTrace;
                return result;
            }

            const auto equippedAfter = readEquippedWeaponSnapshot(index);
            result.observedEquippedFormID = equippedAfter.weapon ? equippedAfter.weapon->GetFormID() : 0;
            result.observedEquippedInstanceData = reinterpret_cast<std::uintptr_t>(equippedAfter.instanceData);
            result.observedEquipIndex = equippedAfter.equipIndex;
            result.committed = equippedAfter.weapon == result.weapon &&
                (!stack.instanceData || equippedAfter.instanceData == stack.instanceData.get());
            if (!result.committed) {
                result.reason = EquipReason::EquippedIdentityMismatch;
                return result;
            }

            const auto equippedStack = findEquippedWeaponStack(player, result.weapon, stack.instanceData.get(), index);
            result.matchedEquippedStack = equippedStack.found &&
                weapon_inventory_stack_selection_policy::matchesEquippedStack(
                    { stack.stackAddress, reinterpret_cast<std::uintptr_t>(stack.instanceData.get()), stack.count },
                    { equippedStack.stackAddress, reinterpret_cast<std::uintptr_t>(equippedStack.instanceData.get()),
                        equippedStack.count });
            ROCK_LOG_INFO(Weapon,
                "Held equip stack validation weapon={:08X} requestedIndex={} equippedIndex={} found={} "
                "identityMatch={} requestedNode=0x{:X} equippedNode=0x{:X} requestedInstance=0x{:X} "
                "equippedInstance=0x{:X}",
                result.weapon->formID, stack.stackID, equippedStack.stackID, equippedStack.found,
                result.matchedEquippedStack, stack.stackAddress, equippedStack.stackAddress,
                reinterpret_cast<std::uintptr_t>(stack.instanceData.get()),
                reinterpret_cast<std::uintptr_t>(equippedStack.instanceData.get()));
            if (!result.matchedEquippedStack) {
                result.reason = EquipReason::EquippedStackMismatch;
                return result;
            }
            separateSpareCopiesFromWornStacks();
            result.success = true;
            result.reason = EquipReason::ActivateRefThenInstantEquip;
            return result;
        }

        InventoryWeaponStack findSelectedInventoryStack(const InventorySelection& selection) noexcept
        {
            auto* player = RE::PlayerCharacter::GetSingleton();
            auto* weapon = RE::TESForm::GetFormByID<RE::TESObjectWEAP>(selection.formID);
            if (!selection.stack || !player || !player->inventoryList || !weapon)
                return {};
            const RE::BSAutoReadLock lock{ player->inventoryList->rwLock };
            std::size_t scanned = 0;
            for (const auto& entry : player->inventoryList->data) {
                if (++scanned > 16384)
                    return {};
                if (entry.object != weapon)
                    continue;
                std::uint32_t index = 0;
                for (auto* stack = entry.stackData.get();
                    stack && index < weapon_inventory_stack_selection_policy::kMaximumObservedStacks;
                    stack = stack->nextStack.get(), ++index) {
                    if (stack != selection.stack.get())
                        continue;
                    if (!hasUnwornCopy(*stack))
                        return {};
                    RE::BSTSmartPointer<RE::TBO_InstanceData> instance{};
                    if (stack->extra) {
                        if (const auto* extra = stack->extra->GetByType<RE::ExtraInstanceData>())
                            instance = extra->data;
                    }
                    if (instance.get() != selection.instance.get())
                        return {};
                    auto* slot = weapon->GetEquipSlot(instance.get());
                    if (!slot)
                        slot = weapon->GetEquipSlot(nullptr);
                    return { .found = true,
                        .matchedInstanceData = true,
                        .stackID = index,
                        .count = stack->GetCount(),
                        .stackAddress = reinterpret_cast<std::uintptr_t>(stack),
                        .instanceData = std::move(instance),
                        .equipSlot = slot,
                        .wornCopies = wornCopies(*stack) };
                }
                return {};
            }
            return {};
        }

    }

    const char* equipReasonName(EquipReason reason) noexcept
    {
        switch (reason) {
        case EquipReason::MissingRef:
            return "missing-ref";
        case EquipReason::MissingPlayer:
            return "missing-player";
        case EquipReason::MissingEquipManager:
            return "missing-equip-manager";
        case EquipReason::DeletedOrDisabled:
            return "deleted-or-disabled";
        case EquipReason::PlayerRef:
            return "player-ref";
        case EquipReason::MissingBaseForm:
            return "missing-base-form";
        case EquipReason::UnsupportedBaseForm:
            return "unsupported-base-form";
        case EquipReason::MissingEquipSlot:
            return "missing-equip-slot";
        case EquipReason::ActivateRefFailed:
            return "activate-ref-failed";
        case EquipReason::MissingInventoryList:
            return "missing-inventory-list";
        case EquipReason::InventoryStackNotFound:
            return "inventory-stack-not-found";
        case EquipReason::EquipObjectFailed:
            return "equip-object-failed";
        case EquipReason::InstantTransitionUnavailable:
            return "instant-transition-unavailable";
        case EquipReason::InvalidNativeActionTrace:
            return "invalid-native-action-trace";
        case EquipReason::EquippedIdentityMismatch:
            return "equipped-identity-mismatch";
        case EquipReason::EquippedStackMismatch:
            return "equipped-stack-mismatch";
        case EquipReason::OneHandRestoreActive:
            return "one-hand-restore-active";
        case EquipReason::InventoryInstantEquip:
            return "inventory-instant-equip";
        case EquipReason::ActivateRefThenInstantEquip:
            return "activate-ref-instant-equip";
        default:
            return "not-attempted";
        }
    }

    const char* dropReasonName(DropReason reason) noexcept
    {
        switch (reason) {
        case DropReason::MissingPlayer:
            return "missing-player";
        case DropReason::MissingEquippedWeapon:
            return "missing-equipped-weapon";
        case DropReason::UnsupportedEquippedForm:
            return "unsupported-equipped-form";
        case DropReason::MissingInventoryList:
            return "missing-inventory-list";
        case DropReason::InventoryStackNotFound:
            return "inventory-stack-not-found";
        case DropReason::RemoveItemFailed:
            return "remove-item-failed";
        case DropReason::DroppedReferenceUnavailable:
            return "dropped-reference-unavailable";
        case DropReason::Dropped:
            return "dropped";
        case DropReason::OneHandRestoreActive:
            return "one-hand-restore-active";
        case DropReason::UnequipUnavailable:
            return "unequip-unavailable";
        default:
            return "not-attempted";
        }
    }

    EquipResult transferHeldWeaponToPlayerAndEquip(EquipInput input) noexcept
    {
        EquipResult result{};
        auto* heldRef = input.heldRef.get();
        result.untransferredRef = std::move(input.heldRef);
        if (!heldRef) {
            result.reason = EquipReason::MissingRef;
            return result;
        }

        result.formID = heldRef->GetFormID();
        result.count = shoulder_stash::resolveReferenceStackCount(heldRef);
        if (heldRef->IsDeleted() || heldRef->IsDisabled()) {
            result.reason = EquipReason::DeletedOrDisabled;
            return result;
        }

        auto* player = RE::PlayerCharacter::GetSingleton();
        if (!player) {
            result.reason = EquipReason::MissingPlayer;
            return result;
        }

        if (heldRef == player) {
            result.reason = EquipReason::PlayerRef;
            return result;
        }

        auto* baseForm = heldRef->GetObjectReference();
        if (!baseForm) {
            result.reason = EquipReason::MissingBaseForm;
            return result;
        }

        result.weapon = baseForm->As<RE::TESObjectWEAP>();
        if (!result.weapon) {
            result.reason = EquipReason::UnsupportedBaseForm;
            return result;
        }

        auto* equipManager = RE::ActorEquipManager::GetSingleton();
        if (!equipManager) {
            result.reason = EquipReason::MissingEquipManager;
            return result;
        }

        if (!player->inventoryList) {
            result.reason = EquipReason::MissingInventoryList;
            return result;
        }

        const auto expectedInstanceData = resolveReferenceInstanceData(heldRef);
        if (input.transitionReason == held_weapon_instant_transition::RequestReason::SameHandTrigger)
            trigger_equip_readiness_trace::begin(result.weapon->formID, result.formID);
        const auto inventoryBeforeTransfer = captureWeaponStacks(player, result.weapon, false);
        result.attempted = true;
        const auto equippedBeforeTransfer = readEquippedWeaponSnapshot();
        result.previousEquippedFormID = equippedBeforeTransfer.weapon ? equippedBeforeTransfer.weapon->GetFormID() : 0;
        result.previousEquippedInstanceData = reinterpret_cast<std::uintptr_t>(equippedBeforeTransfer.instanceData);
        // Retain loose 3D before ActivateRef detaches and releases the ref's handle.
        result.detachedWorldModel.reset(heldRef->Get3D());
        trigger_equip_readiness_trace::parts(result.detachedWorldModel.get(), 0);
        trigger_equip_readiness_trace::stage("before-activate-ref");
        const bool activated = [&] {
            const equip_pickup::Scope intent(heldRef->GetFormID(), result.count);
            return heldRef->ActivateRef(player, nullptr, result.count, false, false, false);
        }();
        trigger_equip_readiness_trace::stage("after-activate-ref");
        if (!activated) {
            result.reason = EquipReason::ActivateRefFailed;
            return result;
        }
        result.transferredToInventory = true;
        // Release TESObjectREFR before stack lookup/EquipObject so pickup teardown completes.
        result.untransferredRef.reset();
        trigger_equip_readiness_trace::stage("world-ref-lease-released");

        const auto inventoryAfterTransfer = captureWeaponStacks(player, result.weapon, true);
        const auto stackSelection =
            weapon_inventory_stack_selection_policy::selectTransferredStack(inventoryBeforeTransfer.witnesses,
                inventoryAfterTransfer.witnesses, reinterpret_cast<std::uintptr_t>(expectedInstanceData.get()));
        trigger_equip_readiness_trace::stage("inventory-stack-resolved");
        result.preTransferStackCount = static_cast<std::uint32_t>(inventoryBeforeTransfer.witnesses.count);
        result.postTransferStackCount = static_cast<std::uint32_t>(inventoryAfterTransfer.witnesses.count);
        result.stackMutationCandidateCount = static_cast<std::uint32_t>(stackSelection.mutationCandidateCount);
        result.stackSelectionEvidence = stackSelection.evidence;
        const auto stack =
            stackSelection.found ? inventoryAfterTransfer.stacks[stackSelection.postIndex] : InventoryWeaponStack{};
        if (!stack.found) {
            result.reason = EquipReason::InventoryStackNotFound;
            return result;
        }
        if (!stack.equipSlot) {
            result.reason = EquipReason::MissingEquipSlot;
            return result;
        }

        result.matchedInstanceData = expectedInstanceData && stack.instanceData.get() == expectedInstanceData.get();
        result = equipSelectedStack(player, equipManager, stack, input.transitionReason, std::move(result),
            input.secondary, input.secondaryLeft);
        return result;
    }

    InventorySelection captureInventoryWeapon(std::uint32_t formID, std::uint32_t stackIndex) noexcept
    {
        auto* player = RE::PlayerCharacter::GetSingleton();
        auto* weapon = RE::TESForm::GetFormByID<RE::TESObjectWEAP>(formID);
        if (!player || !player->inventoryList || !weapon ||
            stackIndex >= weapon_inventory_stack_selection_policy::kMaximumObservedStacks)
            return {};
        const RE::BSAutoReadLock lock{ player->inventoryList->rwLock };
        std::size_t scanned = 0;
        for (const auto& entry : player->inventoryList->data) {
            if (++scanned > 16384)
                return {};
            if (entry.object != weapon)
                continue;
            auto stack = entry.stackData;
            for (std::uint32_t i = 0; stack && i < stackIndex; ++i)
                stack = stack->nextStack;
            if (!stack || !hasUnwornCopy(*stack))
                return {};
            RE::BSTSmartPointer<RE::TBO_InstanceData> instance{};
            if (stack->extra) {
                if (const auto* extra = stack->extra->GetByType<RE::ExtraInstanceData>())
                    instance = extra->data;
            }
            return { formID, stackIndex, std::move(stack), std::move(instance) };
        }
        return {};
    }

    bool inventoryWeaponCurrent(const InventorySelection& selection) noexcept
    {
        return findSelectedInventoryStack(selection).found;
    }

    EquipResult equipInventoryWeapon(const InventorySelection& selection, const bool slotOne,
        const bool slotOneLeft) noexcept
    {
        EquipResult result{};
        auto* player = RE::PlayerCharacter::GetSingleton();
        auto* manager = RE::ActorEquipManager::GetSingleton();
        result.weapon = RE::TESForm::GetFormByID<RE::TESObjectWEAP>(selection.formID);
        const auto stack = findSelectedInventoryStack(selection);
        if (!player || !manager || !result.weapon || !stack.found || !stack.equipSlot) {
            result.reason = EquipReason::InventoryStackNotFound;
            return result;
        }
        const auto before = readEquippedWeaponSnapshot();
        result.previousEquippedFormID = before.weapon ? before.weapon->GetFormID() : 0;
        result.previousEquippedInstanceData = reinterpret_cast<std::uintptr_t>(before.instanceData);
        result.formID = selection.formID;
        result.attempted = true;
        result.matchedInstanceData = stack.instanceData.get() == selection.instance.get();
        result = equipSelectedStack(player, manager, stack,
            held_weapon_instant_transition::RequestReason::InventoryEquip, std::move(result), slotOne, slotOneLeft);
        if (result.success)
            result.reason = EquipReason::InventoryInstantEquip;
        return result;
    }

    bool canRecoverHeldEquip() noexcept
    {
        return RE::PlayerCharacter::GetSingleton() && RE::ActorEquipManager::GetSingleton() && validatedUnequipObject();
    }

    bool unequipExactCurrentWeapon(const std::uint32_t formID, const std::uintptr_t instanceData) noexcept
    {
        auto* player = RE::PlayerCharacter::GetSingleton();
        auto* manager = RE::ActorEquipManager::GetSingleton();
        const auto equipped = readEquippedWeaponSnapshot();
        if (!equipped.weapon)
            return true;
        if (!player || !manager || equipped.weapon->GetFormID() != formID ||
            reinterpret_cast<std::uintptr_t>(equipped.instanceData) != instanceData)
            return false;
        const auto stack = findEquippedWeaponStack(player, equipped.weapon, equipped.instanceData);
        const auto unequip = validatedUnequipObject();
        if (!stack.found || !stack.equipSlot || !stack.count || !unequip ||
            stack.instanceData.get() != equipped.instanceData || !native_one_hand_restore::disabled())
            return false;
        RE::BGSObjectInstance object(equipped.weapon, stack.instanceData.get());
        const bool accepted =
            unequip(manager, player, &object, 1, stack.equipSlot, stack.stackID, false, true, false, true, nullptr);
        const auto remaining = readEquippedWeaponSnapshot();
        ROCK_LOG_INFO(Weapon, "Held transfer recovery unequip form={:08X} instance={:#x} accepted={} remaining={:08X}",
            formID, instanceData, accepted, remaining.weapon ? remaining.weapon->GetFormID() : 0u);
        return !remaining.weapon;
    }

    bool unequipEquippedIndex(const std::uint32_t index, const std::uint32_t formID,
        const std::uintptr_t instanceData) noexcept
    {
        auto* player = RE::PlayerCharacter::GetSingleton();
        auto* manager = RE::ActorEquipManager::GetSingleton();
        const auto equipped = readEquippedWeaponSnapshot(index);
        if (!equipped.weapon)
            return true;
        if (!player || !manager || index > 1 || equipped.weapon->GetFormID() != formID ||
            reinterpret_cast<std::uintptr_t>(equipped.instanceData) != instanceData)
            return false;
        const auto stack = findEquippedWeaponStack(player, equipped.weapon, equipped.instanceData, index);
        const auto unequip = validatedUnequipObject();
        const bool instanceMatch = stack.instanceData.get() == equipped.instanceData;
        if (!stack.found || !stack.equipSlot || !stack.count || !unequip || !instanceMatch ||
            !native_one_hand_restore::disabled()) {
            ROCK_LOG_WARN(Weapon,
                "Equipped index unequip refused index={} form={:08X} stackFound={} slot={} count={} unequip={} "
                "instanceMatch={} stackInstance={:#x} equippedInstance={:#x}",
                index, formID, stack.found, stack.equipSlot != nullptr, stack.count, unequip != nullptr, instanceMatch,
                reinterpret_cast<std::uintptr_t>(stack.instanceData.get()), instanceData);
            return false;
        }
        RE::BGSObjectInstance object(equipped.weapon, stack.instanceData.get());

        struct Call
        {
            UnequipObject unequip;
            RE::ActorEquipManager* manager;
            RE::PlayerCharacter* player;
            const RE::BGSObjectInstance* object;
            const RE::BGSEquipSlot* slot;
            std::uint32_t stackID;
            bool accepted;
        } call{ unequip, manager, player, &object, stack.equipSlot, stack.stackID, false };

        const auto run = [](void* context) noexcept {
            auto& c = *static_cast<Call*>(context);
            c.accepted =
                c.unequip(c.manager, c.player, c.object, 1, c.slot, c.stackID, false, true, false, true, nullptr);
        };
        const bool keepsOther = index <= 1 && readEquippedWeaponSnapshot(1 - index).weapon != nullptr;
        const auto stateBefore = f4vr::getNativeWeaponState(player);
        std::optional<native_equipped_model_lifetime::SurvivorVisibleScope> survivor;
        if (keepsOther)
            survivor.emplace();
        using AccelerationResult = weapon_transition_animation_acceleration::RequestResult;
        auto putAway = AccelerationResult::MissingInput;
        if (!keepsOther &&
            stateBefore == static_cast<std::uint32_t>(held_weapon_equip_state_policy::NativeWeaponState::Drawn)) {
            putAway = weapon_transition_animation_acceleration::request({
                .player = player,
                .identity = { .formID = formID, .instanceData = instanceData, .equipIndex = index },
                .direction = weapon_transition_animation_acceleration_policy::Direction::Sheathe,
            });
        }
        held_weapon_instant_transition::KeptDrawnUnequipResult kept{};
        if (keepsOther)
            kept = held_weapon_instant_transition::unequipKeepingDrawn(player, run, &call);
        if (!keepsOther || kept.code == held_weapon_instant_transition::ImmediateEquipCode::CapabilityUnavailable ||
            kept.code == held_weapon_instant_transition::ImmediateEquipCode::NestedScope ||
            kept.code == held_weapon_instant_transition::ImmediateEquipCode::MissingInput) {
            run(&call);
        }
        survivor.reset();
        const auto remaining = readEquippedWeaponSnapshot(index);
        const auto sheathesSuppressed = held_weapon_instant_transition_policy::actionCount(kept.actionTrace,
            held_weapon_instant_transition_policy::NativeAction::Sheathe);
        const auto stateAfter = f4vr::getNativeWeaponState(player);
        if (putAway == AccelerationResult::Armed &&
            stateAfter != static_cast<std::uint32_t>(held_weapon_equip_state_policy::NativeWeaponState::Sheathing)) {
            weapon_transition_animation_acceleration::cancel("unequip-started-no-put-away");
        }
        ROCK_LOG_INFO(Weapon,
            "Equipped index unequip index={} form={:08X} instance={:#x} slot={:08X} accepted={} remaining={:08X} "
            "keepsOther={} keptDrawn={} sheatheSuppressed={} nativeState={}->{} putAwayAcceleration={}",
            index, formID, instanceData, stack.equipSlot->formID, call.accepted,
            remaining.weapon ? remaining.weapon->GetFormID() : 0u, keepsOther,
            keepsOther ? held_weapon_instant_transition::immediateEquipCodeName(kept.code) : "n/a", sheathesSuppressed,
            stateBefore, stateAfter, static_cast<int>(putAway));
        return !remaining.weapon;
    }

    EquipResult promoteSecondaryToPrimary(const std::uint32_t formID, const std::uintptr_t instanceData,
        const bool secondaryLeft) noexcept
    {
        EquipResult result{};
        result.formID = formID;
        auto* player = RE::PlayerCharacter::GetSingleton();
        auto* weapon = RE::TESForm::GetFormByID<RE::TESObjectWEAP>(formID);
        if (!player || !player->inventoryList || !weapon) {
            result.reason = !player ? EquipReason::MissingPlayer
                : !weapon           ? EquipReason::MissingBaseForm
                                    : EquipReason::MissingInventoryList;
            return result;
        }
        if (readEquippedWeaponSnapshot(0).weapon) {
            result.reason = EquipReason::EquippedIdentityMismatch;
            return result;
        }
        if (!unequipEquippedIndex(1, formID, instanceData)) {
            result.reason = EquipReason::EquippedStackMismatch;
            return result;
        }
        std::uint32_t stackIndex = weapon_inventory_stack_selection_policy::kMaximumObservedStacks;
        {
            const RE::BSAutoReadLock lock{ player->inventoryList->rwLock };
            std::size_t scanned = 0;
            for (const auto& entry : player->inventoryList->data) {
                if (++scanned > 16384 || entry.object != weapon)
                    continue;
                std::uint32_t index = 0;
                for (auto* stack = entry.stackData.get();
                    stack && index < weapon_inventory_stack_selection_policy::kMaximumObservedStacks;
                    stack = stack->nextStack.get(), ++index) {
                    const RE::ExtraInstanceData* extra =
                        stack->extra ? stack->extra->GetByType<RE::ExtraInstanceData>() : nullptr;
                    if (stack->GetCount() && !stack->IsEquipped() &&
                        reinterpret_cast<std::uintptr_t>(extra ? extra->data.get() : nullptr) == instanceData) {
                        stackIndex = index;
                        break;
                    }
                }
                break;
            }
        }
        const auto selection = captureInventoryWeapon(formID, stackIndex);
        if (!selection.stack) {
            result.reason = EquipReason::InventoryStackNotFound;
            ROCK_LOG_WARN(Weapon, "AKIMBO second weapon promotion lost its stack form={:08X} instance={:#x}", formID,
                instanceData);
            return result;
        }
        auto promoted = equipInventoryWeapon(selection);
        if (!promoted.success && !readEquippedWeaponSnapshot(0).weapon && !readEquippedWeaponSnapshot(1).weapon) {
            const auto restored = equipInventoryWeapon(selection, true, secondaryLeft);
            ROCK_LOG_WARN(Weapon,
                "AKIMBO promotion refused by index 0 ({}); weapon {:08X} returned to index 1 hand={} restored={} "
                "reason={}",
                equipReasonName(promoted.reason), formID, secondaryLeft ? "left" : "right", restored.success,
                equipReasonName(restored.reason));
        }
        return promoted;
    }

    PipboyRowCopies pipboyRowCopies(RE::TESObjectWEAP* weapon, const std::uint32_t stackIndex) noexcept
    {
        auto* player = RE::PlayerCharacter::GetSingleton();
        if (!player || !weapon || !player->inventoryList)
            return {};
        std::uintptr_t reference = 0;
        {
            const RE::BSAutoReadLock inventoryLock{ player->inventoryList->rwLock };
            for (auto& inventoryItem : player->inventoryList->data) {
                if (inventoryItem.object != weapon)
                    continue;
                std::uint32_t stackID = 0;
                for (auto* stack = inventoryItem.stackData.get(); stack; stack = stack->nextStack.get(), ++stackID)
                    if (stackID == stackIndex)
                        reference = reinterpret_cast<std::uintptr_t>(stack);
                break;
            }
        }
        return reference ? rowCopiesAt(player, weapon, reference) : PipboyRowCopies{};
    }

    void separateSpareCopiesFromWornStacks() noexcept
    {
        auto* player = RE::PlayerCharacter::GetSingleton();
        if (!player || !player->inventoryList)
            return;
        constexpr std::uint32_t kMaximumSplits = 256;
        for (std::uint32_t index = 0; index < 2; ++index) {
            const auto equipped = readEquippedWeaponSnapshot(index);
            if (!equipped.weapon)
                continue;
            auto worn = findEquippedWeaponStack(player, equipped.weapon, equipped.instanceData, index);
            if (!worn.found || worn.count <= worn.wornCopies)
                continue;
            const auto countBefore = worn.count;
            std::uint16_t id = 0;
            std::uint32_t splits = 0;
            InventoryWeaponStack spare{};
            while (worn.found && worn.count > worn.wornCopies && splits < kMaximumSplits) {
                spare = separateWornCopy(player, equipped.weapon, worn, id);
                if (!spare.found)
                    break;
                id = spare.uniqueID;
                ++splits;
                worn = findEquippedWeaponStack(player, equipped.weapon, equipped.instanceData, index);
            }
            ROCK_LOG_INFO(Weapon,
                "Spare copies separated from the worn stack weapon={:08X} index={} countBefore={} wornCountAfter={} "
                "worn={} splits={} spareStack={} spareCount={} tag={}",
                equipped.weapon->GetFormID(), index, countBefore, worn.found ? worn.count : 0, worn.wornCopies, splits,
                spare.found ? static_cast<int>(spare.stackID) : -1, spare.found ? spare.count : 0, id);
        }
    }

    EquippedDropResult dropEquippedWeaponFromPlayer(const EquippedDropInput& input) noexcept
    {
        EquippedDropResult result{};

        auto* player = RE::PlayerCharacter::GetSingleton();
        if (!player) {
            result.reason = DropReason::MissingPlayer;
            return result;
        }

        const auto equipped = readEquippedWeaponSnapshot(input.index);
        result.weapon = equipped.weapon;
        result.formID = equipped.weapon ? equipped.weapon->GetFormID() : 0;
        if (!equipped.weapon) {
            result.reason = DropReason::MissingEquippedWeapon;
            return result;
        }

        if (!player->inventoryList) {
            result.reason = DropReason::MissingInventoryList;
            return result;
        }

        const auto stack = findEquippedWeaponStack(player, equipped.weapon, equipped.instanceData, input.index);
        if (!stack.found || stack.count == 0) {
            result.reason = DropReason::InventoryStackNotFound;
            return result;
        }

        auto* equipManager = RE::ActorEquipManager::GetSingleton();
        const auto unequip = validatedUnequipObject();
        if (!equipManager || !unequip || !stack.equipSlot) {
            result.reason = DropReason::UnequipUnavailable;
            return result;
        }

        // RemoveItem ignores ExtraUniqueID when keeping an equivalent stack worn; unequip first so the other hand stays untouched.
        std::uint32_t removeStackID = stack.stackID;
        if (input.index <= 1 && readEquippedWeaponSnapshot(1 - input.index).weapon == equipped.weapon) {
            bool unequipped = false;
            {
                const native_equipped_model_lifetime::SurvivorVisibleScope survivor;
                unequipped = unequipEquippedIndex(input.index, result.formID,
                    reinterpret_cast<std::uintptr_t>(equipped.instanceData));
            }
            const auto copy = unequipped
                ? findUnwornCopy(player, equipped.weapon, equipped.instanceData, stack.uniqueID)
                : std::nullopt;
            ROCK_LOG_INFO(Weapon,
                "Equipped detach unequipped identical copy first weapon={:08X} index={} stack={} tag={} unequipped={} "
                "copyStack={}",
                result.formID, input.index, stack.stackID, stack.uniqueID, unequipped,
                copy ? static_cast<int>(*copy) : -1);
            if (!copy) {
                result.reason = unequipped ? DropReason::InventoryStackNotFound : DropReason::UnequipUnavailable;
                return result;
            }
            removeStackID = *copy;
        }

        result.attempted = true;
        result.count = 1;
        result.stackID = removeStackID;
        result.matchedInstanceData = stack.matchedInstanceData;

        RE::TESObjectREFR::RemoveItemData removeData(equipped.weapon, result.count);
        removeData.reason = RE::ITEM_REMOVE_REASON::KDropping;
        if (input.hasDropLoc) {
            removeData.dropLoc = &input.dropLoc;
        }
        if (input.hasDropRot) {
            removeData.rotate = &input.dropRot;
        }
        removeData.stackData.push_back(removeStackID);

        if (!native_one_hand_restore::disabled()) {
            result.reason = DropReason::OneHandRestoreActive;
            return result;
        }
        {
            std::optional<native_equipped_model_lifetime::SurvivorVisibleScope> survivor;
            if (input.index <= 1 && readEquippedWeaponSnapshot(1 - input.index).weapon)
                survivor.emplace();
            result.handle = player->RemoveItem(removeData);
        }
        const auto equippedAfterDrop = readEquippedWeaponSnapshot(input.index);
        bool duplicateUnequipAccepted = false;
        if (result.handle && equippedAfterDrop.weapon == equipped.weapon) {
            // RemoveItem (1403E1C80) skips unequip on partial/equivalent stacks; re-resolve the surviving stack.
            const auto remainingStack =
                findEquippedWeaponStack(player, equippedAfterDrop.weapon, equippedAfterDrop.instanceData, input.index);
            if (remainingStack.found && remainingStack.count != 0 && remainingStack.equipSlot) {
                RE::BGSObjectInstance remainingObject(equippedAfterDrop.weapon, remainingStack.instanceData.get());
                duplicateUnequipAccepted = unequip(equipManager, player, &remainingObject, 1, remainingStack.equipSlot,
                    remainingStack.stackID, false, true, false, true, nullptr);
            }
        }
        const auto equippedAfterRelease = readEquippedWeaponSnapshot(input.index);
        result.equippedSlotReleased = !equippedAfterRelease.weapon;
        ROCK_LOG_INFO(Weapon,
            "Equipped detach native removal: weapon={:08X} stack={} countBefore={} previousRestoreCleared=yes "
            "afterRemoval={:08X} duplicateUnequipAccepted={} remainingEquipped={:08X} handleValid={}",
            result.formID, result.stackID, stack.count,
            equippedAfterDrop.weapon ? equippedAfterDrop.weapon->GetFormID() : 0, duplicateUnequipAccepted,
            equippedAfterRelease.weapon ? equippedAfterRelease.weapon->GetFormID() : 0,
            static_cast<bool>(result.handle));
        if (!result.handle) {
            result.reason = DropReason::RemoveItemFailed;
            return result;
        }

        result.droppedRef = result.handle.get();
        if (!result.droppedRef) {
            result.reason = DropReason::DroppedReferenceUnavailable;
            return result;
        }

        result.success = true;
        result.reason = DropReason::Dropped;
        result.droppedFormID = result.droppedRef->GetFormID();
        return result;
    }

}
