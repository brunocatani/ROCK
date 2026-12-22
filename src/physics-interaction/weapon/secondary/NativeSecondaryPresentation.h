#pragma once

#include "RE/NetImmerse/NiAVObject.h"
#include "RE/NetImmerse/NiSmartPointer.h"

#include <array>
#include <cstdint>

#include "physics-interaction/weapon/authored/AuthoredWeaponGripPose.h"
#include "physics-interaction/weapon/authored/HoldingGripMath.h"

namespace RE
{
    class PlayerCharacter;
    class NiNode;
}

namespace rock::native_secondary_presentation
{
    void beginFrame() noexcept;
    void update() noexcept;
    void afterWeaponPosition() noexcept;
    void afterWorldFinal() noexcept;
    [[nodiscard]] bool beforeNativeArm(const RE::PlayerCharacter* player, const RE::NiNode* weapon,
        const RE::NiNode* offset) noexcept;
    void afterNativeArm(const RE::PlayerCharacter* player, bool secondaryPass) noexcept;
    void endFrame(bool skeletonUpdated) noexcept;
    void reset() noexcept;

    struct DropPose
    {
        bool left = true;
        AuthoredWeaponGripPose pose{};
        RE::NiTransform weaponWorld{};
        RE::NiTransform handWorld{};
        RE::NiAVObject* model = nullptr;
    };

    [[nodiscard]] const char* tryGetDropPose(DropPose& out) noexcept;

    [[nodiscard]] bool restoreLastPlacement() noexcept;

    void bridgeIncoming(RE::NiPointer<RE::NiAVObject> model, std::uint32_t weaponFormID, bool left,
        const RE::NiTransform& handInModel, const std::array<RE::NiTransform, 15>& fingerLocals,
        std::uint16_t fingerMask) noexcept;
    [[nodiscard]] const RE::NiAVObject* incomingModelForTrace(bool& left) noexcept;

    [[nodiscard]] RE::NiAVObject* presentedModel() noexcept;

    [[nodiscard]] bool isPlaced() noexcept;

    [[nodiscard]] bool usesUserWeaponOffset() noexcept;

    [[nodiscard]] bool tryGetFiringSeat(RE::NiTransform& outHandWeaponLocal, RE::NiTransform& outWeaponWorld) noexcept;

    [[nodiscard]] bool tryGetModelIntentWorld(RE::NiTransform& out) noexcept;

    [[nodiscard]] bool tryGetAimFrame(RE::NiTransform& outModelWorld, RE::NiTransform& outProjectileWorld,
        bool& outProjectileValid) noexcept;

    void setMirrorOffsets(holding_grip_math::MirrorOffsets offsets, std::uint32_t formID) noexcept;

    using CollisionResolver = bool (*)(void* context, const RE::NiTransform& modelIntentWorld,
        RE::NiTransform& resolvedModelWorld);
    void setCollisionResolver(void* context, CollisionResolver resolver) noexcept;
}
