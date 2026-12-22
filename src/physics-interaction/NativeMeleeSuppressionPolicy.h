#pragma once

#include <bit>
#include <cstdint>

namespace rock::native_melee_suppression
{
    inline constexpr char kVelocityCheckSetting[] = "bMeleeVelocityCheck:VRInput";
    inline constexpr char kLinearVelocityThresholdSetting[] = "fMeleeLinearVelocityThreshold:VRInput";
    inline constexpr char kAngularVelocityThresholdSetting[] = "fMeleeAngularVelocityThreshold:VRInput";
    inline constexpr char kGunBashLinearVelocityThresholdSetting[] = "fGunBashLinearVelocityThreshold:VRInput";
    inline constexpr char kGunBashAngularVelocityThresholdSetting[] = "fGunBashAngularVelocityThreshold:VRInput";

    // FO4VR 0x140EFE880 swings on linear OR angular speed; wand update 0x140C62D10 clamps angular axes to 0..1 rad/s (max sqrt(3)), so 2.0 disables angular triggers.
    inline constexpr float kAngularGateDisabled = 2.0f;

    struct NativeMeleeVelocityGate
    {
        float meleeLinear = 0.0f;
        float meleeAngular = 0.0f;
        float gunBashLinear = 0.0f;
        float gunBashAngular = 0.0f;

        friend constexpr bool operator==(const NativeMeleeVelocityGate&, const NativeMeleeVelocityGate&) = default;
    };

    [[nodiscard]] constexpr NativeMeleeVelocityGate velocityGate(float meleeSwingSpeed, float gunBashSpeed) noexcept
    {
        return { meleeSwingSpeed, kAngularGateDisabled, gunBashSpeed, kAngularGateDisabled };
    }

    [[nodiscard]] constexpr bool sameRuntimeFloatBits(float left, float right) noexcept
    {
        return std::bit_cast<std::uint32_t>(left) == std::bit_cast<std::uint32_t>(right);
    }

    enum class NativeMeleeEvent
    {
        WeaponSwing,
        HitFrame
    };

    enum class NativeMeleeSuppressionAction
    {
        CallNative,
        ReturnHandled
    };

    enum class NativeMeleeImpactAction
    {
        CallNative,
        Suppress
    };

    // VRMeleeImpact (0x140EFF000) sends non-Actor partners to 0x140E56FA0 (up to 5000 impulse/axis).
    enum class NativeMeleePartner
    {
        Unknown,
        Actor,
        StaticWorld,
        MovableObject
    };

    struct NativeMeleePolicyInput
    {
        bool suppressionActive = false;
        bool actorIsPlayer = false;
    };

    struct NativeMeleePolicyDecision
    {
        NativeMeleeSuppressionAction action = NativeMeleeSuppressionAction::CallNative;
        const char* reason = "native";
    };

    struct NativeMeleeImpactPolicyInput
    {
        bool suppressionActive = false;
        bool actorIsPlayer = false;
        NativeMeleePartner partner = NativeMeleePartner::Unknown;
    };

    struct NativeMeleeImpactPolicyDecision
    {
        NativeMeleeImpactAction action = NativeMeleeImpactAction::CallNative;
        const char* reason = "native";
    };

    inline NativeMeleePolicyDecision evaluateNativeMeleeSuppression(NativeMeleeEvent event,
        const NativeMeleePolicyInput& input)
    {
        if (!input.suppressionActive) {
            return { .action = NativeMeleeSuppressionAction::CallNative, .reason = "suppression-disabled" };
        }

        if (!input.actorIsPlayer) {
            return { .action = NativeMeleeSuppressionAction::CallNative, .reason = "non-player" };
        }

        switch (event) {
        case NativeMeleeEvent::WeaponSwing:
            return { .action = NativeMeleeSuppressionAction::ReturnHandled,
                .reason = "player-weapon-swing-suppressed" };

        case NativeMeleeEvent::HitFrame:
            return { .action = NativeMeleeSuppressionAction::ReturnHandled, .reason = "player-hitframe-suppressed" };
        }

        return { .action = NativeMeleeSuppressionAction::CallNative, .reason = "unknown-event" };
    }

    inline NativeMeleeImpactPolicyDecision evaluateNativeMeleeImpactSuppression(
        const NativeMeleeImpactPolicyInput& input)
    {
        if (!input.actorIsPlayer) {
            return { .action = NativeMeleeImpactAction::CallNative, .reason = "non-player" };
        }

        if (input.suppressionActive) {
            return { .action = NativeMeleeImpactAction::Suppress, .reason = "player-vr-melee-impact-suppressed" };
        }

        if (input.partner == NativeMeleePartner::MovableObject) {
            return { .action = NativeMeleeImpactAction::Suppress, .reason = "player-movable-object-contact" };
        }

        return { .action = NativeMeleeImpactAction::CallNative, .reason = "native" };
    }
}
