#pragma once

#include <cstdint>

#include "physics-interaction/weapon/parts/WeaponPartRuntime.h"

namespace rock::weapon_part_grip_report_policy
{
    enum class HandGripKind : std::uint32_t
    {
        None = 0,
        FiringGrip = 1,
        SupportFullAuthority = 2,
        SupportVisualOnly = 3,
        PartCarry = 4,
        AttachOnly = 5,
    };

    [[nodiscard]] inline constexpr bool partGripCountsAsCarry(bool active, bool attachOnly) noexcept
    {
        return active && !attachOnly;
    }

    struct CarryGripInput
    {
        bool active{ false };
        bool authoredSupportSeat{ false };
        bool providerAuthorityActive{ false };
        bool attachOnly{ false };
    };

    [[nodiscard]] inline constexpr bool usesAuthoredSupportCarryPair(const CarryGripInput& left,
        const CarryGripInput& right) noexcept
    {
        const auto authoredCarrier = [](const CarryGripInput& grip) {
            return grip.active && grip.authoredSupportSeat && !grip.providerAuthorityActive && !grip.attachOnly;
        };
        return authoredCarrier(left) && authoredCarrier(right);
    }

    [[nodiscard]] inline constexpr bool providerGrabModeIsAttachOnly(bool providerAuthorityActive,
        std::uint32_t grabMode) noexcept
    {
        return providerAuthorityActive &&
            grabMode == static_cast<std::uint32_t>(weapon_part_runtime::GrabMode::AttachOnly);
    }

    [[nodiscard]] inline constexpr HandGripKind resolveHandGripKind(bool grippingActive, bool partCarryActive,
        bool primaryOnlyActive, bool isFiringHand, bool partGripActive, bool partGripAttachOnly,
        bool visualOnlyAuthority) noexcept
    {
        if (isFiringHand && (grippingActive || primaryOnlyActive)) {
            return HandGripKind::FiringGrip;
        }
        if (!partGripActive) {
            return HandGripKind::None;
        }
        if (partGripAttachOnly) {
            return HandGripKind::AttachOnly;
        }
        if (partCarryActive) {
            return visualOnlyAuthority ? HandGripKind::SupportVisualOnly : HandGripKind::PartCarry;
        }
        if (grippingActive) {
            return visualOnlyAuthority ? HandGripKind::SupportVisualOnly : HandGripKind::SupportFullAuthority;
        }
        return HandGripKind::None;
    }
}
