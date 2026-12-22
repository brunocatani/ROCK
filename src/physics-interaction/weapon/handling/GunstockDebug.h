#pragma once
#include <array>
#include <cstdint>
#include "RE/NetImmerse/NiTransform.h"

namespace rock::gunstock_debug
{
    enum Pose : std::size_t
    {
        LeftController,
        RightController,
        LeftPhysical,
        PrimarySeat,
        SupportSeat,
        WeaponRendered,
        LeftAimReference,
        RightAimReference,
        LeftAimConfigured,
        RightAimConfigured,
        LeftAimDamped,
        RightAimDamped,
        PrimaryPalm,
        SupportPalm,
        PoseCount
    };

    struct AimError
    {
        bool valid{};
        float yaw{}, pitch{}, angle{};
    };

    AimError aimDirectionError(const RE::NiTransform& reference, const RE::NiPoint3& actualDirection);
    AimError aimError(const RE::NiTransform& reference, const RE::NiTransform& actual);

    struct Sample
    {
        float aimYawDegrees{}, aimPitchDegrees{};
        std::uint64_t frame{}, grip{}, mark{}, valid{};
        std::uint32_t form{}, firingLeft{}, supportActive{}, phase{}, gunstockAim{};
        std::array<RE::NiTransform, PoseCount> poses{};

        bool has(Pose pose) const { return (valid & (std::uint64_t{ 1 } << pose)) != 0; }
    };

    bool setPose(Sample& sample, Pose pose, const RE::NiTransform& value);
}
