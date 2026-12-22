#pragma once

#include "physics-interaction/weapon/authored/AuthoredWeaponGripLibrary.h"
#include "physics-interaction/weapon/authored/HoldingGripMath.h"
#include "physics-interaction/weapon/authored/HoldingGripRecords.h"
#include "physics-interaction/weapon/handling/FrikWeaponOffsets.h"

#include <cstdint>
#include <optional>

namespace rock::weapon_grip_seat
{
    struct Request
    {
        const RE::TESObjectWEAP* weapon{ nullptr };
        const RE::NiAVObject* weaponRoot{ nullptr };
        authored_weapon_grip_library::WeaponVariantIdentity variant{};
        std::uint64_t keywordFlags{ 0 };
        bool inPowerArmor{ false };
    };

    struct NativeSeat
    {
        authored_weapon_grip_library::LookupResult lookup{};
        RE::NiTransform rightHandWeaponLocal{};
        RE::NiPoint3 modelDisplacement{};
        bool compiledMinigun{ false };
        std::optional<frik_weapon_offsets::Override> userOffset{};
        bool userSeat{ false };
        bool modelRegistered{ false };

        [[nodiscard]] bool fixedSeat() const noexcept { return compiledMinigun || userSeat; }

        [[nodiscard]] bool harvested() const noexcept
        {
            return lookup.found && authored_weapon_grip_library::isNativeIdleAuthority(lookup.source);
        }
    };

    [[nodiscard]] NativeSeat resolveNative(const Request& request);

    [[nodiscard]] bool leftFiringSeat(const RE::NiTransform& nativeRight, holding_grip_math::MirrorPlane mirrorPlane,
        RE::NiTransform& outLeft);

    [[nodiscard]] bool mirrorFingerPose(const authored_weapon_grip_library::FiringFingerPose& right,
        authored_weapon_grip_library::FiringFingerPose& outLeft);

    [[nodiscard]] bool customWrist(const NativeSeat& native, const holding_grips::Record& custom, bool isLeft,
        holding_grip_math::MirrorPlane mirrorPlane, RE::NiTransform& outWrist);

    struct FiringSeat
    {
        RE::NiTransform handWeaponLocal{};
        authored_weapon_grip_library::FiringFingerPose fingers{};
        bool custom{ false };
    };

    [[nodiscard]] bool firingSeat(const NativeSeat& native, const holding_grips::Record* custom, bool isLeft,
        holding_grip_math::MirrorPlane mirrorPlane, FiringSeat& out);
}
