#pragma once

#include "physics-interaction/weapon/classification/WeaponTypes.h"

namespace rock::weapon_recoil_policy
{
    enum class Profile : std::uint8_t
    {
        OneHand,
        FullTwoHand,
        CloseSupport,
        PowerArmor,
        Bipod,
    };

    struct ProfileGains
    {
        float translation;
        float rotation;
    };

    inline constexpr ProfileGains kOneHand{ 1.0f, 1.0f };
    inline constexpr ProfileGains kFullTwoHand{ 1.0f, 1.0f };
    inline constexpr ProfileGains kCloseSupport{ 0.45f, 0.30f };
    inline constexpr ProfileGains kPowerArmor{ 0.45f, 0.30f };
    inline constexpr ProfileGains kBipod{ 0.10f, 0.10f };

    [[nodiscard]] inline constexpr Profile selectProfile(const bool inPowerArmor, const bool closeSupport,
        const bool fullTwoHanded, const bool surfaceLatched = false) noexcept
    {
        return surfaceLatched ? Profile::Bipod
            : inPowerArmor    ? Profile::PowerArmor
            : closeSupport    ? Profile::CloseSupport
            : fullTwoHanded   ? Profile::FullTwoHand
                              : Profile::OneHand;
    }

    [[nodiscard]] inline constexpr ProfileGains gainsFor(const Profile profile) noexcept
    {
        switch (profile) {
        case Profile::Bipod:
            return kBipod;
        case Profile::PowerArmor:
            return kPowerArmor;
        case Profile::CloseSupport:
            return kCloseSupport;
        case Profile::FullTwoHand:
            return kFullTwoHand;
        default:
            return kOneHand;
        }
    }

    [[nodiscard]] inline constexpr const char* name(const Profile profile) noexcept
    {
        switch (profile) {
        case Profile::Bipod:
            return "bipod";
        case Profile::PowerArmor:
            return "power-armor";
        case Profile::CloseSupport:
            return "close-support";
        case Profile::FullTwoHand:
            return "full-two-hand";
        default:
            return "one-hand";
        }
    }

    enum class Family : std::uint8_t
    {
        Default,
        Pistol,
        Rifle,
        Shotgun,
        Heavy,
        Laser
    };

    struct WeaponEvidence
    {
        std::uint32_t formID{ 0 };
        std::uint64_t keywordFlags{ 0 };
        WeaponSizeClass sizeClass{ WeaponSizeClass::Rifle };
        WeaponClassificationSource source{ WeaponClassificationSource::None };
        bool resolved{ false };
    };

    [[nodiscard]] inline constexpr Family classifyFamily(const WeaponEvidence& weapon) noexcept
    {
        if (!weapon.resolved || weapon.sizeClass == WeaponSizeClass::Melee) {
            return Family::Default;
        }
        if (hasWeaponKeywordFlag(weapon.keywordFlags, WeaponKeywordFlag::Laser) ||
            hasWeaponKeywordFlag(weapon.keywordFlags, WeaponKeywordFlag::LaserMusket) ||
            hasWeaponKeywordFlag(weapon.keywordFlags, WeaponKeywordFlag::GatlingLaser)) {
            return Family::Laser;
        }
        if (weapon.sizeClass == WeaponSizeClass::Heavy) {
            return Family::Heavy;
        }
        if (hasWeaponKeywordFlag(weapon.keywordFlags, WeaponKeywordFlag::Shotgun)) {
            return Family::Shotgun;
        }
        return weapon.sizeClass == WeaponSizeClass::Pistol ? Family::Pistol : Family::Rifle;
    }

    [[nodiscard]] inline constexpr const char* name(const Family family) noexcept
    {
        switch (family) {
        case Family::Pistol:
            return "pistol";
        case Family::Rifle:
            return "rifle";
        case Family::Shotgun:
            return "shotgun";
        case Family::Heavy:
            return "heavy";
        case Family::Laser:
            return "laser";
        default:
            return "default";
        }
    }

    [[nodiscard]] inline constexpr float selectHoldPercent(const bool oneHanded, const float oneHandPercent,
        const float twoHandPercent) noexcept
    {
        return oneHanded ? oneHandPercent : twoHandPercent;
    }

    struct FamilyPercents
    {
        float laser{ 100.0f };
        float pistolOneHand{ 100.0f };
        float pistolTwoHand{ 100.0f };
        float rifleOneHand{ 100.0f };
        float rifleTwoHand{ 100.0f };
        float shotgunOneHand{ 100.0f };
        float shotgunTwoHand{ 100.0f };
        float heavyOneHand{ 100.0f };
        float heavyTwoHand{ 100.0f };
        float defaultOneHand{ 100.0f };
        float defaultTwoHand{ 100.0f };
    };

    [[nodiscard]] inline constexpr float selectFamilyPercent(const Family family, const bool oneHanded,
        const FamilyPercents& percents) noexcept
    {
        switch (family) {
        case Family::Laser:
            return percents.laser;
        case Family::Pistol:
            return selectHoldPercent(oneHanded, percents.pistolOneHand, percents.pistolTwoHand);
        case Family::Rifle:
            return selectHoldPercent(oneHanded, percents.rifleOneHand, percents.rifleTwoHand);
        case Family::Shotgun:
            return selectHoldPercent(oneHanded, percents.shotgunOneHand, percents.shotgunTwoHand);
        case Family::Heavy:
            return selectHoldPercent(oneHanded, percents.heavyOneHand, percents.heavyTwoHand);
        default:
            return selectHoldPercent(oneHanded, percents.defaultOneHand, percents.defaultTwoHand);
        }
    }

    [[nodiscard]] inline constexpr ProfileGains effectiveGains(const Family family, const Profile profile,
        const float percent) noexcept
    {
        if (profile == Profile::Bipod || (profile == Profile::PowerArmor && family != Family::Laser)) {
            return gainsFor(profile);
        }
        const auto strengthProfile =
            family == Family::Pistol && profile == Profile::CloseSupport ? Profile::FullTwoHand : profile;
        const auto base = family == Family::Laser ? kBipod : gainsFor(strengthProfile);
        const float multiplier = percent * 0.01f;
        return { base.translation * multiplier, base.rotation * multiplier };
    }
}
