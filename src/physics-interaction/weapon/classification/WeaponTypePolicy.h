#pragma once

namespace rock::weapon_type_policy
{
    template <class WeaponType>
    [[nodiscard]] constexpr bool isMelee(const WeaponType type) noexcept
    {
        // WEAPON_TYPE is sequential, not a bitmask (kGun=9 would alias melee in EnumSet::any).
        return type == WeaponType::kOneHandSword || type == WeaponType::kOneHandDagger ||
            type == WeaponType::kOneHandAxe || type == WeaponType::kOneHandMace || type == WeaponType::kTwoHandSword ||
            type == WeaponType::kTwoHandAxe;
    }

    template <class WeaponType>
    [[nodiscard]] constexpr bool isEquippedMelee(const WeaponType type) noexcept
    {
        return type == WeaponType::kHandToHand || isMelee(type);
    }

    template <class WeaponType>
    [[nodiscard]] constexpr bool occupiesHandSlot(const WeaponType type) noexcept
    {
        return type == WeaponType::kGun || isEquippedMelee(type);
    }
}
