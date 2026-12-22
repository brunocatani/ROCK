#pragma once

#include "physics-interaction/weapon/handling/EquippedWeaponHandlingSettings.h"

namespace rock::equipped_weapon_handling_runtime
{
    void publish(const EquippedWeaponHandlingSettings& settings) noexcept;
    [[nodiscard]] const EquippedWeaponHandlingSettings& current() noexcept;
    void reset() noexcept;
}
