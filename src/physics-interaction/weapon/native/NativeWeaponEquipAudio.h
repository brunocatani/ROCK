#pragma once

#include <cstdint>

namespace rock::native_weapon_equip_audio
{
    // Callsites pass actor+0xD0 as position; address comparison only.
    [[nodiscard]] constexpr bool isPlayerSource(std::uintptr_t player, std::uintptr_t position) noexcept
    {
        return player != 0 && position == player + 0xD0;
    }

    [[nodiscard]] constexpr bool isPlayerWeaponItem(std::uintptr_t player, std::uintptr_t actor, bool weapon) noexcept
    {
        return player != 0 && player == actor && weapon;
    }

    [[nodiscard]] bool install() noexcept;
}
