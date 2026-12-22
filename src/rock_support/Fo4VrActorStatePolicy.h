#pragma once

#include <cstddef>
#include <cstdint>

namespace rock::fo4vr_actor_state_policy
{
    // FO4VR 1.2.72: weaponState is at ActorState+0x0C (shift 2, mask 0x7), gunState at shift 15 (mask 0x78000).
    // CommonLibF4VR bitfields are shifted by one bit in VR; decode storage directly.
    inline constexpr std::size_t kWeaponStateStorageOffset = 0x0C;
    inline constexpr std::uint32_t kWeaponStateShift = 2;
    inline constexpr std::uint32_t kWeaponStateValueMask = 0x7;
    inline constexpr std::uint32_t kGunStateShift = 15;
    inline constexpr std::uint32_t kGunStateValueMask = 0xF;
    inline constexpr std::uint32_t kInvalidWeaponState = 0xFFFFFFFFu;
    inline constexpr std::uint32_t kInvalidGunState = 0xFFFFFFFFu;

    [[nodiscard]] inline constexpr bool equippedWeaponOccupiesHand(bool equipped, std::uint32_t weaponState) noexcept
    {
        return equipped && weaponState != 0;
    }

    [[nodiscard]] inline constexpr std::uint32_t decodeWeaponState(const std::uint32_t actorStateStorage) noexcept
    {
        return (actorStateStorage >> kWeaponStateShift) & kWeaponStateValueMask;
    }

    [[nodiscard]] inline constexpr std::uint32_t decodeGunState(const std::uint32_t actorStateStorage) noexcept
    {
        return (actorStateStorage >> kGunStateShift) & kGunStateValueMask;
    }

    [[nodiscard]] inline constexpr bool isWeaponMagicDrawn(const std::uint32_t weaponState) noexcept
    {
        return weaponState >= 3 && weaponState <= 5;
    }
}
