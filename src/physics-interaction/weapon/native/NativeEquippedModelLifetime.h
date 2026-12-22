#pragma once

#include <cstdint>

namespace rock::native_equipped_model_lifetime
{
    [[nodiscard]] bool install() noexcept;
    void noteEquipmentChange() noexcept;
    void updateVisibility() noexcept;
    // middleHigh+0x4A0 hide-owner mask: 0 = unhidden, 0xFF = unreadable.
    [[nodiscard]] std::uint8_t playerWeaponHideOwnerFlags() noexcept;

    class SurvivorVisibleScope
    {
    public:
        SurvivorVisibleScope() noexcept;
        ~SurvivorVisibleScope();
        SurvivorVisibleScope(const SurvivorVisibleScope&) = delete;
        SurvivorVisibleScope& operator=(const SurvivorVisibleScope&) = delete;
    };
}
