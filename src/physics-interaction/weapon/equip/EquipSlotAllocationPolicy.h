#pragma once

#include "physics-interaction/weapon/equip/EquippedWeaponRoster.h"

#include <array>
#include <cstdint>

namespace rock::equip_slot_allocation
{
    using Hand = equipped_weapon_roster::Hand;

    struct SlotState
    {
        bool worn{ false };
        Hand firingHand{ Hand::None };
        Hand holdingHand{ Hand::None };
        bool requestedItem{ false };
    };

    enum class Action : std::uint8_t
    {
        Equip,
        MoveFiringGrip,
        ToggleSupport,
    };

    struct Decision
    {
        Action action{ Action::Equip };
        std::uint32_t slot{ 0 };
        int displacedSlot{ -1 };
    };

    [[nodiscard]] constexpr Decision decide(Hand acting, const std::array<SlotState, 2>& slots) noexcept
    {
        const auto fires = [&](int index) {
            return slots[index].worn && acting != Hand::None && slots[index].firingHand == acting;
        };
        const auto holds = [&](int index) {
            return slots[index].worn && acting != Hand::None && slots[index].firingHand == Hand::None &&
                slots[index].holdingHand == acting;
        };
        const int actingSlot = fires(0) ? 0 : fires(1) ? 1 : -1;
        const int heldSlot = holds(0) ? 0 : holds(1) ? 1 : -1;
        const auto wears = [&](int index) { return index >= 0 && slots[index].worn && slots[index].requestedItem; };
        const int wornSlot = wears(actingSlot) ? actingSlot : wears(0) ? 0 : wears(1) ? 1 : -1;
        if (wornSlot >= 0 && wornSlot != actingSlot) {
            const auto firing = slots[wornSlot].firingHand;
            if (firing != Hand::None && firing != acting) {
                return { .action = Action::ToggleSupport,
                    .slot = static_cast<std::uint32_t>(wornSlot),
                    .displacedSlot = actingSlot >= 0 ? actingSlot : heldSlot };
            }
            return { .action = Action::MoveFiringGrip,
                .slot = static_cast<std::uint32_t>(wornSlot),
                .displacedSlot = actingSlot };
        }
        if (wornSlot >= 0) {
            return { .slot = static_cast<std::uint32_t>(wornSlot) };
        }
        if (actingSlot >= 0) {
            return { .slot = static_cast<std::uint32_t>(actingSlot) };
        }
        if (heldSlot >= 0) {
            return { .slot = static_cast<std::uint32_t>(heldSlot) };
        }
        if (!slots[0].worn) {
            return { .slot = 0 };
        }
        if (!slots[1].worn) {
            return { .slot = 1 };
        }
        return { .slot = slots[0].firingHand == Hand::None ? 0u : 1u };
    }
}
