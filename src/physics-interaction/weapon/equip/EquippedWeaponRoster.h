#pragma once

#include "physics-interaction/weapon/equip/EquippedWeaponToggleGrabPolicy.h"

#include <array>
#include <cstdint>

namespace rock::equipped_weapon_roster
{
    enum class Hand : std::uint8_t
    {
        None,
        Right,
        Left,
    };

    [[nodiscard]] constexpr Hand handFor(bool isLeft) noexcept { return isLeft ? Hand::Left : Hand::Right; }

    struct PartGripFacts
    {
        bool active{ false };
        bool attachOnly{ false };
    };

    struct SlotZeroFacts
    {
        bool holdsHand{ false };
        Hand sessionFiringHand{ Hand::Right };
        Hand firingHand{ Hand::Right };
        bool firingGripConfirmed{ false };
        bool firingGripDetached{ false };
        // [0] right, [1] left.
        std::array<PartGripFacts, 2> partGrips{};
    };

    struct SlotOneFacts
    {
        std::uint32_t formId{ 0 };
        bool equipped{ false };
        bool holdsHand{ false };
        Hand hand{ Hand::None };
    };

    struct PendingGripFacts
    {
        bool bothHands{ false };
        Hand supportHand{ Hand::None };
        Hand firingHand{ Hand::None };
    };

    struct Facts
    {
        SlotZeroFacts slot0{};
        SlotOneFacts slot1{};
        PendingGripFacts pending{};
    };

    class Roster
    {
    public:
        explicit constexpr Roster(const Facts& facts) noexcept : _facts(facts) {}

        [[nodiscard]] constexpr const Facts& facts() const noexcept { return _facts; }

        [[nodiscard]] constexpr bool slotZeroHolds(bool isLeft) const noexcept
        {
            const auto& slot = _facts.slot0;
            if (_facts.pending.bothHands) {
                return true;
            }
            if (_facts.pending.supportHand != Hand::None) {
                return _facts.pending.supportHand == handFor(isLeft);
            }
            if (_facts.pending.firingHand == handFor(isLeft)) {
                return true;
            }
            return slot.partGrips[isLeft ? 1 : 0].active ||
                (slot.holdsHand && !slot.firingGripDetached && slot.firingHand == handFor(isLeft));
        }

        [[nodiscard]] constexpr bool slotOneHolds(bool isLeft) const noexcept
        {
            return _facts.slot1.holdsHand && _facts.slot1.hand == handFor(isLeft);
        }

        [[nodiscard]] constexpr equipped_weapon_toggle_grab_policy::HandGripOccupancy slotZeroGrips(
            bool isLeft) const noexcept
        {
            const auto& slot = _facts.slot0;
            const auto& part = slot.partGrips[isLeft ? 1 : 0];
            return {
                .firingGripActive = slot.firingGripConfirmed && slot.sessionFiringHand == handFor(isLeft),
                .partGripActive = part.active,
                .partGripAttachOnly = part.attachOnly,
            };
        }

        [[nodiscard]] constexpr equipped_weapon_toggle_grab_policy::GripOccupancy slotZeroGrips() const noexcept
        {
            return { .left = slotZeroGrips(true), .right = slotZeroGrips(false) };
        }

        [[nodiscard]] constexpr bool bothHandsHoldWeapons() const noexcept
        {
            return _facts.slot0.holdsHand && _facts.slot1.holdsHand;
        }

    private:
        Facts _facts;
    };
}
