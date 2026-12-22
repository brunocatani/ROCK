#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace rock::equipped_weapon_toggle_grab_policy
{
    enum class Mode : std::uint8_t
    {
        ToggleBoth = 1,
        ToggleFiringOnly = 2,
        HoldBoth = 3,
    };

    [[nodiscard]] constexpr Mode fromSetting(int value) noexcept
    {
        return value >= 1 && value <= 3 ? static_cast<Mode>(value) : Mode::ToggleBoth;
    }

    [[nodiscard]] constexpr bool usesToggleForRole(Mode mode, bool firingGrip) noexcept
    {
        return mode == Mode::ToggleBoth || (mode == Mode::ToggleFiringOnly && firingGrip);
    }

    [[nodiscard]] constexpr bool firingUsesToggle(Mode mode) noexcept { return usesToggleForRole(mode, true); }

    [[nodiscard]] constexpr const char* modeName(Mode mode) noexcept
    {
        switch (mode) {
        case Mode::ToggleBoth:
            return "toggle-both";
        case Mode::ToggleFiringOnly:
            return "toggle-firing-only";
        case Mode::HoldBoth:
            return "hold-both";
        }
        return "invalid";
    }

    enum class HandState : std::uint8_t
    {
        Open,
        Latched,
        ReleasePending,
        BlockedUntilRelease,
    };

    struct ButtonState
    {
        bool held{ false };
        bool pressed{ false };
        bool released{ false };
    };

    [[nodiscard]] constexpr ButtonState rearmResumedHold(bool& awaitingHold, ButtonState physical) noexcept
    {
        if (awaitingHold && !physical.held)
            return { .held = true };
        awaitingHold = false;
        return physical;
    }

    struct TransferReleaseState
    {
        bool buttonReleased{ false };
        bool releaseRequested{ false };
        bool holdObserved{ false };

        constexpr void observe(Mode mode, bool firingGrip, const ButtonState& physical,
            bool retainUntilFirstHold = false) noexcept
        {
            if (!usesToggleForRole(mode, firingGrip)) {
                holdObserved = holdObserved || physical.held;
                releaseRequested =
                    retainUntilFirstHold ? releaseRequested || (holdObserved && !physical.held) : !physical.held;
                return;
            }
            buttonReleased = buttonReleased || physical.released || (!physical.held && !physical.pressed);
            releaseRequested = releaseRequested || (buttonReleased && physical.pressed);
        }
    };

    struct HandGripOccupancy
    {
        bool firingGripActive{ false };
        bool partGripActive{ false };
        bool partGripAttachOnly{ false };

        [[nodiscard]] constexpr bool weaponEngaged() const noexcept { return firingGripActive || partGripActive; }

        [[nodiscard]] constexpr bool carriesWeapon() const noexcept
        {
            return firingGripActive || (partGripActive && !partGripAttachOnly);
        }

        [[nodiscard]] constexpr bool usesToggleGrab(const Mode weaponGrabMode) const noexcept
        {
            return usesToggleForRole(weaponGrabMode, firingGripActive) && !(partGripActive && partGripAttachOnly);
        }
    };

    struct GripOccupancy
    {
        HandGripOccupancy left{};
        HandGripOccupancy right{};
    };

    [[nodiscard]] inline constexpr bool confirmedFiringGripOccupied(std::uint64_t confirmedOwnershipKey,
        std::uint64_t sessionOwnershipKey, bool partCarryActive, bool acquisitionPending = false,
        bool manualOwnership = false) noexcept
    {
        return confirmedOwnershipKey != 0 && (!acquisitionPending || manualOwnership) &&
            !(partCarryActive && sessionOwnershipKey == confirmedOwnershipKey);
    }

    [[nodiscard]] inline constexpr GripOccupancy forGrabInput(GripOccupancy occupancy, bool firingInputArmed) noexcept
    {
        if (!firingInputArmed) {
            occupancy.left.firingGripActive = false;
            occupancy.right.firingGripActive = false;
        }
        return occupancy;
    }

    struct RuntimeState
    {
        std::uint64_t weaponOwnershipKey{ 0 };
        // [0] right, [1] left.
        std::array<HandState, 2> hands{
            HandState::Open,
            HandState::Open,
        };
    };

    struct Input
    {
        Mode weaponGrabMode{ Mode::HoldBoth };
        bool inputAllowed{ false };
        std::uint64_t weaponOwnershipKey{ 0 };
        GripOccupancy occupancy{};
        bool nativeFiringGripTransfer{ false };
        ButtonState left{};
        ButtonState right{};
    };

    struct Decision
    {
        ButtonState left{};
        ButtonState right{};
        bool leftReleasePressConsumed{ false };
        bool rightReleasePressConsumed{ false };
    };

    struct GripReleaseRetention
    {
        bool left{ false };
        bool right{ false };
    };

    struct ReconcileDecision
    {
        bool leftGripAcquired{ false };
        bool rightGripAcquired{ false };
    };

    [[nodiscard]] inline constexpr std::size_t handIndex(const bool isLeft) noexcept { return isLeft ? 1u : 0u; }

    inline constexpr void reset(RuntimeState& state) noexcept { state = {}; }

    namespace detail
    {
        struct HandDecision
        {
            ButtonState button{};
            bool releasePressConsumed{ false };
        };

        [[nodiscard]] inline constexpr HandDecision prepareHand(HandState& state, const ButtonState& physical,
            const bool occupied, const bool toggleGrab, const bool inputAllowed,
            const bool synchronizeOccupancy) noexcept
        {
            if (!toggleGrab &&
                (occupied || (state != HandState::ReleasePending && state != HandState::BlockedUntilRelease))) {
                state = HandState::Open;
                return { .button = physical };
            }

            if (synchronizeOccupancy) {
                if (occupied && state == HandState::Open) {
                    state = HandState::Latched;
                } else if (!occupied && state == HandState::Latched) {
                    state = HandState::Open;
                } else if (!occupied && state == HandState::ReleasePending) {
                    state = HandState::BlockedUntilRelease;
                }
            }

            switch (state) {
            case HandState::Open:
                return inputAllowed ? HandDecision{ .button = physical } : HandDecision{};

            case HandState::Latched:
                if (inputAllowed && physical.pressed) {
                    state = HandState::ReleasePending;
                    return HandDecision{
                        .button =
                            ButtonState{
                                .held = false,
                                .pressed = false,
                                .released = true,
                            },
                        .releasePressConsumed = true,
                    };
                }
                return HandDecision{
                    .button =
                        ButtonState{
                            .held = true,
                            .pressed = false,
                            .released = false,
                        },
                };

            case HandState::ReleasePending:
                return HandDecision{
                    .button =
                        ButtonState{
                            .held = false,
                            .pressed = false,
                            .released = false,
                        },
                };

            case HandState::BlockedUntilRelease:
                if (!physical.held) {
                    state = HandState::Open;
                }
                return {};
            }

            return {};
        }

        [[nodiscard]] inline constexpr bool reconcileHand(HandState& state, const bool occupied, const bool toggleGrab,
            const bool releaseRetained) noexcept
        {
            if (occupied && !toggleGrab) {
                state = HandState::Open;
                return false;
            }

            if (occupied) {
                if (state == HandState::Open) {
                    state = HandState::Latched;
                    return true;
                } else if (state == HandState::BlockedUntilRelease) {
                    state = HandState::ReleasePending;
                } else if (state == HandState::ReleasePending && releaseRetained) {
                    state = HandState::Latched;
                }
                return false;
            }

            if (state == HandState::ReleasePending) {
                state = HandState::BlockedUntilRelease;
            } else if (state == HandState::Latched) {
                state = HandState::Open;
            }
            return false;
        }
    }

    inline constexpr void adoptTransferredGrips(RuntimeState& state, Mode mode, std::uint64_t ownership,
        const GripOccupancy& occupancy) noexcept
    {
        state = {};
        state.weaponOwnershipKey = ownership;
        if (!ownership)
            return;
        for (const bool isLeft : { false, true }) {
            const auto& hand = isLeft ? occupancy.left : occupancy.right;
            state.hands[handIndex(isLeft)] =
                hand.weaponEngaged() && hand.usesToggleGrab(mode) ? HandState::Latched : HandState::Open;
        }
    }

    [[nodiscard]] inline constexpr Decision prepare(RuntimeState& state, const Input& input) noexcept
    {
        if (input.weaponOwnershipKey == 0) {
            reset(state);
            return Decision{
                .left = input.left,
                .right = input.right,
            };
        }

        const bool identityChanged = state.weaponOwnershipKey != input.weaponOwnershipKey;
        if (identityChanged) {
            reset(state);
            state.weaponOwnershipKey = input.weaponOwnershipKey;
        }

        if (input.nativeFiringGripTransfer && firingUsesToggle(input.weaponGrabMode) && input.inputAllowed) {
            if (input.occupancy.left.firingGripActive && input.left.pressed) {
                state.hands[handIndex(true)] = HandState::Latched;
            }
            if (input.occupancy.right.firingGripActive && input.right.pressed) {
                state.hands[handIndex(false)] = HandState::Latched;
            }
        }

        auto left = detail::prepareHand(state.hands[handIndex(true)], input.left, input.occupancy.left.weaponEngaged(),
            input.occupancy.left.usesToggleGrab(input.weaponGrabMode), input.inputAllowed, !identityChanged);
        auto right =
            detail::prepareHand(state.hands[handIndex(false)], input.right, input.occupancy.right.weaponEngaged(),
                input.occupancy.right.usesToggleGrab(input.weaponGrabMode), input.inputAllowed, !identityChanged);
        return Decision{
            .left = left.button,
            .right = right.button,
            .leftReleasePressConsumed = left.releasePressConsumed,
            .rightReleasePressConsumed = right.releasePressConsumed,
        };
    }

    [[nodiscard]] inline constexpr ReconcileDecision reconcile(RuntimeState& state, const Mode weaponGrabMode,
        const std::uint64_t weaponOwnershipKey, const GripOccupancy& occupancy,
        const GripReleaseRetention& releaseRetained) noexcept
    {
        if (weaponOwnershipKey == 0 || state.weaponOwnershipKey != weaponOwnershipKey) {
            reset(state);
            return {};
        }

        return ReconcileDecision{
            .leftGripAcquired = detail::reconcileHand(state.hands[handIndex(true)], occupancy.left.weaponEngaged(),
                occupancy.left.usesToggleGrab(weaponGrabMode), releaseRetained.left),
            .rightGripAcquired = detail::reconcileHand(state.hands[handIndex(false)], occupancy.right.weaponEngaged(),
                occupancy.right.usesToggleGrab(weaponGrabMode), releaseRetained.right),
        };
    }
}
