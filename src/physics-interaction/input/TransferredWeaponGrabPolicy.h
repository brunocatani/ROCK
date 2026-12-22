#pragma once

#include <cstdint>

namespace rock::transferred_weapon_grab_policy
{
    enum class State : std::uint8_t
    {
        AwaitInitialRelease,
        Held,
        ReleaseArmed,
        ReleaseRequested,
    };

    [[nodiscard]] constexpr bool ownsInput(bool pendingTransfer, std::uint64_t committedGrab,
        std::uint64_t heldGrab) noexcept
    {
        return pendingTransfer || (committedGrab != 0 && committedGrab == heldGrab);
    }

    [[nodiscard]] constexpr bool advance(State& state, bool held, bool pressed, bool released,
        bool releaseAllowed = true) noexcept
    {
        if (!releaseAllowed) {
            if (state != State::AwaitInitialRelease || !held) {
                state = State::Held;
            }
            return false;
        }
        switch (state) {
        case State::AwaitInitialRelease:
            if (!held) {
                state = State::Held;
            }
            break;
        case State::Held:
            if (pressed) {
                state = released && !held ? State::ReleaseRequested : State::ReleaseArmed;
            }
            break;
        case State::ReleaseArmed:
            if (!held) {
                state = State::ReleaseRequested;
            }
            break;
        case State::ReleaseRequested:
            break;
        }
        return state == State::ReleaseRequested;
    }
}
