#pragma once

#include <cstdint>

namespace rock::native_activate_prompts
{
    enum class Placement : std::uint8_t
    {
        BothHands = 1,
        CloserHand = 2,
        AtObject = 3,
    };

    bool install() noexcept;

    void update(Placement placement) noexcept;
}
