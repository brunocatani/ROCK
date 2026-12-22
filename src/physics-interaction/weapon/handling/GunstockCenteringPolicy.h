#pragma once

namespace rock::gunstock_mode
{
    enum class Centering : int
    {
        Off = 1,
        Hand = 2,
        Controllers = 3,
    };

    inline constexpr Centering kDefaultCentering = Centering::Controllers;

    [[nodiscard]] constexpr int sanitizeCentering(const int value) noexcept
    {
        return value >= static_cast<int>(Centering::Off) && value <= static_cast<int>(Centering::Controllers)
            ? value
            : static_cast<int>(kDefaultCentering);
    }

    inline constexpr float kHandCenterlineSideGameUnits = 0.45f;

    [[nodiscard]] constexpr float handCenteredSeatSideGameUnits(const bool firingLeft) noexcept
    {
        return firingLeft ? -kHandCenterlineSideGameUnits : kHandCenterlineSideGameUnits;
    }
}
