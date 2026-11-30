// Gunstock centering: where Gunstock Mode puts the weapon's centerline beside
// the firing palm. Free of engine types so the settings loader can use it.
#pragma once

namespace rock::gunstock_mode
{
    // Setting values of WeaponHandling.GunstockCenteringMode.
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

    /*
     * Hand centering puts the centerline this far from the firing palm, toward
     * the grip, on every weapon. Authored firing seats sit 0.1 to 0.8 game
     * units beside their weapon's centerline (two-hand grip log lines across
     * the rifles and pistols tested); this is their median, so a typical
     * weapon keeps about its authored hold. The distance is measured along
     * the weapon's own side axis, which turns with the firing hand, so it
     * stays constant whatever the angle between the hands.
     */
    inline constexpr float kHandCenterlineSideGameUnits = 0.45f;

    // The palm is on the right of the grip for a right firing hand: the
    // weapon-local seat X that puts the centerline at the hand point.
    [[nodiscard]] constexpr float handCenteredSeatSideGameUnits(const bool firingLeft) noexcept
    {
        return firingLeft ? -kHandCenterlineSideGameUnits : kHandCenterlineSideGameUnits;
    }
}
