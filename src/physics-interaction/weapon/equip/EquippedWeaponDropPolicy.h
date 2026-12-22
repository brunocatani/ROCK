#pragma once

#include <cstdint>

namespace rock::equipped_weapon_drop_policy
{
    enum class Mode : std::uint8_t
    {
        Off = 1,
        ToggleDrop = 2,
        AutoDrop = 3,
    };

    inline constexpr int kFirstReleaseMode = 1;
    inline constexpr int kLastReleaseMode = 3;

    [[nodiscard]] inline constexpr Mode releaseMode(int release) noexcept
    {
        switch (release) {
        case 2:
            return Mode::ToggleDrop;
        case 3:
            return Mode::AutoDrop;
        default:
            return Mode::Off;
        }
    }

    enum class SourceHand : std::uint8_t
    {
        None = 0,
        Right,
        Left,
    };

    [[nodiscard]] inline constexpr bool captureOwnerCurrent(bool manual, bool sourceIsLeft, std::uint64_t confirmed,
        std::uint64_t sessionOwner, std::uint64_t generation, bool nativeCanonicalCurrent) noexcept
    {
        return confirmed != 0 && generation != 0 &&
            (manual ? sessionOwner == confirmed : (!sourceIsLeft && nativeCanonicalCurrent));
    }

    [[nodiscard]] inline constexpr bool isLeft(SourceHand hand) noexcept { return hand == SourceHand::Left; }

    [[nodiscard]] inline constexpr const char* sourceHandName(SourceHand hand) noexcept
    {
        switch (hand) {
        case SourceHand::Right:
            return "right";
        case SourceHand::Left:
            return "left";
        case SourceHand::None:
            break;
        }
        return "none";
    }

    [[nodiscard]] inline constexpr bool canStartAutoDrop(bool leftCarries, bool rightCarries,
        bool freeFiringStationHovered) noexcept
    {
        return leftCarries != rightCarries && !freeFiringStationHovered;
    }

    [[nodiscard]] inline constexpr SourceHand simultaneousReleaseSource(bool enabled, bool leftCarries,
        bool rightCarries, bool leftReleased, bool rightReleased, bool firingOccupied, bool firingLeft,
        bool pivotLeft) noexcept
    {
        if (!enabled || !leftCarries || !rightCarries || !leftReleased || !rightReleased)
            return SourceHand::None;
        return (firingOccupied ? firingLeft : pivotLeft) ? SourceHand::Left : SourceHand::Right;
    }

    [[nodiscard]] inline constexpr bool equippedWeaponShoulderStashAvailable(bool shoulderStashConfigured) noexcept
    {
        return shoulderStashConfigured;
    }

    [[nodiscard]] inline constexpr SourceHand resolveEquippedWeaponStashCarryHand(bool primaryOnlyActive,
        bool partCarryActive, bool leftPartGripActive, bool rightPartGripActive, bool firingHandIsLeft) noexcept
    {
        if (primaryOnlyActive) {
            return firingHandIsLeft ? SourceHand::Left : SourceHand::Right;
        }
        if (partCarryActive && leftPartGripActive != rightPartGripActive) {
            return leftPartGripActive ? SourceHand::Left : SourceHand::Right;
        }
        return SourceHand::None;
    }

    [[nodiscard]] inline constexpr bool shouldAttemptPhysicalDrop(bool stashCommitSelected) noexcept
    {
        return !stashCommitSelected;
    }

    struct PhysicalDropCommitInput
    {
        bool dropSucceeded{ false };
        bool droppedReferenceUnavailable{ false };
    };

    [[nodiscard]] inline constexpr bool physicalDropCommitted(const PhysicalDropCommitInput& input) noexcept
    {
        return input.dropSucceeded || input.droppedReferenceUnavailable;
    }

}
