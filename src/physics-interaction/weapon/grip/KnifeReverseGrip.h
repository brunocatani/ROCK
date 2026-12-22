#pragma once

#include "RE/NetImmerse/NiTransform.h"

#include <cstdint>

namespace RE
{
    class TESObjectWEAP;
}

namespace rock::knife_reverse_grip
{
    [[nodiscard]] bool appliesTo(const RE::TESObjectWEAP* weapon) noexcept;

    void observeHand(bool isLeft, std::uint32_t knifeFormID, std::uint32_t wornForm0, std::uint32_t wornForm1,
        bool triggerPressed) noexcept;

    struct SavedGrip
    {
        std::uint32_t formID = 0;
        bool reversed = false;
    };

    // Any thread.
    [[nodiscard]] SavedGrip savedGrip(bool isLeft) noexcept;
    void restoreGrip(bool isLeft, SavedGrip grip) noexcept;

    [[nodiscard]] bool reversed(bool isLeft, std::uint32_t formID) noexcept;

    [[nodiscard]] RE::NiTransform reverseSeat(const RE::NiTransform& seat, bool isLeft, float flatPlaneZ) noexcept;

    [[nodiscard]] RE::NiTransform presentedSeat(const RE::NiTransform& seat, bool isLeft, std::uint32_t formID,
        float flatPlaneZ) noexcept;
}
