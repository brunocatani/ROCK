#pragma once

#include "physics-interaction/visual/AmmoCaliberLabelPolicy.h"
#include "physics-interaction/visual/AmmoCounterPose.h"

#include <ROCK/Weapon.h>

#include <array>
#include <cstdint>

namespace rock::ammo_counters
{
    enum class Style : int
    {
        Minimal = 1,
        Immersive = 2,
        Vanilla = 3,
    };

    struct HandCounter
    {
        bool shown{ false };
        std::uint32_t loaded{ 0 };
        std::uint32_t reserve{ 0 };
        api::weapon::ChamberMarker chamber{ api::weapon::ChamberMarker::None };
        bool colorOverride{ false };
        std::array<float, 3> color{ 1.0f, 1.0f, 1.0f };
        ammo_counter_pose::Pose pose{};
        const char* caliber{ nullptr };
    };

    [[nodiscard]] bool labels() noexcept;

    // hands: [0] right, [1] left.
    bool update(const std::array<HandCounter, 2>& hands, Style style, const std::array<float, 3>& hudColor) noexcept;

    void hide() noexcept;
}
