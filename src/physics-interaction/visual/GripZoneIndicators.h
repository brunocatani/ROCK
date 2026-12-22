#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include "RE/NetImmerse/NiPoint.h"
#include "physics-interaction/weapon/classification/WeaponTypes.h"

namespace rock::grip_zone_indicators
{
    struct Line
    {
        RE::NiPoint3 start{};
        RE::NiPoint3 end{};
    };

    struct Frame
    {
        static constexpr std::size_t kCapacity = MAX_WEAPON_COLLISION_BODIES + 6;
        static constexpr std::size_t kLineCapacity = 64;
        std::array<RE::NiPoint3, kCapacity> positions{};
        std::array<Line, kLineCapacity> lines{};
        std::uint64_t gameFrameIndex{ 0 };
        float diameterGameUnits{ 0.0f };
        std::uint32_t count{ 0 };
        std::uint32_t lineCount{ 0 };
    };

    void EndFrame(std::uint64_t gameFrameIndex) noexcept;
    void Publish(const Frame& frame);
    void Clear() noexcept;
    [[nodiscard]] std::shared_ptr<const Frame> Snapshot() noexcept;
}
