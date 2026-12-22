#pragma once

#include "RE/NetImmerse/NiPoint.h"

#include <cstdint>

namespace RE
{
    class bhkWorld;
}

namespace rock::physics_ray_cast
{
    struct ClosestSegmentResult
    {
        bool hit{ false };
        float hitFraction{ 1.0f };
        RE::NiPoint3 normalGame{};
        bool normalValid{ false };
    };

    [[nodiscard]] bool castClosestSegment(RE::bhkWorld* world, const RE::NiPoint3& startGame,
        const RE::NiPoint3& endGame, std::uint32_t collisionFilterInfo, ClosestSegmentResult& outResult);
}
