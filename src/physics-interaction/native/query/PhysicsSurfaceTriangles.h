#pragma once

#include "RE/Havok/hknpWorld.h"
#include "RE/NetImmerse/NiPoint.h"

#include <cstdint>

namespace rock::physics_surface_triangles
{
    struct Triangle
    {
        RE::NiPoint3 a;
        RE::NiPoint3 b;
        RE::NiPoint3 c;
        RE::NiPoint3 normal;
        std::uint32_t layer = 0;
    };

    struct Result
    {
        std::uint32_t count = 0;
        bool truncated = false;
    };

    bool collect(RE::hknpWorld* world, const RE::NiPoint3& centreGame, float radiusGame, Triangle* out,
        std::uint32_t capacity, Result& result);
}
