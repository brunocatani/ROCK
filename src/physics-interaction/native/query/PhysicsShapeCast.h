#pragma once

#include "physics-interaction/collision/PhysicsShapeCastMath.h"
#include "physics-interaction/native/query/PhysicsQueryResources.h"
#include "physics-interaction/native/query/SelectionFilterInfo.h"

#include "RE/Bethesda/BSHavok.h"
#include "RE/Havok/hknpAllHitsCollector.h"
#include "RE/Havok/hknpWorld.h"
#include "RE/NetImmerse/NiPoint.h"

namespace rock::physics_shape_cast
{
    constexpr std::uint32_t kSelectionQueryCollisionFilterInfo = selection_query_policy::kShapeCastFilterInfo;

    struct SphereCastInput
    {
        RE::NiPoint3 startGame{};
        RE::NiPoint3 directionGame{};
        float distanceGame = 0.0f;
        float radiusGame = 0.0f;
        std::uint32_t collisionFilterInfo = kSelectionQueryCollisionFilterInfo;
    };

    struct SphereCastDiagnostics
    {
        bool attempted = false;
        bool shapeReady = false;
        bool castRan = false;
        int hitCount = 0;
        float distanceGame = 0.0f;
        float radiusGame = 0.0f;
        std::uint32_t collisionFilterInfo = 0;
    };

    bool castSelectionSphere(RE::hknpWorld* world, const SphereCastInput& input, RE::hknpAllHitsCollector& collector,
        SphereCastDiagnostics* diagnostics = nullptr);

    // Sweeps any convex shape, unrotated, from startGame along displacementGame.
    struct ShapeCastInput
    {
        RE::hknpShape* shape = nullptr;
        RE::NiPoint3 startGame{};
        RE::NiPoint3 displacementGame{};
        std::uint32_t collisionFilterInfo = kSelectionQueryCollisionFilterInfo;
    };

    bool castShape(RE::hknpWorld* world, const ShapeCastInput& input, RE::hknpAllHitsCollector& collector);
}
