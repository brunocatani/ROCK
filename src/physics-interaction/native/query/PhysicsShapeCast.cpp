#include "physics-interaction/native/query/PhysicsShapeCast.h"

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/native/havok/HavokOffsets.h"
#include "physics-interaction/native/havok/HavokWorldLock.h"
#include "physics-interaction/native/havok/PhysicsUtils.h"
#include "physics-interaction/performance/PerformanceProfiler.h"

#include "RE/Bethesda/bhkCharacterController.h"
#include "RE/Havok/hknpShape.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <unordered_map>
#include <xmmintrin.h>

namespace rock::physics_shape_cast
{
    namespace
    {
        /*
         * ROCK selection needs swept-sphere body evidence, and FO4VR exposes that
         * through hknp's direct CastShape ABI. The wrapper below centralizes the
         * verified 0x80 query layout and uses
         * process-lifetime query spheres keyed by radius. We do not mutate an existing
         * sphere's radius after construction because the constructor initializes support
         * data along with +0x14; reusing the right constructed shape keeps the query ABI
         * stable while avoiding per-frame allocations.
         */
        RE::hknpShape* getSelectionSphereShape(float radiusHavok)
        {
            using CreateSphereShape_t = RE::hknpShape* (*)(RE::hkVector4f*, float);
            static REL::Relocation<CreateSphereShape_t> createSphere{ REL::Offset(offsets::kFunc_CreateSphereShape) };

            static std::mutex cacheMutex;
            static std::unordered_map<std::uint32_t, RE::hknpShape*> cachedShapes;

            const auto radiusKey = std::bit_cast<std::uint32_t>(radiusHavok);
            std::scoped_lock lock(cacheMutex);
            if (auto it = cachedShapes.find(radiusKey); it != cachedShapes.end()) {
                return it->second;
            }

            RE::hkVector4f center{ 0.0f, 0.0f, 0.0f, 0.0f };
            auto* shape = createSphere(&center, radiusHavok);
            if (!shape) {
                ROCK_LOG_ERROR(Hand, "Selection shape cast: failed to create hknp sphere shape radiusHk={:.4f}",
                    radiusHavok);
                return nullptr;
            }

            cachedShapes.emplace(radiusKey, shape);
            return shape;
        }

        void prepareAllHitsCollector(RE::hknpAllHitsCollector& collector)
        {
            /*
             * CommonLib's constructor correctly points hkInplaceArray storage at this
             * collector's inline buffer. Default assignment from a temporary does not:
             * it copies the temporary's _data pointer and leaves CastShape writing into
             * dead stack memory. Reset the fields in place instead.
             */
            collector.hints = 0;
            collector.earlyOutThreshold.real = _mm_set1_ps((std::numeric_limits<float>::max)());
            // Keep any owned overflow allocation when reusing this collector.
            collector.hits._size = 0;
        }

        bool normalize(RE::NiPoint3 value, RE::NiPoint3& out)
        {
            const float lengthSquared = value.x * value.x + value.y * value.y + value.z * value.z;
            if (lengthSquared <= 1.0e-6f) {
                out = RE::NiPoint3{};
                return false;
            }

            const float inverseLength = 1.0f / std::sqrt(lengthSquared);
            out = RE::NiPoint3(value.x * inverseLength, value.y * inverseLength, value.z * inverseLength);
            return true;
        }

        RE::hkTransformf identityTransform()
        {
            RE::hkTransformf transform{};
            transform.SetIdentity();
            return transform;
        }
    }

    bool castShape(RE::hknpWorld* world, const ShapeCastInput& input, RE::hknpAllHitsCollector& collector)
    {
        if (!world || !input.shape || !physics_query_resources::nativeCleanupReady()) {
            return false;
        }

        auto* filterRef = getQueryFilterRef(world);
        if (!filterRef) {
            ROCK_LOG_WARN(Hand, "Shape cast skipped: missing hknp query filter");
            return false;
        }

        const auto startHavok = niPointToHkVector(input.startGame);
        const physics_shape_cast_math::ShapeCastVec4 start{
            startHavok.x,
            startHavok.y,
            startHavok.z,
            startHavok.w,
        };
        physics_shape_cast_math::ShapeCastVec4 displacement{
            input.displacementGame.x * gameToHavokScale(),
            input.displacementGame.y * gameToHavokScale(),
            input.displacementGame.z * gameToHavokScale(),
            1.0f,
        };

        auto query = physics_shape_cast_math::buildRuntimeShapeCastQuery(filterRef, input.shape,
            input.collisionFilterInfo, start, displacement);
        auto transform = identityTransform();
        prepareAllHitsCollector(collector);
        /*
         * The engine's broadphase cast reads candidate body shapes with no
         * null check, so the cast must never observe world mutation
         * mid-flight. Hold the world read lock exactly across the native
         * cast; the collector stores hit copies, so consumers do not need
         * the lock afterwards.
         */
        havok_world_lock::ScopedWorldReadLock worldReadLock(world);
        world->CastShape(&query, &transform, &collector, &collector);
        return true;
    }

    bool castSelectionSphere(RE::hknpWorld* world, const SphereCastInput& input, RE::hknpAllHitsCollector& collector,
        SphereCastDiagnostics* diagnostics)
    {
        performance_profiler::ScopedTimer profilerTimer(performance_profiler::Scope::SelectionCasts);

        if (diagnostics) {
            *diagnostics = SphereCastDiagnostics{};
            diagnostics->attempted = true;
            diagnostics->distanceGame = input.distanceGame;
            diagnostics->radiusGame = input.radiusGame;
            diagnostics->collisionFilterInfo = input.collisionFilterInfo;
        }

        if (!world || !physics_query_resources::nativeCleanupReady() || input.distanceGame <= 0.001f ||
            input.radiusGame <= 0.001f) {
            return false;
        }

        RE::NiPoint3 direction{};
        if (!normalize(input.directionGame, direction)) {
            return false;
        }

        const float radiusHavok = input.radiusGame * gameToHavokScale();
        auto* shape = getSelectionSphereShape(radiusHavok);
        if (diagnostics) {
            diagnostics->shapeReady = shape != nullptr;
        }
        if (!shape) {
            return false;
        }

        if (!castShape(world,
                ShapeCastInput{ .shape = shape,
                    .startGame = input.startGame,
                    .displacementGame = direction * input.distanceGame,
                    .collisionFilterInfo = input.collisionFilterInfo },
                collector)) {
            return false;
        }

        if (diagnostics) {
            diagnostics->castRan = true;
            diagnostics->hitCount = collector.hits._size;
        }
        if (collector.hits._size > 0) {
            performance_profiler::addEventCount(performance_profiler::Scope::SelectionCasts,
                static_cast<std::uint64_t>(collector.hits._size));
        }

        return true;
    }
}
