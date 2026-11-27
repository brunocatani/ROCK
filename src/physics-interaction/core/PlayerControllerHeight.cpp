#include "physics-interaction/core/PlayerControllerHeight.h"

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/collision/CollisionLayerPolicy.h"
#include "physics-interaction/core/NativePlayerCollisionPolicy.h"
#include "physics-interaction/native/havok/HavokRefCount.h"
#include "physics-interaction/native/havok/HavokRuntime.h"
#include "physics-interaction/native/havok/PhysicsScale.h"
#include "physics-interaction/native/player/CharacterControllerShape.h"
#include "physics-interaction/native/query/PhysicsQueryResources.h"
#include "physics-interaction/native/query/PhysicsShapeCast.h"
#include "physics-interaction/object/PhysicsBodyClassifier.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rock::player_controller_height
{
    namespace
    {
        using character_controller_shape::PencilGeometry;
        using character_controller_shape::PlayerPencil;

        // Game units. The headset sits at the eyes; the skull ends above them.
        constexpr float kHeadTopAboveEyes = 8.0f;
        // Heights are applied in steps, and only once the head has moved most
        // of a step, so head bob does not rebuild the hull.
        constexpr float kHeightStep = 2.0f;
        constexpr float kHeightChangeThreshold = 1.5f;
        // The rise sweep starts this far inside the current hull and stops this
        // far below what it hits.
        constexpr float kSweepStartInside = 1.0f;
        constexpr float kCeilingGap = 0.5f;
        // The sweep shape is narrower than the hull so it does not graze the
        // wall the hull stands against.
        constexpr float kSweepRadiusInset = 1.0f;
        // Havok units: the least prism and tip a rebuilt hull keeps.
        constexpr float kMinPrism = 0.01f;
        constexpr float kMinTaper = 0.01f;
        constexpr float kUnrecognisedLogSeconds = 5.0f;

        struct State
        {
            std::uintptr_t controller = 0;
            // References held while bound.
            RE::hknpShape* compound = nullptr;
            RE::hknpShape* native = nullptr;
            RE::hknpShape* applied = nullptr;
            RE::hknpShape* sweep = nullptr;
            PencilGeometry nativeGeometry{};
            float appliedHeight = 0.0f; // Havok units
            float sweepHeight = 0.0f; // Havok units, apex to tip of the sweep shape
            // A compound whose hull the builder could not reproduce; not retried.
            std::uintptr_t rejectedCompound = 0;
            float unrecognisedSeconds = 0.0f;
            bool unrecognisedLogged = false;
        };

        State s_state;

        void releaseBinding() noexcept
        {
            havok_ref_count::release(s_state.sweep);
            havok_ref_count::release(s_state.applied);
            havok_ref_count::release(s_state.native);
            havok_ref_count::release(s_state.compound);
            s_state.controller = 0;
            s_state.compound = nullptr;
            s_state.native = nullptr;
            s_state.applied = nullptr;
            s_state.sweep = nullptr;
            s_state.nativeGeometry = {};
            s_state.appliedHeight = 0.0f;
            s_state.sweepHeight = 0.0f;
        }

        [[nodiscard]] bool sameGeometry(const PencilGeometry& a, const PencilGeometry& b) noexcept
        {
            constexpr float kTolerance = 0.0002f;
            return a.inset == b.inset && std::abs(a.bottomZ - b.bottomZ) <= kTolerance &&
                std::abs(a.lowerRingZ - b.lowerRingZ) <= kTolerance &&
                std::abs(a.upperRingZ - b.upperRingZ) <= kTolerance && std::abs(a.topZ - b.topZ) <= kTolerance &&
                std::abs(a.ringRadius - b.ringRadius) <= kTolerance && std::abs(a.radius - b.radius) <= kTolerance;
        }

        // The native hull with its top at `height` above its tip. The tip keeps
        // its native slope, which carries the hull up steps, until the hull is
        // too low to hold it.
        [[nodiscard]] PencilGeometry geometryForHeight(const PencilGeometry& native, const float height) noexcept
        {
            PencilGeometry geometry = native;
            geometry.topZ = native.bottomZ + height;
            geometry.upperRingZ = geometry.topZ - native.apex();
            geometry.lowerRingZ = (std::min)(native.lowerRingZ, geometry.upperRingZ - kMinPrism);
            return geometry;
        }

        [[nodiscard]] float minimumHeight(const PencilGeometry& native) noexcept
        {
            return native.apex() + kMinPrism + kMinTaper + 0.002f;
        }

        // The top of the hull alone, its apex at the shape origin.
        [[nodiscard]] PencilGeometry sweepGeometry(const PencilGeometry& native) noexcept
        {
            PencilGeometry geometry{};
            const float margin = native.radius - native.ringRadius;
            geometry.inset = native.inset;
            geometry.radius = native.radius - kSweepRadiusInset * physics_scale::gameToHavok();
            geometry.ringRadius = geometry.radius - margin;
            geometry.topZ = 0.0f;
            geometry.upperRingZ = -geometry.radius * 0.5f;
            geometry.lowerRingZ = geometry.upperRingZ - kMinPrism;
            geometry.bottomZ = geometry.lowerRingZ - kMinTaper * 2.0f;
            return geometry;
        }

        [[nodiscard]] bool bind(const PlayerPencil& current) noexcept
        {
            releaseBinding();
            if (reinterpret_cast<std::uintptr_t>(current.compound) == s_state.rejectedCompound) {
                return false;
            }

            // The hull must come back identical from the builder before any
            // rebuilt hull replaces it.
            PencilGeometry geometry{};
            PencilGeometry rebuilt{};
            RE::hknpShape* probe = nullptr;
            RE::hknpShape* sweep = nullptr;
            const bool reproduced = character_controller_shape::readPencilGeometry(current.pencil, geometry) &&
                (probe = character_controller_shape::createPencil(geometry)) != nullptr &&
                character_controller_shape::readPencilGeometry(probe, rebuilt) && sameGeometry(geometry, rebuilt) &&
                (sweep = character_controller_shape::createPencil(sweepGeometry(geometry))) != nullptr;
            havok_ref_count::release(probe);
            if (!reproduced) {
                havok_ref_count::release(sweep);
                s_state.rejectedCompound = reinterpret_cast<std::uintptr_t>(current.compound);
                ROCK_LOG_ERROR(PlayerController,
                    "Controller hull not reproduced by the native builder; collision height stays native "
                    "(height={:.4f} radius={:.4f} rebuiltHeight={:.4f} rebuiltRadius={:.4f}).",
                    geometry.height(), geometry.radius, rebuilt.height(), rebuilt.radius);
                return false;
            }

            havok_ref_count::addRef(current.compound);
            havok_ref_count::addRef(current.pencil);
            havok_ref_count::addRef(current.pencil);
            s_state.controller = current.controller;
            s_state.compound = current.compound;
            s_state.native = current.pencil;
            s_state.applied = current.pencil;
            s_state.sweep = sweep;
            s_state.nativeGeometry = geometry;
            s_state.appliedHeight = geometry.height();
            s_state.sweepHeight = sweepGeometry(geometry).height();
            s_state.rejectedCompound = 0;
            const float havokToGame = physics_scale::havokToGame();
            ROCK_LOG_INFO(PlayerController,
                "Controller hull follows head height: native height={:.1f} radius={:.1f} step taper={:.1f} "
                "lowest={:.1f} game units.",
                geometry.height() * havokToGame, geometry.radius * havokToGame, geometry.taper() * havokToGame,
                minimumHeight(geometry) * havokToGame);
            return true;
        }

        // A body the controller stops against: world surfaces and fixed props.
        [[nodiscard]] bool blocksController(RE::hknpWorld* world, const RE::hknpBodyId bodyId) noexcept
        {
            std::uint32_t filterInfo = 0;
            const auto* body = havok_runtime::getBody(world, bodyId);
            if (!body || !havok_runtime::tryReadFilterInfo(world, bodyId, filterInfo)) {
                return false;
            }
            const std::uint32_t layer = filterInfo & collision_layer_policy::FO4_LAYER_FILTER_MASK;
            const auto motion = physics_body_classifier::motionTypeFromBodyFlags(body->flags);
            if (collision_layer_policy::isPlayerCharacterControllerSupportLayer(layer)) {
                return motion != physics_body_classifier::BodyMotionType::Dynamic;
            }
            return collision_layer_policy::isDynamicPropInteractionLayer(layer) &&
                native_player_collision::isFixedPropMotion(motion);
        }

        // How far, in game units and at most riseGame, the hull's top can rise
        // from topWorldZGame before it meets something the controller stops against.
        [[nodiscard]] float clearRise(const PlayerPencil& current, RE::hknpWorld* world, const float topWorldZGame,
            const float riseGame) noexcept
        {
            std::uint32_t filterInfo = 0;
            if (!havok_runtime::tryReadFilterInfo(world, RE::hknpBodyId{ current.bodyId }, filterInfo)) {
                return 0.0f;
            }

            physics_query_resources::AllHitsCollector ownedCollector;
            auto& collector = ownedCollector.get();
            const float havokToGame = physics_scale::havokToGame();
            const float travel = riseGame + kSweepStartInside;
            if (!physics_shape_cast::castShape(world,
                    physics_shape_cast::ShapeCastInput{
                        .shape = s_state.sweep,
                        .startGame = { current.originX * havokToGame, current.originY * havokToGame,
                            topWorldZGame - kSweepStartInside },
                        .displacementGame = { 0.0f, 0.0f, travel },
                        .collisionFilterInfo = filterInfo },
                    collector)) {
                return 0.0f;
            }

            // Under a very low hull the sweep shape's own tip reaches the floor
            // the player stands on; only what its top meets is in the way.
            const float sweepRingWorldZ = (topWorldZGame - kSweepStartInside) * physics_scale::gameToHavok() -
                (s_state.sweepHeight - kMinPrism - kMinTaper * 2.0f);
            float fraction = 1.0f;
            for (int i = 0; i < collector.hits._size; ++i) {
                const auto& hit = collector.hits._data[i];
                // A surface beside the hull is not in the way of its top either.
                if (hit.hitBodyInfo.m_bodyId.value == current.bodyId || !std::isfinite(hit.fraction.storage) ||
                    std::abs(hit.normal.z) < 0.3f || !(hit.position.z > sweepRingWorldZ - 0.002f) ||
                    !blocksController(world, hit.hitBodyInfo.m_bodyId)) {
                    continue;
                }
                fraction = (std::min)(fraction, hit.fraction.storage);
            }
            if (fraction >= 1.0f) {
                return riseGame;
            }
            return std::clamp(fraction * travel - kSweepStartInside - kCeilingGap, 0.0f, riseGame);
        }

        [[nodiscard]] bool applyHeight(const PlayerPencil& current, const float height) noexcept
        {
            const bool nativeHeight = height >= s_state.nativeGeometry.height();
            RE::hknpShape* shape = s_state.native;
            if (nativeHeight) {
                havok_ref_count::addRef(shape);
            } else {
                shape = character_controller_shape::createPencil(geometryForHeight(s_state.nativeGeometry, height));
            }
            if (!shape || !character_controller_shape::applyPencil(current, shape)) {
                havok_ref_count::release(shape);
                return false;
            }
            havok_ref_count::release(s_state.applied);
            s_state.applied = shape;
            s_state.appliedHeight = nativeHeight ? s_state.nativeGeometry.height() : height;
            return true;
        }

        void noteUnrecognised(const float deltaSeconds) noexcept
        {
            s_state.unrecognisedSeconds += (std::max)(deltaSeconds, 0.0f);
            if (!s_state.unrecognisedLogged && s_state.unrecognisedSeconds >= kUnrecognisedLogSeconds) {
                s_state.unrecognisedLogged = true;
                ROCK_LOG_WARN(PlayerController,
                    "Player controller hull not recognised (no proxy controller, or no hull-and-bumper compound); "
                    "collision height stays native.");
            }
        }
    }

    void update(RE::hknpWorld* world, const float headWorldZGame, const float deltaSeconds) noexcept
    {
        PlayerPencil current{};
        if (!world || !std::isfinite(headWorldZGame) ||
            !character_controller_shape::resolvePlayerPencil(current) || current.world != world) {
            noteUnrecognised(deltaSeconds);
            return;
        }
        s_state.unrecognisedSeconds = 0.0f;

        const bool bound = s_state.native && s_state.controller == current.controller &&
            s_state.compound == current.compound &&
            (current.pencil == s_state.applied || current.pencil == s_state.native);
        if (!bound && !bind(current)) {
            return;
        }
        if (current.pencil != s_state.applied) {
            // The controller holds the native hull again.
            havok_ref_count::addRef(s_state.native);
            havok_ref_count::release(s_state.applied);
            s_state.applied = s_state.native;
            s_state.appliedHeight = s_state.nativeGeometry.height();
        }

        const float havokToGame = physics_scale::havokToGame();
        const float gameToHavok = physics_scale::gameToHavok();
        if (!std::isfinite(havokToGame) || !std::isfinite(gameToHavok) || havokToGame <= 0.0f || gameToHavok <= 0.0f) {
            return;
        }
        const PencilGeometry& native = s_state.nativeGeometry;
        const float feetWorldZ = (current.originZ + native.bottomZ) * havokToGame;
        const float nativeHeight = native.height() * havokToGame;
        const float appliedHeight = s_state.appliedHeight * havokToGame;
        const float wanted = std::clamp(headWorldZGame + kHeadTopAboveEyes - feetWorldZ,
            minimumHeight(native) * havokToGame, nativeHeight);
        if (std::abs(wanted - appliedHeight) < kHeightChangeThreshold) {
            return;
        }

        float target = wanted >= nativeHeight - kHeightStep * 0.5f
            ? nativeHeight
            : std::clamp(std::round(wanted / kHeightStep) * kHeightStep, minimumHeight(native) * havokToGame,
                  nativeHeight);
        if (target > appliedHeight) {
            const float rise = clearRise(current, world, feetWorldZ + appliedHeight, target - appliedHeight);
            if (rise < target - appliedHeight) {
                target = appliedHeight + std::floor(rise / kHeightStep) * kHeightStep;
            }
        }
        if (std::abs(target - appliedHeight) < kHeightStep * 0.5f) {
            return;
        }

        if (!applyHeight(current, target * gameToHavok)) {
            ROCK_LOG_SAMPLE_WARN(PlayerController, 5000, "Controller hull height {:.1f} could not be applied.", target);
            return;
        }
        ROCK_LOG_SAMPLE_DEBUG(PlayerController, 1000, "Controller hull height {:.1f} of {:.1f} game units (head {:.1f}).",
            s_state.appliedHeight * havokToGame, nativeHeight, wanted);
    }

    void restore() noexcept
    {
        if (!s_state.native || s_state.applied == s_state.native) {
            return;
        }
        PlayerPencil current{};
        if (!character_controller_shape::resolvePlayerPencil(current) || current.controller != s_state.controller ||
            current.compound != s_state.compound || current.pencil != s_state.applied) {
            // The controller that held the lowered hull is gone or was rebuilt
            // by the engine; the next update binds whatever replaced it.
            return;
        }
        if (applyHeight(current, s_state.nativeGeometry.height())) {
            ROCK_LOG_INFO(PlayerController, "Controller hull restored to its native height.");
        }
    }
}
