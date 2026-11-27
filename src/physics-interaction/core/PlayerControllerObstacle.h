// What the player's character controller stops against, for the queries that
// ask whether the player's hull or head has room: world surfaces, and props
// that do not move when pushed.
#pragma once

#include "physics-interaction/collision/CollisionLayerPolicy.h"
#include "physics-interaction/core/NativePlayerCollisionPolicy.h"
#include "physics-interaction/native/havok/HavokRuntime.h"
#include "physics-interaction/object/PhysicsBodyClassifier.h"

#include <cstdint>

namespace rock::player_controller_obstacle
{
    [[nodiscard]] inline bool blocksController(RE::hknpWorld* world, const RE::hknpBodyId bodyId) noexcept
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
}
