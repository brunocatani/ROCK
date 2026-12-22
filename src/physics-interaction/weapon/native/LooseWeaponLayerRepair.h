#pragma once

#include "physics-interaction/collision/CollisionLayerPolicy.h"
#include "physics-interaction/object/PhysicsBodyClassifier.h"

#include <cstdint>
#include <optional>

namespace RE
{
    class TESObjectREFR;
}

namespace rock::loose_weapon_layer_repair
{
    inline constexpr std::optional<std::uint32_t> correctedFilter(std::uint32_t filter, std::uint32_t flags,
        std::uint32_t motion, bool exactLooseOwner)
    {
        using namespace collision_layer_policy;
        using namespace physics_body_classifier;
        const auto type = motionTypeFromBodyFlags(flags);
        if (!exactLooseOwner || !motion || (filter & FO4_LAYER_FILTER_MASK) != FO4_LAYER_STATIC ||
            (type != BodyMotionType::Dynamic && type != BodyMotionType::Keyframed))
            return std::nullopt;
        return (filter & ~FO4_LAYER_FILTER_MASK) | FO4_LAYER_WEAPON;
    }

    void initialize(RE::TESObjectREFR* reference, void (*original)(RE::TESObjectREFR*));
}
