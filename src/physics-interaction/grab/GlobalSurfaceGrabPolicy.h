#pragma once

#include "physics-interaction/collision/CollisionLayerPolicy.h"

#include <cstdint>

namespace rock::global_surface_grab_policy
{
    inline constexpr std::uint64_t kOwnerToken = 0x524F'434B'474C'4F42ULL;
    inline constexpr std::uint64_t kScopeToken = 0x5355'5246'4143'4501ULL;
    inline constexpr std::uint64_t kTargetIdPrefix = 0x474C'4F42'0000'0000ULL;
    inline constexpr std::uint32_t kTargetGeneration = 1;

    struct FallbackContext
    {
        bool enabled = false;
        bool providerMatched = false;
        bool wildcardPass = false;
        bool dynamicSurfaceContact = false;
        std::uint32_t collisionLayer = 0xFFFF'FFFFu;
    };

    [[nodiscard]] inline constexpr bool shouldUseFallback(const FallbackContext& context) noexcept
    {
        return context.enabled && !context.providerMatched && context.wildcardPass && context.dynamicSurfaceContact &&
            collision_layer_policy::isDynamicHandProxySurfaceLayer(context.collisionLayer);
    }

    [[nodiscard]] inline constexpr bool shouldYieldToCloseObject(const bool wildcardTarget,
        const bool closeObjectCandidate) noexcept
    {
        return wildcardTarget && closeObjectCandidate;
    }

    [[nodiscard]] inline constexpr bool canFollowUnclassifiedMotion(const bool globalSurfaceFallback,
        const bool fixedAnchor) noexcept
    {
        return globalSurfaceFallback && fixedAnchor;
    }

    [[nodiscard]] inline constexpr std::uint64_t targetIdForBody(const std::uint32_t bodyId) noexcept
    {
        return kTargetIdPrefix | bodyId;
    }

    [[nodiscard]] inline constexpr bool releaseOnInput(bool commandOwned, bool held, bool released) noexcept
    {
        return released || (!held && !commandOwned);
    }

    [[nodiscard]] inline constexpr std::uint64_t allowedLayerMask() noexcept
    {
        std::uint64_t mask = 0;
        for (std::uint32_t layer = 0; layer < collision_layer_policy::FO4_LAYER_MATRIX_ADDRESSABLE_COUNT; ++layer) {
            if (collision_layer_policy::isDynamicHandProxySurfaceLayer(layer)) {
                mask |= std::uint64_t{ 1 } << layer;
            }
        }
        return mask;
    }
}
