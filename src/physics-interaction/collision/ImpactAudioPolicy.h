#pragma once

#include "physics-interaction/collision/CollisionLayerPolicy.h"

namespace rock::impact_audio_policy
{
    [[nodiscard]] constexpr bool muteShellPair(std::uint32_t a, std::uint32_t b) noexcept
    {
        using namespace collision_layer_policy;
        return (a == FO4_LAYER_SHELLCASING && isRockGeneratedColliderLayer(b)) ||
            (b == FO4_LAYER_SHELLCASING && isRockGeneratedColliderLayer(a));
    }

    [[nodiscard]] constexpr bool isWeaponColliderLayer(std::uint32_t layer) noexcept
    {
        using namespace collision_layer_policy;
        return layer == ROCK_LAYER_WEAPON || layer == ROCK_LAYER_SECONDARY_WEAPON || isDynamicWeaponProxyLayer(layer);
    }

    [[nodiscard]] constexpr int weaponColliderSide(std::uint32_t a, std::uint32_t b) noexcept
    {
        const bool weaponA = isWeaponColliderLayer(a);
        const bool weaponB = isWeaponColliderLayer(b);
        return weaponA == weaponB ? -1 : weaponA ? 0 : 1;
    }
}
