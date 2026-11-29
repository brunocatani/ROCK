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

    // An equipped weapon's collider: its generated hulls or its dynamic proxy.
    [[nodiscard]] constexpr bool isWeaponColliderLayer(std::uint32_t layer) noexcept
    {
        using namespace collision_layer_policy;
        return layer == ROCK_LAYER_WEAPON || layer == ROCK_LAYER_SECONDARY_WEAPON || isDynamicWeaponProxyLayer(layer);
    }

    // Which body of a contact pair is a weapon collider striking something
    // else: 0, 1, or -1 when neither is or both are.
    [[nodiscard]] constexpr int weaponColliderSide(std::uint32_t a, std::uint32_t b) noexcept
    {
        const bool weaponA = isWeaponColliderLayer(a);
        const bool weaponB = isWeaponColliderLayer(b);
        return weaponA == weaponB ? -1 : weaponA ? 0 : 1;
    }
}
