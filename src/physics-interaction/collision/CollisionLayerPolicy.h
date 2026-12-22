#pragma once

#include <cstdint>

namespace rock::collision_layer_policy
{
    inline constexpr std::uint32_t FO4_LAYER_UNIDENTIFIED = 0;
    inline constexpr std::uint32_t FO4_LAYER_FILTER_MASK = 0x7F;
    inline constexpr std::uint32_t kUnknownLayer = 0xFFFF'FFFFu;
    inline constexpr std::uint32_t FO4_LAYER_STATIC = 1;
    inline constexpr std::uint32_t FO4_LAYER_ANIMSTATIC = 2;
    inline constexpr std::uint32_t FO4_LAYER_TRANSPARENT = 3;
    inline constexpr std::uint32_t FO4_LAYER_CLUTTER = 4;
    inline constexpr std::uint32_t FO4_LAYER_WEAPON = 5;
    inline constexpr std::uint32_t FO4_LAYER_PROJECTILE = 6;
    inline constexpr std::uint32_t FO4_LAYER_SPELL = 7;
    inline constexpr std::uint32_t FO4_LAYER_BIPED = 8;
    inline constexpr std::uint32_t FO4_LAYER_TREES = 9;
    inline constexpr std::uint32_t FO4_LAYER_PROPS = 10;
    inline constexpr std::uint32_t FO4_LAYER_TERRAIN = 13;
    inline constexpr std::uint32_t FO4_LAYER_NONCOLLIDABLE = 15;
    inline constexpr std::uint32_t FO4_LAYER_GROUND = 17;
    inline constexpr std::uint32_t FO4_LAYER_DEBRIS_SMALL = 19;
    inline constexpr std::uint32_t FO4_LAYER_DEBRIS_LARGE = 20;
    inline constexpr std::uint32_t FO4_LAYER_SHELLCASING = 25;
    inline constexpr std::uint32_t FO4_LAYER_TRANSPARENT_SMALL = 26;
    inline constexpr std::uint32_t FO4_LAYER_INVISIBLE_WALL = 27;
    inline constexpr std::uint32_t FO4_LAYER_TRANSPARENT_SMALL_ANIM = 28;
    inline constexpr std::uint32_t FO4_LAYER_CLUTTER_LARGE = 29;
    inline constexpr std::uint32_t FO4_LAYER_CHARCONTROLLER = 30;
    inline constexpr std::uint32_t FO4_LAYER_STAIRHELPER = 31;
    inline constexpr std::uint32_t FO4_LAYER_DEADBIP = 32;
    inline constexpr std::uint32_t FO4_LAYER_BIPED_NO_CC = 33;
    inline constexpr std::uint32_t FO4_LAYER_AVOIDBOX = 34;
    inline constexpr std::uint32_t FO4_LAYER_COLLISIONBOX = 35;
    inline constexpr std::uint32_t FO4_LAYER_CAMERASPHERE = 36;
    inline constexpr std::uint32_t FO4_LAYER_CONEPROJECTILE = 38;
    inline constexpr std::uint32_t FO4_LAYER_ITEMPICK = 40;
    inline constexpr std::uint32_t FO4_LAYER_LINEOFSIGHT = 41;
    inline constexpr std::uint32_t FO4_LAYER_PATHPICK = 42;
    inline constexpr std::uint32_t ROCK_LAYER_HAND = 43;
    inline constexpr std::uint32_t ROCK_LAYER_WEAPON = 44;
    inline constexpr std::uint32_t FO4_LAYER_SPELLEXPLOSION = 45;
    inline constexpr std::uint32_t FO4_LAYER_DROPPINGPICK = 46;
    // Extended rows 47..56: vanilla BGSCollisionLayer stops at 46 (hknp matrix has 64 rows).
    inline constexpr std::uint32_t ROCK_LAYER_BODY = 47;
    inline constexpr std::uint32_t ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY = 48;
    // 49-50 retired.
    inline constexpr std::uint32_t ROCK_LAYER_DYNAMIC_WEAPON_PROXY = 51;
    inline constexpr std::uint32_t ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY = 52;
    inline constexpr std::uint32_t ROCK_LAYER_SECONDARY_WEAPON = 53;
    inline constexpr std::uint32_t ROCK_LAYER_STORED_DISPLAY = 54;
    inline constexpr std::uint32_t ROCK_LAYER_PASSIVE_OBSTACLE = 55;
    inline constexpr std::uint32_t ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY = 56;
    inline constexpr std::uint64_t kOptionalObstacleLayers = (std::uint64_t{ 1 } << FO4_LAYER_BIPED) |
        (std::uint64_t{ 1 } << FO4_LAYER_DEADBIP) | (std::uint64_t{ 1 } << FO4_LAYER_BIPED_NO_CC) |
        (std::uint64_t{ 1 } << ROCK_LAYER_PASSIVE_OBSTACLE);
    inline constexpr std::uint64_t kDynamicOnlyObstacleLayers = (std::uint64_t{ 1 } << FO4_LAYER_BIPED) |
        (std::uint64_t{ 1 } << FO4_LAYER_DEADBIP) | (std::uint64_t{ 1 } << FO4_LAYER_BIPED_NO_CC);

    inline constexpr std::uint32_t FO4_LAYER_VANILLA_CONFIGURED_COUNT = 47;
    inline constexpr std::uint32_t FO4_LAYER_MATRIX_ADDRESSABLE_COUNT = 64;

    inline constexpr bool isRockGeneratedColliderLayer(std::uint32_t layer)
    {
        return layer == ROCK_LAYER_HAND || layer == ROCK_LAYER_WEAPON || layer == ROCK_LAYER_BODY ||
            layer == ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY || layer == ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY ||
            layer == ROCK_LAYER_DYNAMIC_WEAPON_PROXY || layer == ROCK_LAYER_SECONDARY_WEAPON ||
            layer == ROCK_LAYER_STORED_DISPLAY || layer == ROCK_LAYER_PASSIVE_OBSTACLE ||
            layer == ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY;
    }

    inline constexpr bool isRockOwnedReusableLayer(std::uint32_t layer)
    {
        return layer == ROCK_LAYER_HAND || layer == ROCK_LAYER_WEAPON || layer == ROCK_LAYER_BODY ||
            layer == ROCK_LAYER_SECONDARY_WEAPON;
    }

    // VRMeleeImpact bypasses the collision matrix; ROCK rows must be filtered at the hook.
    inline constexpr bool isRockOwnedMatrixLayer(std::uint32_t layer)
    {
        return layer == ROCK_LAYER_HAND || layer == ROCK_LAYER_WEAPON ||
            (layer >= ROCK_LAYER_BODY && layer <= ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY);
    }

    inline constexpr bool isDynamicPropInteractionLayer(std::uint32_t layer)
    {
        switch (layer) {
        case FO4_LAYER_CLUTTER:
        case FO4_LAYER_WEAPON:
        case FO4_LAYER_DEBRIS_SMALL:
        case FO4_LAYER_DEBRIS_LARGE:
        case FO4_LAYER_SHELLCASING:
        case FO4_LAYER_CLUTTER_LARGE:
            return true;
        default:
            return false;
        }
    }

    inline constexpr bool isCarRowLayer(std::uint32_t layer)
    {
        return layer == FO4_LAYER_CLUTTER || layer == FO4_LAYER_CLUTTER_LARGE;
    }

    inline constexpr bool isProxyPropRowLayer(std::uint32_t layer) { return isDynamicPropInteractionLayer(layer); }

    inline constexpr bool isActorOrBipedLayer(std::uint32_t layer)
    {
        return layer == FO4_LAYER_BIPED || layer == FO4_LAYER_DEADBIP || layer == FO4_LAYER_BIPED_NO_CC;
    }

    inline constexpr bool isWorldSurfaceLayer(std::uint32_t layer)
    {
        switch (layer) {
        case FO4_LAYER_STATIC:
        case FO4_LAYER_ANIMSTATIC:
        case FO4_LAYER_TRANSPARENT:
        case FO4_LAYER_TREES:
        case FO4_LAYER_TERRAIN:
        case FO4_LAYER_GROUND:
        case FO4_LAYER_TRANSPARENT_SMALL:
        case FO4_LAYER_INVISIBLE_WALL:
        case FO4_LAYER_TRANSPARENT_SMALL_ANIM:
        case FO4_LAYER_STAIRHELPER:
        case FO4_LAYER_AVOIDBOX:
        case FO4_LAYER_COLLISIONBOX:
            return true;
        default:
            return false;
        }
    }

    inline constexpr bool isVisibleSurfaceLayer(std::uint32_t layer)
    {
        switch (layer) {
        case FO4_LAYER_STATIC:
        case FO4_LAYER_ANIMSTATIC:
        case FO4_LAYER_TRANSPARENT:
        case FO4_LAYER_CLUTTER:
        case FO4_LAYER_TREES:
        case FO4_LAYER_PROPS:
        case FO4_LAYER_TERRAIN:
        case FO4_LAYER_GROUND:
        case FO4_LAYER_DEBRIS_SMALL:
        case FO4_LAYER_DEBRIS_LARGE:
        case FO4_LAYER_TRANSPARENT_SMALL:
        case FO4_LAYER_TRANSPARENT_SMALL_ANIM:
            return true;
        default:
            return false;
        }
    }

    inline constexpr bool isDynamicWeaponProxyLayer(std::uint32_t layer)
    {
        return layer == ROCK_LAYER_DYNAMIC_WEAPON_PROXY || layer == ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY;
    }

    inline constexpr bool isDynamicWeaponProxyObstacleLayer(std::uint32_t layer)
    {
        return isWorldSurfaceLayer(layer) || isProxyPropRowLayer(layer) || layer == FO4_LAYER_BIPED ||
            layer == FO4_LAYER_DEADBIP || layer == FO4_LAYER_BIPED_NO_CC || layer == ROCK_LAYER_PASSIVE_OBSTACLE ||
            isDynamicWeaponProxyLayer(layer);
    }

    inline constexpr bool isDynamicWeaponProxySolverObstacleLayer(std::uint32_t layer)
    {
        return isDynamicWeaponProxyObstacleLayer(layer) || layer == ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY ||
            layer == ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY;
    }

    inline constexpr bool isDynamicHandInteractionLayer(std::uint32_t layer)
    {
        return layer == ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY || layer == ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY;
    }

    inline constexpr std::uint32_t dynamicHandProxyLayerForHand(bool isLeft)
    {
        return isLeft ? ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY : ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY;
    }

    inline constexpr bool isDynamicHandProxySurfaceLayer(std::uint32_t layer)
    {
        return isWorldSurfaceLayer(layer) || isProxyPropRowLayer(layer);
    }

    inline constexpr bool isDynamicHandSurfaceContactLayer(std::uint32_t layer)
    {
        return isDynamicHandProxySurfaceLayer(layer) || (layer < 64 && ((kOptionalObstacleLayers >> layer) & 1u) != 0);
    }

    struct PlayerCharacterControllerContactPolicyInput
    {
        bool filterEnabled = false;
        bool playerController = false;
        bool targetLayerKnown = false;
        std::uint32_t targetLayer = FO4_LAYER_UNIDENTIFIED;
        bool targetIsFixed = false;
        bool targetIsDynamicMovableStatic = false;
        bool targetIsCar = false;
        bool targetIsLooseWeapon = false;
    };

    struct PlayerCharacterControllerContactPolicyDecision
    {
        bool suppress = false;
        const char* reason = "native";
    };

    inline constexpr bool isPlayerCharacterControllerSupportLayer(std::uint32_t layer)
    {
        return isWorldSurfaceLayer(layer);
    }

    inline constexpr bool isNativePlayerCollisionBodyLayer(std::uint32_t layer)
    {
        return !isRockOwnedReusableLayer(layer) && layer != FO4_LAYER_CHARCONTROLLER && isActorOrBipedLayer(layer);
    }

    inline constexpr PlayerCharacterControllerContactPolicyDecision evaluatePlayerCharacterControllerContact(
        const PlayerCharacterControllerContactPolicyInput& input)
    {
        if (!input.filterEnabled) {
            return PlayerCharacterControllerContactPolicyDecision{ .suppress = false, .reason = "filterDisabled" };
        }
        if (!input.playerController) {
            return PlayerCharacterControllerContactPolicyDecision{ .suppress = false, .reason = "nonPlayerController" };
        }
        if (!input.targetLayerKnown) {
            return PlayerCharacterControllerContactPolicyDecision{ .suppress = false, .reason = "unknownTargetLayer" };
        }
        if (input.targetLayer == FO4_LAYER_CHARCONTROLLER || isActorOrBipedLayer(input.targetLayer)) {
            return PlayerCharacterControllerContactPolicyDecision{ .suppress = false, .reason = "nativeActor" };
        }
        if (input.targetLayer == FO4_LAYER_WEAPON && input.targetIsLooseWeapon) {
            return PlayerCharacterControllerContactPolicyDecision{ .suppress = true, .reason = "looseWeapon" };
        }
        if (input.targetLayer == FO4_LAYER_WEAPON || input.targetLayer == FO4_LAYER_PROJECTILE ||
            input.targetLayer == FO4_LAYER_SPELL || input.targetLayer == FO4_LAYER_CONEPROJECTILE ||
            input.targetLayer == FO4_LAYER_SPELLEXPLOSION) {
            return PlayerCharacterControllerContactPolicyDecision{ .suppress = false, .reason = "nativeAttack" };
        }
        if (input.targetIsCar) {
            return PlayerCharacterControllerContactPolicyDecision{ .suppress = false, .reason = "carCollision" };
        }
        if (input.targetIsDynamicMovableStatic && isPlayerCharacterControllerSupportLayer(input.targetLayer)) {
            return PlayerCharacterControllerContactPolicyDecision{ .suppress = true,
                .reason = "dynamicMovableStaticSupportLayer" };
        }
        if (isPlayerCharacterControllerSupportLayer(input.targetLayer)) {
            return PlayerCharacterControllerContactPolicyDecision{ .suppress = false, .reason = "supportLayer" };
        }
        if (input.targetIsFixed && isDynamicPropInteractionLayer(input.targetLayer)) {
            return PlayerCharacterControllerContactPolicyDecision{ .suppress = false, .reason = "fixedProp" };
        }
        return PlayerCharacterControllerContactPolicyDecision{ .suppress = true, .reason = "nonSupportLayer" };
    }

    inline constexpr bool isQueryOnlyLayer(std::uint32_t layer)
    {
        return layer == FO4_LAYER_ITEMPICK || layer == FO4_LAYER_LINEOFSIGHT || layer == FO4_LAYER_PATHPICK ||
            layer == FO4_LAYER_CAMERASPHERE;
    }

    inline constexpr bool isMatrixAddressableLayer(std::uint32_t layer)
    {
        return layer < FO4_LAYER_MATRIX_ADDRESSABLE_COUNT;
    }

    inline constexpr std::uint64_t layerBitOrZero(std::uint32_t layer)
    {
        return isMatrixAddressableLayer(layer) ? (1ULL << layer) : 0ULL;
    }

    inline void setPair(std::uint64_t* matrix, std::uint32_t layerA, std::uint32_t layerB, bool enabled)
    {
        if (!matrix || !isMatrixAddressableLayer(layerA) || !isMatrixAddressableLayer(layerB)) {
            return;
        }

        const std::uint64_t bitA = layerBitOrZero(layerA);
        const std::uint64_t bitB = layerBitOrZero(layerB);
        if (bitA == 0 || bitB == 0) {
            return;
        }

        if (enabled) {
            matrix[layerA] |= bitB;
            matrix[layerB] |= bitA;
        } else {
            matrix[layerA] &= ~bitB;
            matrix[layerB] &= ~bitA;
        }
    }

    inline constexpr std::uint64_t allVanillaConfiguredLayerBits()
    {
        return (FO4_LAYER_VANILLA_CONFIGURED_COUNT >= 64) ? ~0ULL
                                                          : ((1ULL << FO4_LAYER_VANILLA_CONFIGURED_COUNT) - 1ULL);
    }

    inline constexpr std::uint64_t withoutLayer(std::uint64_t mask, std::uint32_t layer)
    {
        return mask & ~layerBitOrZero(layer);
    }

    inline constexpr std::uint64_t withLayer(std::uint64_t mask, std::uint32_t layer)
    {
        return mask | layerBitOrZero(layer);
    }

    inline constexpr bool maskEnablesLayer(std::uint64_t mask, std::uint32_t layer)
    {
        const auto bit = layerBitOrZero(layer);
        return bit != 0 && (mask & bit) != 0;
    }

    inline constexpr std::uint64_t buildRockHandExpectedMask(bool includeStaticWorld)
    {
        std::uint64_t mask = allVanillaConfiguredLayerBits();
        mask = withoutLayer(mask, FO4_LAYER_UNIDENTIFIED);
        if (!includeStaticWorld) {
            mask = withoutLayer(mask, FO4_LAYER_STATIC);
            mask = withoutLayer(mask, FO4_LAYER_ANIMSTATIC);
        }
        mask = withoutLayer(mask, FO4_LAYER_PROJECTILE);
        mask = withoutLayer(mask, FO4_LAYER_SPELL);
        mask = withoutLayer(mask, FO4_LAYER_CONEPROJECTILE);
        mask = withoutLayer(mask, FO4_LAYER_NONCOLLIDABLE);
        mask = withoutLayer(mask, ROCK_LAYER_HAND);
        mask = withoutLayer(mask, ROCK_LAYER_BODY);
        mask = withoutLayer(mask, FO4_LAYER_CAMERASPHERE);
        mask = withoutLayer(mask, FO4_LAYER_ITEMPICK);
        mask = withoutLayer(mask, FO4_LAYER_LINEOFSIGHT);
        mask = withoutLayer(mask, FO4_LAYER_PATHPICK);
        mask = withoutLayer(mask, FO4_LAYER_CHARCONTROLLER);
        mask = withLayer(mask, ROCK_LAYER_WEAPON);
        return mask;
    }

    inline constexpr std::uint64_t buildRockWeaponExpectedMask(bool blocksProjectiles, bool blocksSpells,
        bool includeBodyLayer = false)
    {
        std::uint64_t mask = allVanillaConfiguredLayerBits();
        mask = withoutLayer(mask, FO4_LAYER_UNIDENTIFIED);
        mask = withoutLayer(mask, FO4_LAYER_NONCOLLIDABLE);
        mask = withoutLayer(mask, FO4_LAYER_CHARCONTROLLER);
        mask = withoutLayer(mask, ROCK_LAYER_WEAPON);
        mask = withoutLayer(mask, FO4_LAYER_CAMERASPHERE);
        mask = withoutLayer(mask, FO4_LAYER_ITEMPICK);
        mask = withoutLayer(mask, FO4_LAYER_LINEOFSIGHT);
        mask = withoutLayer(mask, FO4_LAYER_PATHPICK);
        if (!blocksProjectiles) {
            mask = withoutLayer(mask, FO4_LAYER_PROJECTILE);
            mask = withoutLayer(mask, FO4_LAYER_CONEPROJECTILE);
        }
        if (!blocksSpells) {
            mask = withoutLayer(mask, FO4_LAYER_SPELL);
        }
        if (includeBodyLayer) {
            mask = withLayer(mask, ROCK_LAYER_BODY);
        }
        return mask;
    }

    inline constexpr std::uint64_t buildRockSecondaryWeaponExpectedMask(bool blocksProjectiles, bool blocksSpells)
    {
        std::uint64_t mask = buildRockWeaponExpectedMask(blocksProjectiles, blocksSpells, false);
        mask = withoutLayer(mask, ROCK_LAYER_HAND);
        mask = withLayer(mask, ROCK_LAYER_WEAPON);
        return mask;
    }

    inline constexpr std::uint64_t buildRockBodyExpectedMask()
    {
        std::uint64_t mask = 0;
        mask = withLayer(mask, FO4_LAYER_STATIC);
        mask = withLayer(mask, FO4_LAYER_ANIMSTATIC);
        mask = withLayer(mask, FO4_LAYER_CLUTTER);
        mask = withLayer(mask, FO4_LAYER_WEAPON);
        mask = withLayer(mask, FO4_LAYER_DEBRIS_SMALL);
        mask = withLayer(mask, FO4_LAYER_DEBRIS_LARGE);
        mask = withLayer(mask, FO4_LAYER_SHELLCASING);
        mask = withLayer(mask, FO4_LAYER_CLUTTER_LARGE);
        mask = withLayer(mask, ROCK_LAYER_WEAPON);
        return mask;
    }

    inline void applyLayerExpectedMask(std::uint64_t* matrix, std::uint32_t layer, std::uint64_t expectedMask)
    {
        if (!matrix || !isMatrixAddressableLayer(layer)) {
            return;
        }

        for (std::uint32_t other = 0; other < FO4_LAYER_MATRIX_ADDRESSABLE_COUNT; ++other) {
            setPair(matrix, layer, other, maskEnablesLayer(expectedMask, other));
        }
    }

    inline constexpr bool layerPairEnabledFromRow(const std::uint64_t* matrix, std::uint32_t rowLayer,
        std::uint32_t otherLayer)
    {
        const auto bit = layerBitOrZero(otherLayer);
        return matrix && isMatrixAddressableLayer(rowLayer) && bit != 0 && ((matrix[rowLayer] & bit) != 0);
    }

    inline constexpr bool layerPairSymmetricMatches(const std::uint64_t* matrix, std::uint32_t layerA,
        std::uint32_t layerB, bool expectedEnabled)
    {
        return layerPairEnabledFromRow(matrix, layerA, layerB) == expectedEnabled &&
            layerPairEnabledFromRow(matrix, layerB, layerA) == expectedEnabled;
    }

    inline constexpr bool rockDynamicExtensionPairsMatch(const std::uint64_t* matrix, std::uint64_t requested)
    {
        if (!matrix)
            return false;
        for (std::uint32_t layer = 0; layer < 64; ++layer) {
            if (!maskEnablesLayer(kOptionalObstacleLayers, layer))
                continue;
            const bool enabled = maskEnablesLayer(requested, layer);
            if (!layerPairSymmetricMatches(matrix, ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY, layer, enabled) ||
                !layerPairSymmetricMatches(matrix, ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY, layer, enabled) ||
                !layerPairSymmetricMatches(matrix, ROCK_LAYER_DYNAMIC_WEAPON_PROXY, layer, enabled) ||
                !layerPairSymmetricMatches(matrix, ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY, layer, enabled))
                return false;
        }
        return true;
    }

    inline constexpr bool pairFilterRowsMatch(const std::uint64_t* matrix, bool pairFilterInstalled)
    {
        if (!matrix)
            return false;
        constexpr std::uint32_t proxies[] = { ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY, ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY,
            ROCK_LAYER_DYNAMIC_WEAPON_PROXY, ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY };
        for (const auto proxy : proxies) {
            for (std::uint32_t row = 0; row < FO4_LAYER_MATRIX_ADDRESSABLE_COUNT; ++row) {
                if (isProxyPropRowLayer(row) && !layerPairSymmetricMatches(matrix, proxy, row, pairFilterInstalled))
                    return false;
            }
        }
        return true;
    }

    inline void applyRockHandLayerPolicy(std::uint64_t* matrix, bool includeStaticWorld)
    {
        applyLayerExpectedMask(matrix, ROCK_LAYER_HAND, buildRockHandExpectedMask(includeStaticWorld));
    }

    inline void applyRockBodyLayerPolicy(std::uint64_t* matrix)
    {
        applyLayerExpectedMask(matrix, ROCK_LAYER_BODY, buildRockBodyExpectedMask());
    }

    struct DynamicProxyPeerPairs
    {
        bool handToHand = true;
        bool handToEquippedWeapon = true;
    };

    inline constexpr std::uint64_t buildRockDynamicHandProxyExpectedMask(bool isLeft = false,
        std::uint64_t extensionObstacleLayers = 0, bool pairFilterInstalled = false, DynamicProxyPeerPairs peers = {})
    {
        std::uint64_t mask = 0;
        for (std::uint32_t layer = 0; layer < FO4_LAYER_MATRIX_ADDRESSABLE_COUNT; ++layer) {
            if (isWorldSurfaceLayer(layer) || (pairFilterInstalled && isProxyPropRowLayer(layer))) {
                mask = withLayer(mask, layer);
            }
        }
        if (peers.handToHand) {
            mask = withLayer(mask, isLeft ? ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY : ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY);
        }
        if (peers.handToEquippedWeapon) {
            mask = withLayer(mask, ROCK_LAYER_DYNAMIC_WEAPON_PROXY);
            mask = withLayer(mask, ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY);
        }
        mask = withLayer(mask, ROCK_LAYER_STORED_DISPLAY);
        mask |= extensionObstacleLayers & kOptionalObstacleLayers;
        return mask;
    }

    inline constexpr std::uint64_t buildRockDynamicWeaponProxyExpectedMask(std::uint64_t extensionObstacleLayers = 0,
        bool pairFilterInstalled = false, DynamicProxyPeerPairs peers = {})
    {
        std::uint64_t mask = 0;
        for (std::uint32_t layer = 0; layer < FO4_LAYER_MATRIX_ADDRESSABLE_COUNT; ++layer) {
            if (isWorldSurfaceLayer(layer) || (pairFilterInstalled && isProxyPropRowLayer(layer))) {
                mask = withLayer(mask, layer);
            }
        }
        if (peers.handToEquippedWeapon) {
            mask = withLayer(mask, ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY);
            mask = withLayer(mask, ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY);
        }
        mask = withLayer(mask, ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY);
        mask |= extensionObstacleLayers & kOptionalObstacleLayers;
        return mask;
    }

    inline constexpr std::uint64_t buildRockSecondaryDynamicWeaponProxyExpectedMask(
        std::uint64_t extensionObstacleLayers = 0, bool pairFilterInstalled = false, DynamicProxyPeerPairs peers = {})
    {
        return withLayer(
            withoutLayer(buildRockDynamicWeaponProxyExpectedMask(extensionObstacleLayers, pairFilterInstalled, peers),
                ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY),
            ROCK_LAYER_DYNAMIC_WEAPON_PROXY);
    }

    inline constexpr bool dynamicProxyPeerPairsMatch(const std::uint64_t* matrix, DynamicProxyPeerPairs peers)
    {
        if (!matrix)
            return false;
        constexpr std::uint32_t hands[] = { ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY, ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY };
        constexpr std::uint32_t weapons[] = { ROCK_LAYER_DYNAMIC_WEAPON_PROXY, ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY };
        if (!layerPairSymmetricMatches(matrix, hands[0], hands[1], peers.handToHand))
            return false;
        for (const auto hand : hands) {
            for (const auto weapon : weapons) {
                if (!layerPairSymmetricMatches(matrix, hand, weapon, peers.handToEquippedWeapon))
                    return false;
            }
        }
        return true;
    }

    inline void applyRockDynamicHandProxyLayerPolicies(std::uint64_t* matrix, std::uint64_t extensionObstacleLayers = 0,
        bool pairFilterInstalled = false, DynamicProxyPeerPairs peers = {})
    {
        applyLayerExpectedMask(matrix, ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY,
            buildRockDynamicHandProxyExpectedMask(false, extensionObstacleLayers, pairFilterInstalled, peers));
        applyLayerExpectedMask(matrix, ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY,
            buildRockDynamicHandProxyExpectedMask(true, extensionObstacleLayers, pairFilterInstalled, peers));
    }

    inline void applyRockDynamicWeaponProxyLayerPolicy(std::uint64_t* matrix, std::uint64_t extensionObstacleLayers = 0,
        bool pairFilterInstalled = false, DynamicProxyPeerPairs peers = {})
    {
        applyLayerExpectedMask(matrix, ROCK_LAYER_DYNAMIC_WEAPON_PROXY,
            buildRockDynamicWeaponProxyExpectedMask(extensionObstacleLayers, pairFilterInstalled, peers));
        applyLayerExpectedMask(matrix, ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY,
            buildRockSecondaryDynamicWeaponProxyExpectedMask(extensionObstacleLayers, pairFilterInstalled, peers));
    }

    inline void applyRockGeneratedLayerPolicies(std::uint64_t* matrix, bool handStaticWorld,
        bool weaponBlocksProjectiles, bool weaponBlocksSpells, std::uint64_t extensionObstacleLayers = 0,
        bool pairFilterInstalled = false, DynamicProxyPeerPairs peers = {})
    {
        const auto keyframedExclusions = extensionObstacleLayers & kDynamicOnlyObstacleLayers;
        applyLayerExpectedMask(matrix, ROCK_LAYER_HAND,
            buildRockHandExpectedMask(handStaticWorld) & ~keyframedExclusions);
        applyLayerExpectedMask(matrix, ROCK_LAYER_WEAPON,
            buildRockWeaponExpectedMask(weaponBlocksProjectiles, weaponBlocksSpells, true) & ~keyframedExclusions);
        // Apply after row 44 (symmetric writes) to keep 44<->53 enabled.
        applyLayerExpectedMask(matrix, ROCK_LAYER_SECONDARY_WEAPON,
            buildRockSecondaryWeaponExpectedMask(weaponBlocksProjectiles, weaponBlocksSpells) & ~keyframedExclusions);
        applyRockBodyLayerPolicy(matrix);
        applyRockDynamicHandProxyLayerPolicies(matrix, extensionObstacleLayers, pairFilterInstalled, peers);
        applyRockDynamicWeaponProxyLayerPolicy(matrix, extensionObstacleLayers, pairFilterInstalled, peers);
        applyLayerExpectedMask(matrix, ROCK_LAYER_STORED_DISPLAY,
            (std::uint64_t{ 1 } << ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY) |
                (std::uint64_t{ 1 } << ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY));
        applyLayerExpectedMask(matrix, ROCK_LAYER_PASSIVE_OBSTACLE,
            maskEnablesLayer(extensionObstacleLayers, ROCK_LAYER_PASSIVE_OBSTACLE)
                ? layerBitOrZero(ROCK_LAYER_DYNAMIC_RIGHT_HAND_PROXY) |
                    layerBitOrZero(ROCK_LAYER_DYNAMIC_LEFT_HAND_PROXY) |
                    layerBitOrZero(ROCK_LAYER_DYNAMIC_WEAPON_PROXY) |
                    layerBitOrZero(ROCK_LAYER_SECONDARY_DYNAMIC_WEAPON_PROXY)
                : 0);
    }
}
