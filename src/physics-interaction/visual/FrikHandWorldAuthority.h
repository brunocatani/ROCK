#pragma once

#include <cstdint>
#include <limits>

#include "physics-interaction/hand/RenderedBoneTransportPolicy.h"
#include "physics-interaction/visual/HandWorldClaimRegistryPolicy.h"

#include "RE/NetImmerse/NiTransform.h"

namespace rock::frik_hand_world_authority
{
    struct RawHandSample
    {
        RE::NiTransform flattenedHandWorld{};
        bool flattenedHandValid = false;
        RE::NiTransform bodyHandNodeWorld{};
        bool bodyHandNodeValid = false;
    };

    struct FrameHandSamples
    {
        RawHandSample right{};
        RawHandSample left{};
        bool recoilKickThisFrame = false;
    };

    void captureRenderedFrame(const FrameHandSamples& samples);

    void beginRockFrame(std::uint64_t sequence);

    void loadScopeDampingConfig();
    void noteNativeRecoilControlled(bool controlled) noexcept;
    [[nodiscard]] std::uint8_t scopeInputRecoveryMask() noexcept;

    [[nodiscard]] bool tryGetInputDriverWorld(bool isLeft, RE::NiTransform& outWorld);
    [[nodiscard]] bool tryGetTrackedWandWorld(bool isLeft, RE::NiTransform& outWorld);

    void prepareWeaponInputs(std::uint64_t ownership, std::uint64_t generation, bool enabled);
    [[nodiscard]] bool weaponFilteringActive();
    [[nodiscard]] bool tryGetWeaponHandWorld(bool isLeft, RE::NiTransform& outWorld);
    [[nodiscard]] bool tryGetWeaponDriverWorld(bool isLeft, RE::NiTransform& outWorld);
    [[nodiscard]] bool tryGetWeaponWandWorld(bool isLeft, RE::NiTransform& outWorld);

    [[nodiscard]] bool tryGetHandlingWandWorld(bool isLeft, RE::NiTransform& outWorld);
    [[nodiscard]] bool filterHeldProxyWorld(bool isLeft, RE::NiTransform& proxyWorld);

    void noteScopeEdge();

    [[nodiscard]] bool publish(const char* tag, bool isLeft, const RE::NiTransform& worldTarget, int priority);
    [[nodiscard]] bool clear(const char* tag, bool isLeft);

    [[nodiscard]] bool hasActiveClaim(bool isLeft);
    [[nodiscard]] bool wasClaimConsumedThisFrame(bool isLeft);

    [[nodiscard]] bool tryGetPublishedHandWorld(bool isLeft, RE::NiTransform& outWorld,
        const char* excludedTag = nullptr, int maximumPriority = (std::numeric_limits<int>::max)());

    [[nodiscard]] bool tryGetPublishedHandClaim(bool isLeft, hand_world_claim_registry_policy::Claim& outClaim);

    void resolveRawHands(const FrameHandSamples& samples);
    [[nodiscard]] bool tryGetRawHandWorld(bool isLeft, RE::NiTransform& outWorld);
    [[nodiscard]] bool tryGetPresentedHandWorld(bool isLeft, RE::NiTransform& outWorld);
    [[nodiscard]] const char* rawHandSourceName(bool isLeft);
    [[nodiscard]] bool hasCalibratedRawHandFrame(bool isLeft);

    void endRockFrame();

    void clearAllClaims();

    void resetForSkeletonRelease();
}
