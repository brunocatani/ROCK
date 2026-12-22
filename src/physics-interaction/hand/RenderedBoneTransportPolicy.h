#pragma once

#include <cstdint>
#include <string_view>

#include "physics-interaction/TransformMath.h"
#include "physics-interaction/debug/SkeletonBoneDebugMath.h"
#include "physics-interaction/hand/TrackedHandIsolationPolicy.h"

#include "RE/NetImmerse/NiTransform.h"

namespace rock::rendered_bone_transport_policy
{
    enum class HandChainSide : std::uint8_t
    {
        None,
        Right,
        Left,
    };

    inline constexpr float kIdentityTranslationEpsilonGameUnits = 0.0005f;
    inline constexpr float kIdentityRotationEpsilonDegrees = 0.005f;

    struct HandTransport
    {
        RE::NiTransform delta{};
        bool active = false;
    };

    [[nodiscard]] inline HandChainSide chainSideForBone(const std::string_view name) noexcept
    {
        HandChainSide side = HandChainSide::None;
        if (name.starts_with("RArm_")) {
            side = HandChainSide::Right;
        } else if (name.starts_with("LArm_")) {
            side = HandChainSide::Left;
        } else {
            return HandChainSide::None;
        }
        const std::string_view tail = name.substr(5);
        const bool finger = tail.starts_with("Finger") &&
            skeleton_bone_debug_math::containsExact(skeleton_bone_debug_math::kRequiredFingerBoneNames, name);
        if (tail == "Hand" || tail == "ForeArm1" || tail == "ForeArm2" || tail == "ForeArm3" || finger) {
            return side;
        }
        return HandChainSide::None;
    }

    [[nodiscard]] inline HandTransport makeHandTransport(const RE::NiTransform& controllerRootInput,
        const bool controllerRootValid, const RE::NiTransform& renderedRootInput, const bool renderedRootValid) noexcept
    {
        namespace isolation = tracked_hand_isolation_policy;
        HandTransport transport{};
        if (!controllerRootValid || !renderedRootValid || !transform_math::isNonCollapsedTransform(controllerRootInput) ||
            !transform_math::isNonCollapsedTransform(renderedRootInput)) {
            return transport;
        }
        // Orthonormalize first so transpose inverse cancels scene float drift.
        const RE::NiTransform controllerRoot = transform_math::orthonormalizedTransform(controllerRootInput);
        const RE::NiTransform renderedRoot = transform_math::orthonormalizedTransform(renderedRootInput);
        if (isolation::translationGameUnits(controllerRoot, renderedRoot) <= kIdentityTranslationEpsilonGameUnits &&
            isolation::rotationDegrees(controllerRoot, renderedRoot) <= kIdentityRotationEpsilonDegrees &&
            std::fabs(controllerRoot.scale - renderedRoot.scale) <= 0.000001f) {
            return transport;
        }
        const RE::NiTransform delta =
            transform_math::composeTransforms(controllerRoot, transform_math::invertTransform(renderedRoot));
        if (!transform_math::isNonCollapsedTransform(delta)) {
            return transport;
        }
        transport.delta = delta;
        transport.active = true;
        return transport;
    }

    [[nodiscard]] inline RE::NiTransform transportWorld(const HandTransport& transport,
        const RE::NiTransform& renderedWorld) noexcept
    {
        if (!transport.active) {
            return renderedWorld;
        }
        return transform_math::composeTransforms(transport.delta,
            transform_math::orthonormalizedTransform(renderedWorld));
    }

    // Move only array worlds, never refNode worlds.
    template <class Bones>
    [[nodiscard]] inline bool transportSnapshotHand(Bones& bones, HandChainSide side,
        const RE::NiTransform& controllerRoot, std::string_view* rejectedSource = nullptr) noexcept
    {
        if (rejectedSource)
            *rejectedSource = {};
        if (side == HandChainSide::None || !transform_math::isNonCollapsedTransform(controllerRoot)) {
            if (rejectedSource)
                *rejectedSource = side == HandChainSide::None ? "hand-side" : "controller-root";
            return false;
        }
        const std::string_view handName = side == HandChainSide::Left ? "LArm_Hand" : "RArm_Hand";
        const RE::NiTransform* sourceRoot = nullptr;
        for (const auto& bone : bones) {
            if (chainSideForBone(bone.name) != side)
                continue;
            if (!transform_math::isNonCollapsedTransform(bone.world)) {
                if (rejectedSource)
                    *rejectedSource = bone.name;
                return false;
            }
            if (bone.name == handName)
                sourceRoot = &bone.world;
        }
        if (!sourceRoot) {
            if (rejectedSource)
                *rejectedSource = "sampled-wrist-missing";
            return false;
        }
        const auto transport = makeHandTransport(controllerRoot, true, *sourceRoot, true);
        for (auto& bone : bones) {
            if (chainSideForBone(bone.name) == side) {
                bone.world = transportWorld(transport, bone.world);
            }
        }
        return true;
    }
}
