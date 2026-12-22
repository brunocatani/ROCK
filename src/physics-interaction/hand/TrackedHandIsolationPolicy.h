#pragma once

#include <cmath>
#include <cstdint>

#include "physics-interaction/TransformMath.h"
#include "physics-interaction/VectorMath.h"

#include "RE/NetImmerse/NiTransform.h"

// Reconstructs raw controller hand from FP skeleton + calibrated relation on claimed frames to avoid feeding ROCK's own output back.
namespace rock::tracked_hand_isolation_policy
{
    inline constexpr float kMaxRelationTranslationGameUnits = 4.0f;
    inline constexpr float kMaxRelationRotationDegrees = 12.0f;
    inline constexpr float kMinRelationScale = 0.25f;
    inline constexpr float kMaxRelationScale = 4.0f;

    struct RelationState
    {
        RE::NiTransform firstPersonToBodyHand{};
        bool valid = false;
        std::uint32_t acceptedSamples = 0;
        std::uint32_t rejectedSamples = 0;
    };

    struct FrameInput
    {
        RE::NiTransform firstPersonHandWorld{};
        bool firstPersonHandValid = false;
        bool firstPersonInputCorrected = false;
        RE::NiTransform bodyHandNodeWorld{};
        bool bodyHandNodeValid = false;
        RE::NiTransform flattenedHandWorld{};
        bool flattenedHandValid = false;
        RE::NiTransform retainedPalmBlend{};
        bool retainedPalmBlendValid = false;
        bool claimConsumed = false;
        bool calibrationAllowed = true;
    };

    enum class RawHandSource : std::uint8_t
    {
        Unavailable,
        Flattened,
        Reconstructed,
        FlattenedContaminated,
    };

    struct FrameResult
    {
        RE::NiTransform rawHandWorld{};
        RawHandSource source = RawHandSource::Unavailable;
        bool valid = false;
    };

    [[nodiscard]] inline bool canDriveExternalPose(const RelationState& relation, const FrameResult& frame) noexcept
    {
        return relation.valid && frame.valid &&
            (frame.source == RawHandSource::Flattened || frame.source == RawHandSource::Reconstructed);
    }

    [[nodiscard]] inline float translationGameUnits(const RE::NiTransform& lhs, const RE::NiTransform& rhs) noexcept
    {
        return vector_math::distance(lhs.translate, rhs.translate);
    }

    [[nodiscard]] inline float rotationDegrees(const RE::NiTransform& lhs, const RE::NiTransform& rhs) noexcept
    {
        return transform_math::rotationDeltaDegreesPrecise(lhs.rotate, rhs.rotate);
    }

    [[nodiscard]] inline bool calibrateRelation(RelationState& state, const RE::NiTransform& firstPersonHandWorld,
        const RE::NiTransform& bodyHandNodeWorld) noexcept
    {
        if (!transform_math::isNonCollapsedTransform(firstPersonHandWorld) || !transform_math::isNonCollapsedTransform(bodyHandNodeWorld)) {
            ++state.rejectedSamples;
            return false;
        }
        const RE::NiTransform relation =
            transform_math::composeTransforms(transform_math::invertTransform(firstPersonHandWorld), bodyHandNodeWorld);
        const RE::NiTransform identity = transform_math::makeIdentityTransform<RE::NiTransform>();
        if (!transform_math::isNonCollapsedTransform(relation) ||
            translationGameUnits(relation, identity) > kMaxRelationTranslationGameUnits ||
            rotationDegrees(relation, identity) > kMaxRelationRotationDegrees || relation.scale < kMinRelationScale ||
            relation.scale > kMaxRelationScale) {
            ++state.rejectedSamples;
            return false;
        }
        state.firstPersonToBodyHand = relation;
        state.valid = true;
        ++state.acceptedSamples;
        return true;
    }

    [[nodiscard]] inline RE::NiTransform makePalmBlend(const RE::NiTransform& bodyHandNodeWorld,
        const RE::NiTransform& flattenedHandWorld) noexcept
    {
        return transform_math::composeTransforms(transform_math::invertTransform(bodyHandNodeWorld),
            flattenedHandWorld);
    }

    [[nodiscard]] inline bool reconstruct(const RelationState& state, const FrameInput& input,
        RE::NiTransform& outRawHandWorld) noexcept
    {
        outRawHandWorld = {};
        if (!state.valid || !input.firstPersonHandValid || !transform_math::isNonCollapsedTransform(input.firstPersonHandWorld)) {
            return false;
        }
        RE::NiTransform palmBlend{};
        if (input.bodyHandNodeValid && input.flattenedHandValid && transform_math::isNonCollapsedTransform(input.bodyHandNodeWorld) &&
            transform_math::isNonCollapsedTransform(input.flattenedHandWorld)) {
            palmBlend = makePalmBlend(input.bodyHandNodeWorld, input.flattenedHandWorld);
        } else if (input.retainedPalmBlendValid && transform_math::isNonCollapsedTransform(input.retainedPalmBlend)) {
            palmBlend = input.retainedPalmBlend;
        } else {
            return false;
        }
        const RE::NiTransform controllerBodyHand =
            transform_math::composeTransforms(input.firstPersonHandWorld, state.firstPersonToBodyHand);
        const RE::NiTransform raw =
            transform_math::orthonormalizedTransform(transform_math::composeTransforms(controllerBodyHand, palmBlend));
        if (!transform_math::isNonCollapsedTransform(raw)) {
            return false;
        }
        outRawHandWorld = raw;
        return true;
    }

    // Orthonormalize first so FRIK float drift doesn't square every frame when inverted as a transpose.
    [[nodiscard]] inline FrameResult resolveFrame(RelationState& state, const FrameInput& rawInput) noexcept
    {
        FrameInput input = rawInput;
        input.firstPersonHandWorld = transform_math::orthonormalizedTransform(rawInput.firstPersonHandWorld);
        input.bodyHandNodeWorld = transform_math::orthonormalizedTransform(rawInput.bodyHandNodeWorld);
        input.flattenedHandWorld = transform_math::orthonormalizedTransform(rawInput.flattenedHandWorld);
        FrameResult result{};
        if (input.firstPersonInputCorrected) {
            if (reconstruct(state, input, result.rawHandWorld)) {
                result.valid = true;
                result.source = RawHandSource::Reconstructed;
            }
            return result;
        }
        if (!input.claimConsumed) {
            if (input.flattenedHandValid && transform_math::isNonCollapsedTransform(input.flattenedHandWorld)) {
                result.rawHandWorld = input.flattenedHandWorld;
                result.source = RawHandSource::Flattened;
                result.valid = true;
            }
            if (input.calibrationAllowed && input.firstPersonHandValid && input.bodyHandNodeValid) {
                (void)calibrateRelation(state, input.firstPersonHandWorld, input.bodyHandNodeWorld);
            }
            if (!result.valid && reconstruct(state, input, result.rawHandWorld)) {
                result.valid = true;
                result.source = RawHandSource::Reconstructed;
            }
            return result;
        }

        if (reconstruct(state, input, result.rawHandWorld)) {
            result.source = RawHandSource::Reconstructed;
            result.valid = true;
            return result;
        }
        if (input.flattenedHandValid && transform_math::isNonCollapsedTransform(input.flattenedHandWorld)) {
            result.source = RawHandSource::FlattenedContaminated;
        }
        return result;
    }
}
