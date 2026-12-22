#pragma once

#include "physics-interaction/TransformMath.h"
#include "physics-interaction/VectorMath.h"

// Phase-locks last substep of each frame to the newest game-frame sample; intra-frame substeps interpolate.

#include "physics-interaction/native/havok/HavokPhysicsTiming.h"
#include "physics-interaction/timing/GameFrameTimingPolicy.h"

#include "RE/NetImmerse/NiMatrix3.h"
#include "RE/NetImmerse/NiPoint.h"

#include <cmath>
#include <cstdint>

namespace rock::grab_authority_source_clock
{
    enum class ResampleAction : std::uint8_t
    {
        Hold,
        Interpolate,
        Lock,
        Rebase,
    };

    constexpr float kMaxSourceIntervalSeconds = 0.1f;
    constexpr float kMaxTranslationJumpGameUnits = 35.0f;
    constexpr float kMaxRotationJumpDegrees = 15.0f;
    constexpr float kSourceIntervalFilterAlpha = 0.1f;

    inline float rotationDeltaDegrees(const RE::NiMatrix3& a, const RE::NiMatrix3& b) noexcept
    {
        return transform_math::rotationDeltaDegrees(a, b);
    }

    inline bool isFiniteVector(const RE::NiPoint3& value) noexcept { return vector_math::hasFiniteComponents(value); }

    struct GameClockPhaseLock
    {
        bool initialized = false;
        RE::NiPoint3 previousTranslation{};
        RE::NiPoint3 currentTranslation{};
        RE::NiMatrix3 currentRotation{};
        std::uint64_t lastSourceSequence = 0;
        float playedFraction = 1.0f;
        float filteredSourceIntervalSeconds = 0.0f;
        std::uint32_t rebaseCount = 0;
        std::uint32_t duplicateSourceCount = 0;
        std::uint32_t invalidSourceCount = 0;

        void reset() noexcept { *this = GameClockPhaseLock{}; }

        void rebaseTo(const RE::NiPoint3& translation, const RE::NiMatrix3& rotation) noexcept
        {
            previousTranslation = translation;
            currentTranslation = translation;
            currentRotation = rotation;
            playedFraction = 1.0f;
            initialized = true;
            ++rebaseCount;
        }

        void advanceSource(const RE::NiPoint3& translation, const RE::NiMatrix3& rotation, float sourceDeltaSeconds,
            std::uint64_t sourceSequence) noexcept
        {
            if (initialized && sourceSequence == lastSourceSequence) {
                ++duplicateSourceCount;
                return;
            }
            lastSourceSequence = sourceSequence;

            if (!isFiniteVector(translation)) {
                ++invalidSourceCount;
                return;
            }

            if (!initialized) {
                rebaseTo(translation, rotation);
                return;
            }

            if (!havok_physics_timing::isUsableDelta(sourceDeltaSeconds) ||
                sourceDeltaSeconds > kMaxSourceIntervalSeconds) {
                rebaseTo(translation, rotation);
                return;
            }

            const float dx = translation.x - currentTranslation.x;
            const float dy = translation.y - currentTranslation.y;
            const float dz = translation.z - currentTranslation.z;
            const float jumpSquared = dx * dx + dy * dy + dz * dz;
            const float motionScale = game_frame_timing_policy::frameMotionScale(sourceDeltaSeconds);
            const float maxJump = kMaxTranslationJumpGameUnits * motionScale;
            if (jumpSquared > maxJump * maxJump ||
                rotationDeltaDegrees(rotation, currentRotation) > kMaxRotationJumpDegrees * motionScale) {
                rebaseTo(translation, rotation);
                return;
            }

            previousTranslation = currentTranslation;
            currentTranslation = translation;
            currentRotation = rotation;
            playedFraction = 0.0f;
            filteredSourceIntervalSeconds = filteredSourceIntervalSeconds > 0.0f ? filteredSourceIntervalSeconds +
                    kSourceIntervalFilterAlpha * (sourceDeltaSeconds - filteredSourceIntervalSeconds)
                                                                                 : sourceDeltaSeconds;
        }

        RE::NiPoint3 evaluate(std::uint32_t substepIndex, std::uint32_t substepCount,
            ResampleAction& outAction) noexcept
        {
            if (!initialized) {
                outAction = ResampleAction::Hold;
                return currentTranslation;
            }

            const float count = substepCount > 0 ? static_cast<float>(substepCount) : 1.0f;
            float fraction = (static_cast<float>(substepIndex) + 1.0f) / count;
            fraction = fraction < 0.0f ? 0.0f : (fraction > 1.0f ? 1.0f : fraction);
            if (fraction <= playedFraction) {
                fraction = playedFraction;
                outAction = ResampleAction::Hold;
            } else {
                playedFraction = fraction;
                outAction = fraction >= 1.0f ? ResampleAction::Lock : ResampleAction::Interpolate;
            }
            return RE::NiPoint3{
                previousTranslation.x + (currentTranslation.x - previousTranslation.x) * fraction,
                previousTranslation.y + (currentTranslation.y - previousTranslation.y) * fraction,
                previousTranslation.z + (currentTranslation.z - previousTranslation.z) * fraction,
            };
        }
    };
}
