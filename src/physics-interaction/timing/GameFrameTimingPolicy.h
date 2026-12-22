#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rock::game_frame_timing_policy
{
    inline constexpr float kMaxOrdinaryDeltaSeconds = 0.1f;

    inline constexpr float kMotionLimitReferenceFrameSeconds = 1.0f / 90.0f;

    [[nodiscard]] inline float frameMotionScale(float frameSeconds) noexcept
    {
        if (!std::isfinite(frameSeconds) || frameSeconds <= kMotionLimitReferenceFrameSeconds) {
            return 1.0f;
        }
        return (std::min)(frameSeconds, kMaxOrdinaryDeltaSeconds) / kMotionLimitReferenceFrameSeconds;
    }

    struct GameFrameTiming
    {
        std::uint64_t sequence = 0;
        float rawDeltaSeconds = 0.0f;
        float deltaSeconds = 0.0f;
        double elapsedGameSeconds = 0.0;
        bool valid = false;
        bool discontinuity = false;
        bool menuPaused = false;
    };

    struct GameFrameClockState
    {
        std::uint64_t sequence = 0;
        double elapsedGameSeconds = 0.0;
        bool hasReference = false;
        std::uint64_t discontinuityCount = 0;
        std::uint64_t invalidSampleCount = 0;
    };

    struct GameFrameSampleInput
    {
        float rawDeltaSeconds = 0.0f;
        bool menuPaused = false;
    };

    [[nodiscard]] inline GameFrameTiming advanceGameFrameClock(GameFrameClockState& state,
        const GameFrameSampleInput& input)
    {
        GameFrameTiming timing{};
        timing.sequence = ++state.sequence;
        timing.menuPaused = input.menuPaused;

        if (!state.hasReference) {
            state.hasReference = true;
            timing.valid = false;
            timing.discontinuity = true;
            ++state.discontinuityCount;
            ++state.invalidSampleCount;
            timing.elapsedGameSeconds = state.elapsedGameSeconds;
            return timing;
        }

        timing.rawDeltaSeconds = input.rawDeltaSeconds;
        if (!std::isfinite(input.rawDeltaSeconds) || input.rawDeltaSeconds <= 0.0f) {
            timing.deltaSeconds = 0.0f;
            timing.valid = false;
            timing.discontinuity = true;
            ++state.discontinuityCount;
            ++state.invalidSampleCount;
        } else if (input.rawDeltaSeconds > kMaxOrdinaryDeltaSeconds) {
            timing.deltaSeconds = kMaxOrdinaryDeltaSeconds;
            timing.valid = true;
            timing.discontinuity = true;
            ++state.discontinuityCount;
        } else {
            timing.deltaSeconds = input.rawDeltaSeconds;
            timing.valid = true;
            timing.discontinuity = false;
        }

        if (timing.valid && !timing.menuPaused) {
            state.elapsedGameSeconds += timing.deltaSeconds;
        }
        timing.elapsedGameSeconds = state.elapsedGameSeconds;
        return timing;
    }

    inline void resetGameFrameClock(GameFrameClockState& state)
    {
        state.hasReference = false;
    }
}
