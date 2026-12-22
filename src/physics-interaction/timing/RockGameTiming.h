#pragma once

#include "physics-interaction/timing/GameFrameTimingPolicy.h"

namespace rock::game_timing
{
    using game_frame_timing_policy::GameFrameTiming;

    const GameFrameTiming& beginGameFrame(bool menuPaused);

    [[nodiscard]] const GameFrameTiming& currentFrameTiming();

    void resetForNewSession();

    struct GameTimingTelemetry
    {
        std::uint64_t sequence = 0;
        float rawDeltaSeconds = 0.0f;
        float deltaSeconds = 0.0f;
        double elapsedGameSeconds = 0.0;
        std::uint64_t discontinuityCount = 0;
        std::uint64_t invalidSampleCount = 0;
        bool valid = false;
        bool menuPaused = false;
    };

    [[nodiscard]] GameTimingTelemetry telemetry();
}
