#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rock::havok_physics_timing
{
    enum class PhysicsStepPhase : std::uint8_t
    {
        WholePreStep,
        SubstepPreCollide,
        BetweenCollideAndSolve,
        SubstepPostSolve,
    };

    struct PhysicsTimingSample
    {
        float rawDeltaSeconds = 0.0f;
        float substepDeltaSeconds = 0.0f;
        float remainderDeltaSeconds = 0.0f;
        float accumulatedDeltaSeconds = 0.0f;
        float simulatedDeltaSeconds = 0.0f;
        float substepProgress = 0.0f;
        float timeMultiplier = 0.0f;
        std::uint32_t substepCount = 1;
        std::uint32_t substepIndex = 0;
        PhysicsStepPhase phase = PhysicsStepPhase::WholePreStep;
        std::uint64_t stepSequence = 0;
        std::uint64_t solveSequence = 0;
        double elapsedSimulatedSeconds = 0.0;
        bool valid = false;
        bool usedFallback = true;
    };

    [[nodiscard]] inline bool shouldAccumulateSimulatedTime(const PhysicsTimingSample& sample)
    {
        return sample.valid && !sample.usedFallback;
    }

    inline bool isUsableDelta(float value) { return std::isfinite(value) && value > 0.000001f && value <= 0.25f; }

    inline PhysicsTimingSample makeTimingSample(float rawDeltaSeconds, float substepDeltaSeconds,
        float remainderDeltaSeconds, float accumulatedDeltaSeconds, std::uint32_t substepCount,
        float timeMultiplier = 1.0f)
    {
        PhysicsTimingSample sample{};
        sample.timeMultiplier = timeMultiplier;
        sample.rawDeltaSeconds = isUsableDelta(rawDeltaSeconds) ? rawDeltaSeconds : 0.0f;
        sample.substepDeltaSeconds = isUsableDelta(substepDeltaSeconds) ? substepDeltaSeconds : sample.rawDeltaSeconds;
        sample.remainderDeltaSeconds = std::isfinite(remainderDeltaSeconds) ? remainderDeltaSeconds : 0.0f;
        sample.accumulatedDeltaSeconds =
            isUsableDelta(accumulatedDeltaSeconds) ? accumulatedDeltaSeconds : sample.rawDeltaSeconds;
        sample.substepCount = (std::min)(substepCount, 6u);
        if (sample.substepCount == 0) {
            sample.substepCount = 1;
        }

        const float simulated = sample.substepDeltaSeconds * static_cast<float>(sample.substepCount);
        sample.simulatedDeltaSeconds = isUsableDelta(simulated) ? simulated : sample.rawDeltaSeconds;
        sample.valid = isUsableDelta(sample.simulatedDeltaSeconds);
        sample.usedFallback =
            !isUsableDelta(rawDeltaSeconds) || !isUsableDelta(substepDeltaSeconds) || substepCount == 0;
        return sample;
    }

    inline PhysicsTimingSample makeSubstepTimingSample(const PhysicsTimingSample& wholeStep, float substepProgress,
        float substepDeltaSeconds, std::uint32_t substepIndex)
    {
        PhysicsTimingSample sample = wholeStep;
        sample.phase = PhysicsStepPhase::SubstepPreCollide;
        sample.substepProgress = std::isfinite(substepProgress) ? std::clamp(substepProgress, 0.0f, 1.0f) : 0.0f;
        sample.substepDeltaSeconds =
            isUsableDelta(substepDeltaSeconds) ? substepDeltaSeconds : wholeStep.substepDeltaSeconds;
        sample.substepIndex = substepIndex;
        sample.usedFallback = sample.usedFallback || !isUsableDelta(substepDeltaSeconds);
        sample.valid = isUsableDelta(sample.substepDeltaSeconds);
        return sample;
    }

    inline PhysicsTimingSample makeSubstepPhaseTimingSample(const PhysicsTimingSample& substep, PhysicsStepPhase phase)
    {
        PhysicsTimingSample sample = substep;
        sample.phase = phase;
        sample.valid = isUsableDelta(sample.substepDeltaSeconds);
        return sample;
    }

    PhysicsTimingSample sampleCurrentTiming();
    bool initializeTimeMultiplierSampling();
    void captureTimeMultiplier();

    [[nodiscard]] inline bool tryGetDriveDeltaSeconds(const PhysicsTimingSample& timing, float& outDeltaSeconds)
    {
        outDeltaSeconds = 0.0f;
        if (timing.usedFallback) {
            return false;
        }
        if ((timing.phase == PhysicsStepPhase::SubstepPreCollide ||
                timing.phase == PhysicsStepPhase::BetweenCollideAndSolve ||
                timing.phase == PhysicsStepPhase::SubstepPostSolve) &&
            isUsableDelta(timing.substepDeltaSeconds)) {
            outDeltaSeconds = timing.substepDeltaSeconds;
            return true;
        }
        if (timing.valid && isUsableDelta(timing.rawDeltaSeconds)) {
            outDeltaSeconds = timing.rawDeltaSeconds;
            return true;
        }
        return false;
    }
}
