#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace rock::pull_motion_math
{
    inline constexpr float kDurationA = 0.715619f;
    inline constexpr float kDurationB = -0.415619f;
    inline constexpr float kDurationC = 0.656256f;
    inline constexpr float kDestinationZOffsetHavok = 0.01f;
    inline constexpr float kGravityHavok = 9.81f;
    inline constexpr float kMaximumVelocityHavok = 10.0f;
    inline constexpr float kMinimumTimeToGoSeconds = 0.1f;
    inline constexpr float kTargetVelocityTimeConstantSeconds = 0.05f;
    inline constexpr float kMaximumPlausibleTargetSpeedHavok = 15.0f;
    inline constexpr float kStallProgressHavok = 0.05f;
    inline constexpr float kStallSeconds = 0.75f;
    inline constexpr float kAutoGrabDistanceGameUnits = 18.0f;
    inline constexpr float kCatchRetryMaximumTimeSeconds = 0.65f;
    inline constexpr float kCatchWindowSeconds = 1.0f;
    inline constexpr float kCatchRadiusGameUnits = 63.0f;
    inline constexpr float kExtractionHandoffMaximumTimeSeconds = 0.65f;
    inline constexpr float kAngularDamping = 8.0f;

    template <class Vec3>
    struct PullFlightInput
    {
        Vec3 targetHavok{};
        Vec3 targetVelocityHavok{};
        Vec3 objectPointHavok{};
        float elapsedSeconds = 0.0f;
        float durationSeconds = 0.0f;
    };

    template <class Vec3>
    struct PullFlightResult
    {
        Vec3 velocityHavok{};
        float timeToGoSeconds = 0.0f;
        bool valid = false;
    };

    template <class Vec3>
    struct TargetVelocityEstimate
    {
        Vec3 lastTargetHavok{};
        Vec3 velocityHavok{};
        bool hasLastTarget = false;
    };

    struct PullProgress
    {
        float closestDistanceHavok = (std::numeric_limits<float>::max)();
        float secondsWithoutProgress = 0.0f;
    };

    inline float computePullDurationSeconds(float distanceHavok)
    {
        const float clampedDistance = std::isfinite(distanceHavok) ? (std::max)(0.0f, distanceHavok) : 0.0f;
        return (std::max)(0.001f, kDurationA + kDurationB * std::exp(-kDurationC * clampedDistance));
    }

    inline float angularVelocityKeepForDamping(float deltaTime)
    {
        if (!std::isfinite(deltaTime) || deltaTime <= 0.0f) {
            return 1.0f;
        }
        return 1.0f / (1.0f + kAngularDamping * deltaTime);
    }

    template <class Vec3>
    float vectorLength(const Vec3& value)
    {
        return std::sqrt(value.x * value.x + value.y * value.y + value.z * value.z);
    }

    template <class Vec3>
    bool isFiniteVector(const Vec3& value)
    {
        return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
    }

    template <class Vec3>
    Vec3 closestPointOnSegment(const Vec3& start, const Vec3& end, const Vec3& point)
    {
        const Vec3 segment{ end.x - start.x, end.y - start.y, end.z - start.z };
        const float lengthSquared = segment.x * segment.x + segment.y * segment.y + segment.z * segment.z;
        if (!std::isfinite(lengthSquared) || lengthSquared <= 1.0e-12f)
            return end;
        const float t =
            ((point.x - start.x) * segment.x + (point.y - start.y) * segment.y + (point.z - start.z) * segment.z) /
            lengthSquared;
        if (!std::isfinite(t))
            return end;
        const float clamped = (std::clamp)(t, 0.0f, 1.0f);
        return Vec3{ start.x + segment.x * clamped, start.y + segment.y * clamped, start.z + segment.z * clamped };
    }

    template <class Vec3>
    Vec3 clampLength(Vec3 value, float maxLength)
    {
        if (maxLength <= 0.0f) {
            return value;
        }

        const float length = vectorLength(value);
        if (length <= maxLength || length <= 0.0001f) {
            return value;
        }

        const float scale = maxLength / length;
        value.x *= scale;
        value.y *= scale;
        value.z *= scale;
        return value;
    }

    template <class Vec3>
    void updateTargetVelocity(TargetVelocityEstimate<Vec3>& estimate, const Vec3& targetHavok, float deltaSeconds)
    {
        if (!isFiniteVector(targetHavok)) {
            return;
        }
        const bool measured = std::isfinite(deltaSeconds) && deltaSeconds > 0.0f;
        if (!estimate.hasLastTarget || !measured) {
            estimate.lastTargetHavok = targetHavok;
            estimate.hasLastTarget = true;
            return;
        }
        const Vec3 raw{ (targetHavok.x - estimate.lastTargetHavok.x) / deltaSeconds,
            (targetHavok.y - estimate.lastTargetHavok.y) / deltaSeconds,
            (targetHavok.z - estimate.lastTargetHavok.z) / deltaSeconds };
        estimate.lastTargetHavok = targetHavok;
        if (!isFiniteVector(raw) || vectorLength(raw) > kMaximumPlausibleTargetSpeedHavok) {
            estimate.velocityHavok = Vec3{};
            return;
        }
        const float blend = (std::min)(1.0f, deltaSeconds / kTargetVelocityTimeConstantSeconds);
        estimate.velocityHavok.x += (raw.x - estimate.velocityHavok.x) * blend;
        estimate.velocityHavok.y += (raw.y - estimate.velocityHavok.y) * blend;
        estimate.velocityHavok.z += (raw.z - estimate.velocityHavok.z) * blend;
    }

    inline bool updatePullProgress(PullProgress& progress, float distanceHavok, float deltaSeconds)
    {
        if (!std::isfinite(distanceHavok)) {
            return false;
        }
        if (distanceHavok < progress.closestDistanceHavok - kStallProgressHavok) {
            progress.closestDistanceHavok = distanceHavok;
            progress.secondsWithoutProgress = 0.0f;
            return false;
        }
        if (std::isfinite(deltaSeconds) && deltaSeconds > 0.0f) {
            progress.secondsWithoutProgress += deltaSeconds;
        }
        return progress.secondsWithoutProgress >= kStallSeconds;
    }

    template <class Vec3>
    PullFlightResult<Vec3> computePullFlight(const PullFlightInput<Vec3>& input)
    {
        PullFlightResult<Vec3> result{};
        if (!isFiniteVector(input.targetHavok) || !isFiniteVector(input.objectPointHavok)) {
            return result;
        }
        const float elapsed = std::isfinite(input.elapsedSeconds) ? (std::max)(0.0f, input.elapsedSeconds) : 0.0f;
        const float duration = std::isfinite(input.durationSeconds) ? (std::max)(0.0f, input.durationSeconds) : 0.0f;
        const float timeToGo = (std::max)(duration - elapsed, kMinimumTimeToGoSeconds);
        const Vec3 targetVelocity = isFiniteVector(input.targetVelocityHavok) ? input.targetVelocityHavok : Vec3{};

        const Vec3 aim{ input.targetHavok.x + targetVelocity.x * timeToGo,
            input.targetHavok.y + targetVelocity.y * timeToGo,
            input.targetHavok.z + targetVelocity.z * timeToGo + kDestinationZOffsetHavok };
        Vec3 velocity{ (aim.x - input.objectPointHavok.x) / timeToGo, (aim.y - input.objectPointHavok.y) / timeToGo,
            0.5f * kGravityHavok * timeToGo + (aim.z - input.objectPointHavok.z) / timeToGo };
        if (!isFiniteVector(velocity)) {
            return result;
        }
        result.velocityHavok = clampLength(velocity, kMaximumVelocityHavok);
        result.timeToGoSeconds = timeToGo;
        result.valid = true;
        return result;
    }
}
