#pragma once

#include <ROCK/TransformMath.h>

#include <algorithm>
#include <cmath>

namespace rock::transform_math
{
    // Scope-hidden nodes use scale 1e-5 (between these thresholds): non-collapsed but non-invertible.
    inline constexpr float kInvertibleScaleMagnitude = 0.0001f;
    inline constexpr float kCollapsedScaleMagnitude = 0.000001f;

    template <class Matrix>
    [[nodiscard]] inline bool isFiniteRotation(const Matrix& rotation) noexcept
    {
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                if (!std::isfinite(rotation.entry[row][column])) {
                    return false;
                }
            }
        }
        return true;
    }

    template <class Transform>
    [[nodiscard]] inline bool isFiniteTransform(const Transform& transform) noexcept
    {
        return isFiniteRotation(transform.rotate) && std::isfinite(transform.translate.x) &&
            std::isfinite(transform.translate.y) && std::isfinite(transform.translate.z) &&
            std::isfinite(transform.scale);
    }

    template <class Transform>
    [[nodiscard]] inline bool isInvertibleTransform(const Transform& transform) noexcept
    {
        return isFiniteTransform(transform) && std::abs(transform.scale) > kInvertibleScaleMagnitude;
    }

    template <class Transform>
    [[nodiscard]] inline bool isNonCollapsedTransform(const Transform& transform) noexcept
    {
        return isFiniteTransform(transform) && std::abs(transform.scale) > kCollapsedScaleMagnitude;
    }

    inline constexpr float kRadiansToDegrees = 57.29577951308232f;

    template <class Matrix>
    [[nodiscard]] inline float rotationDeltaDegrees(const Matrix& first, const Matrix& second) noexcept
    {
        float trace = 0.0f;
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                trace += first.entry[row][column] * second.entry[row][column];
            }
        }
        const float cosine = std::clamp((trace - 1.0f) * 0.5f, -1.0f, 1.0f);
        return std::acos(cosine) * kRadiansToDegrees;
    }

    template <class Matrix>
    [[nodiscard]] inline float rotationDeltaDegreesPrecise(const Matrix& first, const Matrix& second) noexcept
    {
        float relative[3][3]{};
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                float sum = 0.0f;
                for (int k = 0; k < 3; ++k) {
                    sum += first.entry[k][row] * second.entry[k][column];
                }
                relative[row][column] = sum;
            }
        }
        const float trace = relative[0][0] + relative[1][1] + relative[2][2];
        const float skewX = relative[2][1] - relative[1][2];
        const float skewY = relative[0][2] - relative[2][0];
        const float skewZ = relative[1][0] - relative[0][1];
        const float sine = 0.5f * std::sqrt(skewX * skewX + skewY * skewY + skewZ * skewZ);
        const float cosine = 0.5f * (trace - 1.0f);
        return std::atan2(sine, cosine) * kRadiansToDegrees;
    }
}
