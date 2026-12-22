#pragma once

#include <array>
#include <cmath>

#include "RE/NetImmerse/NiPoint.h"
#include "RE/NetImmerse/NiTransform.h"
#include "physics-interaction/TransformMath.h"
#include "physics-interaction/VectorMath.h"

namespace rock::controller_model_policy
{
    // OpenVR device axes (x right, y up, z back) -> wand-node axes (x right, y forward, z up).
    [[nodiscard]] inline RE::NiPoint3 deviceToWandAxes(const float x, const float y, const float z) noexcept
    {
        return { x, -z, y };
    }

    inline constexpr float kMinimumMeasuredTrackingMetres = 0.05f;

    [[nodiscard]] inline float trackingScale(const std::array<RE::NiPoint3, 3>& gameNodes,
        const std::array<RE::NiPoint3, 3>& rawMetres) noexcept
    {
        float game = 0.0f, raw = 0.0f;
        for (std::size_t a = 0; a < 3; ++a)
            for (std::size_t b = a + 1; b < 3; ++b) {
                game += vector_math::distance(gameNodes[a], gameNodes[b]);
                raw += vector_math::distance(rawMetres[a], rawMetres[b]);
            }
        const float scale = game / raw;
        return raw >= kMinimumMeasuredTrackingMetres && std::isfinite(scale) && scale > 0.0f ? scale : 0.0f;
    }

    [[nodiscard]] inline std::array<float, 16> instanceMatrix(const RE::NiTransform& wandWorld, const float scale) noexcept
    {
        std::array<float, 16> matrix{};
        for (int axis = 0; axis < 3; ++axis) {
            RE::NiPoint3 unit{};
            (&unit.x)[axis] = 1.0f;
            auto world = transform_math::rotateLocalVectorToWorld(wandWorld.rotate, unit);
            const float length = vector_math::length(world);
            world = length > 0.0f ? world * (scale / length) : RE::NiPoint3{};
            matrix[axis * 4 + 0] = world.x;
            matrix[axis * 4 + 1] = world.y;
            matrix[axis * 4 + 2] = world.z;
        }
        matrix[12] = wandWorld.translate.x;
        matrix[13] = wandWorld.translate.y;
        matrix[14] = wandWorld.translate.z;
        matrix[15] = 1.0f;
        return matrix;
    }

    [[nodiscard]] inline RE::NiPoint3 applyInstance(const std::array<float, 16>& matrix, const RE::NiPoint3& p) noexcept
    {
        return { p.x * matrix[0] + p.y * matrix[4] + p.z * matrix[8] + matrix[12],
            p.x * matrix[1] + p.y * matrix[5] + p.z * matrix[9] + matrix[13],
            p.x * matrix[2] + p.y * matrix[6] + p.z * matrix[10] + matrix[14] };
    }
}
