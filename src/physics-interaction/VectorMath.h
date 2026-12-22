#pragma once

#include <cmath>

namespace rock::vector_math
{
    template <class Vector>
    [[nodiscard]] constexpr auto dot(const Vector& lhs, const Vector& rhs) noexcept
    {
        return lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z;
    }

    template <class Vector>
    [[nodiscard]] constexpr Vector cross(const Vector& lhs, const Vector& rhs) noexcept
    {
        Vector result{};
        result.x = lhs.y * rhs.z - lhs.z * rhs.y;
        result.y = lhs.z * rhs.x - lhs.x * rhs.z;
        result.z = lhs.x * rhs.y - lhs.y * rhs.x;
        return result;
    }

    template <class Vector>
    [[nodiscard]] constexpr auto lengthSquared(const Vector& value) noexcept
    {
        return dot(value, value);
    }

    template <class Vector>
    [[nodiscard]] inline auto length(const Vector& value) noexcept
    {
        // Qualified to block ADL picking up a caller namespace's lengthSquared.
        return std::sqrt(vector_math::lengthSquared(value));
    }

    template <class Vector>
    [[nodiscard]] inline auto distance(const Vector& lhs, const Vector& rhs) noexcept
    {
        const auto x = lhs.x - rhs.x;
        const auto y = lhs.y - rhs.y;
        const auto z = lhs.z - rhs.z;
        return std::sqrt(x * x + y * y + z * z);
    }

    template <class Vector>
    [[nodiscard]] constexpr bool hasFiniteComponents(const Vector& value) noexcept
    {
        return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
    }
}
