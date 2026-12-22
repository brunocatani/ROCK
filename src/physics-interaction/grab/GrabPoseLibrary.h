#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace rock::grab_pose_library
{
    inline constexpr std::size_t kProfileBins = 8;
    inline constexpr std::size_t kFeatureCount = 5 + 2 * kProfileBins;
    inline constexpr std::size_t kSurfaceSamples = 400;
    inline constexpr double kPalmFootprintGameUnits = 3.0;
    inline constexpr double kMaxRestShiftGameUnits = 6.0;
    inline constexpr double kEdgeMargin = 1e-4;

    struct Exemplar
    {
        std::string_view name;
        std::string_view plugin;
        std::uint32_t localFormId;
        float features[kFeatureCount];
        float canonToPalm[9];
        float palmNorm[3];
        float clearance;
        bool hasClearance;
        float fingerValues[5];
    };

    [[nodiscard]] std::span<const Exemplar> exemplars(bool left) noexcept;

    using Vec3 = std::array<double, 3>;

    struct Shape
    {
        bool valid = false;
        Vec3 center{};
        std::array<Vec3, 3> axes{};
        Vec3 dims{};
        std::array<double, kFeatureCount> features{};
    };

    struct Pose
    {
        // Row-major: palm = rotate * object + translate.
        std::array<double, 9> rotate{ 1, 0, 0, 0, 1, 0, 0, 0, 1 };
        Vec3 translate{};
    };

    struct Candidate
    {
        const Exemplar* exemplar = nullptr;
        std::uint32_t rank = 0;
        std::uint32_t heading = 0;
        double signatureDistance = 0.0;
        Pose pose{};
    };

    namespace detail
    {
        inline Vec3 sub(const Vec3& a, const Vec3& b) { return { a[0] - b[0], a[1] - b[1], a[2] - b[2] }; }
        inline Vec3 add(const Vec3& a, const Vec3& b) { return { a[0] + b[0], a[1] + b[1], a[2] + b[2] }; }
        inline Vec3 scale(const Vec3& a, double s) { return { a[0] * s, a[1] * s, a[2] * s }; }
        inline double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
        inline Vec3 cross(const Vec3& a, const Vec3& b)
        {
            return { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
        }
        inline double length(const Vec3& a) { return std::sqrt(dot(a, a)); }

        template <class Point>
        Vec3 scaled(const Point& p, double s)
        {
            return { static_cast<double>(p.x) * s, static_cast<double>(p.y) * s, static_cast<double>(p.z) * s };
        }

        inline double upperMedian(std::vector<double>& values)
        {
            const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
            std::nth_element(values.begin(), middle, values.end());
            return *middle;
        }

        inline void radialProfile(const std::vector<Vec3>& rel, const Vec3& axis, double length, double* out)
        {
            std::array<std::vector<double>, kProfileBins> bands;
            for (const auto& point : rel) {
                const double t = dot(point, axis);
                const double radial = detail::length(sub(point, scale(axis, t)));
                for (std::size_t bin = 0; bin < kProfileBins; ++bin) {
                    const double lo = -length / 2 + length * static_cast<double>(bin) / kProfileBins;
                    const double hi = -length / 2 + length * static_cast<double>(bin + 1) / kProfileBins;
                    if (t >= lo - kEdgeMargin * length && t <= hi + kEdgeMargin * length) {
                        bands[bin].push_back(radial);
                    }
                }
            }
            double largest = 0.0;
            for (std::size_t bin = 0; bin < kProfileBins; ++bin) {
                out[bin] = 0.0;
                auto& band = bands[bin];
                if (!band.empty()) {
                    const std::size_t index = (std::min)(band.size() - 1, static_cast<std::size_t>(0.9 * band.size()));
                    std::nth_element(band.begin(), band.begin() + static_cast<std::ptrdiff_t>(index), band.end());
                    out[bin] = band[index];
                }
                largest = (std::max)(largest, out[bin]);
            }
            largest = (std::max)(largest, 1e-6);
            for (std::size_t bin = 0; bin < kProfileBins; ++bin) {
                out[bin] /= largest;
            }
        }

        inline Vec3 applyRotation(const std::array<double, 9>& m, const Vec3& v)
        {
            return { m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
                m[6] * v[0] + m[7] * v[1] + m[8] * v[2] };
        }
    }

    template <class Triangles>
    Shape describeShape(const Triangles& triangles, double scale)
    {
        using namespace detail;
        Shape shape{};
        const std::size_t count = std::size(triangles);
        if (count < 4 || !std::isfinite(scale) || scale <= 0.0) {
            return shape;
        }

        std::vector<Vec3> verts;
        verts.reserve(count * 3);
        double weightSum = 0.0, meanX = 0.0, meanY = 0.0;
        std::vector<std::array<double, 3>> centroids;
        centroids.reserve(count);
        for (const auto& triangle : triangles) {
            const Vec3 a = scaled(triangle.v0, scale), b = scaled(triangle.v1, scale), c = scaled(triangle.v2, scale);
            if (!std::isfinite(a[0] + a[1] + a[2] + b[0] + b[1] + b[2] + c[0] + c[1] + c[2])) {
                return shape;
            }
            verts.push_back(a);
            verts.push_back(b);
            verts.push_back(c);
            const double area = length(cross(sub(b, a), sub(c, a))) / 2 + 1e-9;
            const double x = (a[0] + b[0] + c[0]) / 3, y = (a[1] + b[1] + c[1]) / 3;
            centroids.push_back({ x, y, area });
            weightSum += area;
            meanX += area * x;
            meanY += area * y;
        }
        meanX /= weightSum;
        meanY /= weightSum;
        double sxx = 0.0, sxy = 0.0, syy = 0.0;
        for (const auto& centroid : centroids) {
            const double dx = centroid[0] - meanX, dy = centroid[1] - meanY, w = centroid[2] / weightSum;
            sxx += w * dx * dx;
            sxy += w * dx * dy;
            syy += w * dy * dy;
        }
        const double angle = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
        Vec3 e1{ std::cos(angle), std::sin(angle), 0.0 };
        const Vec3 e3{ 0.0, 0.0, 1.0 };
        Vec3 e2 = cross(e3, e1);

        Vec3 lo{ 1e300, 1e300, 1e300 }, hi{ -1e300, -1e300, -1e300 };
        for (const auto& v : verts) {
            const Vec3 p{ dot(v, e1), dot(v, e2), v[2] };
            for (int i = 0; i < 3; ++i) {
                lo[i] = (std::min)(lo[i], p[i]);
                hi[i] = (std::max)(hi[i], p[i]);
            }
        }
        shape.center = add(add(detail::scale(e1, (lo[0] + hi[0]) / 2), detail::scale(e2, (lo[1] + hi[1]) / 2)),
            detail::scale(e3, (lo[2] + hi[2]) / 2));
        for (int i = 0; i < 3; ++i) {
            shape.dims[i] = (std::max)(hi[i] - lo[i], 1e-3);
        }

        std::vector<Vec3> rel;
        rel.reserve(verts.size());
        std::vector<double> upper, lower;
        for (const auto& v : verts) {
            const Vec3 r = sub(v, shape.center);
            rel.push_back(r);
            const double t = dot(r, e1);
            const double spread = std::abs(dot(r, e2)) + std::abs(r[2]);
            if (t > kEdgeMargin * shape.dims[0]) {
                upper.push_back(spread);
            } else if (t < -kEdgeMargin * shape.dims[0]) {
                lower.push_back(spread);
            }
        }
        if (!upper.empty() && !lower.empty() && upperMedian(upper) > upperMedian(lower)) {
            e1 = detail::scale(e1, -1.0);
            e2 = detail::scale(e2, -1.0);
        }
        shape.axes = { e1, e2, e3 };

        for (int i = 0; i < 3; ++i) {
            shape.features[i] = std::log(shape.dims[i]);
        }
        shape.features[3] = 2.0 * shape.dims[1] / shape.dims[0];
        shape.features[4] = 2.0 * shape.dims[2] / (std::max)(shape.dims[0], shape.dims[1]);
        radialProfile(rel, e1, shape.dims[0], shape.features.data() + 5);
        radialProfile(rel, e3, shape.dims[2], shape.features.data() + 5 + kProfileBins);
        for (std::size_t i = 5; i < kFeatureCount; ++i) {
            shape.features[i] *= 0.6;
        }
        shape.valid = true;
        return shape;
    }

    template <class Triangles>
    std::vector<Vec3> sampleSurface(const Triangles& triangles, double scale, std::size_t count = kSurfaceSamples)
    {
        using namespace detail;
        std::vector<Vec3> out;
        double total = 0.0;
        for (const auto& triangle : triangles) {
            const Vec3 a = scaled(triangle.v0, scale);
            total += length(cross(sub(scaled(triangle.v1, scale), a), sub(scaled(triangle.v2, scale), a))) / 2;
        }
        if (!(total > 0.0) || !std::isfinite(total) || count == 0) {
            return out;
        }
        out.reserve(count);
        const double step = total / static_cast<double>(count);
        double accumulated = 0.0, nextAt = step / 2;
        for (const auto& triangle : triangles) {
            const Vec3 a = scaled(triangle.v0, scale), b = scaled(triangle.v1, scale), c = scaled(triangle.v2, scale);
            accumulated += length(cross(sub(b, a), sub(c, a))) / 2;
            while (nextAt <= accumulated && out.size() < count) {
                const double n = static_cast<double>(out.size() + 1);
                double u = std::fmod(0.5 + 0.7548776662466927 * n, 1.0);
                double v = std::fmod(0.5 + 0.5698402909980532 * n, 1.0);
                if (u + v > 1.0) {
                    u = 1.0 - u;
                    v = 1.0 - v;
                }
                out.push_back(add(a, add(detail::scale(sub(b, a), u), detail::scale(sub(c, a), v))));
                nextAt += step;
            }
        }
        return out;
    }

    inline Pose transfer(const Exemplar& exemplar, const Shape& shape, std::span<const Vec3> samples,
        std::uint32_t heading)
    {
        using namespace detail;
        const int turn = static_cast<int>(heading % 4);
        const double c = std::array<double, 4>{ 1, 0, -1, 0 }[turn], s = std::array<double, 4>{ 0, 1, 0, -1 }[turn];
        const std::array<Vec3, 3> turned{
            add(scale(shape.axes[0], c), scale(shape.axes[1], s)),
            add(scale(shape.axes[0], -s), scale(shape.axes[1], c)),
            shape.axes[2],
        };
        const Vec3 dims = turn % 2 ? Vec3{ shape.dims[1], shape.dims[0], shape.dims[2] } : shape.dims;

        Pose pose{};
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                double value = 0.0;
                for (int k = 0; k < 3; ++k) {
                    value += static_cast<double>(exemplar.canonToPalm[row * 3 + k]) * turned[k][column];
                }
                pose.rotate[row * 3 + column] = value;
            }
        }
        Vec3 palmObject = shape.center;
        for (int k = 0; k < 3; ++k) {
            palmObject = add(palmObject, scale(turned[k], static_cast<double>(exemplar.palmNorm[k]) * dims[k]));
        }
        pose.translate = scale(applyRotation(pose.rotate, palmObject), -1.0);

        if (exemplar.hasClearance) {
            bool found = false;
            double nearest = 0.0;
            for (const auto& sample : samples) {
                const Vec3 p = add(applyRotation(pose.rotate, sample), pose.translate);
                if (std::hypot(p[0], p[2]) < kPalmFootprintGameUnits && (!found || -p[1] < nearest)) {
                    nearest = -p[1];
                    found = true;
                }
            }
            if (found) {
                pose.translate[1] += std::clamp(nearest - static_cast<double>(exemplar.clearance),
                    -kMaxRestShiftGameUnits, kMaxRestShiftGameUnits);
            }
        }
        return pose;
    }

    inline std::vector<Candidate> candidates(const Shape& shape, std::span<const Vec3> samples, bool left,
        std::size_t nearestCount = 8)
    {
        std::vector<Candidate> out;
        if (!shape.valid) {
            return out;
        }
        const auto table = exemplars(left);
        std::vector<std::pair<double, std::uint32_t>> order;
        order.reserve(table.size());
        for (std::uint32_t i = 0; i < table.size(); ++i) {
            double sum = 0.0;
            for (std::size_t f = 0; f < kFeatureCount; ++f) {
                const double d = static_cast<double>(table[i].features[f]) - shape.features[f];
                sum += d * d;
            }
            order.emplace_back(std::sqrt(sum), i);
        }
        const std::size_t keep = (std::min)(nearestCount, order.size());
        std::partial_sort(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(keep), order.end());
        for (std::size_t rank = 0; rank < keep; ++rank) {
            const auto& exemplar = table[order[rank].second];
            for (std::uint32_t heading = 0; heading < 4; ++heading) {
                out.push_back(Candidate{ &exemplar, static_cast<std::uint32_t>(rank), heading, order[rank].first,
                    transfer(exemplar, shape, samples, heading) });
            }
        }
        return out;
    }
}
