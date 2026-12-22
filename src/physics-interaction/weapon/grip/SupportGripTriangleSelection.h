#pragma once

#include "physics-interaction/TransformMath.h"
#include "physics-interaction/VectorMath.h"
#include "physics-interaction/grab/MeshGrab.h"
#include "physics-interaction/weapon/collision/WeaponTriangleIndex.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <utility>
#include <vector>

namespace rock::support_grip_triangle_selection
{
    inline constexpr std::size_t kLaneCount = 5;
    inline constexpr std::size_t kLaneReferenceCapacity = 10;
    inline constexpr std::size_t kGlobalRankingIndex = kLaneCount;

    struct RankedTriangle
    {
        float distanceSquared = 0.0f;
        std::uint64_t deterministicOrdinal = 0;
        TriangleData weaponLocalTriangle{};
    };

    inline bool rankedTriangleLess(const RankedTriangle& lhs, const RankedTriangle& rhs)
    {
        if (lhs.distanceSquared == rhs.distanceSquared) {
            return lhs.deterministicOrdinal < rhs.deterministicOrdinal;
        }
        return lhs.distanceSquared < rhs.distanceSquared;
    }

    using Rankings = std::array<std::vector<RankedTriangle>, kLaneCount + 1>;

    struct References
    {
        RE::NiPoint3 seatPoint{};
        std::array<std::array<RE::NiPoint3, kLaneReferenceCapacity>, kLaneCount> lanePoints{};
        std::array<std::size_t, kLaneCount> laneCounts{};
    };

    struct Part
    {
        std::span<const TriangleData> sourceTriangles{};
        const WeaponTriangleIndex* index{ nullptr };
        RE::NiTransform sourceToWeapon{};
        std::uint64_t firstOrdinal{ 0 };
    };

    struct Stats
    {
        std::uint64_t trianglesMeasured = 0;
        std::uint64_t exactDistances = 0;
        std::uint64_t nodesVisited = 0;
    };

    namespace detail
    {
        inline float boxDistanceSquared(const RE::NiPoint3& p, const RE::NiPoint3& minimum, const RE::NiPoint3& maximum)
        {
            const float x = p.x - std::clamp(p.x, minimum.x, maximum.x);
            const float y = p.y - std::clamp(p.y, minimum.y, maximum.y);
            const float z = p.z - std::clamp(p.z, minimum.z, maximum.z);
            return x * x + y * y + z * z;
        }

        inline void padBox(RE::NiPoint3& minimum, RE::NiPoint3& maximum, float magnitude)
        {
            const float padding = 0.001f + magnitude * 0.00001f;
            minimum = { minimum.x - padding, minimum.y - padding, minimum.z - padding };
            maximum = { maximum.x + padding, maximum.y + padding, maximum.z + padding };
        }

        inline bool weaponFrameBox(const RE::NiTransform& sourceToWeapon, const RE::NiPoint3& minimum,
            const RE::NiPoint3& maximum, RE::NiPoint3& outMinimum, RE::NiPoint3& outMaximum)
        {
            outMinimum = { (std::numeric_limits<float>::max)(), (std::numeric_limits<float>::max)(),
                (std::numeric_limits<float>::max)() };
            outMaximum = { -(std::numeric_limits<float>::max)(), -(std::numeric_limits<float>::max)(),
                -(std::numeric_limits<float>::max)() };
            float magnitude = 0.0f;
            for (int corner = 0; corner < 8; ++corner) {
                const RE::NiPoint3 local{ (corner & 1) ? maximum.x : minimum.x, (corner & 2) ? maximum.y : minimum.y,
                    (corner & 4) ? maximum.z : minimum.z };
                const RE::NiPoint3 p = transform_math::localPointToWorld(sourceToWeapon, local);
                if (!vector_math::hasFiniteComponents(p)) {
                    return false;
                }
                outMinimum = { (std::min)(outMinimum.x, p.x), (std::min)(outMinimum.y, p.y),
                    (std::min)(outMinimum.z, p.z) };
                outMaximum = { (std::max)(outMaximum.x, p.x), (std::max)(outMaximum.y, p.y),
                    (std::max)(outMaximum.z, p.z) };
                magnitude = (std::max)({ magnitude, std::abs(p.x), std::abs(p.y), std::abs(p.z) });
            }
            padBox(outMinimum, outMaximum, magnitude);
            return true;
        }

        inline void triangleBox(const TriangleData& triangle, RE::NiPoint3& outMinimum, RE::NiPoint3& outMaximum)
        {
            outMinimum = triangle.v0;
            outMaximum = triangle.v0;
            float magnitude = (std::max)({ std::abs(triangle.v0.x), std::abs(triangle.v0.y), std::abs(triangle.v0.z) });
            for (const auto& p : { triangle.v1, triangle.v2 }) {
                outMinimum = { (std::min)(outMinimum.x, p.x), (std::min)(outMinimum.y, p.y),
                    (std::min)(outMinimum.z, p.z) };
                outMaximum = { (std::max)(outMaximum.x, p.x), (std::max)(outMaximum.y, p.y),
                    (std::max)(outMaximum.z, p.z) };
                magnitude = (std::max)({ magnitude, std::abs(p.x), std::abs(p.y), std::abs(p.z) });
            }
            padBox(outMinimum, outMaximum, magnitude);
        }

        inline float nearestReferenceBoxDistanceSquared(const References& references, const RE::NiPoint3& minimum,
            const RE::NiPoint3& maximum)
        {
            float bound = boxDistanceSquared(references.seatPoint, minimum, maximum);
            for (std::size_t lane = 0; lane < kLaneCount; ++lane) {
                for (std::size_t referenceIndex = 0; referenceIndex < references.laneCounts[lane]; ++referenceIndex) {
                    bound = (std::min)(bound,
                        boxDistanceSquared(references.lanePoints[lane][referenceIndex], minimum, maximum));
                }
            }
            return bound;
        }

        inline void retainNearest(std::vector<RankedTriangle>& ranking, std::size_t limit,
            const RankedTriangle& candidate)
        {
            if (ranking.size() < limit) {
                ranking.push_back(candidate);
                std::push_heap(ranking.begin(), ranking.end(), rankedTriangleLess);
                return;
            }
            if (rankedTriangleLess(candidate, ranking.front())) {
                std::pop_heap(ranking.begin(), ranking.end(), rankedTriangleLess);
                ranking.back() = candidate;
                std::push_heap(ranking.begin(), ranking.end(), rankedTriangleLess);
            }
        }
    }

    inline void rankParts(std::span<const Part> parts, const References& references, std::size_t laneLimit,
        std::size_t globalLimit, Rankings& rankings, Stats* stats = nullptr)
    {
        const auto finiteTriangle = [](const TriangleData& triangle) {
            return vector_math::hasFiniteComponents(triangle.v0) && vector_math::hasFiniteComponents(triangle.v1) &&
                vector_math::hasFiniteComponents(triangle.v2);
        };
        const auto toWeaponFrame = [](const TriangleData& sourceTriangle, const RE::NiTransform& sourceToWeapon) {
            return TriangleData{
                transform_math::localPointToWorld(sourceToWeapon, sourceTriangle.v0),
                transform_math::localPointToWorld(sourceToWeapon, sourceTriangle.v1),
                transform_math::localPointToWorld(sourceToWeapon, sourceTriangle.v2),
            };
        };
        const auto measure = [&](std::uint64_t ordinal, const TriangleData& weaponLocalTriangle,
                                 const RE::NiPoint3* boxMinimum, const RE::NiPoint3* boxMaximum) {
            if (stats)
                ++stats->trianglesMeasured;
            const auto& global = rankings[kGlobalRankingIndex];
            const bool globalFull = !global.empty() && global.size() >= globalLimit;
            float globalMinimumDistanceSquared = (std::numeric_limits<float>::infinity)();
            (void)closestPointOnTriangleToPoint(references.seatPoint, weaponLocalTriangle,
                globalMinimumDistanceSquared);
            if (stats)
                ++stats->exactDistances;
            for (std::size_t lane = 0; lane < kLaneCount; ++lane) {
                const auto& ranking = rankings[lane];
                const bool bounded =
                    boxMinimum && boxMaximum && globalFull && !ranking.empty() && ranking.size() >= laneLimit;
                const float skipAbove =
                    bounded ? (std::max)(ranking.front().distanceSquared, global.front().distanceSquared) : 0.0f;
                float laneMinimumDistanceSquared = (std::numeric_limits<float>::infinity)();
                const std::size_t referenceCount = references.laneCounts[lane];
                const auto measureReference = [&](std::size_t referenceIndex) {
                    if (stats)
                        ++stats->exactDistances;
                    float distanceSquared = 0.0f;
                    (void)closestPointOnTriangleToPoint(references.lanePoints[lane][referenceIndex],
                        weaponLocalTriangle, distanceSquared);
                    if (std::isfinite(distanceSquared)) {
                        laneMinimumDistanceSquared = (std::min)(laneMinimumDistanceSquared, distanceSquared);
                    }
                };
                if (boxMinimum && boxMaximum) {
                    std::array<float, kLaneReferenceCapacity> boxDistances{};
                    std::size_t nearestBox = 0;
                    for (std::size_t referenceIndex = 0; referenceIndex < referenceCount; ++referenceIndex) {
                        boxDistances[referenceIndex] = detail::boxDistanceSquared(
                            references.lanePoints[lane][referenceIndex], *boxMinimum, *boxMaximum);
                        if (boxDistances[referenceIndex] < boxDistances[nearestBox]) {
                            nearestBox = referenceIndex;
                        }
                    }
                    for (std::size_t step = 0; step < referenceCount; ++step) {
                        const std::size_t referenceIndex = step == 0 ? nearestBox : (step <= nearestBox ? step - 1 : step);
                        const float boxDistance = boxDistances[referenceIndex];
                        if ((bounded && boxDistance > skipAbove) || boxDistance > laneMinimumDistanceSquared) {
                            continue;
                        }
                        measureReference(referenceIndex);
                    }
                } else {
                    for (std::size_t referenceIndex = 0; referenceIndex < referenceCount; ++referenceIndex) {
                        measureReference(referenceIndex);
                    }
                }
                if (std::isfinite(laneMinimumDistanceSquared)) {
                    globalMinimumDistanceSquared = (std::min)(globalMinimumDistanceSquared, laneMinimumDistanceSquared);
                    detail::retainNearest(rankings[lane], laneLimit,
                        RankedTriangle{ .distanceSquared = laneMinimumDistanceSquared,
                            .deterministicOrdinal = ordinal,
                            .weaponLocalTriangle = weaponLocalTriangle });
                }
            }
            if (std::isfinite(globalMinimumDistanceSquared)) {
                detail::retainNearest(rankings[kGlobalRankingIndex], globalLimit,
                    RankedTriangle{ .distanceSquared = globalMinimumDistanceSquared,
                        .deterministicOrdinal = ordinal,
                        .weaponLocalTriangle = weaponLocalTriangle });
            }
        };

        const auto boxCannotRank = [&](const RE::NiPoint3& minimum, const RE::NiPoint3& maximum) {
            const auto& global = rankings[kGlobalRankingIndex];
            if (global.size() < globalLimit || global.empty()) {
                return false;
            }
            float globalBound = detail::boxDistanceSquared(references.seatPoint, minimum, maximum);
            for (std::size_t lane = 0; lane < kLaneCount; ++lane) {
                if (references.laneCounts[lane] == 0) {
                    continue;
                }
                const auto& ranking = rankings[lane];
                if (ranking.size() < laneLimit || ranking.empty()) {
                    return false;
                }
                float laneBound = (std::numeric_limits<float>::infinity)();
                for (std::size_t referenceIndex = 0; referenceIndex < references.laneCounts[lane]; ++referenceIndex) {
                    laneBound = (std::min)(laneBound,
                        detail::boxDistanceSquared(references.lanePoints[lane][referenceIndex], minimum, maximum));
                }
                // Ties break by lower ordinal, so strict > keeps equal-distance nodes.
                if (!(laneBound > ranking.front().distanceSquared)) {
                    return false;
                }
                globalBound = (std::min)(globalBound, laneBound);
            }
            return globalBound > global.front().distanceSquared;
        };

        std::vector<std::pair<float, std::size_t>> walkOrder{};
        walkOrder.reserve(parts.size());
        for (std::size_t partIndex = 0; partIndex < parts.size(); ++partIndex) {
            const auto& part = parts[partIndex];
            if (part.sourceTriangles.empty()) {
                continue;
            }
            if (!part.index) {
                for (std::size_t i = 0; i < part.sourceTriangles.size(); ++i) {
                    if (finiteTriangle(part.sourceTriangles[i])) {
                        measure(part.firstOrdinal + i, toWeaponFrame(part.sourceTriangles[i], part.sourceToWeapon),
                            nullptr, nullptr);
                    }
                }
                continue;
            }
            RE::NiPoint3 rootMinimum{}, rootMaximum{}, boxMinimum{}, boxMaximum{};
            float orderKey = 0.0f;
            if (part.index->bounds(rootMinimum, rootMaximum) &&
                detail::weaponFrameBox(part.sourceToWeapon, rootMinimum, rootMaximum, boxMinimum, boxMaximum)) {
                orderKey = detail::nearestReferenceBoxDistanceSquared(references, boxMinimum, boxMaximum);
            }
            walkOrder.emplace_back(std::isfinite(orderKey) ? orderKey : 0.0f, partIndex);
        }
        std::sort(walkOrder.begin(), walkOrder.end());

        for (const auto& [orderKey, partIndex] : walkOrder) {
            const auto& part = parts[partIndex];
            const RE::NiPoint3 orderPoint = transform_math::localPointToWorld(
                transform_math::invertTransform(part.sourceToWeapon), references.seatPoint);
            WeaponTriangleIndex::QueryStats queryStats{};
            part.index->visitPruned(
                orderPoint,
                [&](const RE::NiPoint3& minimum, const RE::NiPoint3& maximum) {
                    RE::NiPoint3 boxMinimum{}, boxMaximum{};
                    // Keep nodes with non-finite corners so triangles are checked individually.
                    return !detail::weaponFrameBox(part.sourceToWeapon, minimum, maximum, boxMinimum, boxMaximum) ||
                        !boxCannotRank(boxMinimum, boxMaximum);
                },
                [&](std::uint32_t sourceIndex) {
                    const auto& sourceTriangle = part.sourceTriangles[sourceIndex];
                    if (!finiteTriangle(sourceTriangle)) {
                        return;
                    }
                    const TriangleData weaponLocalTriangle = toWeaponFrame(sourceTriangle, part.sourceToWeapon);
                    RE::NiPoint3 boxMinimum{}, boxMaximum{};
                    detail::triangleBox(weaponLocalTriangle, boxMinimum, boxMaximum);
                    if (!boxCannotRank(boxMinimum, boxMaximum)) {
                        measure(part.firstOrdinal + sourceIndex, weaponLocalTriangle, &boxMinimum, &boxMaximum);
                    }
                },
                &queryStats);
            if (stats)
                stats->nodesVisited += queryStats.nodes;
        }
    }

    inline void mergeRankings(Rankings& rankings, std::size_t limit, std::vector<TriangleData>& outTriangles)
    {
        for (auto& ranking : rankings) {
            std::sort(ranking.begin(), ranking.end(), rankedTriangleLess);
        }
        constexpr std::uint64_t kEmptySlot = (std::numeric_limits<std::uint64_t>::max)();
        std::size_t rankedCount = 0;
        for (const auto& ranking : rankings) {
            rankedCount += ranking.size();
        }
        const std::size_t storedAtMost = (std::min)(limit, rankedCount);
        std::size_t slotCount = 16;
        while (slotCount / 2 < storedAtMost) {
            slotCount *= 2;
        }
        std::vector<std::uint64_t> selectedOrdinals(slotCount, kEmptySlot);
        const auto insertOrdinal = [&](std::uint64_t ordinal) {
            std::size_t slot = static_cast<std::size_t>((ordinal * 0x9E3779B97F4A7C15ull) >> 32) & (slotCount - 1);
            while (selectedOrdinals[slot] != kEmptySlot) {
                if (selectedOrdinals[slot] == ordinal) {
                    return false;
                }
                slot = (slot + 1) & (slotCount - 1);
            }
            selectedOrdinals[slot] = ordinal;
            return true;
        };
        outTriangles.reserve(limit);
        const auto appendUnique = [&](const RankedTriangle& ranked) {
            if (outTriangles.size() >= limit || !insertOrdinal(ranked.deterministicOrdinal)) {
                return false;
            }
            outTriangles.push_back(ranked.weaponLocalTriangle);
            return true;
        };

        std::array<std::size_t, kLaneCount> laneCursors{};
        bool laneCandidateRemaining = true;
        while (outTriangles.size() < limit && laneCandidateRemaining) {
            laneCandidateRemaining = false;
            for (std::size_t lane = 0; lane < kLaneCount && outTriangles.size() < limit; ++lane) {
                auto& cursor = laneCursors[lane];
                const auto& ranking = rankings[lane];
                while (cursor < ranking.size()) {
                    laneCandidateRemaining = true;
                    const auto& candidate = ranking[cursor++];
                    if (appendUnique(candidate)) {
                        break;
                    }
                }
            }
        }
        for (const auto& ranked : rankings[kGlobalRankingIndex]) {
            if (outTriangles.size() >= limit) {
                break;
            }
            (void)appendUnique(ranked);
        }
    }
}
