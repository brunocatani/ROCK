#pragma once

#include "RE/Fallout.h"
#include "physics-interaction/TransformMath.h"
#include "physics-interaction/VectorMath.h"
#include "physics-interaction/grab/SegmentVisibilityPolicy.h"
#include "physics-interaction/grab/SkinnedSurfaceMath.h"
#include "physics-interaction/performance/PerformanceProfiler.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <span>
#include <vector>

namespace rock
{
    namespace VROffset
    {
        constexpr int rendererData = 0x188;
        constexpr int vertexDesc = 0x190;
        constexpr int geometryType = 0x198;
        constexpr int numTriangles = 0x1A0;
        constexpr int numVertices = 0x1A4;
        constexpr int skinInstance = 0x180;

        constexpr int dynamicDataSize = 0x1B0;
        constexpr int dynamicLock = 0x1B8;
        constexpr int dynamicLockCnt = 0x1BC;
        constexpr int dynamicVertices = 0x1C0;
        constexpr int dynamicSegments = 0x1C8;

        constexpr std::uint8_t kTypeBSTriShape = 3;
        constexpr std::uint8_t kTypeBSDynamicTriShape = 4;

        constexpr std::uintptr_t kFuncDynamicTriShapeLockVertices = 0x1C43B70;
        constexpr std::uintptr_t kFuncDynamicTriShapeUnlockVertices = 0x1C43BD0;
    }

    namespace BSSkinOffset
    {
        // Live counts, not capacities: native resize 141C358D0/141C35960,
        // iterator 1402888E0, render palette 141DABC60/141DB6CA0.
        constexpr int bonesData = 0x10;
        constexpr int bonesCount = 0x20;
        constexpr int worldTransforms = 0x28;
        constexpr int worldTransformCount = 0x38;
        constexpr int boneData = 0x40;
        constexpr int extraScale = 0x50;
        constexpr int transformArrayData = 0x10;
        constexpr int transformArrayCount = 0x20;
    }

    constexpr std::uint32_t kMaxMeshExtractionTriangles = 1'000'000;
    static_assert(sizeof(RE::BSSkin::Instance) == 0xC0);
    static_assert(sizeof(RE::BSSkin::BoneData::BoneTransform) == 0x50);

    inline RE::NiPoint3 transformPoint(const RE::NiTransform& t, const RE::NiPoint3& p)
    {
        /*
         * Mesh extraction must match FO4VR's native NiTransform compose
         * convention. Ghidra verification of the engine compose path showed
         * child-local vectors are applied through the parent column basis.
         */
        RE::NiPoint3 scaled(p.x * t.scale, p.y * t.scale, p.z * t.scale);
        RE::NiPoint3 rotated;
        rotated.x = t.rotate.entry[0][0] * scaled.x + t.rotate.entry[1][0] * scaled.y + t.rotate.entry[2][0] * scaled.z;
        rotated.y = t.rotate.entry[0][1] * scaled.x + t.rotate.entry[1][1] * scaled.y + t.rotate.entry[2][1] * scaled.z;
        rotated.z = t.rotate.entry[0][2] * scaled.x + t.rotate.entry[1][2] * scaled.y + t.rotate.entry[2][2] * scaled.z;
        return RE::NiPoint3(rotated.x + t.translate.x, rotated.y + t.translate.y, rotated.z + t.translate.z);
    }

    struct TriangleData
    {
        RE::NiPoint3 v0, v1, v2;

        void applyTransform(const RE::NiTransform& t)
        {
            v0 = transformPoint(t, v0);
            v1 = transformPoint(t, v1);
            v2 = transformPoint(t, v2);
        }
    };

    enum class GrabSurfaceSourceKind : std::uint8_t
    {
        Static,
        Dynamic,
        Skinned,
        CollisionQuery,
        Fallback
    };

    struct GrabSurfaceVertexInfluence
    {
        RE::NiAVObject* bone = nullptr;
        float weight = 0.0f;
    };

    using GrabSurfaceVertexInfluences = std::array<GrabSurfaceVertexInfluence, 4>;

    // One skinned shape's per-vertex bone influences, shared by its triangles.
    // Ragdoll ownership remaps these bones in place, once per table.
    struct GrabSurfaceSkin
    {
        std::vector<GrabSurfaceVertexInfluences> vertices;
    };

    /*
     * One extracted surface triangle. Skin influences live in the shape's
     * shared table, not inline: inline they were 192 of ~264 bytes per
     * triangle and zero on every static mesh, which made a 78k-triangle
     * object a 23.6 MB allocation per grab.
     */
    struct GrabSurfaceTriangleData
    {
        TriangleData triangle{};
        RE::NiAVObject* sourceNode = nullptr;
        RE::BSTriShape* sourceShape = nullptr;
        // Set only on skinned triangles whose three vertices carry complete
        // influences; skinVertices index its table.
        std::shared_ptr<GrabSurfaceSkin> skin;
        std::uint32_t triangleIndex = 0;
        std::array<std::uint16_t, 3> skinVertices{};
        GrabSurfaceSourceKind sourceKind = GrabSurfaceSourceKind::Static;
        bool hasSkinInfluences = false;

        // Requires skin.
        [[nodiscard]] const GrabSurfaceVertexInfluences& vertexInfluences(std::size_t corner) const
        {
            return skin->vertices[skinVertices[corner]];
        }
    };

    // Owned by one acquisition. Rebuild after filtering/replacing its surface
    // vector; neither this index nor its query scratch survives the acquisition.
    // Contiguous leaves preserve source order (including equal-distance hits)
    // and build in linear time without sorting the full visual mesh.
    class GrabSurfaceQueryIndex
    {
    public:
        struct RankedTriangle
        {
            float distanceSquared;
            std::size_t index;
        };

        // Forgets the indexed vector while keeping node capacity. Required
        // before that vector is refilled in place: a reused buffer can keep the
        // same data pointer and size, which the staleness check compares.
        void clear()
        {
            _source = nullptr;
            _size = 0;
            _nodes.clear();
            _nearest.clear();
            _cachedCount = 0;
            _cachedSource = nullptr;
            _cachedSize = 0;
        }

        void build(const std::vector<GrabSurfaceTriangleData>& triangles, std::size_t minimumIndexedTriangles = 2048)
        {
            performance_profiler::ScopedTimer timer(performance_profiler::Scope::GrabMeshQueryIndexBuild);
            _source = triangles.data();
            _size = triangles.size();
            _nodes.clear();
            _nearest.clear();
            _cachedCount = 0;
            if (_size > minimumIndexedTriangles) {
                _nodes.reserve((_size / kLeafSize + 1) * 4);
                buildNode(triangles, 0, _size);
            }
        }

        template <class Limit, class Visit>
        std::size_t visit(const std::vector<GrabSurfaceTriangleData>& triangles, const RE::NiPoint3& point,
            Limit&& limitSquared, Visit&& visitor, bool nearestFirst = false) const
        {
            std::size_t tested = 0;
            if (_source != triangles.data() || _size != triangles.size() || _nodes.empty() || !finite(point)) {
                for (std::size_t i = 0; i < triangles.size(); ++i) {
                    visitor(i);
                    ++tested;
                }
                return tested;
            }
            if (nearestFirst) {
                // Balanced range splits bound the stack by the address width.
                std::array<std::size_t, std::numeric_limits<std::size_t>::digits> stack{};
                std::size_t pending = 1;
                while (pending) {
                    const auto n = stack[--pending];
                    const auto& node = _nodes[n];
                    if (distanceSquared(node, point) > limitSquared())
                        continue;
                    if (node.end - node.begin <= kLeafSize) {
                        for (auto i = node.begin; i < node.end; ++i) {
                            visitor(i);
                            ++tested;
                        }
                    } else {
                        auto nearNode = n + 1;
                        auto farNode = _nodes[nearNode].escape;
                        if (distanceSquared(_nodes[farNode], point) < distanceSquared(_nodes[nearNode], point))
                            std::swap(nearNode, farNode);
                        stack[pending++] = farNode;
                        stack[pending++] = nearNode;
                    }
                }
                return tested;
            }
            for (std::size_t n = 0; n < _nodes.size();) {
                const auto& node = _nodes[n];
                if (distanceSquared(node, point) > limitSquared()) {
                    n = node.escape;
                } else if (node.end - node.begin <= kLeafSize) {
                    for (auto i = node.begin; i < node.end; ++i) {
                        visitor(i);
                        ++tested;
                    }
                    ++n;
                } else {
                    ++n;
                }
            }
            return tested;
        }

        const std::vector<RankedTriangle>& nearest(const std::vector<GrabSurfaceTriangleData>& triangles,
            const RE::NiPoint3& point, std::size_t count) const
        {
            performance_profiler::ScopedTimer timer(performance_profiler::Scope::GrabTriangleSelection);
            if (_cachedSource == triangles.data() && _cachedSize == triangles.size() && _cachedCount == count &&
                point.x == _cachedPoint.x && point.y == _cachedPoint.y && point.z == _cachedPoint.z &&
                !_nearest.empty()) {
                performance_profiler::observeValue(performance_profiler::ValueMetric::GrabTriangleSelectionTests, 0);
                return _nearest;
            }
            _nearest.clear();
            _cachedCount = count;
            _cachedPoint = point;
            _cachedSource = triangles.data();
            _cachedSize = triangles.size();
            count = (std::min)(count, triangles.size());
            if (count == 0)
                return _nearest;
            _nearest.reserve(count);
            const auto tested = visit(
                triangles, point,
                [&] {
                    return _nearest.size() == count ? _nearest.front().distanceSquared
                                                    : std::numeric_limits<float>::infinity();
                },
                [&](std::size_t i) {
                    const auto& triangle = triangles[i].triangle;
                    const RE::NiPoint3 centroid = (triangle.v0 + triangle.v1 + triangle.v2) * (1.0f / 3.0f);
                    const RankedTriangle candidate{ (std::min)({ vector_math::lengthSquared(centroid - point),
                                                        vector_math::lengthSquared(triangle.v0 - point),
                                                        vector_math::lengthSquared(triangle.v1 - point),
                                                        vector_math::lengthSquared(triangle.v2 - point) }),
                        i };
                    if (_nearest.size() < count) {
                        _nearest.push_back(candidate);
                        std::push_heap(_nearest.begin(), _nearest.end(), less);
                    } else if (less(candidate, _nearest.front())) {
                        std::pop_heap(_nearest.begin(), _nearest.end(), less);
                        _nearest.back() = candidate;
                        std::push_heap(_nearest.begin(), _nearest.end(), less);
                    }
                },
                true);
            std::sort_heap(_nearest.begin(), _nearest.end(), less);
            performance_profiler::observeValue(performance_profiler::ValueMetric::GrabTriangleSelectionTests, tested);
            return _nearest;
        }

    private:
        static constexpr std::size_t kLeafSize = 16;

        struct Node
        {
            RE::NiPoint3 low{ INFINITY, INFINITY, INFINITY };
            RE::NiPoint3 high{ -INFINITY, -INFINITY, -INFINITY };
            std::size_t begin = 0, end = 0, escape = 0;
        };

        static bool finite(const RE::NiPoint3& p)
        {
            return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
        }

        static bool less(const RankedTriangle& a, const RankedTriangle& b)
        {
            return a.distanceSquared == b.distanceSquared ? a.index < b.index : a.distanceSquared < b.distanceSquared;
        }

        static void extend(Node& node, const RE::NiPoint3& p)
        {
            if (!finite(p)) {
                node.low = { -INFINITY, -INFINITY, -INFINITY };
                node.high = { INFINITY, INFINITY, INFINITY };
                return;
            }
            node.low = { (std::min)(node.low.x, p.x), (std::min)(node.low.y, p.y), (std::min)(node.low.z, p.z) };
            node.high = { (std::max)(node.high.x, p.x), (std::max)(node.high.y, p.y), (std::max)(node.high.z, p.z) };
        }

        std::size_t buildNode(const std::vector<GrabSurfaceTriangleData>& triangles, std::size_t begin, std::size_t end)
        {
            const auto index = _nodes.size();
            _nodes.emplace_back();
            Node node;
            node.begin = begin;
            node.end = end;
            if (end - begin <= kLeafSize) {
                for (auto i = begin; i < end; ++i) {
                    const auto& t = triangles[i].triangle;
                    extend(node, t.v0);
                    extend(node, t.v1);
                    extend(node, t.v2);
                }
            } else {
                const auto middle = begin + (end - begin) / 2;
                const auto left = buildNode(triangles, begin, middle);
                const auto right = buildNode(triangles, middle, end);
                extend(node, _nodes[left].low);
                extend(node, _nodes[left].high);
                extend(node, _nodes[right].low);
                extend(node, _nodes[right].high);
            }
            node.escape = _nodes.size();
            _nodes[index] = node;
            return index;
        }

        static double distanceSquared(const Node& node, const RE::NiPoint3& point)
        {
            // Outward padding covers float interpolation/centroid rounding at
            // world-coordinate magnitudes. Prune only strictly outside so ties
            // and inclusive distance thresholds still reach the exact predicate.
            const auto axis = [](float p, float lo, float hi) {
                const double scale = (std::max)({ 1.0, std::abs(static_cast<double>(p)),
                    std::abs(static_cast<double>(lo)), std::abs(static_cast<double>(hi)) });
                const double padding = 32.0 * std::numeric_limits<float>::epsilon() * scale;
                return (std::max)(
                    { 0.0, static_cast<double>(lo) - p - padding, static_cast<double>(p) - hi - padding });
            };
            const auto x = axis(point.x, node.low.x, node.high.x);
            const auto y = axis(point.y, node.low.y, node.high.y);
            const auto z = axis(point.z, node.low.z, node.high.z);
            return x * x + y * y + z * z;
        }

        const GrabSurfaceTriangleData* _source = nullptr;
        std::size_t _size = 0;
        std::vector<Node> _nodes;
        mutable std::vector<RankedTriangle> _nearest;
        mutable RE::NiPoint3 _cachedPoint{};
        mutable std::size_t _cachedCount = 0;
        mutable const GrabSurfaceTriangleData* _cachedSource = nullptr;
        mutable std::size_t _cachedSize = 0;
    };

    struct GrabSurfaceHit
    {
        RE::NiPoint3 position{};
        RE::NiPoint3 normal{};
        int triangleIndex = -1;
        float distance = 1e30f;
        RE::NiAVObject* sourceNode = nullptr;
        RE::BSTriShape* sourceShape = nullptr;
        std::uint32_t sourceTriangleIndex = 0;
        TriangleData triangle{};
        GrabSurfaceSourceKind sourceKind = GrabSurfaceSourceKind::Fallback;
        std::uint32_t shapeKey = 0xFFFF'FFFF;
        std::uint32_t shapeCollisionFilterInfo = 0;
        float hitFraction = 1.0f;
        float pivotToSurfaceDistanceGameUnits = 0.0f;
        float selectionToMeshDistanceGameUnits = 0.0f;
        float signedAlongPalmDistanceGameUnits = 0.0f;
        float lateralPalmDistanceGameUnits = 0.0f;
        bool hasSelectionHit = false;
        bool resolvedOwnerMatchesBody = false;
        bool hasTriangle = false;
        bool hasSkinInfluences = false;
        bool hasShapeKey = false;
        bool valid = false;
    };

    inline const char* grabSurfaceSourceKindName(GrabSurfaceSourceKind kind)
    {
        switch (kind) {
        case GrabSurfaceSourceKind::Static:
            return "static";
        case GrabSurfaceSourceKind::Dynamic:
            return "dynamic";
        case GrabSurfaceSourceKind::Skinned:
            return "skinned";
        case GrabSurfaceSourceKind::CollisionQuery:
            return "collisionQuery";
        case GrabSurfaceSourceKind::Fallback:
        default:
            return "fallback";
        }
    }

    inline bool hasAnySkinInfluence(const GrabSurfaceVertexInfluences& vertexInfluences)
    {
        for (const auto& influence : vertexInfluences) {
            if (influence.bone && influence.weight > 0.0f) {
                return true;
            }
        }
        return false;
    }

    inline bool hasAnySkinInfluence(const GrabSurfaceTriangleData& surfaceTriangle)
    {
        if (!surfaceTriangle.skin) {
            return false;
        }
        for (std::size_t corner = 0; corner < 3; ++corner) {
            if (hasAnySkinInfluence(surfaceTriangle.vertexInfluences(corner))) {
                return true;
            }
        }
        return false;
    }

    inline float halfToFloat(std::uint16_t h)
    {
        std::uint32_t sign = (h >> 15) & 0x1;
        std::uint32_t exponent = (h >> 10) & 0x1F;
        std::uint32_t mantissa = h & 0x3FF;

        std::uint32_t f;

        if (exponent == 0) {
            if (mantissa == 0) {
                f = sign << 31;
            } else {
                exponent = 0;
                while ((mantissa & 0x400) == 0) {
                    mantissa <<= 1;
                    exponent++;
                }
                mantissa &= 0x3FF;

                f = (sign << 31) | ((114 - exponent) << 23) | (mantissa << 13);
            }
        } else if (exponent == 0x1F) {
            f = (sign << 31) | (0xFF << 23) | (mantissa << 13);
        } else {
            f = (sign << 31) | ((exponent - 15 + 127) << 23) | (mantissa << 13);
        }

        float result;
        std::memcpy(&result, &f, sizeof(float));
        return result;
    }

    inline RE::NiPoint3 readVertexPosition(const std::uint8_t* vertexBase, std::uint32_t posOffset, bool fullPrec)
    {
        const std::uint8_t* posPtr = vertexBase + posOffset;
        if (fullPrec) {
            const float* fp = reinterpret_cast<const float*>(posPtr);
            return RE::NiPoint3(fp[0], fp[1], fp[2]);
        } else {
            const std::uint16_t* hp = reinterpret_cast<const std::uint16_t*>(posPtr);
            return RE::NiPoint3(halfToFloat(hp[0]), halfToFloat(hp[1]), halfToFloat(hp[2]));
        }
    }

    struct TriShapeRawGeometry
    {
        void* rendererData = nullptr;
        std::uint32_t numTriangles = 0;
        std::uint16_t numVertices = 0;
        std::uint64_t vertexDesc = 0;
        std::uint16_t* triangles = nullptr;
    };

    struct MeshExtractionStats
    {
        std::uint32_t visitedShapes = 0;
        std::uint32_t staticShapes = 0;
        std::uint32_t dynamicShapes = 0;
        std::uint32_t skinnedShapes = 0;
        std::uint32_t dynamicSkinnedSkipped = 0;
        std::uint32_t emptyShapes = 0;
        std::uint32_t filteredShapes = 0;
        std::uint32_t staticTriangles = 0;
        std::uint32_t dynamicTriangles = 0;
        std::uint32_t skinnedTriangles = 0;

        [[nodiscard]] std::uint32_t totalTriangles() const noexcept
        {
            return staticTriangles + dynamicTriangles + skinnedTriangles;
        }
    };

    inline std::vector<std::uint8_t> referencedMeshVertices(std::span<const std::uint16_t> indices,
        std::size_t vertexCount, std::span<const std::uint8_t> visibleTriangles)
    {
        std::vector<std::uint8_t> referenced(vertexCount, 0);
        for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
            if (!visibleTriangles.empty() && (i / 3 >= visibleTriangles.size() || !visibleTriangles[i / 3]))
                continue;
            const auto a = indices[i], b = indices[i + 1], c = indices[i + 2];
            if (a >= vertexCount || b >= vertexCount || c >= vertexCount)
                continue;
            referenced[a] = referenced[b] = referenced[c] = 1;
        }
        return referenced;
    }

    inline std::array<float, 4> skinVertexWeights(const std::uint8_t* vertex, std::uint32_t skinOffset)
    {
        const auto* weights = reinterpret_cast<const std::uint16_t*>(vertex + skinOffset);
        const float w0 = halfToFloat(weights[0]), w1 = halfToFloat(weights[1]), w2 = halfToFloat(weights[2]);
        return { w0, w1, w2, 1.0f - w0 - w1 - w2 };
    }

    inline std::vector<std::uint8_t> referencedSkinBones(const std::uint8_t* vertices, std::uint32_t stride,
        std::uint32_t skinOffset, std::span<const std::uint8_t> referencedVertices, std::size_t boneCount)
    {
        std::vector<std::uint8_t> referenced(boneCount, 0);
        for (std::size_t vi = 0; vi < referencedVertices.size(); ++vi) {
            if (!referencedVertices[vi])
                continue;
            const auto* vertex = vertices + vi * stride;
            const auto weights = skinVertexWeights(vertex, skinOffset);
            const auto* indices = vertex + skinOffset + 8;
            for (std::size_t k = 0; k < weights.size(); ++k) {
                if (std::isfinite(weights[k]) && weights[k] > 0.0f && indices[k] < boneCount) {
                    referenced[indices[k]] = 1;
                }
            }
        }
        return referenced;
    }

    inline void appendSurfaceTriangle(std::vector<GrabSurfaceTriangleData>* outSurfaceTriangles,
        const TriangleData& triangle, RE::BSTriShape* sourceShape, std::uint32_t triangleIndex,
        GrabSurfaceSourceKind sourceKind, const std::shared_ptr<GrabSurfaceSkin>* skin = nullptr,
        const std::array<std::uint16_t, 3>& skinVertices = {})
    {
        if (!outSurfaceTriangles) {
            return;
        }

        auto& surfaceTriangle = outSurfaceTriangles->emplace_back();
        surfaceTriangle.triangle = triangle;
        surfaceTriangle.sourceNode = sourceShape;
        surfaceTriangle.sourceShape = sourceShape;
        surfaceTriangle.triangleIndex = triangleIndex;
        surfaceTriangle.sourceKind = sourceKind;
        if (skin && *skin) {
            surfaceTriangle.skin = *skin;
            surfaceTriangle.skinVertices = skinVertices;
            surfaceTriangle.hasSkinInfluences = hasAnySkinInfluence(surfaceTriangle);
            if (!surfaceTriangle.hasSkinInfluences) {
                surfaceTriangle.skin.reset();
            }
        }
    }

    // The caller validates the buffers and visibility mask. Cache only vertices
    // referenced by admitted triangles; hidden/invalid triangles still do no work.
    inline int appendStaticMeshTriangles(const TriShapeRawGeometry& geometry, const std::uint8_t* vertices,
        std::uint32_t stride, std::uint32_t positionOffset, bool fullPrecision,
        const std::vector<std::uint8_t>& visibleTriangles, const RE::NiTransform& worldTransform,
        RE::BSTriShape* sourceShape, std::vector<TriangleData>& outTriangles,
        std::vector<GrabSurfaceTriangleData>* outSurfaceTriangles, std::vector<TriangleData>* outLocalTriangles)
    {
        struct Vertex
        {
            RE::NiPoint3 local{}, world{};
            bool ready = false;
        };

        std::vector<Vertex> cache(geometry.numVertices);
        std::size_t transformed = 0;
        const auto vertex = [&](std::uint16_t index) -> const Vertex& {
            auto& value = cache[index];
            if (!value.ready) {
                value.local = readVertexPosition(vertices + index * stride, positionOffset, fullPrecision);
                value.world = transformPoint(worldTransform, value.local);
                value.ready = true;
                ++transformed;
            }
            return value;
        };
        const auto visibleCount = visibleTriangles.empty()
            ? geometry.numTriangles
            : static_cast<std::size_t>(std::count_if(visibleTriangles.begin(), visibleTriangles.end(),
                  [](auto value) { return value != 0; }));
        const auto reserveAppend = [visibleCount](auto& output) {
            const auto required = output.size() + visibleCount;
            if (required > output.capacity())
                output.reserve((std::max)(required, output.capacity() * 2));
        };
        int added = 0;
        for (std::uint32_t i = 0; i < geometry.numTriangles; ++i) {
            if (!visibleTriangles.empty() && !visibleTriangles[i])
                continue;
            const auto i0 = geometry.triangles[i * 3];
            const auto i1 = geometry.triangles[i * 3 + 1];
            const auto i2 = geometry.triangles[i * 3 + 2];
            if (i0 >= geometry.numVertices || i1 >= geometry.numVertices || i2 >= geometry.numVertices)
                continue;
            if (added == 0) {
                reserveAppend(outTriangles);
                if (outSurfaceTriangles)
                    reserveAppend(*outSurfaceTriangles);
                if (outLocalTriangles)
                    reserveAppend(*outLocalTriangles);
            }
            const auto& v0 = vertex(i0);
            const auto& v1 = vertex(i1);
            const auto& v2 = vertex(i2);
            const TriangleData triangle{ v0.world, v1.world, v2.world };
            outTriangles.push_back(triangle);
            if (outLocalTriangles)
                outLocalTriangles->push_back({ v0.local, v1.local, v2.local });
            appendSurfaceTriangle(outSurfaceTriangles, triangle, sourceShape, i, GrabSurfaceSourceKind::Static);
            ++added;
        }
        performance_profiler::observeValue(performance_profiler::ValueMetric::MeshStaticVerticesTransformed,
            transformed);
        return added;
    }

    // True for a shape that is drawn with the object but is not its surface.
    using SurfaceShapeFilter = bool (*)(const RE::BSTriShape*);

    struct BoundedSurfaceMeshExtraction
    {
        MeshExtractionStats stats{};
        std::uint32_t candidateShapes = 0;
        std::uint32_t examinedTriangles = 0;
        std::uint32_t visitedNodes = 0;
        bool nodeBudgetExceeded = false;
        bool shapeBudgetExceeded = false;
        bool triangleBudgetExceeded = false;

        [[nodiscard]] bool hasTriangles() const noexcept { return stats.totalTriangles() != 0; }
    };

    [[nodiscard]] bool readVisibleTriangleRanges(RE::BSTriShape* shape, std::uint32_t triangleCount,
        segment_visibility::VisibleRanges& visible);

    int extractTrianglesFromTriShape(RE::BSTriShape* triShape, std::vector<TriangleData>& outTriangles,
        std::vector<GrabSurfaceTriangleData>* outSurfaceTriangles = nullptr,
        std::vector<TriangleData>* outLocalTriangles = nullptr);

    [[nodiscard]] bool isSkinned(RE::BSTriShape* triShape);

    /*
     * outPositionTriangles, when given, receives every triangle whose three
     * vertices blended: exactly what a call without outSurfaceTriangles puts
     * in outTriangles. A surface call drops triangles without complete skin
     * owners from outTriangles, so one skinning pass can serve a reader of
     * positions and a reader of surface evidence without either losing data.
     */
    int extractTrianglesFromSkinnedTriShape(RE::BSTriShape* triShape, std::vector<TriangleData>& outTriangles,
        std::vector<GrabSurfaceTriangleData>* outSurfaceTriangles = nullptr,
        bool allowPositionOnlySkinnedSurface = false, std::vector<TriangleData>* outLocalTriangles = nullptr,
        std::vector<TriangleData>* outPositionTriangles = nullptr);

    void extractAllTriangles(RE::NiAVObject* root, std::vector<TriangleData>& outTriangles, int maxDepth = 10,
        MeshExtractionStats* stats = nullptr);

    void extractAllSurfaceTrianglesRecursive(RE::NiAVObject* root, std::vector<TriangleData>& outTriangles,
        std::vector<GrabSurfaceTriangleData>& outSurfaceTriangles, int maxDepth = 10,
        MeshExtractionStats* stats = nullptr, bool allowPositionOnlySkinnedSurface = false,
        std::vector<TriangleData>* outPositionTriangles = nullptr, SurfaceShapeFilter notSurface = nullptr);

    void extractAllSurfaceTriangles(RE::NiAVObject* root, std::vector<TriangleData>& outTriangles,
        std::vector<GrabSurfaceTriangleData>& outSurfaceTriangles, int maxDepth = 10,
        MeshExtractionStats* stats = nullptr, bool allowPositionOnlySkinnedSurface = false,
        SurfaceShapeFilter notSurface = nullptr);

    BoundedSurfaceMeshExtraction extractBoundedSurfaceTriangles(RE::NiAVObject* root,
        std::vector<TriangleData>& outTriangles, std::vector<GrabSurfaceTriangleData>& outSurfaceTriangles,
        int maxDepth, std::uint32_t maxShapes, std::uint32_t maxTriangles,
        bool allowPositionOnlySkinnedSurface = false);

    inline float dot(const RE::NiPoint3& a, const RE::NiPoint3& b) { return vector_math::dot(a, b); }

    inline RE::NiPoint3 cross(const RE::NiPoint3& a, const RE::NiPoint3& b) { return vector_math::cross(a, b); }

    inline RE::NiPoint3 normalize(const RE::NiPoint3& v)
    {
        float len = std::sqrt(vector_math::lengthSquared(v));
        if (len < 1e-8f)
            return RE::NiPoint3(0, 0, 0);
        return RE::NiPoint3(v.x / len, v.y / len, v.z / len);
    }

    inline RE::NiPoint3 sub(const RE::NiPoint3& a, const RE::NiPoint3& b)
    {
        return RE::NiPoint3(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    inline RE::NiPoint3 closestPointOnTriangleToPoint(const RE::NiPoint3& point, const TriangleData& tri,
        float& outDistSq)
    {
        const RE::NiPoint3 ab = sub(tri.v1, tri.v0);
        const RE::NiPoint3 ac = sub(tri.v2, tri.v0);
        const RE::NiPoint3 ap = sub(point, tri.v0);
        const float d1 = dot(ab, ap);
        const float d2 = dot(ac, ap);
        if (d1 <= 0.0f && d2 <= 0.0f) {
            outDistSq = dot(sub(point, tri.v0), sub(point, tri.v0));
            return tri.v0;
        }

        const RE::NiPoint3 bp = sub(point, tri.v1);
        const float d3 = dot(ab, bp);
        const float d4 = dot(ac, bp);
        if (d3 >= 0.0f && d4 <= d3) {
            outDistSq = dot(sub(point, tri.v1), sub(point, tri.v1));
            return tri.v1;
        }

        const float vc = d1 * d4 - d3 * d2;
        if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
            const float v = d1 / (d1 - d3);
            const RE::NiPoint3 result{ tri.v0.x + ab.x * v, tri.v0.y + ab.y * v, tri.v0.z + ab.z * v };
            outDistSq = dot(sub(point, result), sub(point, result));
            return result;
        }

        const RE::NiPoint3 cp = sub(point, tri.v2);
        const float d5 = dot(ab, cp);
        const float d6 = dot(ac, cp);
        if (d6 >= 0.0f && d5 <= d6) {
            outDistSq = dot(sub(point, tri.v2), sub(point, tri.v2));
            return tri.v2;
        }

        const float vb = d5 * d2 - d1 * d6;
        if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
            const float w = d2 / (d2 - d6);
            const RE::NiPoint3 result{ tri.v0.x + ac.x * w, tri.v0.y + ac.y * w, tri.v0.z + ac.z * w };
            outDistSq = dot(sub(point, result), sub(point, result));
            return result;
        }

        const float va = d3 * d6 - d5 * d4;
        if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
            const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            const RE::NiPoint3 bc = sub(tri.v2, tri.v1);
            const RE::NiPoint3 result{ tri.v1.x + bc.x * w, tri.v1.y + bc.y * w, tri.v1.z + bc.z * w };
            outDistSq = dot(sub(point, result), sub(point, result));
            return result;
        }

        const float denom = 1.0f / (va + vb + vc);
        const float v = vb * denom;
        const float w = vc * denom;
        const RE::NiPoint3 result{ tri.v0.x + ab.x * v + ac.x * w, tri.v0.y + ab.y * v + ac.y * w,
            tri.v0.z + ab.z * v + ac.z * w };
        outDistSq = dot(sub(point, result), sub(point, result));
        return result;
    }

    inline RE::NiPoint3 closestPointOnTriangleToLine(const RE::NiPoint3& linePoint, const RE::NiPoint3& lineDir,
        const TriangleData& tri, float& outDistSq)
    {
        RE::NiPoint3 edge0 = sub(tri.v1, tri.v0);
        RE::NiPoint3 edge1 = sub(tri.v2, tri.v0);
        RE::NiPoint3 triNormal = normalize(cross(edge0, edge1));

        float denom = dot(triNormal, lineDir);
        float t = 0.0f;
        if (std::abs(denom) > 1e-8f) {
            t = dot(sub(tri.v0, linePoint), triNormal) / denom;
        }

        RE::NiPoint3 lineOnPlane(linePoint.x + lineDir.x * t, linePoint.y + lineDir.y * t, linePoint.z + lineDir.z * t);

        RE::NiPoint3 v0ToP = sub(lineOnPlane, tri.v0);
        float d00 = dot(edge0, edge0);
        float d01 = dot(edge0, edge1);
        float d11 = dot(edge1, edge1);
        float d20 = dot(v0ToP, edge0);
        float d21 = dot(v0ToP, edge1);

        float baryDenom = d00 * d11 - d01 * d01;
        if (std::abs(baryDenom) < 1e-12f) {
            outDistSq = (std::numeric_limits<float>::max)();
            return tri.v0;
        }
        float invDenom = 1.0f / baryDenom;
        float u = (d11 * d20 - d01 * d21) * invDenom;
        float v = (d00 * d21 - d01 * d20) * invDenom;

        if (u >= 0.0f && v >= 0.0f && u + v <= 1.0f) {
            outDistSq = dot(sub(lineOnPlane, linePoint), sub(lineOnPlane, linePoint));
            return lineOnPlane;
        }

        auto closestOnSegment = [](const RE::NiPoint3& p, const RE::NiPoint3& a,
                                    const RE::NiPoint3& b) -> RE::NiPoint3 {
            RE::NiPoint3 ab = sub(b, a);
            float t2 = dot(sub(p, a), ab) / dot(ab, ab);
            t2 = (std::max)(0.0f, (std::min)(1.0f, t2));
            return RE::NiPoint3(a.x + ab.x * t2, a.y + ab.y * t2, a.z + ab.z * t2);
        };

        RE::NiPoint3 c0 = closestOnSegment(lineOnPlane, tri.v0, tri.v1);
        RE::NiPoint3 c1 = closestOnSegment(lineOnPlane, tri.v1, tri.v2);
        RE::NiPoint3 c2 = closestOnSegment(lineOnPlane, tri.v2, tri.v0);

        RE::NiPoint3 d0 = sub(c0, lineOnPlane);
        RE::NiPoint3 d1 = sub(c1, lineOnPlane);
        RE::NiPoint3 d2 = sub(c2, lineOnPlane);

        float dist0 = dot(d0, d0);
        float dist1 = dot(d1, d1);
        float dist2 = dot(d2, d2);

        RE::NiPoint3 closest = c0;
        float minDist = dist0;
        if (dist1 < minDist) {
            closest = c1;
            minDist = dist1;
        }
        if (dist2 < minDist) {
            closest = c2;
            minDist = dist2;
        }

        RE::NiPoint3 toClosest = sub(closest, linePoint);
        outDistSq = dot(toClosest, toClosest);
        return closest;
    }

    struct GrabPoint
    {
        RE::NiPoint3 position;
        RE::NiPoint3 normal;
        int triangleIndex = -1;
        float distance = 1e30f;
        float signedAlongPalmDistanceGameUnits = 0.0f;
        float lateralPalmDistanceGameUnits = 0.0f;
    };

    inline RE::NiAVObject* resolveDominantSurfaceOwnerNode(const GrabSurfaceTriangleData& surfaceTriangle,
        const RE::NiPoint3& hitPoint)
    {
        if (!surfaceTriangle.hasSkinInfluences) {
            return surfaceTriangle.sourceNode;
        }

        // Three vertices, four influences each. Preserve influence order for
        // deterministic ties at a joint instead of relying on hash iteration.
        std::array<std::pair<RE::NiAVObject*, float>, 12> accumulated{};
        std::size_t ownerCount = 0;
        const RE::NiPoint3 vertices[3] = { surfaceTriangle.triangle.v0, surfaceTriangle.triangle.v1,
            surfaceTriangle.triangle.v2 };
        for (std::size_t vertex = 0; vertex < 3; ++vertex) {
            const RE::NiPoint3 delta = sub(vertices[vertex], hitPoint);
            float distance = std::sqrt(dot(delta, delta));
            if (distance < 0.001f) {
                distance = 0.001f;
            }
            const float distanceWeight = 1.0f / distance;
            for (const auto& influence : surfaceTriangle.vertexInfluences(vertex)) {
                if (!influence.bone || influence.weight <= 0.0f) {
                    continue;
                }
                std::size_t owner = 0;
                for (; owner < ownerCount; ++owner)
                    if (accumulated[owner].first == influence.bone)
                        break;
                if (owner == ownerCount)
                    accumulated[ownerCount++].first = influence.bone;
                accumulated[owner].second += influence.weight * distanceWeight;
            }
        }

        RE::NiAVObject* best = nullptr;
        float bestWeight = 0.0f;
        for (const auto& [bone, weight] : accumulated) {
            if (bone && weight > bestWeight) {
                best = bone;
                bestWeight = weight;
            }
        }
        return best ? best : surfaceTriangle.sourceNode;
    }

    namespace detail
    {
        template <class TriangleAt>
        [[nodiscard]] inline bool findClosestDirectionalTriangle(std::size_t count, TriangleAt&& triangleAt,
            const RE::NiPoint3& palmPos, const RE::NiPoint3& palmDir, float lateralWeight, float directionalWeight,
            float behindPalmToleranceGameUnits, int* outRejectedBehindPalm, int& outBestIdx, RE::NiPoint3& outBestPos,
            RE::NiPoint3& outBestNormal, float& outBestWeightedDist, float& outBestSignedAlong, float& outBestLateral)
        {
            float bestDist = 1e30f;
            int bestIdx = -1;
            RE::NiPoint3 bestPos{};
            RE::NiPoint3 bestNormal{};
            float bestSignedAlong = 0.0f;
            float bestLateral = 0.0f;
            const float behindTolerance =
                (std::max)(0.0f, std::isfinite(behindPalmToleranceGameUnits) ? behindPalmToleranceGameUnits : 0.0f);

            for (std::size_t i = 0; i < count; ++i) {
                const auto& tri = triangleAt(i);
                const RE::NiPoint3 triNormal = normalize(cross(sub(tri.v1, tri.v0), sub(tri.v2, tri.v1)));
                if (dot(triNormal, palmDir) > 0.0f) {
                    continue;
                }

                float distSq = 0.0f;
                const RE::NiPoint3 closest = closestPointOnTriangleToLine(palmPos, palmDir, tri, distSq);

                const RE::NiPoint3 toClosest = sub(closest, palmPos);
                const float dirComponent = dot(toClosest, palmDir);
                if (dirComponent < -behindTolerance) {
                    if (outRejectedBehindPalm) {
                        ++(*outRejectedBehindPalm);
                    }
                    continue;
                }
                const RE::NiPoint3 dirVec(palmDir.x * dirComponent, palmDir.y * dirComponent, palmDir.z * dirComponent);
                const RE::NiPoint3 latVec = sub(toClosest, dirVec);

                const float dirDist = dirComponent * dirComponent;
                const float latDist = dot(latVec, latVec);
                const float weightedDist = directionalWeight * dirDist + lateralWeight * latDist;

                if (weightedDist < bestDist) {
                    bestDist = weightedDist;
                    bestIdx = static_cast<int>(i);
                    bestPos = closest;
                    bestNormal = triNormal;
                    bestSignedAlong = dirComponent;
                    bestLateral = std::sqrt(latDist);
                }
            }

            if (bestIdx < 0) {
                return false;
            }
            outBestIdx = bestIdx;
            outBestPos = bestPos;
            outBestNormal = bestNormal;
            outBestWeightedDist = bestDist;
            outBestSignedAlong = bestSignedAlong;
            outBestLateral = bestLateral;
            return true;
        }

        inline void populateGrabSurfaceHit(const GrabSurfaceTriangleData& surfaceTriangle, int triangleIndex,
            const RE::NiPoint3& position, const RE::NiPoint3& normal, float linearDistanceGameUnits,
            float signedAlong, float lateral, GrabSurfaceHit& outResult)
        {
            outResult.position = position;
            outResult.normal = normal;
            outResult.triangleIndex = triangleIndex;
            outResult.distance = linearDistanceGameUnits;
            outResult.sourceNode = resolveDominantSurfaceOwnerNode(surfaceTriangle, position);
            outResult.sourceShape = surfaceTriangle.sourceShape;
            outResult.sourceTriangleIndex = surfaceTriangle.triangleIndex;
            outResult.triangle = surfaceTriangle.triangle;
            outResult.sourceKind = surfaceTriangle.sourceKind;
            outResult.hasSkinInfluences = surfaceTriangle.hasSkinInfluences;
            outResult.hasTriangle = true;
            outResult.signedAlongPalmDistanceGameUnits = signedAlong;
            outResult.lateralPalmDistanceGameUnits = lateral;
            outResult.valid = true;
        }

        inline bool findClosestGrabSurfaceHitToPointImpl(const std::vector<GrabSurfaceTriangleData>& triangles,
            const RE::NiPoint3& point, const RE::NiPoint3& referenceNormal, bool enforceNormalAngle,
            float maxNormalAngleDegrees, float maxDistanceGameUnits, GrabSurfaceHit& outResult,
            const GrabSurfaceQueryIndex* queryIndex)
        {
            performance_profiler::ScopedTimer stageTimer(performance_profiler::Scope::MeshPointQuery);
            if (maxDistanceGameUnits < 0.0f || !std::isfinite(maxDistanceGameUnits)) {
                return false;
            }

            const RE::NiPoint3 preferred = normalize(referenceNormal);
            const bool hasPreferredNormal = dot(preferred, preferred) > 0.0f;
            if (enforceNormalAngle && !hasPreferredNormal) {
                return false;
            }

            const float maxDistSq = maxDistanceGameUnits * maxDistanceGameUnits;
            const float minNormalDot = enforceNormalAngle
                ? std::cos(std::clamp(maxNormalAngleDegrees, 0.0f, 179.0f) * 3.14159265358979323846f / 180.0f)
                : -1.0f;
            float bestDistSq = (std::numeric_limits<float>::max)();
            int bestIdx = -1;
            RE::NiPoint3 bestPoint{};
            RE::NiPoint3 bestNormal{};
            float bestSignedAlong = 0.0f;
            float bestLateral = 0.0f;

            performance_profiler::observeValue(performance_profiler::ValueMetric::MeshPointQueryTriangles,
                triangles.size());
            const auto testTriangle = [&](std::size_t i) {
                const auto& surfaceTriangle = triangles[i];
                const auto& tri = surfaceTriangle.triangle;
                RE::NiPoint3 triNormal = normalize(cross(sub(tri.v1, tri.v0), sub(tri.v2, tri.v0)));
                if (dot(triNormal, triNormal) <= 0.0f) {
                    return;
                }
                if (hasPreferredNormal && dot(triNormal, preferred) < 0.0f) {
                    triNormal = RE::NiPoint3{ -triNormal.x, -triNormal.y, -triNormal.z };
                }
                if (enforceNormalAngle && dot(triNormal, preferred) < minNormalDot) {
                    return;
                }

                float distSq = 0.0f;
                const RE::NiPoint3 candidate = closestPointOnTriangleToPoint(point, tri, distSq);
                if (distSq > maxDistSq || distSq >= bestDistSq) {
                    return;
                }

                float signedAlong = 0.0f;
                float lateral = 0.0f;
                if (!enforceNormalAngle) {
                    lateral = std::sqrt(distSq);
                    if (hasPreferredNormal) {
                        const RE::NiPoint3 toCandidate = sub(candidate, point);
                        signedAlong = dot(toCandidate, preferred);
                        const RE::NiPoint3 alongVec{ preferred.x * signedAlong, preferred.y * signedAlong,
                            preferred.z * signedAlong };
                        const RE::NiPoint3 lateralVec = sub(toCandidate, alongVec);
                        lateral = std::sqrt((std::max)(0.0f, dot(lateralVec, lateralVec)));
                    }
                }

                bestDistSq = distSq;
                bestIdx = static_cast<int>(i);
                bestPoint = candidate;
                bestNormal = triNormal;
                bestSignedAlong = signedAlong;
                bestLateral = lateral;
            };
            std::size_t tested = triangles.size();
            if (queryIndex) {
                tested =
                    queryIndex->visit(triangles, point, [&] { return (std::min)(maxDistSq, bestDistSq); }, testTriangle);
            } else {
                for (std::size_t i = 0; i < triangles.size(); ++i)
                    testTriangle(i);
            }
            performance_profiler::observeValue(performance_profiler::ValueMetric::MeshPointQueryTriangleTests, tested);

            if (bestIdx < 0) {
                return false;
            }

            populateGrabSurfaceHit(triangles[bestIdx], bestIdx, bestPoint, bestNormal, std::sqrt(bestDistSq),
                bestSignedAlong, bestLateral, outResult);
            return true;
        }
    }

    template <class TriangleRange>
    inline bool findClosestGrabPoint(const TriangleRange& triangles, const RE::NiPoint3& palmPos,
        const RE::NiPoint3& palmDir, float lateralWeight, float directionalWeight, GrabPoint& outResult,
        float behindPalmToleranceGameUnits = 0.0f, int* outRejectedBehindPalm = nullptr)
    {
        int bestIdx = -1;
        RE::NiPoint3 bestPos{};
        RE::NiPoint3 bestNormal{};
        float bestWeightedDist = 0.0f;
        float bestSignedAlong = 0.0f;
        float bestLateral = 0.0f;
        if (!detail::findClosestDirectionalTriangle(triangles.size(),
                [&](std::size_t i) -> decltype(auto) { return triangles[i]; }, palmPos, palmDir, lateralWeight,
                directionalWeight, behindPalmToleranceGameUnits, outRejectedBehindPalm, bestIdx, bestPos, bestNormal,
                bestWeightedDist, bestSignedAlong, bestLateral)) {
            return false;
        }
        outResult.position = bestPos;
        outResult.normal = bestNormal;
        outResult.triangleIndex = bestIdx;
        outResult.distance = bestWeightedDist;
        outResult.signedAlongPalmDistanceGameUnits = bestSignedAlong;
        outResult.lateralPalmDistanceGameUnits = bestLateral;
        return true;
    }

    inline bool findClosestGrabSurfaceHit(const std::vector<GrabSurfaceTriangleData>& triangles,
        const RE::NiPoint3& palmPos, const RE::NiPoint3& palmDir, float lateralWeight, float directionalWeight,
        GrabSurfaceHit& outResult, float behindPalmToleranceGameUnits = 0.0f, int* outRejectedBehindPalm = nullptr)
    {
        performance_profiler::ScopedTimer stageTimer(performance_profiler::Scope::MeshDirectionalQuery);
        performance_profiler::observeValue(performance_profiler::ValueMetric::MeshDirectionalQueryTriangles,
            triangles.size());

        int bestIdx = -1;
        RE::NiPoint3 bestPos{};
        RE::NiPoint3 bestNormal{};
        float bestWeightedDist = 0.0f;
        float bestSignedAlong = 0.0f;
        float bestLateral = 0.0f;
        if (!detail::findClosestDirectionalTriangle(triangles.size(),
                [&](std::size_t i) -> const TriangleData& { return triangles[i].triangle; }, palmPos, palmDir,
                lateralWeight, directionalWeight, behindPalmToleranceGameUnits, outRejectedBehindPalm, bestIdx, bestPos,
                bestNormal, bestWeightedDist, bestSignedAlong, bestLateral)) {
            return false;
        }
        detail::populateGrabSurfaceHit(triangles[bestIdx], bestIdx, bestPos, bestNormal,
            vector_math::length(sub(bestPos, palmPos)), bestSignedAlong, bestLateral, outResult);
        return true;
    }

    inline bool findClosestGrabSurfaceHitToPoint(const std::vector<GrabSurfaceTriangleData>& triangles,
        const RE::NiPoint3& point, const RE::NiPoint3& expectedNormal, float maxDistanceGameUnits,
        float maxNormalAngleDegrees, GrabSurfaceHit& outResult, const GrabSurfaceQueryIndex* queryIndex = nullptr)
    {
        return detail::findClosestGrabSurfaceHitToPointImpl(triangles, point, expectedNormal, true,
            maxNormalAngleDegrees, maxDistanceGameUnits, outResult, queryIndex);
    }

    inline bool findClosestGrabSurfaceHitToPointPositionOnly(const std::vector<GrabSurfaceTriangleData>& triangles,
        const RE::NiPoint3& point, const RE::NiPoint3& preferredNormal, float maxDistanceGameUnits,
        GrabSurfaceHit& outResult, const GrabSurfaceQueryIndex* queryIndex = nullptr)
    {
        return detail::findClosestGrabSurfaceHitToPointImpl(triangles, point, preferredNormal, false, 180.0f,
            maxDistanceGameUnits, outResult, queryIndex);
    }
}
