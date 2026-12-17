#include "physics-interaction/grab/MeshGrab.h"

#include "RE/Bethesda/BSVisit.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/grab/SkinnedBoneOwner.h"
#include "physics-interaction/grenade/LooseMolotovVisualPolicy.h"
#include "physics-interaction/native/NativeMemory.h"

#include <memory>
#include <unordered_map>

namespace rock
{
    namespace
    {
        void appendSurfaceTriangle(std::vector<GrabSurfaceTriangleData>* outSurfaceTriangles,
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

        bool readTriShapeRawGeometry(RE::BSTriShape* triShape, TriShapeRawGeometry& out)
        {
            if (!triShape)
                return false;

            // Flame render geometry belongs to the armed-state visual, never to the
            // bottle's grab/finger surface. Preserve this reader's guarded boundary.
            const char* shapeName = nullptr;
            std::array<char, sizeof(loose_molotov_visual_policy::kVisualShapeName)> name{};
            if (!native_memory::tryReadField(triShape, offsetof(RE::NiObjectNET, name), shapeName))
                return false;
            if (shapeName && native_memory::guardedCopyFromMemory(shapeName, name.data(), name.size()) &&
                name.back() == '\0' && loose_molotov_visual_policy::isVisualOnlyShape(name.data()))
                return false;

            if (!native_memory::tryReadField(triShape, VROffset::rendererData, out.rendererData))
                return false;
            if (!out.rendererData)
                return false;

            if (!native_memory::tryReadField(triShape, VROffset::numTriangles, out.numTriangles) ||
                !native_memory::tryReadField(triShape, VROffset::numVertices, out.numVertices) ||
                !native_memory::tryReadField(triShape, VROffset::vertexDesc, out.vertexDesc))
                return false;
            if (out.numTriangles == 0 || out.numVertices == 0)
                return false;
            if (out.numTriangles > kMaxMeshExtractionTriangles)
                return false;

            void* triangleDataPtr = nullptr;
            if (!native_memory::tryReadField(out.rendererData, 0x10, triangleDataPtr))
                return false;
            if (!triangleDataPtr)
                return false;

            if (!native_memory::tryReadField(triangleDataPtr, 0x08, out.triangles) || !out.triangles)
                return false;

            const auto triangleBytes = static_cast<std::size_t>(out.numTriangles) * 3u * sizeof(std::uint16_t);
            return native_memory::pointerRangeLooksReadable(out.triangles, triangleBytes);
        }

        std::uint8_t* readStaticVertexBlock(void* rendererData)
        {
            if (!rendererData)
                return nullptr;

            void* vertexDataPtr = nullptr;
            if (!native_memory::tryReadField(rendererData, 0x08, vertexDataPtr))
                return nullptr;
            if (!vertexDataPtr)
                return nullptr;

            std::uint8_t* vertices = nullptr;
            return native_memory::tryReadField(vertexDataPtr, 0x08, vertices) ? vertices : nullptr;
        }

        bool vertexBufferRangeLooksReadable(const std::uint8_t* vertices, std::uint32_t vertexCount,
            std::uint32_t vertexStride)
        {
            if (!vertices || vertexCount == 0 || vertexStride == 0) {
                return false;
            }

            const auto byteCount = static_cast<std::size_t>(vertexCount) * static_cast<std::size_t>(vertexStride);
            return native_memory::pointerRangeLooksReadable(vertices, byteCount);
        }

        bool isDynamicTriShape(RE::BSTriShape* triShape)
        {
            if (!triShape)
                return false;
            std::uint8_t geometryType = 0;
            return native_memory::tryReadField(triShape, VROffset::geometryType, geometryType) &&
                geometryType == VROffset::kTypeBSDynamicTriShape;
        }

        RE::NiPoint3 readDynamicVertexPosition(const std::uint8_t* vertexBase)
        {
            const auto* hp = reinterpret_cast<const std::uint16_t*>(vertexBase);
            return RE::NiPoint3(halfToFloat(hp[0]), halfToFloat(hp[1]), halfToFloat(hp[2]));
        }

        class DynamicTriShapeVertexLock
        {
        public:
            explicit DynamicTriShapeVertexLock(RE::BSTriShape* triShape) : _shape(triShape)
            {
                if (!_shape)
                    return;

                using lock_t = std::uint8_t* (*)(void*);
                static REL::Relocation<lock_t> lock{ REL::Offset(VROffset::kFuncDynamicTriShapeLockVertices) };
                _vertices = lock(_shape);
                _locked = true;
            }

            ~DynamicTriShapeVertexLock()
            {
                if (!_locked || !_shape)
                    return;

                using unlock_t = int (*)(void*);
                static REL::Relocation<unlock_t> unlock{ REL::Offset(VROffset::kFuncDynamicTriShapeUnlockVertices) };
                unlock(_shape);
            }

            DynamicTriShapeVertexLock(const DynamicTriShapeVertexLock&) = delete;
            DynamicTriShapeVertexLock& operator=(const DynamicTriShapeVertexLock&) = delete;

            [[nodiscard]] const std::uint8_t* vertices() const noexcept { return _vertices; }

        private:
            RE::BSTriShape* _shape = nullptr;
            std::uint8_t* _vertices = nullptr;
            bool _locked = false;
        };

        int extractTrianglesFromDynamicTriShape(RE::BSTriShape* triShape, std::vector<TriangleData>& outTriangles,
            std::vector<GrabSurfaceTriangleData>* outSurfaceTriangles = nullptr,
            std::vector<TriangleData>* outLocalTriangles = nullptr)
        {
            performance_profiler::ScopedTimer stageTimer(performance_profiler::Scope::MeshDynamicExtraction);
            [[maybe_unused]] const char* shapeName = triShape->name.c_str() ? triShape->name.c_str() : "(null)";

            TriShapeRawGeometry geometry;
            if (!readTriShapeRawGeometry(triShape, geometry))
                return 0;

            std::uint32_t dynamicStride = static_cast<std::uint32_t>((geometry.vertexDesc >> 2) & 0x3C);
            if (dynamicStride < 6) {
                ROCK_LOG_WARN(MeshGrab, "Dynamic '{}': bad dynamic stride {}", shapeName, dynamicStride);
                return 0;
            }

            std::uint32_t dynamicDataSize = 0;
            if (!native_memory::tryReadField(triShape, VROffset::dynamicDataSize, dynamicDataSize)) {
                ROCK_LOG_WARN(MeshGrab, "Dynamic '{}': unreadable dynamic data size", shapeName);
                return 0;
            }
            std::uint64_t requiredBytes = static_cast<std::uint64_t>(dynamicStride) * geometry.numVertices;
            if (dynamicDataSize < requiredBytes) {
                ROCK_LOG_WARN(MeshGrab, "Dynamic '{}': vertex buffer too small (size={}, required={}, verts={}, stride={})",
                    shapeName, dynamicDataSize, requiredBytes, geometry.numVertices, dynamicStride);
                return 0;
            }

            DynamicTriShapeVertexLock lockedVertices(triShape);
            const std::uint8_t* verts = lockedVertices.vertices();
            if (!verts) {
                ROCK_LOG_WARN(MeshGrab, "Dynamic '{}': null dynamic vertex buffer", shapeName);
                return 0;
            }
            if (!vertexBufferRangeLooksReadable(verts, geometry.numVertices, dynamicStride)) {
                ROCK_LOG_WARN(MeshGrab, "Dynamic '{}': unreadable dynamic vertex buffer (verts={}, stride={})", shapeName,
                    geometry.numVertices, dynamicStride);
                return 0;
            }

            RE::NiTransform worldTransform = triShape->world;

            int added = 0;
            for (std::uint32_t i = 0; i < geometry.numTriangles; i++) {
                std::uint16_t i0 = geometry.triangles[i * 3 + 0];
                std::uint16_t i1 = geometry.triangles[i * 3 + 1];
                std::uint16_t i2 = geometry.triangles[i * 3 + 2];

                if (i0 >= geometry.numVertices || i1 >= geometry.numVertices || i2 >= geometry.numVertices) {
                    continue;
                }

                TriangleData localTriangle;
                localTriangle.v0 = readDynamicVertexPosition(verts + i0 * dynamicStride);
                localTriangle.v1 = readDynamicVertexPosition(verts + i1 * dynamicStride);
                localTriangle.v2 = readDynamicVertexPosition(verts + i2 * dynamicStride);
                TriangleData worldTriangle = localTriangle;
                worldTriangle.applyTransform(worldTransform);

                outTriangles.push_back(worldTriangle);
                if (outLocalTriangles) {
                    outLocalTriangles->push_back(localTriangle);
                }
                appendSurfaceTriangle(outSurfaceTriangles, worldTriangle, triShape, i, GrabSurfaceSourceKind::Dynamic);
                added++;
            }

            return added;
        }

        bool readVisibleTriangles(RE::BSTriShape* shape, std::uint32_t triangleCount,
            std::vector<std::uint8_t>& visible)
        {
            segment_visibility::VisibleRanges ranges{};
            if (!readVisibleTriangleRanges(shape, triangleCount, ranges))
                return false;
            if (ranges.count == 1 && ranges.ranges[0].first == 0 && ranges.ranges[0].count == triangleCount)
                return true;
            visible.assign(triangleCount, 0);
            for (std::size_t i = 0; i < ranges.count; ++i)
                std::fill_n(visible.begin() + ranges.ranges[i].first, ranges.ranges[i].count, 1);
            return true;
        }

        // The caller validates the buffers and visibility mask. Cache only vertices
        // referenced by admitted triangles; hidden/invalid triangles still do no work.
        int appendStaticMeshTriangles(const TriShapeRawGeometry& geometry, const std::uint8_t* vertices,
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
    }

    bool readVisibleTriangleRanges(RE::BSTriShape* shape, std::uint32_t triangleCount,
        segment_visibility::VisibleRanges& visible)
    {
        std::uint8_t type = 0;
        if (!native_memory::tryReadField(shape, VROffset::geometryType, type))
            return false;
        visible = {};
        if (type != 8) {
            visible.ranges[0] = { 0, triangleCount };
            visible.count = 1;
            visible.valid = true;
            return true;
        }
        // BSSubIndexTriShape constructor 141D56860 and accessor 141D571D0.
        static const bool verified = [] {
            constexpr std::array<std::uint8_t, 8> expected{ 0x48, 0x8B, 0x81, 0xB0, 0x01, 0x00, 0x00, 0xC3 };
            std::array<std::uint8_t, 8> live{};
            return native_memory::guardedCopyFromMemory(
                       reinterpret_cast<const void*>(REL::Module::get().base() + 0x1D571D0), live.data(),
                       live.size()) &&
                live == expected;
        }();
        void* data = nullptr;
        void* shared = nullptr;
        const segment_visibility::Segment* entries = nullptr;
        const std::uint32_t* rootMap = nullptr;
        std::uint32_t rootCount = 0, segmentCount = 0, specialRoot = 0, contiguousCount = 0;
        std::uint8_t contiguous = 0;
        if (!verified || !native_memory::tryReadField(shape, 0x1B0, data) || !data ||
            !native_memory::tryReadField(data, 0x10, shared) || !native_memory::tryReadField(data, 0x18, entries) ||
            !native_memory::tryReadField(data, 0x2C, rootCount) ||
            !native_memory::tryReadField(data, 0x30, segmentCount) ||
            !native_memory::tryReadField(data, 0x34, contiguousCount) ||
            !native_memory::tryReadField(data, 0x38, specialRoot) ||
            !native_memory::tryReadField(data, 0x3D, contiguous) || rootCount > segment_visibility::kMaxSegments ||
            segmentCount > segment_visibility::kMaxSegments || (segmentCount && !entries) ||
            (shared && !native_memory::tryReadField(shared, 0x18, rootMap))) {
            ROCK_LOG_SAMPLE_WARN(MeshGrab, 2000,
                "Mesh visibility rejected '{}': invalid segment arrays roots={} segments={}", shape->name.c_str(),
                rootCount, segmentCount);
            return false;
        }
        // Native render consumers 141DA03D0 and 142891340 use this optimized whole range.
        if (contiguous && contiguousCount) {
            if (contiguousCount > triangleCount)
                return false;
            visible.ranges[0] = { 0, contiguousCount };
            visible.count = 1;
            visible.valid = true;
            return true;
        }
        std::array<segment_visibility::Segment, segment_visibility::kMaxSegments> segments{};
        std::array<std::uint32_t, segment_visibility::kMaxSegments> roots{};
        if (segmentCount &&
            !native_memory::guardedCopyFromMemory(entries, segments.data(), segmentCount * sizeof(segments[0])))
            return false;
        for (std::uint32_t i = 0; i < rootCount; ++i) {
            auto index = i == specialRoot ? 0u : i;
            if (shared) {
                if (!rootMap || !native_memory::tryReadValue(rootMap + index, roots[i]))
                    return false;
            } else
                roots[i] = index;
        }
        const auto ranges =
            segment_visibility::resolve({ segments.data(), segmentCount }, { roots.data(), rootCount }, triangleCount);
        if (!ranges.valid) {
            ROCK_LOG_SAMPLE_WARN(MeshGrab, 2000, "Mesh visibility rejected '{}': invalid segment hierarchy/range",
                shape->name.c_str());
            return false;
        }
        visible = ranges;
        return true;
    }

    int extractTrianglesFromTriShape(RE::BSTriShape* triShape, std::vector<TriangleData>& outTriangles,
        std::vector<GrabSurfaceTriangleData>* outSurfaceTriangles, std::vector<TriangleData>* outLocalTriangles)
    {
        if (isDynamicTriShape(triShape)) {
            return extractTrianglesFromDynamicTriShape(triShape, outTriangles, outSurfaceTriangles, outLocalTriangles);
        }

        performance_profiler::ScopedTimer stageTimer(performance_profiler::Scope::MeshStaticExtraction);
        TriShapeRawGeometry geometry;
        if (!readTriShapeRawGeometry(triShape, geometry))
            return 0;

        std::uint32_t vtxStride = static_cast<std::uint32_t>(geometry.vertexDesc & 0xF) * 4;

        std::uint32_t posOffset = static_cast<std::uint32_t>((geometry.vertexDesc >> 2) & 0x3C);
        bool fullPrecision = ((geometry.vertexDesc >> 54) & 1) != 0;

        std::uint32_t minStride = fullPrecision ? (posOffset + 12) : (posOffset + 6);
        if (vtxStride < minStride)
            return 0;

        auto* verts = readStaticVertexBlock(geometry.rendererData);
        if (!verts)
            return 0;
        if (!vertexBufferRangeLooksReadable(verts, geometry.numVertices, vtxStride))
            return 0;

        RE::NiTransform worldTransform = triShape->world;

        std::vector<std::uint8_t> visibleTriangles;
        if (!readVisibleTriangles(triShape, geometry.numTriangles, visibleTriangles))
            return 0;
        return appendStaticMeshTriangles(geometry, verts, vtxStride, posOffset, fullPrecision, visibleTriangles,
            worldTransform, triShape, outTriangles, outSurfaceTriangles, outLocalTriangles);
    }

    bool isSkinned(RE::BSTriShape* triShape)
    {
        void* skinInst = nullptr;
        if (!native_memory::tryReadField(triShape, VROffset::skinInstance, skinInst)) {
            return false;
        }
        return skinInst != nullptr;
    }

    // Select work from visible, valid triangles before skinning. Every admitted
    // vertex still uses the same full blend; hidden or unreferenced data cannot

    int extractTrianglesFromSkinnedTriShape(RE::BSTriShape* triShape, std::vector<TriangleData>& outTriangles,
        std::vector<GrabSurfaceTriangleData>* outSurfaceTriangles, bool allowPositionOnlySkinnedSurface,
        std::vector<TriangleData>* outLocalTriangles, std::vector<TriangleData>* outPositionTriangles)
    {
        performance_profiler::ScopedTimer stageTimer(performance_profiler::Scope::MeshSkinnedExtraction);
        [[maybe_unused]] const char* shapeName = triShape->name.c_str() ? triShape->name.c_str() : "(null)";
        const bool dynamicSkinned = isDynamicTriShape(triShape);

        void* rendererData = nullptr;
        if (!native_memory::tryReadField(triShape, VROffset::rendererData, rendererData)) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': unreadable rendererData field", shapeName);
            return 0;
        }
        if (!rendererData) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': null rendererData", shapeName);
            return 0;
        }

        std::uint32_t numTris = 0;
        std::uint16_t numVerts = 0;
        std::uint64_t vtxDescRaw = 0;
        if (!native_memory::tryReadField(triShape, VROffset::numTriangles, numTris) ||
            !native_memory::tryReadField(triShape, VROffset::numVertices, numVerts) ||
            !native_memory::tryReadField(triShape, VROffset::vertexDesc, vtxDescRaw)) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': unreadable geometry fields", shapeName);
            return 0;
        }
        std::uint32_t vtxStride = static_cast<std::uint32_t>(vtxDescRaw & 0xF) * 4;

        std::uint32_t posOffset = static_cast<std::uint32_t>((vtxDescRaw >> 2) & 0x3C);
        bool fullPrecision = ((vtxDescRaw >> 54) & 1) != 0;

        std::uint32_t skinOffset = static_cast<std::uint32_t>((vtxDescRaw >> 26) & 0x3C);

        std::uint32_t minPosSize = fullPrecision ? (posOffset + 12) : (posOffset + 6);
        std::uint32_t minSkinEnd = skinOffset + 12;
        std::uint32_t minStride = dynamicSkinned ? minSkinEnd : (std::max)(minPosSize, minSkinEnd);
        if (numTris == 0 || numTris > kMaxMeshExtractionTriangles || numVerts == 0 || vtxStride < minStride) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': bad geometry (tris={}, verts={}, stride={}, minNeeded={})",
                shapeName, numTris, numVerts, vtxStride, minStride);
            return 0;
        }

        std::uint32_t dynamicStride = 0;
        if (dynamicSkinned) {
            dynamicStride = static_cast<std::uint32_t>((vtxDescRaw >> 2) & 0x3C);
            if (dynamicStride < 6) {
                ROCK_LOG_WARN(MeshGrab, "Skinned '{}': bad dynamic stride {}", shapeName, dynamicStride);
                return 0;
            }
        }

        void* vertexDataPtr = nullptr;
        void* triangleDataPtr = nullptr;
        if (!native_memory::tryReadField(rendererData, 0x08, vertexDataPtr) ||
            !native_memory::tryReadField(rendererData, 0x10, triangleDataPtr)) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': unreadable vertex/triangle data pointers", shapeName);
            return 0;
        }
        if (!vertexDataPtr || !triangleDataPtr) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': null vertex/triangle data", shapeName);
            return 0;
        }

        std::uint8_t* verts = nullptr;
        std::uint16_t* tris = nullptr;
        if (!native_memory::tryReadField(vertexDataPtr, 0x08, verts) ||
            !native_memory::tryReadField(triangleDataPtr, 0x08, tris)) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': unreadable CPU buffer pointers", shapeName);
            return 0;
        }
        if (!verts || !tris) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': null CPU buffers", shapeName);
            return 0;
        }
        if (!vertexBufferRangeLooksReadable(verts, numVerts, vtxStride) ||
            !native_memory::pointerRangeLooksReadable(tris,
                static_cast<std::size_t>(numTris) * 3u * sizeof(std::uint16_t))) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': unreadable CPU buffers (tris={}, verts={}, stride={})", shapeName,
                numTris, numVerts, vtxStride);
            return 0;
        }

        std::uint32_t dynamicDataSize = 0;
        if (dynamicSkinned && !native_memory::tryReadField(triShape, VROffset::dynamicDataSize, dynamicDataSize)) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': unreadable dynamic data size", shapeName);
            return 0;
        }
        const std::uint64_t requiredDynamicBytes = static_cast<std::uint64_t>(dynamicStride) * numVerts;
        if (dynamicSkinned && dynamicDataSize < requiredDynamicBytes) {
            ROCK_LOG_WARN(MeshGrab,
                "Skinned '{}': dynamic vertex buffer too small (size={}, required={}, verts={}, stride={})", shapeName,
                dynamicDataSize, requiredDynamicBytes, numVerts, dynamicStride);
            return 0;
        }

        DynamicTriShapeVertexLock dynamicVertexLock(dynamicSkinned ? triShape : nullptr);
        const std::uint8_t* dynamicVerts = dynamicVertexLock.vertices();
        if (dynamicSkinned && !dynamicVerts) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': null dynamic vertex buffer", shapeName);
            return 0;
        }
        if (dynamicSkinned && !vertexBufferRangeLooksReadable(dynamicVerts, numVerts, dynamicStride)) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': unreadable dynamic vertex buffer (verts={}, stride={})", shapeName,
                numVerts, dynamicStride);
            return 0;
        }

        RE::BSSkin::Instance* skinInst = nullptr;
        if (!native_memory::tryReadField(triShape, VROffset::skinInstance, skinInst)) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': unreadable skinInstance field", shapeName);
            return 0;
        }
        if (!skinInst) {
            ROCK_LOG_WARN(MeshGrab, "Skinned '{}': null skinInstance (should not happen)", shapeName);
            return 0;
        }

        // Verify the live image before using the corrected native skin layout.
        if (!nativeSkinLayoutVerified())
            return 0;

        std::uint32_t boneCount = 0, nodeCount = 0, bindCount = 0;
        RE::NiAVObject** boneNodes = nullptr;
        const RE::NiTransform** worldTransforms = nullptr;
        void* boneData = nullptr;
        const char* skinToBoneArray = nullptr;
        const char* extraScales = nullptr;
        RE::NiAVObject* skinRoot = nullptr;
        if (!native_memory::tryReadField(skinInst, BSSkinOffset::worldTransformCount, boneCount) ||
            !native_memory::tryReadField(skinInst, BSSkinOffset::bonesCount, nodeCount) || boneCount == 0 ||
            boneCount > 512 || nodeCount > boneCount ||
            !native_memory::tryReadField(skinInst, BSSkinOffset::bonesData, boneNodes) ||
            !native_memory::tryReadField(skinInst, BSSkinOffset::worldTransforms, worldTransforms) ||
            !native_memory::tryReadField(skinInst, BSSkinOffset::boneData, boneData) ||
            !native_memory::tryReadField(boneData, BSSkinOffset::transformArrayData, skinToBoneArray) ||
            !native_memory::tryReadField(boneData, BSSkinOffset::transformArrayCount, bindCount) ||
            bindCount < boneCount || bindCount > 512 || !worldTransforms || !skinToBoneArray ||
            !native_memory::tryReadField(skinInst, 0x48, skinRoot) ||
            !native_memory::tryReadField(skinInst, BSSkinOffset::extraScale, extraScales)) {
            ROCK_LOG_SAMPLE_WARN(MeshGrab, 2000,
                "Skinned '{}': invalid live palette arrays nodes={} worlds={} binds={}", shapeName, nodeCount,
                boneCount, bindCount);
            return 0;
        }

        std::vector<std::uint8_t> visibleTriangles;
        if (!readVisibleTriangles(triShape, numTris, visibleTriangles))
            return 0;
        const auto referencedVertices =
            referencedMeshVertices({ tris, static_cast<std::size_t>(numTris) * 3 }, numVerts, visibleTriangles);
        const auto referencedBones = referencedSkinBones(verts, vtxStride, skinOffset, referencedVertices, boneCount);
        const auto evaluatedVertices = std::count(referencedVertices.begin(), referencedVertices.end(), 1);
        performance_profiler::observeValue(performance_profiler::ValueMetric::MeshSkinnedVerticesSource, numVerts);
        performance_profiler::observeValue(performance_profiler::ValueMetric::MeshSkinnedVerticesEvaluated,
            evaluatedVertices);
        performance_profiler::observeValue(performance_profiler::ValueMetric::MeshSkinnedBonesSource, boneCount);
        performance_profiler::observeValue(performance_profiler::ValueMetric::MeshSkinnedBonesEvaluated,
            std::count(referencedBones.begin(), referencedBones.end(), 1));
        if (evaluatedVertices == 0)
            return 0;

        struct BoneCombined
        {
            skinned_surface_math::Affine matrix{};
            bool valid = false;
        };

        std::vector<BoneCombined> boneTransforms(boneCount);
        std::vector<RE::NiAVObject*> boneNodesByIndex(boneCount, nullptr);
        std::uint32_t invalidBoneNodePointers = 0;
        std::uint32_t invalidBoneTransforms = 0;
        for (std::uint32_t b = 0; b < boneCount; ++b) {
            if (!referencedBones[b])
                continue;
            const RE::NiTransform* worldTransform = nullptr;
            skinned_surface_math::Transform boneWorld{}, skinToBone{};
            std::array<float, 3> extraScale{};
            if (!native_memory::tryReadValue(worldTransforms + b, worldTransform) || !worldTransform ||
                !native_memory::guardedCopyFromMemory(worldTransform, boneWorld.data(), sizeof(boneWorld)) ||
                !native_memory::guardedCopyFromMemory(skinToBoneArray + b * 0x50 + 0x10, skinToBone.data(),
                    sizeof(skinToBone)) ||
                (extraScales &&
                    !native_memory::guardedCopyFromMemory(extraScales + b * 0x10, extraScale.data(),
                        sizeof(extraScale))) ||
                !skinned_surface_math::worldFromSkin(boneWorld, skinToBone, extraScale, boneTransforms[b].matrix)) {
                ++invalidBoneTransforms;
                continue;
            }
            boneTransforms[b].valid = true;
            RE::NiAVObject* boneNode = nullptr;
            if (b < nodeCount && boneNodes && native_memory::tryReadValue(boneNodes + b, boneNode) && boneNode &&
                native_memory::pointerRangeLooksReadable(boneNode, sizeof(RE::NiAVObject))) {
                boneNodesByIndex[b] = boneNode;
            } else {
                boneNodesByIndex[b] = resolveFlattenedSkinBoneOwner(skinRoot, worldTransform);
                if (!boneNodesByIndex[b])
                    ++invalidBoneNodePointers;
            }
        }

        ROCK_LOG_DEBUG(MeshGrab,
            "Skinned '{}': extracting {} tris, {} verts, {} bones (stride={}, skinOff={}, fullPrec={}, dynamic={})",
            shapeName, numTris, numVerts, boneCount, vtxStride, skinOffset, fullPrecision ? 1 : 0,
            dynamicSkinned ? 1 : 0);

        std::vector<RE::NiPoint3> worldVerts(numVerts);
        std::vector<RE::NiPoint3> dynamicLocalVerts;
        if (dynamicSkinned && outLocalTriangles) {
            dynamicLocalVerts.resize(numVerts);
        }
        std::vector<std::uint8_t> worldVertexValid(numVerts, 0);
        std::vector<std::uint8_t> positionValid(outPositionTriangles ? numVerts : 0, 0);
        std::vector<std::uint8_t> vertexSkinInfluencesValid(numVerts, 0);
        std::vector<std::array<GrabSurfaceVertexInfluence, 4>> vertexInfluences(numVerts);
        std::uint32_t invalidSkinnedVertices = 0;
        std::uint32_t positionOnlySkinnedVertices = 0;
        for (std::uint16_t vi = 0; vi < numVerts; vi++) {
            if (!referencedVertices[vi])
                continue;
            const std::uint8_t* vtx = verts + vi * vtxStride;

            const RE::NiPoint3 bindPos = dynamicSkinned ? readDynamicVertexPosition(dynamicVerts + vi * dynamicStride)
                                                        : readVertexPosition(vtx, posOffset, fullPrecision);

            const std::uint8_t* idxPtr = vtx + skinOffset + 8;
            std::uint8_t bi0 = idxPtr[0];
            std::uint8_t bi1 = idxPtr[1];
            std::uint8_t bi2 = idxPtr[2];
            std::uint8_t bi3 = idxPtr[3];

            const auto weights = skinVertexWeights(vtx, skinOffset);
            std::array<const skinned_surface_math::Affine*, 4> weightedMatrices{};
            std::uint8_t indices[4] = { bi0, bi1, bi2, bi3 };

            float validWeight = 0.0f;
            bool missingWeightedBone = false;
            bool hasWeightedBoneInfluence = false;
            bool completeBoneOwners = true;
            for (int k = 0; k < 4; k++) {
                float w = weights[k];
                if (!std::isfinite(w) || w <= 0.0f)
                    continue;

                std::uint8_t bIdx = indices[k];
                if (bIdx >= boneCount) {
                    missingWeightedBone = true;
                    continue;
                }
                if (!boneTransforms[bIdx].valid) {
                    missingWeightedBone = true;
                    continue;
                }
                weightedMatrices[k] = &boneTransforms[bIdx].matrix;
                validWeight += w;
                hasWeightedBoneInfluence = hasWeightedBoneInfluence || boneNodesByIndex[bIdx] != nullptr;
                completeBoneOwners = completeBoneOwners && boneNodesByIndex[bIdx] != nullptr;
                vertexInfluences[vi][k] = GrabSurfaceVertexInfluence{ boneNodesByIndex[bIdx], w };
            }

            if (missingWeightedBone || validWeight <= 0.00001f ||
                !skinned_surface_math::blendVertex(weightedMatrices, weights, bindPos, triShape->world.translate,
                    worldVerts[vi])) {
                ++invalidSkinnedVertices;
                continue;
            }
            if (outPositionTriangles) {
                positionValid[vi] = 1;
            }
            if (dynamicSkinned && outLocalTriangles) {
                dynamicLocalVerts[vi] = transform_math::worldPointToLocal(triShape->world, worldVerts[vi]);
            }
            if (hasWeightedBoneInfluence && completeBoneOwners) {
                vertexSkinInfluencesValid[vi] = 1;
            } else {
                ++positionOnlySkinnedVertices;
                if (outSurfaceTriangles && !allowPositionOnlySkinnedSurface)
                    continue;
            }
            worldVertexValid[vi] = 1;
        }

        // Surface extraction shares the influence table with this shape's
        // triangles instead of copying three vertices' worth into each.
        std::shared_ptr<GrabSurfaceSkin> surfaceSkin;
        if (outSurfaceTriangles) {
            surfaceSkin = std::make_shared<GrabSurfaceSkin>();
            surfaceSkin->vertices = std::move(vertexInfluences);
        }

        int added = 0;
        std::uint32_t skippedInvalidVertexTriangles = 0;
        for (std::uint32_t i = 0; i < numTris; i++) {
            if (!visibleTriangles.empty() && !visibleTriangles[i])
                continue;
            std::uint16_t i0 = tris[i * 3 + 0];
            std::uint16_t i1 = tris[i * 3 + 1];
            std::uint16_t i2 = tris[i * 3 + 2];

            if (i0 >= numVerts || i1 >= numVerts || i2 >= numVerts)
                continue;
            if (outPositionTriangles && positionValid[i0] && positionValid[i1] && positionValid[i2]) {
                TriangleData positionTriangle;
                positionTriangle.v0 = worldVerts[i0];
                positionTriangle.v1 = worldVerts[i1];
                positionTriangle.v2 = worldVerts[i2];
                outPositionTriangles->push_back(positionTriangle);
            }
            if (!worldVertexValid[i0] || !worldVertexValid[i1] || !worldVertexValid[i2]) {
                ++skippedInvalidVertexTriangles;
                continue;
            }

            TriangleData tri;
            tri.v0 = worldVerts[i0];
            tri.v1 = worldVerts[i1];
            tri.v2 = worldVerts[i2];

            outTriangles.push_back(tri);
            if (dynamicSkinned && outLocalTriangles) {
                outLocalTriangles->push_back(TriangleData{
                    .v0 = dynamicLocalVerts[i0],
                    .v1 = dynamicLocalVerts[i1],
                    .v2 = dynamicLocalVerts[i2],
                });
            }
            const bool completeVertexInfluences =
                vertexSkinInfluencesValid[i0] && vertexSkinInfluencesValid[i1] && vertexSkinInfluencesValid[i2];
            appendSurfaceTriangle(outSurfaceTriangles, tri, triShape, i, GrabSurfaceSourceKind::Skinned,
                completeVertexInfluences ? &surfaceSkin : nullptr, { i0, i1, i2 });
            added++;
        }

        if (invalidBoneNodePointers != 0 || invalidBoneTransforms != 0 || invalidSkinnedVertices != 0 ||
            skippedInvalidVertexTriangles != 0) {
            ROCK_LOG_SAMPLE_WARN(MeshGrab, 2000,
                "Skinned '{}': skipped invalid data bonePtrs={} boneTransforms={} vertices={} triangles={}", shapeName,
                invalidBoneNodePointers, invalidBoneTransforms, invalidSkinnedVertices, skippedInvalidVertexTriangles);
        }
        ROCK_LOG_DEBUG(MeshGrab, "Skinned '{}': extracted {} triangles (positionOnlyVertices={})", shapeName, added,
            positionOnlySkinnedVertices);
        return added;
    }

    namespace
    {
        void extractShapeTriangles(RE::BSTriShape* triShape, std::vector<TriangleData>& outTriangles,
            std::vector<GrabSurfaceTriangleData>* outSurfaceTriangles, MeshExtractionStats* stats,
            bool allowPositionOnlySkinnedSurface, std::vector<TriangleData>* outPositionTriangles = nullptr)
        {
            if (!triShape) {
                return;
            }

            if (stats) {
                stats->visitedShapes++;
            }

            const auto before = outTriangles.size();
            const bool dynamic = isDynamicTriShape(triShape);
            const bool skinned = isSkinned(triShape);

            if (skinned) {
                if (stats) {
                    stats->skinnedShapes++;
                }
                extractTrianglesFromSkinnedTriShape(triShape, outTriangles, outSurfaceTriangles,
                    allowPositionOnlySkinnedSurface, nullptr, outPositionTriangles);
                const auto added = static_cast<std::uint32_t>(outTriangles.size() - before);
                if (stats) {
                    stats->skinnedTriangles += added;
                    if (dynamic && added == 0) {
                        stats->dynamicSkinnedSkipped++;
                    }
                }
            } else if (dynamic) {
                if (stats) {
                    stats->dynamicShapes++;
                }
                extractTrianglesFromTriShape(triShape, outTriangles, outSurfaceTriangles);
                if (stats) {
                    stats->dynamicTriangles += static_cast<std::uint32_t>(outTriangles.size() - before);
                }
            } else {
                if (stats) {
                    stats->staticShapes++;
                }
                extractTrianglesFromTriShape(triShape, outTriangles, outSurfaceTriangles);
                if (stats) {
                    stats->staticTriangles += static_cast<std::uint32_t>(outTriangles.size() - before);
                }
            }

            // Only a skinned surface read drops triangles; the other kinds give
            // the position reader the same triangles they appended.
            if (outPositionTriangles && !skinned) {
                outPositionTriangles->insert(outPositionTriangles->end(),
                    outTriangles.begin() + static_cast<std::ptrdiff_t>(before), outTriangles.end());
            }

            if (stats && outTriangles.size() == before) {
                stats->emptyShapes++;
            }
        }

        void extractSurfaceTrianglesFromTriShape(RE::BSTriShape* triShape, std::vector<TriangleData>& outTriangles,
            std::vector<GrabSurfaceTriangleData>& outSurfaceTriangles, MeshExtractionStats* stats,
            bool allowPositionOnlySkinnedSurface, std::vector<TriangleData>* outPositionTriangles = nullptr)
        {
            extractShapeTriangles(triShape, outTriangles, &outSurfaceTriangles, stats,
                allowPositionOnlySkinnedSurface, outPositionTriangles);
        }

        bool surfaceShapeFiltered(const RE::BSTriShape* triShape, SurfaceShapeFilter notSurface,
            MeshExtractionStats* stats)
        {
            if (!notSurface || !notSurface(triShape))
                return false;
            if (stats)
                stats->filteredShapes++;
            return true;
        }

        void extractAllSurfaceTrianglesWithScenegraphVisitor(RE::NiAVObject* root,
            std::vector<TriangleData>& outTriangles, std::vector<GrabSurfaceTriangleData>& outSurfaceTriangles,
            MeshExtractionStats* stats = nullptr, bool allowPositionOnlySkinnedSurface = false,
            SurfaceShapeFilter notSurface = nullptr)
        {
            if (!root) {
                return;
            }

            /*
             * Some loaded objects expose render geometry through the engine geometry
             * visitor even when the selected root node itself is culled or otherwise
             * not useful to the hand-rolled NiNode walk. Keep this as a zero-triangle
             * recovery path so strict grab still requires real render geometry.
             */
            RE::BSVisit::TraverseScenegraphGeometries(root, [&](RE::BSGeometry* geometry) -> RE::BSVisit::BSVisitControl {
                if (!geometry) {
                    return RE::BSVisit::BSVisitControl::kContinue;
                }

                auto* triShape = geometry->IsTriShape();
                if (!triShape) {
                    return RE::BSVisit::BSVisitControl::kContinue;
                }

                if (triShape->flags.flags & 1) {
                    return RE::BSVisit::BSVisitControl::kContinue;
                }
                if (surfaceShapeFiltered(triShape, notSurface, stats)) {
                    return RE::BSVisit::BSVisitControl::kContinue;
                }

                extractSurfaceTrianglesFromTriShape(triShape, outTriangles, outSurfaceTriangles, stats,
                    allowPositionOnlySkinnedSurface);
                return RE::BSVisit::BSVisitControl::kContinue;
            });
        }

        void extractBoundedSurfaceTrianglesRecursive(RE::NiAVObject* root, std::vector<TriangleData>& outTriangles,
            std::vector<GrabSurfaceTriangleData>& outSurfaceTriangles, int maxDepth, std::uint32_t maxShapes,
            std::uint32_t maxTriangles, BoundedSurfaceMeshExtraction& result, bool allowPositionOnlySkinnedSurface = false)
        {
            if (!root || maxDepth <= 0 || maxShapes == 0 || maxTriangles == 0) {
                return;
            }
            if (result.visitedNodes >= 4096) {
                result.nodeBudgetExceeded = true;
                return;
            }
            ++result.visitedNodes;
            if (root->flags.flags & 1) {
                return;
            }
            if (auto* triShape = root->IsTriShape()) {
                if (result.nodeBudgetExceeded || result.candidateShapes >= maxShapes) {
                    result.shapeBudgetExceeded = true;
                    return;
                }
                ++result.candidateShapes;

                TriShapeRawGeometry geometry{};
                if (!readTriShapeRawGeometry(triShape, geometry)) {
                    ++result.stats.emptyShapes;
                    return;
                }
                const std::uint32_t remaining =
                    result.examinedTriangles < maxTriangles ? maxTriangles - result.examinedTriangles : 0;
                if (geometry.numTriangles > remaining) {
                    result.triangleBudgetExceeded = true;
                    return;
                }

                result.examinedTriangles += geometry.numTriangles;
                extractSurfaceTrianglesFromTriShape(triShape, outTriangles, outSurfaceTriangles, &result.stats,
                    allowPositionOnlySkinnedSurface);
                return;
            }

            auto* node = root->IsNode();
            if (!node) {
                return;
            }
            auto& children = node->GetRuntimeData().children;
            for (auto index = decltype(children.size()){ 0 }; index < children.size(); ++index) {
                if (result.nodeBudgetExceeded)
                    return;
                if (result.candidateShapes >= maxShapes) {
                    result.shapeBudgetExceeded = true;
                    return;
                }
                auto* child = children[index].get();
                if (!child) {
                    continue;
                }
                extractBoundedSurfaceTrianglesRecursive(child, outTriangles, outSurfaceTriangles, maxDepth - 1, maxShapes,
                    maxTriangles, result, allowPositionOnlySkinnedSurface);
            }
        }
    }

    void extractAllTriangles(RE::NiAVObject* root, std::vector<TriangleData>& outTriangles, int maxDepth,
        MeshExtractionStats* stats)
    {
        if (!root || maxDepth <= 0)
            return;

        if (root->flags.flags & 1)
            return;

        if (auto* triShape = root->IsTriShape()) {
            extractShapeTriangles(triShape, outTriangles, nullptr, stats, false);
            return;
        }

        if (auto* niNode = root->IsNode()) {
            auto& kids = niNode->GetRuntimeData().children;
            for (auto i = decltype(kids.size()){ 0 }; i < kids.size(); i++) {
                if (auto* kid = kids[i].get())
                    extractAllTriangles(kid, outTriangles, maxDepth - 1, stats);
            }
        }
    }

    void extractAllSurfaceTrianglesRecursive(RE::NiAVObject* root, std::vector<TriangleData>& outTriangles,
        std::vector<GrabSurfaceTriangleData>& outSurfaceTriangles, int maxDepth, MeshExtractionStats* stats,
        bool allowPositionOnlySkinnedSurface, std::vector<TriangleData>* outPositionTriangles,
        SurfaceShapeFilter notSurface)
    {
        if (!root || maxDepth <= 0)
            return;

        if (root->flags.flags & 1)
            return;

        auto* triShape = root->IsTriShape();
        if (triShape) {
            if (surfaceShapeFiltered(triShape, notSurface, stats))
                return;
            extractSurfaceTrianglesFromTriShape(triShape, outTriangles, outSurfaceTriangles, stats,
                allowPositionOnlySkinnedSurface, outPositionTriangles);
            return;
        }

        auto* niNode = root->IsNode();
        if (niNode) {
            auto& kids = niNode->GetRuntimeData().children;
            for (auto i = decltype(kids.size()){ 0 }; i < kids.size(); i++) {
                auto* kid = kids[i].get();
                if (kid)
                    extractAllSurfaceTrianglesRecursive(kid, outTriangles, outSurfaceTriangles, maxDepth - 1, stats,
                        allowPositionOnlySkinnedSurface, outPositionTriangles, notSurface);
            }
        }
    }

    void extractAllSurfaceTriangles(RE::NiAVObject* root, std::vector<TriangleData>& outTriangles,
        std::vector<GrabSurfaceTriangleData>& outSurfaceTriangles, int maxDepth, MeshExtractionStats* stats,
        bool allowPositionOnlySkinnedSurface, SurfaceShapeFilter notSurface)
    {
        const auto beforeTriangles = outTriangles.size();
        extractAllSurfaceTrianglesRecursive(root, outTriangles, outSurfaceTriangles, maxDepth, stats,
            allowPositionOnlySkinnedSurface, nullptr, notSurface);
        if (outTriangles.size() != beforeTriangles || !root || maxDepth <= 0) {
            return;
        }

        extractAllSurfaceTrianglesWithScenegraphVisitor(root, outTriangles, outSurfaceTriangles, stats,
            allowPositionOnlySkinnedSurface, notSurface);
    }

    BoundedSurfaceMeshExtraction extractBoundedSurfaceTriangles(RE::NiAVObject* root,
        std::vector<TriangleData>& outTriangles, std::vector<GrabSurfaceTriangleData>& outSurfaceTriangles,
        int maxDepth, std::uint32_t maxShapes, std::uint32_t maxTriangles, bool allowPositionOnlySkinnedSurface)
    {
        BoundedSurfaceMeshExtraction result{};
        extractBoundedSurfaceTrianglesRecursive(root, outTriangles, outSurfaceTriangles, maxDepth, maxShapes,
            maxTriangles, result, allowPositionOnlySkinnedSurface);
        return result;
    }
}
