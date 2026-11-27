#pragma once

/*
 * hknpShape.h is not self-contained: it uses hkVector4f,
 * hknpCollisionQueryCollector, and hkContainerHeapAllocator without
 * declaring them. Production translation units receive them transitively;
 * standalone consumers (policy tests) compile this header first, so declare
 * the missing names here with their exact library tags before including it.
 */
namespace RE
{
    class hkVector4f;
    class hknpCollisionQueryCollector;
    struct hkContainerHeapAllocator;
}

#include "RE/Havok/hknpShape.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace rock::havok_compound_shape_builder
{
    [[nodiscard]] constexpr std::uint8_t compoundShapeKeyBitCount(std::size_t childCount) noexcept
    {
        std::uint8_t bits = 0;
        do {
            ++bits;
            childCount >>= 1;
        } while (childCount != 0);
        return bits;
    }

    [[nodiscard]] constexpr std::optional<std::uint16_t> decodeTopLevelCompoundInstanceId(std::uint32_t shapeKey,
        std::uint8_t bitCount) noexcept
    {
        if (shapeKey == 0xFFFF'FFFFu || bitCount == 0 || bitCount >= 32) {
            return std::nullopt;
        }
        return static_cast<std::uint16_t>(shapeKey >> (32u - bitCount));
    }

    /*
     * PAPER reload bodies need one generated body for one authored part even
     * when the point cloud must be split into several convex children. Ghidra
     * verification on FO4VR shows Bethesda's own static-compound constructor
     * builds the required child storage, references, bounds, and tree data, so
     * ROCK exposes only the native construction path here instead of writing
     * hknpStaticCompoundShape internals by hand.
     */
    struct alignas(16) Vector4
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        float w = 0.0f;
        bool operator==(const Vector4&) const = default;
    };

    struct alignas(16) ChildTransform
    {
        Vector4 column0{ 1.0f, 0.0f, 0.0f, 0.0f };
        Vector4 column1{ 0.0f, 1.0f, 0.0f, 0.0f };
        Vector4 column2{ 0.0f, 0.0f, 1.0f, 0.0f };
        Vector4 translation{ 0.0f, 0.0f, 0.0f, 1.0f };
        Vector4 scale{ 1.0f, 1.0f, 1.0f, 1.0f };
        int scaleMode = 0;
        bool operator==(const ChildTransform&) const = default;
    };

    struct CompoundChild
    {
        const RE::hknpShape* shape = nullptr;
        ChildTransform transform;
    };

    inline constexpr std::size_t kMaxStaticCompoundChildren = 0x7FFE;

    RE::hknpShape* buildStaticCompoundShape(std::span<const CompoundChild> children) noexcept;

    /*
     * A compound the engine built, such as a character controller's hull and
     * bumper, is edited the way the engine edits it: the child record is
     * copied, changed and submitted through updateInstances. These two calls
     * read the live child records and replace one child's shape; the child
     * keeps its transform, scale, flags and tag, and the compound takes its
     * own reference to the new shape. A child can also be switched off: it
     * stays in the compound and collides with nothing. Frame thread.
     */
    struct NativeCompoundChild
    {
        std::int16_t instanceIndex = -1;
        const RE::hknpShape* shape = nullptr;
        ChildTransform transform;
        bool enabled = true;
    };

    // Number of children written; 0 when the compound cannot be read or has
    // more live children than `out` holds.
    [[nodiscard]] std::size_t readDynamicCompoundChildren(const RE::hknpShape* compound,
        std::span<NativeCompoundChild> out) noexcept;

    [[nodiscard]] bool replaceDynamicCompoundChildShape(RE::hknpShape* compound, std::int16_t instanceIndex,
        const RE::hknpShape* newChild) noexcept;

    [[nodiscard]] bool setDynamicCompoundChildEnabled(RE::hknpShape* compound, std::int16_t instanceIndex,
        bool enabled) noexcept;

    struct DynamicCompoundUpdateResult
    {
        bool succeeded = false;
        std::size_t changedChildCount = 0;
    };

    struct HavokShapeRelease
    {
        void operator()(RE::hknpShape* shape) const noexcept;
    };

    /*
     * Owns one FO4VR hknpDynamicCompoundShape and the stable instance IDs
     * returned by its native constructor. Child shapes are referenced by the
     * compound itself. The retained instance records are non-owning templates
     * used to submit transform-only changes through the native
     * updateInstances contract without allocating in the physics callback.
     */
    class DynamicCompoundShape
    {
    public:
        DynamicCompoundShape() = default;
        DynamicCompoundShape(const DynamicCompoundShape&) = delete;
        DynamicCompoundShape& operator=(const DynamicCompoundShape&) = delete;
        DynamicCompoundShape(DynamicCompoundShape&&) noexcept = default;
        DynamicCompoundShape& operator=(DynamicCompoundShape&&) noexcept = default;
        ~DynamicCompoundShape() = default;

        [[nodiscard]] bool create(std::span<const CompoundChild> children) noexcept;
        [[nodiscard]] DynamicCompoundUpdateResult updateTransforms(std::span<const ChildTransform> transforms) noexcept;
        void reset() noexcept;

        [[nodiscard]] RE::hknpShape* get() const noexcept { return _shape.get(); }

        [[nodiscard]] std::size_t childCount() const noexcept { return _instances.size(); }

        [[nodiscard]] std::optional<std::size_t> tryResolveChildIndex(std::uint32_t shapeKey) const noexcept;

        [[nodiscard]] std::uint8_t shapeKeyBitCount() const noexcept { return _shapeKeyBitCount; }

        [[nodiscard]] explicit operator bool() const noexcept { return _shape != nullptr; }

    private:
        struct alignas(16) ShapeInstanceStorage
        {
            std::array<std::byte, 0x80> bytes{};
        };

        std::unique_ptr<RE::hknpShape, HavokShapeRelease> _shape;
        std::vector<ShapeInstanceStorage> _instances;
        std::vector<std::int16_t> _instanceIds;
        std::vector<ChildTransform> _lastTransforms;
        std::vector<ShapeInstanceStorage> _updateInstances;
        std::vector<std::int16_t> _updateIds;
        std::uint8_t _shapeKeyBitCount = 0;
    };
}
