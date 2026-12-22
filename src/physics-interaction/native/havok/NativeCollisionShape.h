#pragma once

#include <cstdint>

namespace RE
{
    class NiAVObject;
    class hknpShape;
}

namespace rock::native_scene
{
    enum class CollisionShapeQueryStage : std::uint8_t
    {
        Node,
        CollisionObject,
        NativeDispatch,
        PhysicsSystem,
        Shape,
        Complete,
        Count,
    };

    struct CollisionShapeQueryResult
    {
        RE::hknpShape* shape{ nullptr };
        CollisionShapeQueryStage stage{ CollisionShapeQueryStage::Node };
    };

    [[nodiscard]] CollisionShapeQueryResult queryCollisionShape(RE::NiAVObject* node);
}
