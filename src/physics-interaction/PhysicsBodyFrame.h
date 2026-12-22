#pragma once

#include <cmath>
#include <cstdint>
#include <format>

#include "RE/NetImmerse/NiPoint.h"
#include "physics-interaction/VectorMath.h"

namespace rock::body_frame
{
    // Body/shape frame != motion frame (motion origin is COM, axes are principal inertia).
    inline constexpr std::uint32_t kFreeMotionIndex = 0x7FFF'FFFF;
    inline constexpr std::uint32_t kInvalidBodyId = 0x7FFF'FFFF;
    inline constexpr std::uint32_t kMaxReadableBodyIndex = 0x000F'FFFF;

    enum class BodyFrameSource : std::uint8_t
    {
        BodyTransform = 0,
        MotionCenterOfMass,
        OwnerNode,
        ContactPoint,
        None
    };

    struct BodyFrameAnchor
    {
        RE::NiPoint3 position{};
        BodyFrameSource source{ BodyFrameSource::None };
    };

    inline bool hasUsableMotionIndex(std::uint32_t motionIndex)
    {
        return motionIndex > 0 && motionIndex < kFreeMotionIndex;
    }

    inline bool motionSlotCanBeRead(std::uint32_t motionIndex, std::uint32_t slotCount, std::uint32_t capacityAndFlags)
    {
        const auto capacity = capacityAndFlags & 0x3FFF'FFFFu;
        return hasUsableMotionIndex(motionIndex) && motionIndex < slotCount && slotCount <= capacity &&
            capacity <= kMaxReadableBodyIndex + 1u;
    }

    inline bool bodySlotCanBeRead(std::uint32_t bodyId, std::uint32_t highWaterMark)
    {
        return bodyId != kInvalidBodyId && bodyId <= kMaxReadableBodyIndex && highWaterMark <= kMaxReadableBodyIndex &&
            bodyId <= highWaterMark;
    }

    inline BodyFrameAnchor chooseSelectionDistanceAnchor(bool hasContactPoint, const RE::NiPoint3& contactPoint,
        bool hasBodyTransform, const RE::NiPoint3& bodyTransform, bool hasOwnerNode, const RE::NiPoint3& ownerNode,
        bool hasMotionCenterOfMass, const RE::NiPoint3& motionCenterOfMass)
    {
        if (hasContactPoint) {
            return BodyFrameAnchor{ contactPoint, BodyFrameSource::ContactPoint };
        }
        if (hasBodyTransform) {
            return BodyFrameAnchor{ bodyTransform, BodyFrameSource::BodyTransform };
        }
        if (hasOwnerNode) {
            return BodyFrameAnchor{ ownerNode, BodyFrameSource::OwnerNode };
        }
        if (hasMotionCenterOfMass) {
            return BodyFrameAnchor{ motionCenterOfMass, BodyFrameSource::MotionCenterOfMass };
        }
        return BodyFrameAnchor{ RE::NiPoint3{}, BodyFrameSource::None };
    }

    using vector_math::distance;
}
