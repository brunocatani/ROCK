#pragma once

#include <array>
#include <atomic>
#include <cmath>
#include "RE/NetImmerse/NiPoint.h"
#include "RE/NetImmerse/NiTransform.h"
#include "RockConfig.h"
#include "physics-interaction/hand/HandColliderTypes.h"
#include "physics-interaction/hand/HandSelection.h"

namespace rock::handspace_convention
{
    // Handspace: X = fingers, Y = palm depth, Z = cross-palm (bone already carries left/right handedness).
    template <class Vector>
    inline Vector makeVector(float x, float y, float z)
    {
        Vector result{};
        result.x = x;
        result.y = y;
        result.z = z;
        return result;
    }

    template <class Vector>
    inline Vector authoredToRaw(Vector value)
    {
        return makeVector<Vector>(value.x, value.y, -value.z);
    }

    template <class Vector>
    inline Vector authoredToRawForHand(Vector value, bool isLeft)
    {
        (void)isLeft;
        return authoredToRaw(value);
    }
}

namespace rock
{
    inline RE::NiPoint3 palmNormalHandspace() noexcept { return RE::NiPoint3{ 0.0f, -1.0f, 0.0f }; }

    inline RE::NiPoint3 legacyPointingVectorHandspace() noexcept { return RE::NiPoint3{ 0.0f, -1.0f, 0.0f }; }

    inline RE::NiPoint3 authoredHandspaceToRawHandspaceForHand(RE::NiPoint3 value, bool isLeft)
    {
        return handspace_convention::authoredToRawForHand(value, isLeft);
    }

    inline RE::NiPoint3 normalizeDirection(RE::NiPoint3 value)
    {
        const float lengthSquared = value.x * value.x + value.y * value.y + value.z * value.z;
        if (lengthSquared <= 1.0e-8f) {
            return RE::NiPoint3(0.0f, 0.0f, 1.0f);
        }

        const float inverseLength = 1.0f / std::sqrt(lengthSquared);
        value.x *= inverseLength;
        value.y *= inverseLength;
        value.z *= inverseLength;
        return value;
    }

    inline RE::NiPoint3 transformHandspaceLocalToWorld(const RE::NiTransform& handTransform,
        const RE::NiPoint3& localVector)
    {
        // FO4VR compose (0x1401A8D60) applies local vectors via parent Transpose(); CommonLib's matrix*vec is transposed.
        return handTransform.rotate.Transpose() * localVector;
    }

    inline RE::NiPoint3 transformHandspacePosition(const RE::NiTransform& handTransform,
        const RE::NiPoint3& localPosition, bool isLeft)
    {
        return handTransform.translate +
            transformHandspaceLocalToWorld(handTransform,
                authoredHandspaceToRawHandspaceForHand(localPosition, isLeft) * handTransform.scale);
    }

    inline RE::NiPoint3 transformHandspaceDirection(const RE::NiTransform& handTransform,
        const RE::NiPoint3& localDirection, bool isLeft)
    {
        return normalizeDirection(transformHandspaceLocalToWorld(handTransform,
            authoredHandspaceToRawHandspaceForHand(localDirection, isLeft)));
    }

    namespace palm_point
    {
        struct HandLocal
        {
            std::atomic<float> x{ 0.0f };
            std::atomic<float> y{ 0.0f };
            std::atomic<float> z{ 0.0f };
        };

        inline std::array<HandLocal, 2> g_handLocal{};

        inline void publishHandLocal(bool isLeft, const RE::NiPoint3& point)
        {
            auto& slot = g_handLocal[isLeft ? 1 : 0];
            slot.x.store(point.x, std::memory_order_relaxed);
            slot.y.store(point.y, std::memory_order_relaxed);
            slot.z.store(point.z, std::memory_order_relaxed);
        }

        inline RE::NiPoint3 handLocal(bool isLeft)
        {
            const auto& slot = g_handLocal[isLeft ? 1 : 0];
            return RE::NiPoint3{ slot.x.load(std::memory_order_relaxed), slot.y.load(std::memory_order_relaxed),
                slot.z.load(std::memory_order_relaxed) };
        }
    }

    inline RE::NiPoint3 computeGrabPalmPointWorldFromHandBasis(const RE::NiTransform& handTransform, bool isLeft)
    {
        return handTransform.translate +
            transformHandspaceLocalToWorld(handTransform, palm_point::handLocal(isLeft) * handTransform.scale);
    }

    inline RE::NiPoint3 computePalmNormalFromHandBasis(const RE::NiTransform& handTransform, bool isLeft)
    {
        return transformHandspaceDirection(handTransform, palmNormalHandspace(), isLeft);
    }

    inline RE::NiPoint3 computePointingVectorFromHandBasis(const RE::NiTransform& handTransform, bool isLeft)
    {
        return transformHandspaceDirection(handTransform, legacyPointingVectorHandspace(), isLeft);
    }

    inline RE::NiPoint3 computeSelectionDirectionFromHandBasis(const RE::NiTransform& handTransform, int angleDegrees,
        bool isLeft)
    {
        return transformHandspaceDirection(handTransform,
            selection_query_policy::selectionAimHandspaceVectorFromAngleDegrees<RE::NiPoint3>(angleDegrees), isLeft);
    }

    inline RE::NiPoint3 computeCloseSelectionDirectionFromHandBasis(const RE::NiTransform& handTransform, bool isLeft)
    {
        return computeSelectionDirectionFromHandBasis(handTransform,
            selection_query_policy::selectionAimAngleDegrees(g_rockConfig.rockGrabDirection), isLeft);
    }

    inline RE::NiPoint3 computeFarSelectionDirectionFromHandBasis(const RE::NiTransform& handTransform, bool isLeft)
    {
        return computeSelectionDirectionFromHandBasis(handTransform,
            selection_query_policy::selectionAimAngleDegrees(g_rockConfig.rockGrabDirection), isLeft);
    }

    inline RE::NiPoint3 computePinchDetectionDirectionFromHandBasis(const RE::NiTransform& handTransform, bool isLeft)
    {
        return transformHandspaceDirection(handTransform, g_rockConfig.rockGrabPinchDetectionDirectionHandspace,
            isLeft);
    }

    inline RE::NiPoint3 computeGrabAuthorityProxyOffsetLocalGame(bool isLeft)
    {
        return isLeft ? g_rockConfig.rockLeftGrabAuthorityProxyOffsetGameUnits
                      : g_rockConfig.rockRightGrabAuthorityProxyOffsetGameUnits;
    }

    inline RE::NiPoint3 generatedProxyLocalVectorToWorld(const RE::NiTransform& proxyFrameWorld,
        const RE::NiPoint3& localVector)
    {
        return hand_bone_collider_geometry_math::generatedColliderLocalVectorToWorld(proxyFrameWorld, localVector);
    }

    inline RE::NiPoint3 generatedProxyLocalPointToWorld(const RE::NiTransform& proxyFrameWorld,
        const RE::NiPoint3& localPoint)
    {
        return proxyFrameWorld.translate + generatedProxyLocalVectorToWorld(proxyFrameWorld, localPoint);
    }

    inline RE::NiTransform makeGeneratedProxyAuthorityRelationFrame(const RE::NiTransform& proxyFrameWorld)
    {
        RE::NiTransform result = proxyFrameWorld;
        result.rotate = hand_bone_collider_geometry_math::transposeStoredRotation(proxyFrameWorld.rotate);
        return result;
    }

    inline RE::NiTransform applyGrabAuthorityProxyLocalOffsetToFrame(const RE::NiTransform& proxyFrameWorld,
        bool isLeft)
    {
        RE::NiTransform result = proxyFrameWorld;
        const RE::NiPoint3 localOffset = computeGrabAuthorityProxyOffsetLocalGame(isLeft);
        if (std::isfinite(localOffset.x) && std::isfinite(localOffset.y) && std::isfinite(localOffset.z)) {
            result.translate = result.translate + generatedProxyLocalVectorToWorld(proxyFrameWorld, localOffset);
        }
        return result;
    }

}
