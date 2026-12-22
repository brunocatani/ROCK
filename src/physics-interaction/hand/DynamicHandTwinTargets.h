#pragma once

#include "physics-interaction/hand/HandColliderTypes.h"

#include "RE/NetImmerse/NiTransform.h"

#include <array>
#include <cstdint>

namespace rock::dynamic_hand_twin
{
    inline constexpr std::size_t kForearmSegmentCountPerHand = 1;

    struct TwinSlotFrame
    {
        bool valid = false;
        RE::NiTransform target{};
        float length = 0.0f;
        float radius = 0.0f;
        float convexRadius = 0.0f;
    };

    struct TwinTargets
    {
        TwinSlotFrame palm{};
        std::array<std::array<TwinSlotFrame, hand_collider_semantics::kHandFingerSegmentCount>,
            hand_collider_semantics::kHandFingerCount>
            fingers{};
        std::uint64_t updateCounter = 0;
        std::uint64_t geometryGeneration = 0;
    };

    struct ForearmTwinTargets
    {
        std::array<TwinSlotFrame, kForearmSegmentCountPerHand> right{};
        std::array<TwinSlotFrame, kForearmSegmentCountPerHand> left{};
        std::uint64_t updateCounter = 0;
        std::uint64_t geometryGeneration = 0;

        [[nodiscard]] const std::array<TwinSlotFrame, kForearmSegmentCountPerHand>& forHand(bool isLeft) const
        {
            return isLeft ? left : right;
        }
    };

    inline void applyCanonicalSlotDimensions(TwinSlotFrame& live, const TwinSlotFrame& canonical)
    {
        if (!live.valid) {
            return;
        }
        if (!canonical.valid || canonical.length <= 0.0f || canonical.radius <= 0.0f || canonical.convexRadius < 0.0f) {
            live.valid = false;
            return;
        }
        live.length = canonical.length;
        live.radius = canonical.radius;
        live.convexRadius = canonical.convexRadius;
    }

    inline void applyCanonicalHandDimensions(TwinTargets& liveTargets, const TwinTargets& canonicalTargets)
    {
        applyCanonicalSlotDimensions(liveTargets.palm, canonicalTargets.palm);
        for (std::size_t finger = 0; finger < liveTargets.fingers.size(); ++finger) {
            for (std::size_t segment = 0; segment < liveTargets.fingers[finger].size(); ++segment) {
                applyCanonicalSlotDimensions(liveTargets.fingers[finger][segment],
                    canonicalTargets.fingers[finger][segment]);
            }
        }
    }

    inline void applyCanonicalForearmDimensions(ForearmTwinTargets& liveTargets,
        const ForearmTwinTargets& canonicalTargets)
    {
        for (std::size_t index = 0; index < kForearmSegmentCountPerHand; ++index) {
            applyCanonicalSlotDimensions(liveTargets.right[index], canonicalTargets.right[index]);
            applyCanonicalSlotDimensions(liveTargets.left[index], canonicalTargets.left[index]);
        }
    }
}
