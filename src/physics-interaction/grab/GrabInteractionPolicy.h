#pragma once

#include <cstdint>
#include <string_view>

#include "physics-interaction/collision/CollisionLayerPolicy.h"
#include "physics-interaction/object/GrabTargetKind.h"

namespace rock::grab_interaction_policy
{
    struct LooseObjectSelectionDecision
    {
        bool blocked = false;
        const char* reason = "none";
    };

    inline bool canAttemptSelectedObjectGrab(bool isFarSelection, float selectionDistance, float configuredFarRange)
    {
        if (!isFarSelection) {
            return true;
        }

        return configuredFarRange > 0.0f && selectionDistance >= 0.0f && selectionDistance <= configuredFarRange;
    }

    inline bool shouldBlockSelectedObjectInteraction(std::string_view formType, bool hasMotionProps,
        std::uint16_t motionPropsId)
    {
        if (formType == "DOOR" || formType == "CONT" || formType == "TERM" || formType == "FURN") {
            return true;
        }

        if (formType == "ACTI" && hasMotionProps) {
            const auto motionPreset = static_cast<std::uint8_t>(motionPropsId & 0xFF);
            if (motionPreset == 0 || motionPreset == 2) {
                return true;
            }
        }

        return false;
    }

    inline bool shouldBlockSelectedObjectInteractionForTarget(grab_target::Kind targetKind, std::string_view formType,
        bool hasMotionProps, std::uint16_t motionPropsId)
    {
        if (targetKind == grab_target::Kind::ExtractableItem || targetKind == grab_target::Kind::BlockedExtension) {
            return true;
        }

        return shouldBlockSelectedObjectInteraction(formType, hasMotionProps, motionPropsId);
    }

    inline bool looseObjectSelectionLayerCanReachActiveGrab(std::uint32_t layer) noexcept
    {
        return collision_layer_policy::isDynamicPropInteractionLayer(layer) ||
            layer == collision_layer_policy::FO4_LAYER_PROPS;
    }

    inline LooseObjectSelectionDecision evaluateLooseObjectSelectionCandidate(std::string_view formType,
        bool hasMotionProps, std::uint16_t motionPropsId, bool hasCollisionLayer, std::uint32_t collisionLayer)
    {
        if (shouldBlockSelectedObjectInteraction(formType, hasMotionProps, motionPropsId)) {
            return { .blocked = true, .reason = "blocked-selected-interaction" };
        }

        if (hasCollisionLayer && !looseObjectSelectionLayerCanReachActiveGrab(collisionLayer)) {
            return { .blocked = true, .reason = "unsupported-active-grab-layer" };
        }

        return {};
    }
}
