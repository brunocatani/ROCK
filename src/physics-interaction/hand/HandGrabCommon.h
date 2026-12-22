#pragma once

#include "physics-interaction/visual/FrikVisualAuthorityBridge.h"
#include "physics-interaction/object/ObjectPhysicsBodySet.h"

namespace rock::hand_grab_common
{
    inline constexpr const char* GRAB_EXTERNAL_HAND_TAG = "ROCK_GrabVisual";
    inline constexpr const char* GRAB_HAND_POSE_TAG = "ROCK_Grab";

    [[nodiscard]] inline const char* grabPrimaryPoseBlockTag(bool isLeft)
    {
        return isLeft ? "ROCK_GrabPrimaryPoseLeft" : "ROCK_GrabPrimaryPoseRight";
    }

    inline void clearGrabExternalHandWorldTransform(bool isLeft)
    {
        (void)frik_visual_authority::clearHandWorld(GRAB_EXTERNAL_HAND_TAG, frik_visual_authority::handFromBool(isLeft));
    }

    inline void clearGrabHandPose(bool isLeft)
    {
        (void)frik_visual_authority::clearHandPose(GRAB_HAND_POSE_TAG, frik_visual_authority::handFromBool(isLeft));
        (void)frik_visual_authority::blockPrimaryHandWeaponPose(grabPrimaryPoseBlockTag(isLeft), false);
    }

    inline const char* primaryBodyChoiceReasonName(object_physics_body_set::PrimaryBodyChoiceReason reason)
    {
        using object_physics_body_set::PrimaryBodyChoiceReason;
        switch (reason) {
        case PrimaryBodyChoiceReason::PreferredHitAccepted:
            return "preferredHitAccepted";
        case PrimaryBodyChoiceReason::SurfaceOwnerAccepted:
            return "surfaceOwnerAccepted";
        case PrimaryBodyChoiceReason::NearestAccepted:
            return "nearestAccepted";
        case PrimaryBodyChoiceReason::NoAcceptedBody:
            return "noAcceptedBody";
        case PrimaryBodyChoiceReason::None:
        default:
            return "none";
        }
    }
}
