#pragma once

#include "physics-interaction/visual/FrikVisualAuthorityBridge.h"
#include "physics-interaction/object/ObjectPhysicsBodySet.h"

namespace rock::hand_grab_common
{
    inline constexpr const char* GRAB_EXTERNAL_HAND_TAG = "ROCK_GrabVisual";
    inline constexpr const char* GRAB_HAND_POSE_TAG = "ROCK_Grab";

    // FRIK's primary weapon hand pose block a loose weapon's authored grab pose takes.
    [[nodiscard]] inline const char* grabPrimaryPoseBlockTag(bool isLeft)
    {
        return isLeft ? "ROCK_GrabPrimaryPoseLeft" : "ROCK_GrabPrimaryPoseRight";
    }

    inline void clearGrabExternalHandWorldTransform(bool isLeft)
    {
        (void)frik_visual_authority::clearHandWorld(GRAB_EXTERNAL_HAND_TAG, frik_visual_authority::handFromBool(isLeft));
    }

    /*
     * Ends the grab's finger pose and the primary weapon hand pose block that
     * goes with it. Every end of a grab clears both: a block left behind keeps
     * FRIK's weapon hand pose off that hand, also in FRIK's weapon adjustment.
     */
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
