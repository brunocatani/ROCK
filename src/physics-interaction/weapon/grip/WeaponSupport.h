#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include "physics-interaction/TransformMath.h"
#include "physics-interaction/VectorMath.h"
#include "physics-interaction/weapon/classification/WeaponTypes.h"
#include "physics-interaction/weapon/immersive/ImmersiveWeaponPolicy.h"

namespace rock::weapon_support_authority_policy
{
    enum class FiringGripPromotionResult
    {
        NotApplicable,
        Blocked,
        Promoted,
    };

    enum class WeaponSupportAuthorityMode
    {
        FullTwoHandedSolver = 0,
        VisualOnlySupport = 1,
    };

    [[nodiscard]] inline constexpr bool canCarryAfterFiringGripDetach(const WeaponSupportAuthorityMode mode) noexcept
    {
        return mode == WeaponSupportAuthorityMode::FullTwoHandedSolver;
    }

    inline constexpr bool canApplyFiringGripProximityAuthority(bool providerGrabModeOverride)
    {
        return !providerGrabModeOverride;
    }

    inline constexpr WeaponSupportAuthorityMode resolveFiringGripProximityAuthorityMode(
        float supportPalmToFiringGripDistance, float visualOnlyRadius)
    {
        return supportPalmToFiringGripDistance <= visualOnlyRadius ? WeaponSupportAuthorityMode::VisualOnlySupport
                                                                   : WeaponSupportAuthorityMode::FullTwoHandedSolver;
    }

    inline constexpr bool supportGripOwnsWeaponTransform(WeaponSupportAuthorityMode mode)
    {
        return mode == WeaponSupportAuthorityMode::FullTwoHandedSolver;
    }

    inline constexpr bool supportGripAppliesPrimaryHandAuthority(WeaponSupportAuthorityMode mode)
    {
        return mode == WeaponSupportAuthorityMode::FullTwoHandedSolver;
    }

    inline constexpr bool shouldApplyVisualOnlySupportRecoilAssist(WeaponSupportAuthorityMode mode,
        bool supportGripActive, bool providerAuthorityActive, bool attachOnly)
    {
        return mode == WeaponSupportAuthorityMode::VisualOnlySupport && supportGripActive && !providerAuthorityActive &&
            !attachOnly;
    }

    inline constexpr bool shouldUseDynamicSupportAcquisition(WeaponSupportAuthorityMode mode, bool authoredSupportGrip,
        bool providerAuthorityActive, bool attachOnly)
    {
        return mode == WeaponSupportAuthorityMode::FullTwoHandedSolver && !authoredSupportGrip &&
            !providerAuthorityActive && !attachOnly;
    }

    inline constexpr bool canPromoteSupportGripToFiringGrip(bool supportGripActive, bool attachOnly,
        bool insideFiringZone)
    {
        return supportGripActive && !attachOnly && insideFiringZone;
    }

    struct DynamicHandoffGripCaptureInput
    {
        bool normalSupportAcquisition{ false };
        bool supportPoseAbsent{ false };
        bool firingGripProximityAuthorityEnabled{ false };
        bool providerPartAuthorityActive{ false };
        bool authoredCaptureEligible{ false };
        bool supportPalmInsideHandoffZone{ false };
    };

    [[nodiscard]] inline constexpr bool shouldCaptureDynamicHandoffGrip(
        const DynamicHandoffGripCaptureInput& input) noexcept
    {
        if (!input.normalSupportAcquisition || !input.supportPoseAbsent || !input.firingGripProximityAuthorityEnabled ||
            input.providerPartAuthorityActive || !input.supportPalmInsideHandoffZone) {
            return false;
        }

        return !input.authoredCaptureEligible;
    }

    template <class Transform>
    inline Transform buildVisualOnlySupportHandWorld(const Transform& weaponWorld,
        const Transform& supportHandWeaponLocal)
    {
        return transform_math::composeTransforms(weaponWorld, supportHandWeaponLocal);
    }

}

namespace rock::weapon_support_grip_policy
{
    inline WeaponGripPoseId fallbackPoseForPart(WeaponPartKind partKind)
    {
        switch (partKind) {
        case WeaponPartKind::Foregrip:
            return WeaponGripPoseId::VerticalForegrip;
        case WeaponPartKind::Pump:
            return WeaponGripPoseId::PumpGrip;
        case WeaponPartKind::Handguard:
            return WeaponGripPoseId::HandguardClamp;
        case WeaponPartKind::Barrel:
        case WeaponPartKind::MuzzleDevice:
        case WeaponPartKind::Bipod:
            return WeaponGripPoseId::BarrelWrap;
        case WeaponPartKind::Magazine:
        case WeaponPartKind::Magwell:
            return WeaponGripPoseId::MagwellHold;
        case WeaponPartKind::Stock:
        case WeaponPartKind::Receiver:
        case WeaponPartKind::Grip:
        case WeaponPartKind::Bolt:
        case WeaponPartKind::Slide:
        case WeaponPartKind::ChargingHandle:
        case WeaponPartKind::BreakAction:
        case WeaponPartKind::Cylinder:
        case WeaponPartKind::Chamber:
        case WeaponPartKind::LaserCell:
        case WeaponPartKind::Lever:
        case WeaponPartKind::Sight:
        case WeaponPartKind::Accessory:
        case WeaponPartKind::LaserSight:
        case WeaponPartKind::Flashlight:
        case WeaponPartKind::LaserFlashlightCombo:
        case WeaponPartKind::Scope:
            return WeaponGripPoseId::ReceiverSupport;
        case WeaponPartKind::Shell:
        case WeaponPartKind::Round:
        case WeaponPartKind::CosmeticAmmo:
        case WeaponPartKind::Other:
        case WeaponPartKind::Count:
        default:
            return WeaponGripPoseId::BarrelWrap;
        }
    }

    inline WeaponGripPoseId resolveSupportGripPose(const WeaponInteractionContact& contact)
    {
        return contact.fallbackGripPose != WeaponGripPoseId::None ? contact.fallbackGripPose
                                                                  : fallbackPoseForPart(contact.partKind);
    }

    inline bool canUseContactForSupportGrip(const WeaponInteractionContact& contact,
        const WeaponInteractionRuntimeState& runtimeState)
    {
        return contact.valid && runtimeState.supportGripAllowed;
    }
}

namespace rock::equipped_weapon_manual_ownership_policy
{
    inline constexpr std::uint8_t kPrimaryReleaseConfirmFrames = 2;

    struct GripReleaseDebounceState
    {
        std::uint8_t consecutiveOpenFrames{ 0 };
    };

    struct GripReleaseDebounceDecision
    {
        bool retained{ false };
        bool releaseConfirmed{ false };
    };

    struct RuntimeState
    {
        bool active{ false };
        std::uint64_t ownershipKey{ 0 };
    };

    struct Input
    {
        bool weaponEquipped{ false };
        std::uint64_t ownershipKey{ 0 };
        bool startRequested{ false };
        bool primaryGripRetained{ false };
        bool supportGripRetained{ false };
    };

    struct Decision
    {
        bool active{ false };
        bool started{ false };
        bool cleared{ false };
        bool dropRequested{ false };
    };

    enum class PrimaryOnlyStartSource : std::uint8_t
    {
        GripInput,
        HeldWeaponEquip,
        DefaultEquip,
        InventoryEquip,
    };

    struct PendingPrimaryOnlyStartInput
    {
        bool pending{ false };
        bool gripHeld{ false };
        PrimaryOnlyStartSource source{ PrimaryOnlyStartSource::GripInput };
        bool ownershipModeEnabled{ true };
        bool primaryPoseBlockerAvailable{ true };
    };

    struct FiringGripModeAvailability
    {
        bool primaryDetachEnabled{ false };
        bool integratedDetachEnabled{ false };
        bool ambidextrousHandoffAvailable{ false };
        bool leftHandedModeEnabled{ false };
    };

    struct HeldWeaponEquipOwnershipInput
    {
        FiringGripModeAvailability modes{};
        bool handIsLeft{ false };
        bool holdingLooseWeapon{ false };
    };

    [[nodiscard]] inline constexpr bool firingGripOwnershipEnabled(const FiringGripModeAvailability& modes) noexcept
    {
        return modes.primaryDetachEnabled || modes.integratedDetachEnabled || modes.ambidextrousHandoffAvailable ||
            modes.leftHandedModeEnabled;
    }

    [[nodiscard]] inline constexpr bool shouldStartHeldWeaponEquipOwnership(
        const HeldWeaponEquipOwnershipInput& input) noexcept
    {
        return input.holdingLooseWeapon &&
            (input.modes.primaryDetachEnabled || input.modes.integratedDetachEnabled ||
                input.modes.leftHandedModeEnabled || (input.handIsLeft && input.modes.ambidextrousHandoffAvailable));
    }

    [[nodiscard]] inline constexpr bool canSettleEquipInGripZone(bool gripZoneEquipEnabled) noexcept
    {
        return gripZoneEquipEnabled;
    }

    [[nodiscard]] inline constexpr bool shouldTrackHeldWeaponGripFrame(const bool holdingLooseWeapon,
        const bool gripZoneEquipEnabled, const bool equipOwnershipEligible) noexcept
    {
        return holdingLooseWeapon && (gripZoneEquipEnabled || equipOwnershipEligible);
    }

    [[nodiscard]] inline constexpr bool firingHandMayReleaseLastGrip(bool primaryDetachEnabled,
        bool lastGripReleaseDropEnabled, bool surfaceRetentionAvailable) noexcept
    {
        return primaryDetachEnabled && (lastGripReleaseDropEnabled || surfaceRetentionAvailable);
    }

    [[nodiscard]] inline constexpr bool shouldRetainPrimaryOnlyOwnership(bool lastGripReleaseAllowed,
        bool primaryGripHeld) noexcept
    {
        if (!lastGripReleaseAllowed) {
            return true;
        }

        return primaryGripHeld;
    }

    [[nodiscard]] inline constexpr bool featureAvailable(bool ownershipModeEnabled, bool primaryPoseBlockerAvailable,
        bool weaponNodeAvailable, std::uint64_t equippedWeaponOwnershipKey) noexcept
    {
        return ownershipModeEnabled && primaryPoseBlockerAvailable && weaponNodeAvailable &&
            equippedWeaponOwnershipKey != 0;
    }

    [[nodiscard]] inline constexpr bool shouldKeepPendingPrimaryOnlyStart(
        const PendingPrimaryOnlyStartInput& input) noexcept
    {
        return input.pending && (input.gripHeld || input.source != PrimaryOnlyStartSource::GripInput) &&
            input.ownershipModeEnabled && input.primaryPoseBlockerAvailable;
    }

    [[nodiscard]] inline constexpr bool shouldStartPendingPrimaryOnlyGrip(bool pendingMatchesCurrentWeapon,
        bool gripHeld, PrimaryOnlyStartSource source) noexcept
    {
        return pendingMatchesCurrentWeapon && (gripHeld || source != PrimaryOnlyStartSource::GripInput);
    }

    [[nodiscard]] inline constexpr bool canPreserveManualOwnership(std::uint64_t activeEquippedOwnershipKey,
        std::uint64_t currentEquippedOwnershipKey, std::uint64_t currentCollisionGenerationKey,
        bool collisionGenerationRequired = true) noexcept
    {
        return activeEquippedOwnershipKey != 0 && activeEquippedOwnershipKey == currentEquippedOwnershipKey &&
            (!collisionGenerationRequired || currentCollisionGenerationKey != 0);
    }

    struct PrimaryReleaseIntentState
    {
        std::uint64_t ownershipKey{ 0 };
        bool firingHandIsLeft{ false };
        bool pending{ false };
    };

    struct PrimaryReleaseIntentInput
    {
        std::uint64_t ownershipKey{ 0 };
        bool firingHandIsLeft{ false };
        bool logicalHeld{ false };
        bool logicalReleased{ false };
        bool supportGripActive{ false };
        bool freeSupportIndicatorActive{ false };
        bool primaryOwned{ true };
    };

    struct PrimaryReleaseIntentDecision
    {
        bool retained{ true };
        bool blockedBySupportHover{ false };
    };

    [[nodiscard]] inline constexpr PrimaryReleaseIntentDecision resolvePrimaryReleaseIntent(
        PrimaryReleaseIntentState& state, const PrimaryReleaseIntentInput& input) noexcept
    {
        if (state.ownershipKey != input.ownershipKey || state.firingHandIsLeft != input.firingHandIsLeft) {
            state = { input.ownershipKey, input.firingHandIsLeft, false };
        }
        if (!input.ownershipKey) {
            state = {};
            return {};
        }
        if (!input.primaryOwned) {
            state.pending = false;
            return { .retained = input.logicalHeld };
        }
        if (input.logicalReleased) {
            if (!input.supportGripActive && input.freeSupportIndicatorActive) {
                state.pending = false;
                return { .retained = true, .blockedBySupportHover = true };
            }
            state.pending = true;
        } else if (input.logicalHeld) {
            state.pending = false;
        }
        return { .retained = !state.pending };
    }

    [[nodiscard]] inline constexpr GripReleaseDebounceDecision debouncePrimaryGripRelease(
        GripReleaseDebounceState& state, bool physicallyHeld, bool primaryOwned,
        std::uint8_t confirmFrames = kPrimaryReleaseConfirmFrames) noexcept
    {
        if (physicallyHeld) {
            state = {};
            return GripReleaseDebounceDecision{ .retained = true };
        }

        if (!primaryOwned || confirmFrames == 0) {
            state = {};
            return GripReleaseDebounceDecision{ .releaseConfirmed = true };
        }

        if (state.consecutiveOpenFrames < confirmFrames) {
            ++state.consecutiveOpenFrames;
        }
        return GripReleaseDebounceDecision{
            .retained = state.consecutiveOpenFrames < confirmFrames,
            .releaseConfirmed = state.consecutiveOpenFrames == confirmFrames,
        };
    }

    inline constexpr Decision update(RuntimeState& state, const Input& input) noexcept
    {
        Decision decision{};

        if (!input.weaponEquipped || input.ownershipKey == 0) {
            decision.cleared = state.active;
            state = {};
            return decision;
        }

        if (state.active && state.ownershipKey != input.ownershipKey) {
            decision.cleared = true;
            state = {};
        }

        if (!state.active && input.startRequested) {
            state.active = true;
            state.ownershipKey = input.ownershipKey;
            decision.started = true;
        }

        if (state.active && !input.primaryGripRetained && !input.supportGripRetained) {
            decision.dropRequested = true;
            state = {};
            return decision;
        }

        decision.active = state.active;
        return decision;
    }
}

namespace rock
{
    template <class Vector>
    inline Vector weaponSolverSub(const Vector& lhs, const Vector& rhs);

    template <class Vector>
    inline Vector weaponSolverAdd(const Vector& lhs, const Vector& rhs);
}

namespace rock::weapon_two_handed_grip_math
{
    enum class SupportReleaseManualAction
    {
        EndSupportOnly = 0,
        KeepPrimaryOwnership = 1,
    };

    struct SupportReleaseOwnershipInput
    {
        bool firingGripOwnershipEnabled{ false };
    };

    template <class Transform, class Vector>
    inline Transform alignHandFrameToGripPoint(const Transform& handWorldTransform, const Vector& currentGripPivotWorld,
        const Vector& targetGripPointWorld)
    {
        Transform result = handWorldTransform;
        const Vector correction = weaponSolverSub(targetGripPointWorld, currentGripPivotWorld);
        result.translate = weaponSolverAdd(result.translate, correction);
        return result;
    }

    template <class Transform, class Vector>
    inline Transform virtualizeMeshForTranslatedHandSeat(const Transform& meshWorldTransform,
        const Vector& currentGripPivotWorld, const Vector& targetGripPointWorld)
    {
        Transform result = meshWorldTransform;
        const Vector handSeatCorrection = weaponSolverSub(targetGripPointWorld, currentGripPivotWorld);
        result.translate = weaponSolverSub(result.translate, handSeatCorrection);
        return result;
    }

    template <class Transform>
    inline Transform virtualizeMeshForSeatedHand(const Transform& meshWorldTransform, const Transform& rawHandWorld,
        const Transform& seatedHandWorld)
    {
        return transform_math::composeTransforms(
            transform_math::composeTransforms(rawHandWorld, transform_math::invertTransform(seatedHandWorld)),
            meshWorldTransform);
    }

    template <class Transform, class Vector>
    inline Vector virtualizeWorldPointForSeatedHand(const Vector& pointWorld, const Transform& rawHandWorld,
        const Transform& seatedHandWorld)
    {
        const Transform seatedToRawWorld =
            transform_math::composeTransforms(rawHandWorld, transform_math::invertTransform(seatedHandWorld));
        return transform_math::localPointToWorld(seatedToRawWorld, pointWorld);
    }

    inline bool canStartSupportGrip(bool touchingSupportPart, bool gripPressed, bool supportHandHoldingObject)
    {
        return touchingSupportPart && gripPressed && !supportHandHoldingObject;
    }

    inline bool shouldContinueSupportGrip(bool gripPressed, bool supportHandHoldingObject)
    {
        return gripPressed && !supportHandHoldingObject;
    }

    inline constexpr SupportReleaseManualAction resolveSupportReleaseManualAction(
        const SupportReleaseOwnershipInput& input)
    {
        if (!input.firingGripOwnershipEnabled) {
            return SupportReleaseManualAction::EndSupportOnly;
        }

        return SupportReleaseManualAction::KeepPrimaryOwnership;
    }

    [[nodiscard]] inline constexpr bool canReleaseCarryGrip(bool gripCarries, bool peerGripCarries,
        bool lastGripReleaseDropEnabled, bool releaseRequiresNewHold = false) noexcept
    {
        return !gripCarries || (!releaseRequiresNewHold && (peerGripCarries || lastGripReleaseDropEnabled));
    }

    struct FiringGripReattachInput
    {
        bool partCarryActive{ false };
        bool menuInputActive{ false };
        bool handHoldingObject{ false };
    };

    inline constexpr bool canAttemptFiringGripReattach(const FiringGripReattachInput& input)
    {
        return input.partCarryActive && !input.menuInputActive && !input.handHoldingObject;
    }

    inline constexpr bool shouldReattachFiringGripOnGrab(bool gripHeld, bool palmInsideReattachZone)
    {
        return gripHeld && palmInsideReattachZone;
    }

    inline constexpr bool isFiringGripReattachHoverCandidate(bool gripHeld, bool palmInsideReattachZone)
    {
        return !gripHeld && palmInsideReattachZone;
    }

    inline constexpr bool canStartFreeHandPartGrip(bool routedSupportGrip, bool gripPressed, bool handHoldingObject,
        bool handAlreadyGripping)
    {
        return routedSupportGrip && gripPressed && !handHoldingObject && !handAlreadyGripping;
    }
}

namespace rock
{
    template <class Transform, class Vector>
    struct WeaponTwoHandedSolverInput
    {
        Transform weaponWorldTransform{};
        Vector primaryGripLocal{};
        Vector supportGripLocal{};
        Vector primaryTargetWorld{};
        Vector supportTargetWorld{};
        Vector supportNormalLocal{};
        Vector supportNormalTargetWorld{};
        float minimumSeparation{ 0.001f };
        float supportNormalTwistFactor{ 0.0f };
        bool useSupportNormalTwist{ false };
    };

    template <class Transform>
    struct WeaponTwoHandedSolverResult
    {
        Transform weaponWorldTransform{};
        decltype(Transform{}.rotate) rotationDelta{};
        bool solved{ false };
        float primaryError{ 0.0f };
        float supportError{ 0.0f };
    };

    template <class Vector>
    inline Vector weaponSolverSub(const Vector& lhs, const Vector& rhs)
    {
        return Vector{ lhs.x - rhs.x, lhs.y - rhs.y, lhs.z - rhs.z };
    }

    template <class Vector>
    inline Vector weaponSolverAdd(const Vector& lhs, const Vector& rhs)
    {
        return Vector{ lhs.x + rhs.x, lhs.y + rhs.y, lhs.z + rhs.z };
    }

    template <class Vector>
    inline Vector weaponSolverScale(const Vector& vector, float scale)
    {
        return Vector{ vector.x * scale, vector.y * scale, vector.z * scale };
    }

    template <class Vector>
    inline float weaponSolverDot(const Vector& lhs, const Vector& rhs)
    {
        return vector_math::dot(lhs, rhs);
    }

    template <class Vector>
    inline Vector weaponSolverCross(const Vector& lhs, const Vector& rhs)
    {
        return vector_math::cross(lhs, rhs);
    }

    template <class Vector>
    inline float weaponSolverLength(const Vector& vector)
    {
        return std::sqrt(weaponSolverDot(vector, vector));
    }

    template <class Vector>
    inline Vector weaponSolverNormalize(const Vector& vector)
    {
        const float length = weaponSolverLength(vector);
        if (length <= 0.000001f) {
            return Vector{};
        }
        return weaponSolverScale(vector, 1.0f / length);
    }

    template <class Matrix, class Vector>
    inline Matrix weaponSolverStoredRotationFromConventionalRows(const Vector rows[3])
    {
        Matrix result{};
        for (int row = 0; row < 3; ++row) {
            result.entry[row][0] = rows[0].x;
            result.entry[row][1] = rows[1].x;
            result.entry[row][2] = rows[2].x;
        }
        result.entry[0][0] = rows[0].x;
        result.entry[0][1] = rows[1].x;
        result.entry[0][2] = rows[2].x;
        result.entry[1][0] = rows[0].y;
        result.entry[1][1] = rows[1].y;
        result.entry[1][2] = rows[2].y;
        result.entry[2][0] = rows[0].z;
        result.entry[2][1] = rows[1].z;
        result.entry[2][2] = rows[2].z;
        return result;
    }

    template <class Vector>
    inline Vector weaponSolverOrthogonalAxis(const Vector& value)
    {
        Vector axis = std::abs(value.x) < 0.7f ? Vector{ 1.0f, 0.0f, 0.0f } : Vector{ 0.0f, 1.0f, 0.0f };
        return weaponSolverNormalize(weaponSolverCross(value, axis));
    }

    template <class Matrix, class Vector>
    inline Matrix weaponSolverRotationBetweenStored(const Vector& fromRaw, const Vector& toRaw)
    {
        const Vector from = weaponSolverNormalize(fromRaw);
        const Vector to = weaponSolverNormalize(toRaw);
        float cosTheta = (std::max)(-1.0f, (std::min)(1.0f, weaponSolverDot(from, to)));

        // 0.9999 (~0.81 deg) deadzones part-carry feedback into snaps; 0.999999 (~0.08 deg) stays above float noise.
        if (cosTheta > 0.999999f) {
            return transform_math::makeIdentityRotation<Matrix>();
        }

        Vector axis{};
        float sinTheta = 0.0f;
        if (cosTheta < -0.9999f) {
            axis = weaponSolverOrthogonalAxis(from);
            sinTheta = 0.0f;
            cosTheta = -1.0f;
        } else {
            axis = weaponSolverNormalize(weaponSolverCross(from, to));
            sinTheta = std::sqrt((std::max)(0.0f, 1.0f - cosTheta * cosTheta));
        }

        const float x = axis.x;
        const float y = axis.y;
        const float z = axis.z;
        const float oneMinusCos = 1.0f - cosTheta;

        Vector conventionalRows[3]{
            Vector{ cosTheta + x * x * oneMinusCos, x * y * oneMinusCos - z * sinTheta,
                x * z * oneMinusCos + y * sinTheta },
            Vector{ y * x * oneMinusCos + z * sinTheta, cosTheta + y * y * oneMinusCos,
                y * z * oneMinusCos - x * sinTheta },
            Vector{ z * x * oneMinusCos - y * sinTheta, z * y * oneMinusCos + x * sinTheta,
                cosTheta + z * z * oneMinusCos },
        };

        return weaponSolverStoredRotationFromConventionalRows<Matrix, Vector>(conventionalRows);
    }

    template <class Matrix, class Vector>
    inline Matrix weaponSolverAxisAngleStored(const Vector& axisRaw, float angle)
    {
        const Vector axis = weaponSolverNormalize(axisRaw);
        const float x = axis.x;
        const float y = axis.y;
        const float z = axis.z;
        const float cosTheta = std::cos(angle);
        const float sinTheta = std::sin(angle);
        const float oneMinusCos = 1.0f - cosTheta;

        Vector conventionalRows[3]{
            Vector{ cosTheta + x * x * oneMinusCos, x * y * oneMinusCos - z * sinTheta,
                x * z * oneMinusCos + y * sinTheta },
            Vector{ y * x * oneMinusCos + z * sinTheta, cosTheta + y * y * oneMinusCos,
                y * z * oneMinusCos - x * sinTheta },
            Vector{ z * x * oneMinusCos - y * sinTheta, z * y * oneMinusCos + x * sinTheta,
                cosTheta + z * z * oneMinusCos },
        };

        return weaponSolverStoredRotationFromConventionalRows<Matrix, Vector>(conventionalRows);
    }

    template <class Matrix, class Vector>
    inline Matrix weaponSolverApplyWorldRotationToStoredBasis(const Matrix& worldRotationStored,
        const Matrix& baseRotation)
    {
        Matrix result{};
        const Vector basis[3]{
            Vector{ baseRotation.entry[0][0], baseRotation.entry[0][1], baseRotation.entry[0][2] },
            Vector{ baseRotation.entry[1][0], baseRotation.entry[1][1], baseRotation.entry[1][2] },
            Vector{ baseRotation.entry[2][0], baseRotation.entry[2][1], baseRotation.entry[2][2] },
        };

        for (int axis = 0; axis < 3; ++axis) {
            const Vector rotated = transform_math::rotateLocalVectorToWorld(worldRotationStored, basis[axis]);
            result.entry[axis][0] = rotated.x;
            result.entry[axis][1] = rotated.y;
            result.entry[axis][2] = rotated.z;
        }
        return result;
    }

    template <class Matrix, class Vector>
    inline Vector weaponSolverApplyStoredWorldRotationToVector(const Matrix& worldRotationStored, const Vector& vector)
    {
        return transform_math::rotateLocalVectorToWorld(worldRotationStored, vector);
    }

    template <class Vector>
    inline Vector weaponSolverProjectOntoPlane(const Vector& vector, const Vector& planeNormal)
    {
        const float normalDot = weaponSolverDot(vector, planeNormal);
        return weaponSolverSub(vector, weaponSolverScale(planeNormal, normalDot));
    }

    template <class Transform, class Vector>
    inline Vector makePrimaryAnchoredSupportGripTarget(const Transform& weaponAimWorld, const Vector& primaryGripLocal,
        const Vector& supportGripLocal, const Vector& primaryTargetWorld)
    {
        return weaponSolverAdd(primaryTargetWorld,
            transform_math::localVectorToWorld(weaponAimWorld, weaponSolverSub(supportGripLocal, primaryGripLocal)));
    }

    template <class Vector>
    inline Vector makeLockedSupportGripTarget(const Vector& primaryTargetWorld, const Vector& supportControllerWorld,
        const Vector& fallbackSupportTargetWorld, float lockedGripDistance, float minimumSeparation)
    {
        if (lockedGripDistance <= minimumSeparation) {
            return fallbackSupportTargetWorld;
        }

        Vector targetAxis = weaponSolverSub(supportControllerWorld, primaryTargetWorld);
        if (weaponSolverLength(targetAxis) <= minimumSeparation) {
            targetAxis = weaponSolverSub(fallbackSupportTargetWorld, primaryTargetWorld);
        }
        if (weaponSolverLength(targetAxis) <= minimumSeparation) {
            return fallbackSupportTargetWorld;
        }

        const Vector direction = weaponSolverNormalize(targetAxis);
        return weaponSolverAdd(primaryTargetWorld, weaponSolverScale(direction, lockedGripDistance));
    }

    template <class Transform, class Vector>
    inline WeaponTwoHandedSolverResult<Transform> solveTwoHandedWeaponTransform(
        const WeaponTwoHandedSolverInput<Transform, Vector>& input)
    {
        WeaponTwoHandedSolverResult<Transform> result{};
        result.weaponWorldTransform = input.weaponWorldTransform;
        result.rotationDelta = transform_math::makeIdentityRotation<decltype(input.weaponWorldTransform.rotate)>();

        const Vector localAxis = weaponSolverSub(input.supportGripLocal, input.primaryGripLocal);
        const Vector currentAxisWorld = transform_math::localVectorToWorld(input.weaponWorldTransform, localAxis);
        const Vector desiredAxisWorld = weaponSolverSub(input.supportTargetWorld, input.primaryTargetWorld);

        if (weaponSolverLength(currentAxisWorld) <= input.minimumSeparation ||
            weaponSolverLength(desiredAxisWorld) <= input.minimumSeparation) {
            return result;
        }

        const auto rotationDelta =
            weaponSolverRotationBetweenStored<decltype(input.weaponWorldTransform.rotate), Vector>(currentAxisWorld,
                desiredAxisWorld);
        result.rotationDelta = rotationDelta;
        result.weaponWorldTransform.rotate =
            weaponSolverApplyWorldRotationToStoredBasis<decltype(input.weaponWorldTransform.rotate), Vector>(
                rotationDelta, input.weaponWorldTransform.rotate);

        const Vector primaryAfterRotation =
            transform_math::localPointToWorld(result.weaponWorldTransform, input.primaryGripLocal);
        const Vector primaryCorrection = weaponSolverSub(input.primaryTargetWorld, primaryAfterRotation);
        result.weaponWorldTransform.translate =
            weaponSolverAdd(result.weaponWorldTransform.translate, primaryCorrection);

        const Vector primaryWorld =
            transform_math::localPointToWorld(result.weaponWorldTransform, input.primaryGripLocal);
        const Vector supportWorld =
            transform_math::localPointToWorld(result.weaponWorldTransform, input.supportGripLocal);
        result.primaryError = weaponSolverLength(weaponSolverSub(primaryWorld, input.primaryTargetWorld));
        result.supportError = weaponSolverLength(weaponSolverSub(supportWorld, input.supportTargetWorld));

        if (input.useSupportNormalTwist && input.supportNormalTwistFactor > 0.0f) {
            const Vector twistAxis =
                weaponSolverNormalize(weaponSolverSub(input.supportTargetWorld, input.primaryTargetWorld));
            const Vector currentNormalWorld =
                transform_math::localVectorToWorld(result.weaponWorldTransform, input.supportNormalLocal);
            const Vector desiredNormalWorld = input.supportNormalTargetWorld;
            const Vector currentProjected =
                weaponSolverNormalize(weaponSolverProjectOntoPlane(currentNormalWorld, twistAxis));
            const Vector desiredProjected =
                weaponSolverNormalize(weaponSolverProjectOntoPlane(desiredNormalWorld, twistAxis));

            if (weaponSolverLength(currentProjected) > input.minimumSeparation &&
                weaponSolverLength(desiredProjected) > input.minimumSeparation) {
                const float dotValue =
                    (std::max)(-1.0f, (std::min)(1.0f, weaponSolverDot(currentProjected, desiredProjected)));
                const Vector crossValue = weaponSolverCross(currentProjected, desiredProjected);
                const float signedAngle =
                    std::atan2(weaponSolverDot(twistAxis, crossValue), dotValue) * input.supportNormalTwistFactor;
                const auto twistRotation =
                    weaponSolverAxisAngleStored<decltype(input.weaponWorldTransform.rotate), Vector>(twistAxis,
                        signedAngle);
                result.rotationDelta =
                    weaponSolverApplyWorldRotationToStoredBasis<decltype(input.weaponWorldTransform.rotate), Vector>(
                        twistRotation, result.rotationDelta);

                const Vector supportPivot = input.supportTargetWorld;
                const Vector pivotToWeapon = weaponSolverSub(result.weaponWorldTransform.translate, supportPivot);
                const Vector rotatedPivotToWeapon =
                    weaponSolverApplyStoredWorldRotationToVector<decltype(input.weaponWorldTransform.rotate), Vector>(
                        twistRotation, pivotToWeapon);
                result.weaponWorldTransform.translate = weaponSolverAdd(supportPivot, rotatedPivotToWeapon);
                result.weaponWorldTransform.rotate =
                    weaponSolverApplyWorldRotationToStoredBasis<decltype(input.weaponWorldTransform.rotate), Vector>(
                        twistRotation, result.weaponWorldTransform.rotate);

                const Vector primaryAfterTwist =
                    transform_math::localPointToWorld(result.weaponWorldTransform, input.primaryGripLocal);
                const Vector primaryTwistCorrection = weaponSolverSub(input.primaryTargetWorld, primaryAfterTwist);
                result.weaponWorldTransform.translate =
                    weaponSolverAdd(result.weaponWorldTransform.translate, primaryTwistCorrection);

                const Vector primaryFinal =
                    transform_math::localPointToWorld(result.weaponWorldTransform, input.primaryGripLocal);
                const Vector supportFinal =
                    transform_math::localPointToWorld(result.weaponWorldTransform, input.supportGripLocal);
                result.primaryError = weaponSolverLength(weaponSolverSub(primaryFinal, input.primaryTargetWorld));
                result.supportError = weaponSolverLength(weaponSolverSub(supportFinal, input.supportTargetWorld));
            }
        }

        result.solved = true;
        return result;
    }

    template <class Transform, class Vector>
    inline WeaponTwoHandedSolverResult<Transform> solveTwoHandedWeaponTransformFrikPivot(
        const WeaponTwoHandedSolverInput<Transform, Vector>& input)
    {
        return solveTwoHandedWeaponTransform(input);
    }

    namespace weapon_support_acquisition_math
    {
        inline float smoothStepAlpha(float rawAlpha)
        {
            if (!std::isfinite(rawAlpha)) {
                return 0.0f;
            }
            const float alpha = std::clamp(rawAlpha, 0.0f, 1.0f);
            return alpha * alpha * (3.0f - 2.0f * alpha);
        }

        inline float timedSmoothStepAlpha(float elapsedSeconds, float durationSeconds)
        {
            if (!std::isfinite(elapsedSeconds) || !std::isfinite(durationSeconds)) {
                return 1.0f;
            }
            if (durationSeconds <= 0.0f) {
                return 1.0f;
            }
            return smoothStepAlpha((std::max)(0.0f, elapsedSeconds) / durationSeconds);
        }

        template <class Vector>
        inline bool isFiniteVector(const Vector& value)
        {
            return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
        }

        using transform_math::isFiniteRotation;
        using transform_math::isFiniteTransform;
        using transform_math::isInvertibleTransform;

        template <class Transform>
        inline bool tryCaptureSupportInputBaseline(const Transform& supportInputWorld,
            const Transform& supportGripTargetWorld, Transform& outInputToGripTargetLocal)
        {
            outInputToGripTargetLocal = {};
            if (!isInvertibleTransform(supportInputWorld) || !isInvertibleTransform(supportGripTargetWorld)) {
                return false;
            }

            const Transform relation = transform_math::composeTransforms(
                transform_math::invertTransform(supportInputWorld), supportGripTargetWorld);
            if (!isInvertibleTransform(relation)) {
                return false;
            }

            outInputToGripTargetLocal = relation;
            return true;
        }

        template <class Transform>
        inline bool tryResolveSupportInputTarget(const Transform& supportInputWorld,
            const Transform& inputToGripTargetLocal, Transform& outSupportTargetWorld)
        {
            outSupportTargetWorld = {};
            if (!isInvertibleTransform(supportInputWorld) || !isInvertibleTransform(inputToGripTargetLocal)) {
                return false;
            }

            const Transform target = transform_math::composeTransforms(supportInputWorld, inputToGripTargetLocal);
            if (!isInvertibleTransform(target)) {
                return false;
            }

            outSupportTargetWorld = target;
            return true;
        }

        template <class Transform>
        inline bool tryCaptureDynamicSupportDriverBaseline(const Transform& primaryDriverWorld,
            const Transform& primaryGripTargetWorld, const Transform& supportDriverWorld,
            const Transform& supportGripTargetWorld, Transform& outPrimaryDriverToTargetLocal,
            Transform& outSupportDriverToTargetLocal)
        {
            outPrimaryDriverToTargetLocal = {};
            outSupportDriverToTargetLocal = {};
            Transform primaryRelation{};
            Transform supportRelation{};
            if (!tryCaptureSupportInputBaseline(primaryDriverWorld, primaryGripTargetWorld, primaryRelation) ||
                !tryCaptureSupportInputBaseline(supportDriverWorld, supportGripTargetWorld, supportRelation)) {
                return false;
            }

            outPrimaryDriverToTargetLocal = primaryRelation;
            outSupportDriverToTargetLocal = supportRelation;
            return true;
        }

        template <class Transform>
        inline bool tryResolveDynamicSupportDriverTargets(const Transform& primaryDriverWorld,
            const Transform& primaryDriverToTargetLocal, const Transform& supportDriverWorld,
            const Transform& supportDriverToTargetLocal, Transform& outPrimaryTargetWorld,
            Transform& outSupportTargetWorld)
        {
            outPrimaryTargetWorld = {};
            outSupportTargetWorld = {};
            Transform primaryTarget{};
            Transform supportTarget{};
            if (!tryResolveSupportInputTarget(primaryDriverWorld, primaryDriverToTargetLocal, primaryTarget) ||
                !tryResolveSupportInputTarget(supportDriverWorld, supportDriverToTargetLocal, supportTarget)) {
                return false;
            }

            outPrimaryTargetWorld = primaryTarget;
            outSupportTargetWorld = supportTarget;
            return true;
        }

        template <class Matrix>
        inline bool shortestArcSlerpFromIdentity(const Matrix& fullRotationDelta, float alpha,
            Matrix& outPartialRotationDelta);

        template <class Matrix>
        inline float rotationAngleRadians(const Matrix& rotation);

        template <class Transform, class Vector>
        struct SurfaceAlignedHandFrameResult
        {
            Transform handWorld{};
            float appliedRotationRadians{ 0.0f };
            bool usedSurfaceNormal{ false };
            bool valid{ false };
        };

        template <class Transform, class Vector>
        inline SurfaceAlignedHandFrameResult<Transform, Vector> alignHandFrameToGripSurface(const Transform& handWorld,
            const Vector& palmPivotWorld, const Vector& palmNormalWorld, const Vector& targetGripPointWorld,
            const Vector& surfaceNormalWorld, float maxCorrectionRadians)
        {
            SurfaceAlignedHandFrameResult<Transform, Vector> result{};
            result.handWorld = handWorld;
            if (!isInvertibleTransform(handWorld) || !isFiniteVector(palmPivotWorld) ||
                !isFiniteVector(targetGripPointWorld)) {
                return result;
            }

            auto seatWithoutRotation = [&]() {
                result.handWorld.translate =
                    weaponSolverAdd(result.handWorld.translate, weaponSolverSub(targetGripPointWorld, palmPivotWorld));
                result.valid = isInvertibleTransform(result.handWorld);
            };

            const float palmLength = weaponSolverLength(palmNormalWorld);
            const float surfaceLength = weaponSolverLength(surfaceNormalWorld);
            if (!std::isfinite(maxCorrectionRadians) || maxCorrectionRadians <= 0.0f || palmLength <= 0.0001f ||
                surfaceLength <= 0.0001f) {
                seatWithoutRotation();
                return result;
            }

            const Vector currentPalmNormal = weaponSolverNormalize(palmNormalWorld);
            const Vector desiredPalmNormal = weaponSolverScale(weaponSolverNormalize(surfaceNormalWorld), -1.0f);
            const auto fullRotation = weaponSolverRotationBetweenStored<decltype(handWorld.rotate), Vector>(
                currentPalmNormal, desiredPalmNormal);
            const float fullAngle = rotationAngleRadians(fullRotation);
            if (!std::isfinite(fullAngle)) {
                seatWithoutRotation();
                return result;
            }

            decltype(handWorld.rotate) boundedRotation =
                transform_math::makeIdentityRotation<decltype(handWorld.rotate)>();
            const float alpha = fullAngle > 0.000001f ? std::clamp(maxCorrectionRadians / fullAngle, 0.0f, 1.0f) : 0.0f;
            if (fullAngle > 0.000001f && !shortestArcSlerpFromIdentity(fullRotation, alpha, boundedRotation)) {
                seatWithoutRotation();
                return result;
            }

            result.handWorld.rotate = weaponSolverApplyWorldRotationToStoredBasis<decltype(handWorld.rotate), Vector>(
                boundedRotation, handWorld.rotate);
            const Vector originFromPalm = weaponSolverSub(handWorld.translate, palmPivotWorld);
            result.handWorld.translate = weaponSolverAdd(targetGripPointWorld,
                weaponSolverApplyStoredWorldRotationToVector<decltype(handWorld.rotate), Vector>(boundedRotation,
                    originFromPalm));
            result.appliedRotationRadians = rotationAngleRadians(boundedRotation);
            result.usedSurfaceNormal = fullAngle > 0.000001f;
            result.valid = isInvertibleTransform(result.handWorld) && std::isfinite(result.appliedRotationRadians);
            return result;
        }

        inline bool normalizeQuaternion(float quaternion[4])
        {
            float lengthSquared = 0.0f;
            for (int index = 0; index < 4; ++index) {
                if (!std::isfinite(quaternion[index])) {
                    return false;
                }
                lengthSquared += quaternion[index] * quaternion[index];
            }
            if (!std::isfinite(lengthSquared) || lengthSquared <= 0.000001f) {
                return false;
            }

            const float inverseLength = 1.0f / std::sqrt(lengthSquared);
            for (int index = 0; index < 4; ++index) {
                quaternion[index] *= inverseLength;
            }
            return true;
        }

        template <class Matrix>
        inline bool shortestArcSlerpFromIdentity(const Matrix& fullRotationDelta, float alpha,
            Matrix& outPartialRotationDelta)
        {
            outPartialRotationDelta = transform_math::makeIdentityRotation<Matrix>();
            if (!std::isfinite(alpha) || !isFiniteRotation(fullRotationDelta)) {
                return false;
            }

            const float t = std::clamp(alpha, 0.0f, 1.0f);
            if (t <= 0.0f) {
                return true;
            }
            if (t >= 1.0f) {
                outPartialRotationDelta = fullRotationDelta;
                return true;
            }

            float target[4]{};
            transform_math::niRowsToHavokQuaternion(fullRotationDelta, target);
            if (!normalizeQuaternion(target)) {
                return false;
            }

            float cosTheta = target[3];
            if (cosTheta < 0.0f) {
                for (float& component : target) {
                    component = -component;
                }
                cosTheta = -cosTheta;
            }
            cosTheta = std::clamp(cosTheta, -1.0f, 1.0f);

            float partial[4]{};
            if (cosTheta > 0.9995f) {
                partial[0] = target[0] * t;
                partial[1] = target[1] * t;
                partial[2] = target[2] * t;
                partial[3] = 1.0f + (target[3] - 1.0f) * t;
            } else {
                const float theta = std::acos(cosTheta);
                const float sinTheta = std::sin(theta);
                if (!std::isfinite(sinTheta) || std::abs(sinTheta) <= 0.000001f) {
                    return false;
                }
                const float identityWeight = std::sin((1.0f - t) * theta) / sinTheta;
                const float targetWeight = std::sin(t * theta) / sinTheta;
                partial[0] = target[0] * targetWeight;
                partial[1] = target[1] * targetWeight;
                partial[2] = target[2] * targetWeight;
                partial[3] = identityWeight + target[3] * targetWeight;
            }

            if (!normalizeQuaternion(partial)) {
                return false;
            }
            outPartialRotationDelta = transform_math::havokQuaternionToNiRows<Matrix>(partial);
            return isFiniteRotation(outPartialRotationDelta);
        }

        template <class Matrix>
        inline float rotationDistanceRadians(const Matrix& from, const Matrix& to)
        {
            if (!isFiniteRotation(from) || !isFiniteRotation(to)) {
                return (std::numeric_limits<float>::quiet_NaN)();
            }

            float fromQuaternion[4]{};
            float toQuaternion[4]{};
            transform_math::niRowsToHavokQuaternion(from, fromQuaternion);
            transform_math::niRowsToHavokQuaternion(to, toQuaternion);
            if (!normalizeQuaternion(fromQuaternion) || !normalizeQuaternion(toQuaternion)) {
                return (std::numeric_limits<float>::quiet_NaN)();
            }

            const float dotValue = std::abs(fromQuaternion[0] * toQuaternion[0] + fromQuaternion[1] * toQuaternion[1] +
                fromQuaternion[2] * toQuaternion[2] + fromQuaternion[3] * toQuaternion[3]);
            return 2.0f * std::acos(std::clamp(dotValue, 0.0f, 1.0f));
        }

        template <class Matrix>
        inline float rotationAngleRadians(const Matrix& rotation)
        {
            return rotationDistanceRadians(transform_math::makeIdentityRotation<Matrix>(), rotation);
        }

        template <class Transform>
        struct PivotPreservingRotationResult
        {
            Transform weaponWorldTransform{};
            decltype(Transform{}.rotate) partialRotationDelta{};
            float primaryError{ 0.0f };
            float appliedRotationRadians{ 0.0f };
            bool valid{ false };
        };

        template <class Transform, class Vector>
        inline PivotPreservingRotationResult<Transform> applyRotationAroundPrimaryPivot(
            const Transform& oneHandWeaponWorld, const decltype(Transform{}.rotate)& fullRotationDelta,
            const Vector& primaryGripLocal, const Vector& primaryTargetWorld, float alpha)
        {
            PivotPreservingRotationResult<Transform> result{};
            result.weaponWorldTransform = oneHandWeaponWorld;
            result.partialRotationDelta = transform_math::makeIdentityRotation<decltype(oneHandWeaponWorld.rotate)>();

            if (!isFiniteTransform(oneHandWeaponWorld) || std::abs(oneHandWeaponWorld.scale) <= 0.0001f ||
                !isFiniteRotation(fullRotationDelta) || !isFiniteVector(primaryGripLocal) ||
                !isFiniteVector(primaryTargetWorld) || !std::isfinite(alpha) ||
                !shortestArcSlerpFromIdentity(fullRotationDelta, alpha, result.partialRotationDelta)) {
                return result;
            }

            result.weaponWorldTransform.rotate =
                weaponSolverApplyWorldRotationToStoredBasis<decltype(oneHandWeaponWorld.rotate), Vector>(
                    result.partialRotationDelta, oneHandWeaponWorld.rotate);

            const Vector primaryAfterRotation =
                transform_math::localPointToWorld(result.weaponWorldTransform, primaryGripLocal);
            result.weaponWorldTransform.translate = weaponSolverAdd(result.weaponWorldTransform.translate,
                weaponSolverSub(primaryTargetWorld, primaryAfterRotation));

            if (!isFiniteTransform(result.weaponWorldTransform)) {
                result.weaponWorldTransform = oneHandWeaponWorld;
                result.partialRotationDelta =
                    transform_math::makeIdentityRotation<decltype(oneHandWeaponWorld.rotate)>();
                return result;
            }

            const Vector primaryFinal =
                transform_math::localPointToWorld(result.weaponWorldTransform, primaryGripLocal);
            result.primaryError = weaponSolverLength(weaponSolverSub(primaryFinal, primaryTargetWorld));
            result.appliedRotationRadians = rotationAngleRadians(result.partialRotationDelta);
            result.valid = std::isfinite(result.primaryError) && std::isfinite(result.appliedRotationRadians);
            return result;
        }
    }
}
