#pragma once
#include <span>
#include "physics-interaction/grab/HeldObjectTarget.h"
#include "physics-interaction/native/havok/HavokPairCollisionFilter.h"

#include "RockConfig.h"
#include "physics-interaction/PhysicsBodyFrame.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/collision/CollisionSuppressionRegistry.h"
#include "physics-interaction/contact/ContactClock.h"
#include "physics-interaction/debug/SkeletonBoneDebugMath.h"
#include "physics-interaction/grab/GrabAuthoritySourceClockResampler.h"
#include "physics-interaction/grab/GrabConstraint.h"
#include "physics-interaction/grab/GrabCore.h"
#include "physics-interaction/grab/GrabFingerCapsuleSweep.h"
#include "physics-interaction/grab/GrabFingerProbePreview.h"
#include "physics-interaction/grab/GrabHeldObject.h"
#include "physics-interaction/grab/GrabMotionController.h"
#include "physics-interaction/grab/GrabOffsetAcquisition.h"
#include "physics-interaction/grab/GrabPinchPocket.h"
#include "physics-interaction/grab/GrabPoseReplay.h"
#include "physics-interaction/grab/GrabTelemetry.h"
#include "physics-interaction/grab/GrabThreePhase.h"
#include "physics-interaction/grab/HeldPlacementPolicy.h"
#include "physics-interaction/grab/SavedGrabCaptureFormat.h"
#include "physics-interaction/grab/TimedReleaseVelocityHistory.h"
#include "physics-interaction/hand/HandBoneColliderSet.h"
#include "physics-interaction/hand/HandInteractionStateMachine.h"
#include "physics-interaction/hand/HandLifecycle.h"
#include "physics-interaction/hand/HandSelection.h"
#include "physics-interaction/hand/HandVisual.h"
#include "physics-interaction/native/havok/BethesdaPhysicsBody.h"
#include "physics-interaction/native/havok/PhysicsUtils.h"
#include "physics-interaction/object/CountBasedAmmo.h"
#include "physics-interaction/object/ObjectDetection.h"
#include "physics-interaction/object/ObjectPhysicsBodySet.h"
#include "physics-interaction/object/RagdollBodyScope.h"
#include "physics-interaction/weapon/grip/WeaponGripTransfer.h"
#include "rock_support/Fo4VrRuntime.h"

#include "RE/Bethesda/TESObjectREFRs.h"
#include "RE/Bethesda/bhkPhysicsSystem.h"
#include "RE/Havok/hkReferencedObject.h"
#include "RE/Havok/hknpBodyCinfo.h"
#include "RE/Havok/hknpBodyId.h"
#include "RE/Havok/hknpWorld.h"

#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>
#include <source_location>
#include <utility>
#include <vector>

namespace rock
{
    class BodyBoneColliderSet;

    enum class GrabAttemptResult : std::uint8_t
    {
        Rejected,
        ContactUnavailable,
        Grabbed,
    };

    struct GrabProbeContact
    {
        std::array<grab_finger_probe_preview::FingerState, 5> states{};
        const char* reason = "notEvaluated";
        std::uint32_t triangleCount = 0;
        std::uint8_t fingerMask = 0;
        bool touching = false;
    };

    constexpr std::uint32_t ROCK_HAND_LAYER = 43;

    constexpr std::uint32_t INVALID_BODY_ID = 0x7FFF'FFFF;
    inline constexpr std::size_t kGrabCollisionSuppressionArmBodyCountPerHand = 3;
    inline constexpr std::size_t kGrabCollisionSuppressionBodyCountPerHand =
        hand_collider_semantics::kHandColliderBodyCountPerHand + kGrabCollisionSuppressionArmBodyCountPerHand;

    struct GrabPivotDebugSnapshot
    {
        RE::NiPoint3 handPivotWorld{};
        RE::NiPoint3 objectPivotWorld{};
        RE::NiPoint3 handBodyWorld{};
        RE::NiPoint3 objectBodyWorld{};
        float pivotErrorGameUnits = 0.0f;
    };

    struct GrabPocketNormalDebugSnapshot
    {
        RE::NiPoint3 contactPointWorld{};
        RE::NiPoint3 normalEndWorld{};
    };

    struct GrabAuthorityProxyDebugSnapshot
    {
        RE::NiTransform palmAuthorityBaseWorld{};
        RE::NiTransform proxyTargetWorld{};
        RE::NiPoint3 localOffsetGameUnits{};
        std::uint32_t palmMotionIndex{ body_frame::kFreeMotionIndex };
    };

    struct GrabAuthorityProxyClockDebugSnapshot
    {
        RE::NiTransform queuedProxyTargetWorld{};
        RE::NiTransform queuedRawHandWorld{};
        RE::NiTransform appliedProxyTargetWorld{};
        RE::NiTransform appliedRawHandWorld{};
        RE::hknpBodyId proxyBodyId{ INVALID_BODY_ID };
        std::uint64_t queuedSequence = 0;
        std::uint64_t flushSequence = 0;
        bool hasQueuedTarget = false;
        bool hasAppliedTarget = false;
    };

    struct GrabOverlayPointProbeSample
    {
        RE::NiTransform appliedProxyTargetWorld{};
        RE::NiTransform appliedRawHandWorld{};
        RE::hknpBodyId proxyBodyId{ INVALID_BODY_ID };
        RE::hknpBodyId objectBodyId{ INVALID_BODY_ID };
        std::uint64_t flushSequence = 0;
    };

    struct GrabPresentationNodeDebugPose
    {
        const RE::NiAVObject* node = nullptr;
        const RE::NiAVObject* parent = nullptr;
        RE::NiTransform local{};
        RE::NiTransform world{};
        RE::NiTransform previousWorld{};
        bool valid = false;
    };

    struct GrabPresentationNodeDebugSnapshot
    {
        GrabPresentationNodeDebugPose collisionOwner{};
        GrabPresentationNodeDebugPose referenceRoot{};
        GrabPresentationNodeDebugPose visibleGeometry{};
        GrabPresentationNodeDebugPose visibleGeometryParent{};
        std::uint64_t traceId = 0;
        grab_target::Kind targetKind = grab_target::Kind::None;
        held_object_drive_policy::HeldBodySetDriveMode driveMode{};
        bool looseWeapon = false;
    };

    struct GrabSupportFrameDebugSnapshot
    {
        std::array<RE::NiPoint3, 3> pivotTriangleWorld{};
        RE::NiPoint3 pivotWorld{};
        RE::NiPoint3 normalEndWorld{};
        RE::NiPoint3 supportAxisEndWorld{};
        RE::NiPoint3 binormalEndWorld{};
        float axisLengthGameUnits = 0.0f;
        const char* pivotAuthoritySource = "none";
        const char* activeGrabPointMode = "none";
        bool hasNormal = false;
        bool hasSupportAxis = false;
        bool hasBinormal = false;
        bool hasPivotTriangle = false;
        bool positionOnlyPivot = false;
        bool normalTrusted = false;
    };

    struct GrabForceTorqueDebugSnapshot
    {
        std::array<RE::NiPoint3, 3> pivotTriangleWorld{};
        RE::hknpBodyId pivotSourceBodyId{ INVALID_BODY_ID };
        RE::NiTransform liveBodyWorld{};
        RE::NiTransform desiredBodyWorld{};
        RE::NiTransform motorConstraintAWorld{};
        RE::NiTransform motorConstraintBWorld{};
        RE::NiTransform motorAtomTargetBodyWorld{};
        RE::NiTransform motorRelationInputBodyWorld{};
        RE::NiTransform motorRelationInverseBodyWorld{};
        RE::NiTransform motorSolverEffectiveBodyWorld{};
        RE::NiPoint3 targetPivotWorld{};
        RE::NiPoint3 livePivotWorld{};
        RE::NiPoint3 motorAnchorAWorld{};
        RE::NiPoint3 motorAnchorBWorld{};
        RE::NiPoint3 motorAtomTargetPivotWorld{};
        RE::NiPoint3 motorRelationPivotWorld{};
        RE::NiPoint3 motorAngularAxisEndWorld{};
        RE::NiPoint3 motorTargetBodyDeltaEndWorld{};
        RE::NiPoint3 activePivotBLiveBodyWorld{};
        RE::NiPoint3 activePivotBDesiredBodyWorld{};
        RE::NiPoint3 activePivotBVisualNodeWorld{};
        RE::NiPoint3 correctionEndWorld{};
        RE::NiPoint3 leverArmEndWorld{};
        RE::NiPoint3 torqueAxisEndWorld{};
        RE::NiPoint3 meshGripPointWorld{};
        RE::NiPoint3 visualMeshGripPointWorld{};
        RE::NiPoint3 captureMeshGripPointBodyWorld{};
        RE::NiPoint3 captureMeshGripPointVisualWorld{};
        float pivotErrorGameUnits = 0.0f;
        float pivotTrackingErrorGameUnits = 0.0f;
        float bodyVisualMeshLockErrorGameUnits = 0.0f;
        float activePivotBVisualLockErrorGameUnits = 0.0f;
        float captureGripLocalDeltaGameUnits = 0.0f;
        float captureFreezeBodyShiftGameUnits = 0.0f;
        float captureFreezeBodyRotationDegrees = 0.0f;
        float captureFreezePivotGapBeforeGameUnits = 0.0f;
        float captureFreezePivotGapAfterGameUnits = 0.0f;
        float captureFreezeShiftDot = 0.0f;
        float captureFreezePivotLeverGameUnits = 0.0f;
        float rotationErrorDegrees = 0.0f;
        float leverLengthGameUnits = 0.0f;
        float correctionLengthGameUnits = 0.0f;
        float torqueWitnessGameUnitsSquared = 0.0f;
        float motorTargetBodyDeltaGameUnits = 0.0f;
        float motorTargetBodyDeltaDegrees = 0.0f;
        float motorRelationInverseBodyDeltaGameUnits = 0.0f;
        float motorRelationInverseBodyDeltaDegrees = 0.0f;
        float motorAtomToRelationInverseDeltaDegrees = 0.0f;
        float motorSolverEffectiveBodyDeltaGameUnits = 0.0f;
        float motorSolverEffectiveBodyDeltaDegrees = 0.0f;
        float motorSolverEffectiveToAtomDeltaDegrees = 0.0f;
        float motorSolverEffectiveLiveABodyDeltaDegrees = 0.0f;
        float motorTargetProxyToLiveProxyDeltaDegrees = 0.0f;
        float motorTargetProxyToLiveProxyDeltaGameUnits = 0.0f;
        float motorTransformBRelationLocalDeltaGameUnits = 0.0f;
        float motorTransformBPivotToAnchorAGameUnits = 0.0f;
        float pocketDistanceGameUnits = 0.0f;
        float selectionDistanceGameUnits = 0.0f;
        float longLeverGameUnits = 0.0f;
        float positionConfidence = 0.0f;
        const char* pivotAuthoritySource = "none";
        const char* activeGrabPointMode = "none";
        const char* authorityFrameSource = "none";
        const char* acquisitionPhase = "none";
        const char* capturePivotAuthoritySource = "none";
        const char* captureGrabPointMode = "none";
        bool hasTorqueAxis = false;
        bool hasMotorConstraintFrames = false;
        bool hasMotorRelationFrames = false;
        bool hasMotorSolverEffectiveBody = false;
        bool hasMotorAngularCommand = false;
        bool hasMotorTargetBodyDelta = false;
        bool hasPivotTriangle = false;
        bool hasMeshGripPoint = false;
        bool hasVisualMeshGripPoint = false;
        bool hasActivePivotBVisualNode = false;
        bool hasCaptureMeshGripPoint = false;
        bool gripPointMutatedAfterCapture = false;
        bool positionOnlyPivot = false;
        bool normalTrusted = false;
    };

    enum class GrabReleaseCollisionRestoreMode : std::uint8_t
    {
        Delayed,
        Immediate
    };

    struct GrabSharedObjectContext
    {
        bool joiningPeerHeldObject = false;
        const SavedObjectState* peerSavedObjectState = nullptr;
        const active_grab_body_lifecycle::BodyLifecycleSnapshot* peerActiveGrabLifecycle = nullptr;
        const std::vector<std::uint32_t>* peerHeldBodyIds = nullptr;

        [[nodiscard]] bool hasPeerState() const noexcept
        {
            return joiningPeerHeldObject && peerSavedObjectState && peerSavedObjectState->isValid();
        }
    };

    struct GrabReleaseContext
    {
        bool finalObjectRelease = true;
        bool peerHandStillHolding = false;
        GrabReleaseDisposition disposition = GrabReleaseDisposition::PhysicalDrop;
        bool applyCapturedReleaseVelocity = true;
        const char* reason = "single-hand";
    };

    struct GrabReleaseOutcome
    {
        struct VelocitySnapshot
        {
            static constexpr std::size_t kMaxBodyIds = 64;

            bool available = false;
            RE::hknpBodyId primaryBodyId{ INVALID_BODY_ID };
            std::array<std::uint32_t, kMaxBodyIds> bodyIds{};
            std::uint32_t bodyCount = 0;
            RE::NiPoint3 linearVelocityHavok{};
            RE::NiPoint3 angularVelocityRadiansPerSecond{};
            bool overrideAngularVelocity = false;
        };

        bool released = false;
        RE::NiPointer<RE::TESObjectREFR> retainedRef{};
        RE::TESObjectREFR* refr = nullptr;
        std::uint32_t formID = 0;
        bool finalObjectRelease = true;
        VelocitySnapshot velocity{};

        [[nodiscard]] RE::NiPointer<RE::TESObjectREFR> takeRetainedReference() noexcept
        {
            refr = nullptr;
            return std::move(retainedRef);
        }
    };

    class Hand
    {
    public:
        enum class ExtractedItemHandoffStatus : std::uint8_t
        {
            None,
            Pending,
            Ready,
            InvalidSelection,
            MissingDroppedReference,
            TimedOut,
        };

        Hand(bool isLeft, const contact_clock::ContactClock& contactClock) :
            _isLeft(isLeft), _contactClock(contactClock)
        {}

        bool isLeft() const { return _isLeft; }

        HandState getState() const { return _state; }

        HandState getStateAtomic() const { return _stateAtomic.load(std::memory_order_acquire); }

        bool hasContactEvidenceSuppressedAtomic() const
        {
            return suppressesGeneratedHandContactEvidence(getStateAtomic());
        }

        const char* handName() const { return _isLeft ? "Left" : "Right"; }

        void reset();

        void collectHeldBodyIds(RE::TESObjectREFR* refr);

    private:
        void collectBodyIdsRecursive(RE::NiAVObject* node, int maxDepth = 10);
        void suppressHandCollisionForGrab(RE::hknpWorld* world);
        void restoreHandCollisionAfterGrab(RE::hknpWorld* world);
        void clearGrabHandCollisionSuppressionState();
        void clearPullRuntimeState(bool restorePreparedObject = true, const char* context = "clear-pull-runtime");
        void clearPullPrepTracking();
        void restorePullPrepIfActive(const char* context);
        bool consumePullPrepLifecycleForActiveGrab(RE::TESObjectREFR* refr,
            active_grab_body_lifecycle::BodyLifecycleSnapshot& outLifecycle);
        object_physics_body_set::BodySetScanOptions makeActiveGrabBodyScanOptions(
            const SelectedObject& selection) const;
        void clearGrabAcquisitionCache(const char* reason);
        void updateGrabAcquisitionCache(RE::bhkWorld* bhkWorld, RE::hknpWorld* hknpWorld);
        bool grabAcquisitionCacheMatches(RE::bhkWorld* bhkWorld, RE::hknpWorld* hknpWorld,
            const SelectedObject& selection, const object_physics_body_set::BodySetScanOptions& options) const;
        bool tryUseGrabAcquisitionBeforePrepCache(RE::bhkWorld* bhkWorld, RE::hknpWorld* hknpWorld,
            const SelectedObject& selection, const object_physics_body_set::BodySetScanOptions& options,
            object_physics_body_set::ObjectPhysicsBodySet& outBodySet) const;
        bool tryBuildGrabAcquisitionPreparedBodySetFromCache(RE::bhkWorld* bhkWorld, RE::hknpWorld* hknpWorld,
            const SelectedObject& selection, const object_physics_body_set::BodySetScanOptions& options,
            object_physics_body_set::ObjectPhysicsBodySet& outBodySet, bool& outPostPrepComplete) const;
        void updateSelectedCloseFingerPose();
        void clearSelectedCloseFingerPose();

    public:
        const std::vector<std::uint32_t>& getHeldBodyIds() const { return _heldBodyIds; }

        bool isHeldBodyId(std::uint32_t bodyId) const
        {
            const auto before = _heldBodyIdsSequence.load(std::memory_order_acquire);
            if (before & 1u)
                return false;
            const int count = _heldBodyIdsCount.load(std::memory_order_acquire);
            bool found = false;
            for (int i = 0; i < count; ++i)
                found = found || _heldBodyIdsSnapshot[i].load(std::memory_order_acquire) == bodyId;
            return found && before == _heldBodyIdsSequence.load(std::memory_order_acquire);
        }

        bool isHoldingAtomic() const { return _isHoldingFlag.load(std::memory_order_acquire); }

        const SelectedObject& getSelection() const { return _currentSelection; }

        bool hasSelection() const { return _currentSelection.isValid(); }

        struct GrabClockTelemetry
        {
            float physicsHz = 0.0f;
            float sourceIntervalSeconds = 0.0f;
        };

        GrabClockTelemetry getGrabClockTelemetry() const
        {
            return GrabClockTelemetry{
                .physicsHz = _lastGrabPhysicsHz.load(std::memory_order_relaxed),
                .sourceIntervalSeconds = _lastGrabSourceIntervalSeconds.load(std::memory_order_relaxed),
            };
        }

        static constexpr float kTouchActiveWindowSeconds = 5.0f / 90.0f;

        std::uint32_t getTouchedBodyId() const
        {
            const double stamp = _touchStampSeconds.load(std::memory_order_acquire);
            if (_contactClock.seconds() - stamp >= _contactClock.freshnessWindowSeconds(kTouchActiveWindowSeconds)) {
                return hand_semantic_contact_state::kInvalidBodyId;
            }
            return _touchBodyId.load(std::memory_order_acquire);
        }

        void clearTouch();

        bool isHolding() const { return isHoldingState(_state); }

        bool isHoldingLooseWeapon() const { return isHolding() && _heldObjectIsLooseWeapon; }

        bool isGrabHandCollisionRestorePending() const { return _grabHandCollisionSuppression.delayedRestorePending(); }

        bool isHoldingAuthoredSupportGrip() const
        {
            return isHoldingLooseWeapon() && _grabFrame.authoredLooseWeaponSupportGrip;
        }

        bool isHoldingFiringGrip() const
        {
            return isHoldingLooseWeapon() && _grabFrame.syntheticLooseWeaponPrimaryAttach &&
                !_grabFrame.authoredLooseWeaponSupportGrip;
        }

        bool heldWeaponGunstockAim() const
        {
            return isHoldingFiringGrip() && _grabFrame.looseObjectSharedPeerTrace != 0 && _looseShared.gunstockAim;
        }

        bool captureWeaponGripTransfer(weapon_grip_transfer::HandGrip& out) const;

        loose_weapon_authored_grab_policy::Arrangement heldWeaponArrangement() const
        {
            return _grabFrame.authoredWeaponArrangement;
        }

        RE::TESObjectREFR* getHeldRef() const { return _savedObjectState.refr; }

        const ActiveConstraint& getActiveConstraint() const { return _activeConstraint; }

        const SavedObjectState& getSavedObjectState() const { return _savedObjectState; }

        const active_grab_body_lifecycle::BodyLifecycleSnapshot& getActiveGrabLifecycle() const
        {
            return _activeGrabLifecycle;
        }

        bool tryGetHeldObjectGrabPivotWorld(RE::hknpWorld* world, RE::NiPoint3& outPivotWorld) const;
        bool getHeldBodyContactMesh(RE::hknpWorld* world, std::span<const GrabLocalTriangle>& triangles,
            RE::NiTransform& meshWorld, const HeldContactMeshCache*& cache) const;

        std::uint64_t heldGrabIdentity() const { return isHolding() ? _grabFrame.traceId : 0; }

        api::Status setHeldObjectTarget(api::OwnerToken, const api::grab::HeldObjectTarget&,
            std::span<const std::uint32_t> weaponBodies);
        api::Status clearHeldObjectTarget(api::OwnerToken);
        bool readHeldObjectRoot(RE::hknpWorld*, RE::NiTransform&) const;
        void flushConsumerObjectPairs(RE::hknpWorld*);
        bool getGrabPivotDebugSnapshot(RE::hknpWorld* world, GrabPivotDebugSnapshot& out) const;
        bool getGrabPocketNormalDebugSnapshot(RE::hknpWorld* world, GrabPocketNormalDebugSnapshot& out) const;
        bool getGrabAuthorityProxyDebugSnapshot(RE::hknpWorld* world, GrabAuthorityProxyDebugSnapshot& out) const;
        bool tryGetGrabAuthorityProxyClockDebugSnapshot(RE::hknpWorld* world,
            GrabAuthorityProxyClockDebugSnapshot& out);
        bool tryGetGrabOverlayPointProbeSample(RE::hknpWorld* world, GrabOverlayPointProbeSample& out);
        bool getGrabPresentationNodeDebugSnapshot(GrabPresentationNodeDebugSnapshot& out) const;
        bool getGrabSupportFrameDebugSnapshot(RE::hknpWorld* world, GrabSupportFrameDebugSnapshot& out) const;
        bool getGrabForceTorqueDebugSnapshot(RE::hknpWorld* world, GrabForceTorqueDebugSnapshot& out) const;
        bool buildGrabFingerProbePreview(grab_finger_probe_preview::Snapshot& out);
        void clearGrabFingerProbePreview() { _grabFingerProbePreview.clear(); }
        void trimGrabFingerProbePreview(float deltaSeconds);
        [[nodiscard]] GrabProbeContact evaluateGrabProbeContact(bool commitShare, bool handPocketOnlyGrab);

        void updateMeshReachLease(RE::hknpWorld* world, bool gripHeld, const RE::NiPoint3& handWorldPoint);
        void endMeshReachLease(const char* reason);
        [[nodiscard]] std::span<const std::uint32_t> meshReachLeaseBodies() const noexcept
        {
            return std::span(_meshReachLease.bodies).first(_meshReachLease.count);
        }
        GrabAttemptResult grabSelectedObject(RE::hknpWorld* world, const RE::NiTransform& handWorldTransform, float tau,
            float damping, float maxForce, float proportionalRecovery, float constantRecovery,
            const GrabSharedObjectContext& sharedContext = {}, const AuthoredWeaponGripPose* transferPose = nullptr);

        bool acquirePeerHeldCloseSelection(RE::bhkWorld* bhkWorld, RE::hknpWorld* hknpWorld,
            const SavedObjectState& peerSavedObjectState, const std::vector<std::uint32_t>& peerHeldBodyIds,
            const RE::NiPoint3& selectionOrigin, const RE::NiPoint3& palmNormal,
            const char** outRefusalReason = nullptr);

        bool promoteHeldObjectToConstraintDrive(RE::bhkWorld* bhkWorld, RE::hknpWorld* world,
            const RE::NiTransform& handWorldTransform, float tau, float damping, float maxForce,
            float proportionalRecovery, float constantRecovery, const char* reason);

        void updateHeldObject(RE::hknpWorld* world, const RE::NiTransform& handWorldTransform, float deltaTime,
            float forceFadeInTime, float tauMin, const GrabReleaseContext& releaseContext = {},
            Hand* peerHand = nullptr, const RE::NiTransform* peerHandWorld = nullptr);
        void publishHeldBodyScope(RE::hknpWorld* world);
        bool refreshRagdollBodyScope(RE::hknpWorld* world, const GrabReleaseContext& releaseContext);
        bool placeHeldBodiesOnHandTarget(RE::hknpWorld* world, const RE::NiTransform& primaryBodyWorld,
            const RE::NiTransform& targetBodyWorld, float gripErrorGameUnits);
        static std::size_t moveBodySetRigidly(RE::hknpWorld* world, std::uint32_t primaryBodyId,
            const std::vector<std::uint32_t>& bodyIds, const RE::NiTransform& worldDelta);
        bool validateHeldObjectUpdate(RE::hknpWorld* world, const GrabReleaseContext& releaseContext);

        bool restoreCountBasedAmmoAssembly(RE::hknpWorld* world, const count_based_ammo::Assembly& assembly,
            const object_physics_body_set::ObjectPhysicsBodySet& bodySet, const char* context);
        void carryCountBasedAmmoAnchor(RE::hknpWorld* world);
        void clearCountBasedAmmoCarry() noexcept { _ammoCarry = {}; }
        [[nodiscard]] std::uint32_t countBasedAmmoAnchorBodyId() const noexcept
        {
            return _ammoCarry.active() ? _ammoCarry.anchorBodyId : object_physics_body_set::INVALID_BODY_ID;
        }

        void captureHeldReleaseMotion(RE::hknpWorld* world, const RE::NiTransform& handWorldTransform,
            const game_frame_timing_policy::GameFrameTiming& timing);

        void captureCarriedWeaponMotion(const RE::NiTransform& handWorldTransform,
            const game_frame_timing_policy::GameFrameTiming& timing);

        struct CarriedWeaponThrow
        {
            bool available{ false };
            RE::NiPoint3 linearVelocityHavok{};
            RE::NiPoint3 angularVelocityRadiansPerSecond{};
        };
        [[nodiscard]] CarriedWeaponThrow composeCarriedWeaponThrow(float leverGameUnits) const;

        bool finalizeCollisionPose(RE::hknpWorld* world, const RE::NiTransform& rawHand, float deltaTime,
            const DirectSkeletonBoneSnapshot& bones)
        {
            return _boneColliders.finalizePose(world, _isLeft, rawHand, _handBody, deltaTime, bones);
        }

        void invalidateCollisionPose(RE::hknpWorld* world) { _boneColliders.invalidatePose(world, _handBody); }

        void applyReleaseVelocitySnapshot(RE::hknpWorld* world,
            const GrabReleaseOutcome::VelocitySnapshot& snapshot) const;

        GrabReleaseOutcome releaseGrabbedObject(RE::hknpWorld* world,
            GrabReleaseCollisionRestoreMode collisionRestoreMode = GrabReleaseCollisionRestoreMode::Delayed,
            const GrabReleaseContext& releaseContext = {},
            const std::source_location& caller = std::source_location::current());
        void updateGrabVisualReturn(const RE::NiTransform& trackedHandWorld, float deltaTime);
        void cancelGrabVisualReturn(const char* reason);

        bool isGrabVisualReturnActive() const { return _grabVisualReturn.active; }

        void abandonHavokStateAfterWorldLoss();
        void updateDelayedGrabHandCollisionRestore(RE::hknpWorld* world, float deltaTime);

        bool lockFarSelection();
        bool lockGesturePullSelection(RE::bhkWorld* bhkWorld, RE::hknpWorld* world, const RE::NiPoint3& handOrigin);
        bool refreshGesturePullSelection(RE::bhkWorld* bhkWorld, RE::hknpWorld* world, const RE::NiPoint3& handOrigin,
            RE::NiPoint3& targetWorld);
        bool unlockFarSelection();
        bool startDynamicPull(RE::hknpWorld* world, const RE::NiTransform& handWorldTransform);
        bool updateDynamicPull(RE::hknpWorld* world, const RE::NiTransform& handWorldTransform, float deltaTime);
        void capturePullSeat(RE::hknpWorld* world, RE::NiAVObject* rootNode, const RE::NiPoint3& pulledMeshPointWorld);
        bool tryComputePullSeatBodyWorld(const RE::NiTransform& rawHandWorld, RE::NiTransform& outBodyWorld) const;
        void prepareLibraryGrabPose(RE::TESObjectREFR* refr, RE::NiAVObject* rootNode,
            const std::vector<TriangleData>& worldTriangles, bool rigidObject);
        bool findLibraryGrabPose(RE::TESObjectREFR* refr, saved_grab_offset::HandOffset& out) const;
        void prewarmLibraryGrabPose();
        bool libraryGrabPoseKnown(std::uint32_t baseFormId, float scale, std::uint8_t ammoVariant) const;
        bool startLibraryGrabPoseJob(RE::TESObjectREFR* refr, const RE::NiTransform& objectFrameWorld,
            std::uint8_t ammoVariant, const std::vector<TriangleData>& worldTriangles);
        void finishLibraryGrabPoseJob(float grabFrameMilliseconds);
        bool hasOwnAuthoredGrabOffset(RE::TESObjectREFR* refr) const;
        void finishPullPrepAsPhysicalDropIfActive(const char* context);
        bool hasActivePullCatchIntent() const;
        bool hasArrivedPullCatchIntent() const;
        bool hasPendingPullCatchCommit() const;
        bool advancePullCatchCommit(float deltaTime, float maxCommitSeconds);
        bool advancePullCatchWindow(float deltaTime, float windowSeconds);
        void notePullCatchCommitAttemptFailed();
        RE::TESObjectREFR* getPullCatchIntentRef() const;
        bool pullCatchPointWithin(RE::hknpWorld* world, const RE::NiPoint3& originWorld, float radiusGameUnits,
            RE::NiPoint3* outPointWorld = nullptr, float* outDistanceGameUnits = nullptr) const;
        [[nodiscard]] std::span<const std::uint32_t> pullFlightBodyIds() const noexcept;
        bool reacquirePullCatchCloseSelection(RE::bhkWorld* bhkWorld, RE::hknpWorld* hknpWorld,
            const RE::NiPoint3& selectionOrigin, const RE::NiPoint3& palmNormal, float radiusGameUnits);
        bool beginExtractedItemHandoff(const api::native_interaction::ExtractedReference& dropResult,
            const RE::NiPoint3& sourceHitPointWorld);
        bool hasPendingExtractedItemHandoff() const;
        ExtractedItemHandoffStatus advanceExtractedItemHandoff(RE::bhkWorld* bhkWorld, RE::hknpWorld* hknpWorld,
            float deltaSeconds, float maxHandoffSeconds);
        bool replaceExtractedSelectionWithLooseObject(RE::bhkWorld* bhkWorld, RE::hknpWorld* hknpWorld,
            RE::TESObjectREFR* droppedRef, const RE::NiPoint3& sourceHitPointWorld);
        bool acquireForceGrabLooseSelection(RE::bhkWorld* bhkWorld, RE::hknpWorld* hknpWorld,
            RE::TESObjectREFR* targetRef, const RE::NiPoint3& sourcePointWorld, std::uint32_t preferredBodyId,
            float maxDistanceGame, bool allowProjectileLayerForExactTarget, bool equippedWeaponTransfer = false);
        void clearExtractedItemHandoff(const char* reason = "cleared");
        void clearPullCatchIntent(const char* reason = "cleared");
        void clearSelectionState(bool rememberDeselect);

        void updateSelection(RE::bhkWorld* bhkWorld, RE::hknpWorld* hknpWorld, const RE::NiPoint3& selectionOrigin,
            const RE::NiPoint3& closeSelectionDirection, const RE::NiPoint3& farSelectionDirection,
            const RE::NiPoint3& pinchOrigin, const RE::NiPoint3& pinchDirection, bool hasPinchOrigin,
            const FarSelectionHmdConeGate& farHmdConeGate, float deltaTime,
            const OtherHandSelectionContext& otherHandContext);

        struct LivePalmAnchorReference
        {
            bool valid = false;
            RE::NiTransform world{};
            std::uint32_t motionIndex{ body_frame::kFreeMotionIndex };
            bool hasMotionVelocity = false;
            RE::NiPoint3 linearVelocityHavok{};
            RE::NiPoint3 angularVelocityRadiansPerSecond{};
        };

        RE::hknpBodyId getCollisionBodyId() const { return _handBody.getBodyId(); }

        RE::hknpBodyId getGrabAuthorityProxyBodyId() const { return _grabAuthorityProxy.getBodyId(); }

        bool hasCollisionBody() const { return _handBody.isValid(); }
        bool collisionCreateWaitedOnPose() const { return _boneColliders.createWaitedOnPose(); }

        BethesdaPhysicsBody& getHandBody() { return _handBody; }

        const BethesdaPhysicsBody& getHandBody() const { return _handBody; }

        bool tryResolveLivePalmAnchorReference(RE::hknpWorld* world, LivePalmAnchorReference& outReference) const;
        RE::NiPoint3 computeGrabPivotAWorld(RE::hknpWorld* world,
            const RE::NiTransform& fallbackHandWorldTransform) const;
        void logGrabPoseQuality();
        void writeGrabPoseReplay(const root_flattened_finger_skeleton_runtime::Snapshot& rendered,
            const RE::NiTransform& renderedObjectWorld);
        bool tryComputeGrabProxyLocalPalmPocketFrameWorld(RE::hknpWorld* world, RE::NiTransform& outFrameWorld) const;
        bool tryComputeGrabProxyLocalPalmPocketPivotAWorld(RE::hknpWorld* world, RE::NiPoint3& outPivotWorld) const;

        bool tryComputeGrabProxyFrameForRawHand(const RE::NiTransform& rawHandWorld,
            RE::NiTransform& outProxyWorld) const;
        bool tryComputePresentedHeldGrabProxyFrame(RE::NiTransform& outProxyWorld) const;
        bool tryResolvePalmTargetGrabProxy(RE::NiTransform& outProxyWorld, RE::NiTransform& outRawHandWorld) const;
        bool resolveAuthoredGrabOffset(const SelectedObject& sel, bool looseWeaponGrab, bool programmaticArrival,
            bool joiningPeerHeldObject, saved_grab_offset::HandOffset& out, bool& outFixedPose) const;

        struct GrabFingerPoseSnapshot
        {
            std::array<float, 5> values{ 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
            bool hasJointValues = false;
            std::array<float, 15> jointValues{};
        };

        bool tryGetLiveGrabFingerPoseSnapshot(GrabFingerPoseSnapshot& outSnapshot) const;

        bool tryBuildSavedGrabCapture(RE::hknpWorld* world, const RE::NiTransform& savedObjectProxyLocal,
            saved_grab_capture::HandCapture& outCapture) const;

        std::uint32_t getHandColliderBodyCount() const { return _boneColliders.getBodyCount(); }

        std::uint32_t getHandColliderBodyIdAtomic(std::size_t index) const
        {
            return _boneColliders.getBodyIdAtomic(index);
        }

        bool isHandColliderBodyId(std::uint32_t bodyId) const { return _boneColliders.isColliderBodyIdAtomic(bodyId); }

        bool tryGetHandColliderMetadata(std::uint32_t bodyId, HandColliderBodyMetadata& outMetadata) const
        {
            return _boneColliders.tryGetBodyMetadataAtomic(bodyId, outMetadata);
        }

        bool tryGetHandColliderMetadataAtIndex(std::uint32_t index, std::uint32_t bodyId,
            HandColliderBodyMetadata& outMetadata) const
        {
            return _boneColliders.tryGetBodyMetadataAtIndexAtomic(index, bodyId, outMetadata);
        }

        bool tryGetPalmAnchorTarget(RE::NiTransform& outTarget) const
        {
            return _boneColliders.tryGetPalmAnchorTarget(outTarget);
        }

        const dynamic_hand_twin::TwinTargets& dynamicTwinTargets() const { return _boneColliders.dynamicTwinTargets(); }

        std::size_t getPinkyOperatingProbes(std::array<RE::NiPoint3, 2>& outProbes) const;
        bool tryGetPinchFingerFrame(grab_pinch_pocket_policy::FingerFrame& outFrame) const;

        RE::hknpShape* buildDynamicTwinShape(const dynamic_hand_twin::TwinSlotFrame& slotFrame, bool isPalm) const
        {
            return _boneColliders.buildDynamicTwinShape(slotFrame, isPalm);
        }

        void recordSemanticContact(const HandColliderBodyMetadata& metadata, std::uint32_t otherBodyId,
            const hand_semantic_contact_state::SemanticContactVector* contactPointGame,
            const hand_semantic_contact_state::SemanticContactVector* contactNormalGame, bool touchTarget);
        void clearSemanticContactEvidence();
        bool getFreshSemanticContactForRole(hand_collider_semantics::HandColliderRole role,
            std::uint32_t maxFramesSinceContact, hand_semantic_contact_state::SemanticContactRecord& outContact) const;
        hand_semantic_contact_state::SemanticContactCollection collectFreshSemanticContactsWithinSeconds(
            float maxAgeSeconds) const;
        hand_semantic_contact_state::SemanticContactCollection collectFreshSemanticContactsForBodyWithinSeconds(
            std::uint32_t targetBodyId, float maxAgeSeconds) const;

        bool createCollision(RE::hknpWorld* world, void* bhkWorld, const RE::NiTransform& rollAuthorityWorld);

        void setPhysicsCallbackGate(PhysicsCallbackQuiescenceGate* gate)
        {
            _boneColliders.setPhysicsCallbackGate(gate);
        }

        void destroyCollision(void* bhkWorld);

        void updateCollisionTransform(RE::hknpWorld* world, const RE::NiTransform& rollAuthorityWorld, float deltaTime,
            const DirectSkeletonBoneSnapshot& colliderBones);

        void flushPendingCollisionPhysicsDrive(RE::hknpWorld* world,
            const havok_physics_timing::PhysicsTimingSample& timing);
        void flushPendingCustomGrabAuthority(RE::hknpWorld* world,
            const havok_physics_timing::PhysicsTimingSample& timing);
        void observeCustomGrabAuthorityAfterSolve(RE::hknpWorld* world,
            const havok_physics_timing::PhysicsTimingSample& timing);
        bool beginStashCandidate();
        bool cancelStashCandidate();
        bool beginConsumeCandidate();
        bool cancelConsumeCandidate();

    private:
        struct ValidatedGrabSelection;
        struct GrabBodyPreparation;
        struct GrabProxyPreparation;
        struct GrabMeshCaptureSetup;

        struct GrabMeshExtraction
        {
            RE::NiAVObject* meshSourceNode = nullptr;
            MeshExtractionStats stats{};
            std::vector<TriangleData> meshTriangles{};
            std::vector<GrabSurfaceTriangleData> surfaceTriangles{};
            GrabSurfaceQueryIndex queryIndex{};
            std::vector<GrabLocalTriangle> objectLocalTriangles{};

            void reset()
            {
                meshSourceNode = nullptr;
                stats = {};
                meshTriangles.clear();
                surfaceTriangles.clear();
                queryIndex.clear();
                objectLocalTriangles.clear();
            }
        };
        struct GrabSurfaceEvidence;
        struct GrabBodyResolution;
        struct ResolvedGrabBodyCapture;
        struct GrabPivotEvidence;
        struct GrabCommitPreparationInput;
        struct GrabBodyFrameCaptureInput;
        struct GrabBodyFrameCapture;
        struct GrabSeatCaptureInput;
        struct GrabSeatCaptureResult;
        struct GrabFrozenCommitInput;
        struct GrabPostFreezeInput;
        struct GrabConstraintCommitInput;
        held_object_target::Lease _consumerObjectTarget{};
        // Guarded by _grabAuthorityProxyMutex; reconciled at pre-collide only.
        struct ConsumerPairSet
        {
            HavokPairCollisionLeaseSet leases{};
            std::array<HavokPairCollisionLeaseSet::DesiredPair, 34> desired{};
            std::size_t count{};
            std::uint64_t expire{};
        };
        ConsumerPairSet _consumerPairSet;
        std::uint64_t runtimeFrameForObjectTarget() const;
        struct HeldDriveUpdate;
        bool validateSelectedGrab(RE::hknpWorld* world, const GrabSharedObjectContext& sharedContext,
            ValidatedGrabSelection& outSelection);
        bool coordinateLooseObjectProxy(RE::hknpWorld* world, Hand* peer, const RE::NiTransform* peerHandWorld,
            RE::NiTransform& proxyWorld);
        bool updateHeldDrive(RE::hknpWorld* world, const RE::NiTransform& handWorldTransform, float deltaTime,
            float forceFadeInTime, float tauMin, const GrabReleaseContext& releaseContext, HeldDriveUpdate& outUpdate,
            Hand* peerHand, const RE::NiTransform* peerHandWorld);
        bool updateHeldVisualPresentation(RE::hknpWorld* world, const RE::NiTransform& handWorldTransform,
            float deltaTime, const HeldDriveUpdate& driveUpdate, const GrabReleaseContext& releaseContext,
            bool& outConvergingAcquisitionPhase);
        void updateHeldAcquisition(RE::hknpWorld* world, const RE::NiTransform& handWorldTransform, float deltaTime,
            const HeldDriveUpdate& driveUpdate, bool convergingAcquisitionPhase);
        void finalizeHeldObjectUpdate(RE::hknpWorld* world, float forceFadeInTime, const HeldDriveUpdate& driveUpdate);
        void prepareSelectedGrabBodies(RE::hknpWorld* world, const GrabSharedObjectContext& sharedContext,
            const ValidatedGrabSelection& selection, GrabBodyPreparation& outPreparation);
        bool prepareGrabProxyAuthority(RE::hknpWorld* world, const RE::NiTransform& handWorldTransform,
            GrabProxyPreparation& outPreparation);
        bool prepareGrabMeshCapture(const RE::NiTransform& handWorldTransform, const ValidatedGrabSelection& selection,
            const std::string& objectName, GrabMeshCaptureSetup& outSetup);
        void extractGrabMeshEvidence(RE::hknpWorld* world, RE::hknpBodyId objectBodyId, RE::NiAVObject* rootNode,
            RE::NiAVObject* collidableNode, RE::NiAVObject* meshSourceNode, bool handPocketOnlyGrab,
            bool surfaceEvidenceRequired, GrabMeshExtraction& outExtraction);
        void resolveGrabSurfaceEvidence(const ValidatedGrabSelection& selection, const GrabProxyPreparation& proxy,
            const GrabMeshCaptureSetup& capture, const GrabMeshExtraction& mesh,
            GrabSurfaceEvidence& outEvidence);
        void resolveGrabBodyAndContactPolicy(const ValidatedGrabSelection& selection,
            const object_physics_body_set::ObjectPhysicsBodySet& beforePrepBodySet,
            const object_physics_body_set::ObjectPhysicsBodySet& preparedBodySet,
            const active_grab_body_lifecycle::BodyLifecycleSnapshot& activeLifecycle, const GrabProxyPreparation& proxy,
            GrabSurfaceEvidence& surface, GrabBodyResolution& outResolution);
        bool captureResolvedGrabBody(RE::hknpWorld* world, const GrabMeshCaptureSetup& meshCapture,
            const GrabBodyResolution& resolution,
            const object_physics_body_set::ObjectPhysicsBodySet& beforePrepBodySet,
            const std::vector<TriangleData>& meshTriangles, const RE::NiPointer<RE::TESObjectREFR>& selectedRef,
            std::uint16_t selectedOriginalMotionPropsId, const std::string& objectName,
            ResolvedGrabBodyCapture& outCapture, std::vector<GrabLocalTriangle>& outLocalMeshTriangles);
        void resolveGrabPivotEvidence(const GrabProxyPreparation& proxy, const ResolvedGrabBodyCapture& bodyCapture,
            const GrabSurfaceEvidence& surface, GrabPivotEvidence& outEvidence);
        void beginResolvedGrabCommit(const GrabCommitPreparationInput& input);
        bool captureGrabBodyFrame(RE::hknpWorld* world, const GrabBodyFrameCaptureInput& input,
            GrabBodyFrameCapture& outCapture);
        bool resolveGrabSeatCapture(const GrabSeatCaptureInput& input, GrabSeatCaptureResult& outCapture);
        bool commitFrozenGrabAuthority(const GrabFrozenCommitInput& input);
        void initializePostFreezeGrab(RE::hknpWorld* world, const GrabPostFreezeInput& input);
        bool commitGrabConstraintAndPose(RE::hknpWorld* world, const GrabConstraintCommitInput& input);
        void abortInProgressGrabCommit();
        void clearHeldRuntimeFields();

        struct GrabFingerSolveFrame
        {
            RE::NiTransform objectWorld{};
            RE::NiTransform liveHandWorld{};
            RE::NiTransform solveHandWorld{};
            RE::NiPoint3 pivotWorld{};
            bool touchHeld = false;
            const char* stage = "";
        };

        void solveAndPublishGrabFingerPose(const GrabFingerSolveFrame& frame);
        void beginGrabPoseReplay(const GrabFingerSolveFrame& frame,
            const std::vector<GrabLocalTriangle>& localTriangles,
            const root_flattened_finger_skeleton_runtime::Snapshot& solveSkeleton,
            const grab_finger_capsule_sweep::Result& solve, const grab_finger_capsule_sweep::Options& options);

        HandTransitionResult applyTransition(const HandTransitionRequest& request);

        bool createProxyConstraintGrabDrive(RE::bhkWorld* bhkWorld, RE::hknpWorld* world, RE::hknpBodyId objectBodyId,
            const RE::NiTransform& proxyWorldTransform, const RE::NiTransform& rawHandWorldTransform,
            const RE::NiPoint3& grabPivotAWorld, float tau, float damping, float maxForce, float authorityForceScale,
            float proportionalRecovery, float constantRecovery, bool looseWeaponGrab, const char* reason);
        bool updateProxyConstraintGrabDriveTarget(RE::hknpWorld* world, const RE::NiTransform& proxyWorldTransform,
            RE::NiTransform& outDesiredObjectWorld, RE::NiTransform& outDesiredBodyWorld,
            RE::NiPoint3& outDesiredTargetPointWorld, RE::NiPoint3& outActivePivotBBodyLocalGame);
        enum class GrabAuthorityProxyFramePolicy : std::uint8_t
        {
            LivePalmOnly = 0,
            PreferQueuedPalmTarget
        };
        bool resolveGrabAuthorityProxyFrame(RE::hknpWorld* world, RE::NiTransform& outProxyWorld,
            const char*& outSource,
            GrabAuthorityProxyFramePolicy policy = GrabAuthorityProxyFramePolicy::LivePalmOnly) const;
        bool resolveActiveGrabAuthorityPivotAWorld(const RE::NiTransform& proxyWorldTransform,
            RE::NiPoint3& outPivotWorld) const;
        bool updateConstraintGrabDriveMotors(RE::hknpWorld* world, float deltaTime, float forceFadeInTime, float tauMin,
            float authorityForceScale, bool heldBodyColliding,
            const grab_motion_controller::HeldAuthorityState& heldAuthority);
        void queueProxyGrabAuthorityTarget(const RE::NiTransform& proxyWorldTransform,
            const RE::NiTransform& rawHandWorldTransform, const char* proxyFrameSource, float deltaTime,
            float forceFadeInTime, float tauMin, float grabPositionErrorGameUnits, float grabRotationErrorDegrees,
            float authorityForceScale, bool heldBodyColliding);
        void destroyGrabAuthorityProxy(RE::bhkWorld* bhkWorld);
        void abandonGrabAuthorityProxy();
        void clearGrabAuthorityProxyRuntime();
        void destroyGrabAuthorityProxyLocked(RE::bhkWorld* bhkWorld);
        void abandonGrabAuthorityProxyLocked();
        void clearGrabAuthorityProxyRuntimeLocked();
        void beginGrabVisualReturn();
        void clearGrabVisualReturn(const char* reason, bool logCancellation);
        bool tryGetGrabDriveObjectWorldTransform(RE::hknpWorld* world, RE::hknpBodyId bodyId,
            RE::NiTransform& outTransform) const;
        RE::NiPoint3 activeProxyConstraintPivotBLocalGame() const;

        struct PullCatchIntent
        {
            bool active = false;
            bool commitPending = false;
            RE::TESObjectREFR* refr = nullptr;
            std::uint32_t formId = 0;
            std::uint32_t primaryBodyId = INVALID_BODY_ID;
            grab_target::Kind targetKind = grab_target::Kind::LooseObject;
            float commitElapsedSeconds = 0.0f;
            float windowElapsedSeconds = 0.0f;
            std::uint32_t failedCommitAttempts = 0;
        };

        struct ExtractedItemHandoff
        {
            bool active = false;
            RE::ObjectRefHandle handle{};
            RE::NiPointer<RE::TESObjectREFR> droppedRef;
            RE::NiPoint3 sourceHitPointWorld{};
            float elapsedSeconds = 0.0f;
            std::uint32_t attempts = 0;
            std::uint32_t actorFormId = 0;
            std::uint32_t itemFormId = 0;
            std::uint32_t droppedFormId = 0;
        };

        struct GrabAcquisitionCache
        {
            enum class Stage : std::uint8_t
            {
                Empty,
                PreScanRunning,
                PreScanReady,
            };

            RE::TESObjectREFR* refr = nullptr;
            RE::NiPointer<RE::NiAVObject> rootNode;
            RE::NiPointer<RE::NiAVObject> hitNode;
            RE::bhkWorld* bhkWorld = nullptr;
            RE::hknpWorld* hknpWorld = nullptr;
            std::uint32_t formId = 0;
            std::uint32_t selectedBodyId = INVALID_BODY_ID;
            std::uint32_t rightHandBodyId = INVALID_BODY_ID;
            std::uint32_t leftHandBodyId = INVALID_BODY_ID;
            std::uint32_t sourceBodyId = INVALID_BODY_ID;
            grab_target::Kind targetKind = grab_target::Kind::LooseObject;
            bool allowProjectileLayerForExactTarget = false;
            int maxDepth = 0;
            Stage stage = Stage::Empty;
            object_physics_body_set::ObjectPhysicsBodyScanCursor scanCursor;
            object_physics_body_set::ObjectPhysicsBodyScanCache scanCache;
            object_physics_body_set::ObjectPhysicsBodySet beforePrepBodySet;
            object_physics_body_set::ObjectPhysicsBodyScanCache postPrepScanCache;
            object_physics_body_set::ObjectPhysicsBodySet postPrepBodySet;
            bool postPrepComplete = false;
            bool valid = false;

            void clear() noexcept
            {
                refr = nullptr;
                rootNode.reset();
                hitNode.reset();
                bhkWorld = nullptr;
                hknpWorld = nullptr;
                formId = 0;
                selectedBodyId = INVALID_BODY_ID;
                rightHandBodyId = INVALID_BODY_ID;
                leftHandBodyId = INVALID_BODY_ID;
                sourceBodyId = INVALID_BODY_ID;
                targetKind = grab_target::Kind::LooseObject;
                allowProjectileLayerForExactTarget = false;
                maxDepth = 0;
                stage = Stage::Empty;
                scanCursor.clear();
                scanCache.clear();
                beforePrepBodySet = {};
                postPrepScanCache.clear();
                postPrepBodySet = {};
                postPrepComplete = false;
                valid = false;
            }
        };

        void armPullCatchIntent(RE::TESObjectREFR* refr, std::uint32_t primaryBodyId, grab_target::Kind targetKind);
        void markPullCatchIntentArrived();
        bool pullCatchIntentMatchesSelection() const;

        bool _isLeft;
        const contact_clock::ContactClock& _contactClock;
        HandState _state = HandState::Idle;
        std::atomic<HandState> _stateAtomic{ HandState::Idle };

        BethesdaPhysicsBody _handBody;
        HandBoneColliderSet _boneColliders;

        SelectedObject _currentSelection;
        struct GestureSelection
        {
            RE::NiPointer<RE::NiAVObject> root;
            std::uintptr_t collisionOwner = 0;
            selection_query_policy::BodyLocalSelectionAnchor anchor{};
        };
        GestureSelection _gestureSelection;
        struct SelectionTracking
        {
            SelectedObject cachedFarCandidate;
            int farDetectCounter = 0;
            float holdSeconds = 0.0f;
            int deselectCooldown = 0;
            RE::TESObjectREFR* lastDeselectedRef = nullptr;
        };
        SelectionTracking _selectionTracking;
        GrabAcquisitionCache _grabAcquisitionCache;
        int _selectionHighlightRefreshFrames = 0;

        std::atomic<int> _heldBodyContactFrame{ 100 };
        held_placement_policy::SurfaceContactState _heldSurfaceContact;
        mutable std::mutex _heldContactMutex;
        struct HeldBodyContactData
        {
            RE::NiPoint3 contactPointHavok{};
            RE::NiPoint3 contactNormalHavok{};
            std::uint32_t heldBodyId = INVALID_BODY_ID;
            std::uint32_t otherBodyId = INVALID_BODY_ID;
            std::uint32_t otherLayer = 0xFFFF'FFFFu;
            bool hasNormal = false;
        };
        HeldBodyContactData _heldContactData{};

        collision_suppression_registry::SuppressionLeaseSet<kGrabCollisionSuppressionBodyCountPerHand>
            _grabHandCollisionSuppression{ collision_suppression_registry::CollisionSuppressionOwner::Grab };
        std::atomic<std::uint32_t> _touchBodyId{ hand_semantic_contact_state::kInvalidBodyId };
        std::atomic<double> _touchStampSeconds{ -1.0e9 };

        struct SemanticContactSet
        {
            template <class Value>
            using Slots = std::array<std::atomic<Value>, hand_semantic_contact_state::kMaxSemanticContactRecords>;

            std::mutex writeMutex;
            Slots<double> seconds{};
            Slots<std::uint32_t> valid{};
            Slots<std::uint32_t> role{};
            Slots<std::uint32_t> finger{};
            Slots<std::uint32_t> segment{};
            Slots<std::uint32_t> handBodyId{};
            Slots<std::uint32_t> otherBodyId{};
            Slots<std::uint32_t> frames{};
            Slots<std::uint32_t> runStartFrames{};
            Slots<std::uint32_t> sequence{};
            Slots<std::uint32_t> hasPointGame{};
            Slots<std::uint32_t> hasNormalGame{};
            Slots<float> pointGameX{};
            Slots<float> pointGameY{};
            Slots<float> pointGameZ{};
            Slots<float> normalGameX{};
            Slots<float> normalGameY{};
            Slots<float> normalGameZ{};
        };
        SemanticContactSet _semanticContactSet;

    public:
        bool isHeldBodyColliding() const { return _heldBodyContactFrame.load(std::memory_order_acquire) < 5; }

        void notifyHeldSurfaceContact(std::uint32_t heldBody, std::uint32_t surfaceBody)
        {
            _heldSurfaceContact.publish(heldBody, surfaceBody);
        }

        held_placement_policy::SurfaceContact readHeldSurfaceContact() const { return _heldSurfaceContact.read(); }

        struct HeldBodyContactSnapshot
        {
            RE::NiPoint3 contactPointHavok{};
            RE::NiPoint3 contactNormalHavok{};
            std::uint32_t heldBodyId = INVALID_BODY_ID;
            std::uint32_t otherBodyId = INVALID_BODY_ID;
            std::uint32_t otherLayer = 0xFFFF'FFFFu;
            bool recent = false;
            bool hasNormal = false;
        };

        void clearHeldBodyContactSnapshot()
        {
            _heldSurfaceContact.clear();
            {
                std::scoped_lock lock(_heldContactMutex);
                _heldContactData = {};
            }
            _heldBodyContactFrame.store(100, std::memory_order_release);
        }

        void notifyHeldBodyContact()
        {
            {
                std::scoped_lock lock(_heldContactMutex);
                _heldContactData = {};
            }
            _heldBodyContactFrame.store(0, std::memory_order_release);
        }

        void notifyHeldBodyContact(std::uint32_t heldBodyId, std::uint32_t otherBodyId, std::uint32_t otherLayer,
            const RE::NiPoint3& contactPointHavok, const RE::NiPoint3& contactNormalHavok, bool hasNormal)
        {
            {
                std::scoped_lock lock(_heldContactMutex);
                _heldContactData = HeldBodyContactData{
                    .contactPointHavok = contactPointHavok,
                    .contactNormalHavok = contactNormalHavok,
                    .heldBodyId = heldBodyId,
                    .otherBodyId = otherBodyId,
                    .otherLayer = otherLayer,
                    .hasNormal = hasNormal,
                };
            }
            _heldBodyContactFrame.store(0, std::memory_order_release);
        }

        HeldBodyContactSnapshot readHeldBodyContactSnapshot() const
        {
            HeldBodyContactSnapshot snapshot{};
            snapshot.recent = isHeldBodyColliding();
            if (!snapshot.recent) {
                return snapshot;
            }
            HeldBodyContactData data{};
            {
                std::scoped_lock lock(_heldContactMutex);
                data = _heldContactData;
            }
            snapshot.heldBodyId = data.heldBodyId;
            snapshot.otherBodyId = data.otherBodyId;
            snapshot.otherLayer = data.otherLayer;
            snapshot.hasNormal = data.hasNormal;
            snapshot.contactPointHavok = data.contactPointHavok;
            snapshot.contactNormalHavok = data.contactNormalHavok;
            return snapshot;
        }

        void tickHeldBodyContact()
        {
            _heldSurfaceContact.tick();
            int current = _heldBodyContactFrame.load(std::memory_order_acquire);
            if (current < 100) {
                _heldBodyContactFrame.compare_exchange_weak(current, current + 1, std::memory_order_release,
                    std::memory_order_relaxed);
            }
        }

    private:
        struct HeldHandMotionSample
        {
            RE::NiPoint3 localLinearVelocityHavok{};
            RE::NiPoint3 angularVelocityRadiansPerSecond{};
            bool hasLocalLinearVelocity = false;
            bool hasAngularVelocity = false;
        };

        HeldHandMotionSample recordHeldControllerMotionSample(const RE::NiTransform& handWorldTransform,
            const game_frame_timing_policy::GameFrameTiming& timing);
        void recordHeldObjectVelocitySample(RE::hknpWorld* world);

        ActiveConstraint _activeConstraint;
        std::atomic<float> _lastGrabPhysicsHz{ 0.0f };
        std::atomic<float> _lastGrabSourceIntervalSeconds{ 0.0f };
        BethesdaPhysicsBody _grabAuthorityProxy;
        RE::bhkWorld* _grabAuthorityProxyBhkWorld = nullptr;
        RE::hknpWorld* _grabAuthorityProxyHknpWorld = nullptr;
        RE::NiPoint3 _grabAuthorityPivotAProxyLocalGame{};
        RE::NiPoint3 _grabAuthorityPivotBConstraintLocalGame{};
        bool _grabAuthorityProxyFrameValid = false;

        struct GrabAuthorityProxyPendingTarget
        {
            RE::NiTransform proxyWorld{};
            RE::NiTransform rawHandWorld{};
            const char* proxyFrameSource = "unknown";
            float deltaTime = 0.0f;
            float forceFadeInTime = 0.0f;
            float tauMin = 0.0f;
            float grabPositionErrorGameUnits = 0.0f;
            float grabRotationErrorDegrees = 0.0f;
            float authorityForceScale = 1.0f;
            bool heldBodyColliding = false;
            bool valid = false;
        };

        GrabAuthorityProxyPendingTarget _grabAuthorityPendingTarget{};
        // Guarded by _grabAuthorityProxyMutex.
        grab_authority_source_clock::GameClockPhaseLock _grabAuthoritySourceClock{};
        RE::NiTransform _lastAppliedGrabAuthorityProxyWorld{};
        RE::NiTransform _lastAppliedGrabAuthorityRawHandWorld{};
        bool _hasLastAppliedGrabAuthorityProxyWorld = false;
        GeneratedKeyframedBodyDriveState _grabAuthorityProxyDriveState{};
        std::uint64_t _grabAuthorityProxyQueuedSequence = 0;
        std::uint64_t _grabAuthorityProxyFlushSequence = 0;
        std::uint64_t _grabAuthorityProxyFailedFlushes = 0;
        float _grabAuthorityProxyLastFlushDeltaSeconds = 0.0f;
        int _grabAuthorityProxyLogCounter = 0;
        std::atomic<bool> _grabAuthorityProxyReleasePending{ false };
        std::mutex _grabAuthorityProxyMutex;
        SavedObjectState _savedObjectState;
        active_grab_body_lifecycle::BodyLifecycleSnapshot _activeGrabLifecycle;
        float _grabStartTime = 0.0f;
        std::uint64_t _heldObjectUpdateFrame = 0;
        int _heldLogCounter = 0;

        CanonicalGrabFrame _grabFrame;
        GrabMeshExtraction _grabMeshExtraction;
        struct GrabSharedExtraction
        {
            bool valid = false;
            std::uint64_t frameIndex = 0;
            RE::NiAVObject* meshNode = nullptr;
            int depth = 0;
            bool handPocketOnlyGrab = false;
            MeshExtractionStats stats{};
            std::vector<TriangleData> meshTriangles{};
            std::vector<GrabSurfaceTriangleData> surfaceTriangles{};

            void clear()
            {
                valid = false;
                meshNode = nullptr;
                stats = {};
                meshTriangles.clear();
                surfaceTriangles.clear();
            }
        };
        GrabSharedExtraction _grabSharedExtraction;
        grab_offset_acquisition::Transition<RE::NiTransform> _grabOffsetAcquisition;
        struct LooseShared
        {
            grab_offset_acquisition::Transition<RE::NiTransform> acquisition;
            std::uint64_t acquisitionPeer{};
            std::uint64_t acquisitionFrame{};
            bool gunstockAim{};
            float handBlendAlpha{ -1.0f };
        };
        LooseShared _looseShared;
        std::uint64_t _looseWeaponReturnStartFrame{};
        hand_visual_lerp_math::VisualReturnConfig _grabVisualReturnConfig{};
        float _grabOffsetMaximumGripError = 0.0f;
        float _grabOffsetMaximumRotationError = 0.0f;
        grab_three_phase::AcquisitionPhase _grabAcquisitionPhase = grab_three_phase::AcquisitionPhase::Idle;
        grab_three_phase::ObjectGripArea _grabObjectGripAtGrab{};
        held_object_drive_policy::HeldBodySetDriveDecision _heldDriveDecision{};
        struct RagdollGrab
        {
            RE::NiPointer<RE::NiCollisionObject> owner;
            RE::NiPointer<RE::BSTriShape> surface;
            std::uint32_t triangle = 0;
        };
        RagdollGrab _ragdollGrab;
        held_object_drive_policy::HeldBodySetDriveDecision _pullDriveDecision{};
        struct CountBasedAmmoCarry
        {
            std::uint32_t anchorBodyId = INVALID_BODY_ID;
            std::uint32_t primaryBodyId = INVALID_BODY_ID;
            RE::NiTransform anchorFromPrimary{};

            [[nodiscard]] bool active() const noexcept
            {
                return anchorBodyId != INVALID_BODY_ID && primaryBodyId != INVALID_BODY_ID;
            }
        };
        CountBasedAmmoCarry _ammoCarry{};
        bool _heldObjectIsLooseWeapon = false;
        struct GrabFingers
        {
            bool posePublished = false;
            bool sweptArc = false;
            bool localTransformFinalizePending = false;
            std::array<float, 15> jointPose{};
            std::array<RE::NiTransform, 15> localTransforms{};
            std::uint16_t localTransformMask = 0;
            grab_finger_pose_runtime::SolvedGrabFingerPose pose{};
            grab_finger_pose_runtime::FingerPoseTriangleSpatialIndex triangleIndex{};
            bool hasJointPose = false;
            bool hasLocalTransforms = false;
            bool hasPose = false;
        };
        GrabFingers _grabFingers;
        struct GrabConverge
        {
            float stableInsidePocketSeconds = 0.0f;
            float previousGripErrorGameUnits = std::numeric_limits<float>::max();
        };
        GrabConverge _grabConverge;
        float _grabTransitPlacementElapsedSeconds = 0.0f;
        struct GrabDeviationHistory
        {
            std::array<float, 5> samples{};
            std::size_t count = 0;
            std::size_t next = 0;
        };
        GrabDeviationHistory _grabDeviation;
        RE::NiTransform _grabVisualHandTransform{};
        bool _hasGrabVisualHandTransform = false;
        RE::NiTransform _lastPublishedGrabVisualHandTransform{};
        bool _hasLastPublishedGrabVisualHandTransform = false;
        hand_visual_lerp_math::VisualReturnTransition<RE::NiTransform> _grabVisualReturn{};
        struct GrabVisualHandLerp
        {
            RE::NiTransform startTransform{};
            float elapsedSeconds = 0.0f;
            float durationSeconds = 0.0f;
        };
        GrabVisualHandLerp _grabVisualHandLerp;
        int _grabPoseQualityUpdatesRemaining = -1;
        std::optional<grab_pose_replay::Record> _grabPoseReplay;

        struct GrabFingerProbePreviewCache
        {
            std::vector<GrabLocalTriangle> localTriangles;
            std::vector<std::pair<float, std::uint32_t>> nearestScratch;
            grab_finger_pose_runtime::FingerPoseTriangleSpatialIndex index{};
            RE::NiPoint3 indexCenterLocal{};
            std::uintptr_t objectNodeKey = 0;
            std::uintptr_t meshNodeKey = 0;
            std::uint32_t refFormId = 0;
            bool extracted = false;
            bool indexCoversAll = false;
            bool rigid = true;

            struct ShapePlacement
            {
                std::uintptr_t shape = 0;
                RE::NiTransform inObject{};
            };

            std::vector<ShapePlacement> shapePlacements;
            std::vector<ShapePlacement> placementScratch;
            // 0 = visual node, 1 = collision owner, 2 = root.
            std::uint8_t sourceNode = 0;
            bool placementsComplete = false;
            float unusedSeconds = 0.0f;

            void clear()
            {
                localTriangles.clear();
                localTriangles.shrink_to_fit();
                nearestScratch.clear();
                nearestScratch.shrink_to_fit();
                shapePlacements.clear();
                shapePlacements.shrink_to_fit();
                placementScratch.clear();
                placementScratch.shrink_to_fit();
                sourceNode = 0;
                placementsComplete = false;
                unusedSeconds = 0.0f;
                index.clear();
                indexCenterLocal = {};
                objectNodeKey = 0;
                meshNodeKey = 0;
                refFormId = 0;
                extracted = false;
                indexCoversAll = false;
                rigid = true;
            }
        };
        bool solveSelectedObjectProbes(grab_finger_probe_preview::Snapshot& out, bool refreshDeformingMesh,
            bool commitShare = false, bool handPocketOnlyGrab = false);
        void beginMeshReachLease(RE::bhkWorld* bhkWorld, RE::hknpWorld* world);
        GrabFingerProbePreviewCache _grabFingerProbePreview{};

        struct MeshReachLease
        {
            static constexpr std::size_t kMaxBodies = 32;
            RE::NiPointer<RE::TESObjectREFR> ref{};
            RE::hknpWorld* world = nullptr;
            std::array<std::uint32_t, kMaxBodies> bodies{};
            std::size_t count = 0;
        };
        MeshReachLease _meshReachLease{};
        struct SelectedClose
        {
            bool fingerPoseActive = false;
            RE::NiPoint3 lastOrigin{};
            bool hasLastOrigin = false;
            float handSpeedMetersPerSecond = 0.0f;
        };
        SelectedClose _selectedClose;

        struct ReleaseObjectSample
        {
            RE::hknpWorld* world = nullptr; // Identity only, never dereferenced by readback.
            std::uint32_t bodyId = INVALID_BODY_ID;
            std::uint64_t grabTrace = 0;
            std::uint64_t solve = 0;
            double capturedAt = 0.0;
            RE::NiPoint3 velocity{};
        };
        struct ReleaseTracking
        {
            release_velocity::History<RE::NiPoint3> controllerHistory;
            release_velocity::History<RE::NiPoint3> objectHistory;
            std::uint64_t controllerFrame = 0;
            // Guarded by _grabAuthorityProxyMutex (written by physics, read by game thread).
            ReleaseObjectSample objectSample;
            double objectNotBefore = 0.0;
        };
        ReleaseTracking _release;
        struct PreviousHeldSample
        {
            bool valid = false;
            RE::NiTransform rawHandWorld{};
            RE::NiTransform roomWorld{};
            const char* roomSource = nullptr;
        };
        PreviousHeldSample _previousHeld;
        RE::NiPoint3 _lastHeldHandPositionHavok{};

        std::vector<std::uint32_t> _heldBodyIds;
        std::vector<std::uint32_t> _pulledBodyIds;
        active_grab_body_lifecycle::BodyLifecycleSnapshot _pullActiveLifecycle;
        struct PullPrep
        {
            RE::hknpWorld* hknpWorld = nullptr;
            RE::NiPointer<RE::NiAVObject> rootNode{};
            RE::NiPointer<RE::TESObjectREFR> refr{};
            grab_target::Kind targetKind = grab_target::Kind::LooseObject;
            std::uint16_t originalMotionPropsId = 1;
            bool restoreArmed = false;
        };
        PullPrep _pullPrep;
        std::uint32_t _pulledPrimaryBodyId = INVALID_BODY_ID;
        struct PullFlight
        {
            RE::NiPoint3 meshPointBodyLocal{};
            pull_motion_math::TargetVelocityEstimate<RE::NiPoint3> targetVelocity{};
            pull_motion_math::PullProgress progress{};
            float elapsedSeconds = 0.0f;
            float durationSeconds = 0.0f;
            RE::NiPoint3 previousObjectPointHavok{};
            bool hasPreviousObjectPoint = false;
        };
        PullFlight _pullFlight;
        struct PullPresentation
        {
            RE::NiPoint3 axisBodyLocal{};
            bool valid = false;
        };
        PullPresentation _pullPresentation;
        struct PullSeat
        {
            bool valid = false;
            RE::NiTransform objectProxyLocal{};
            RE::NiTransform bodyInFrame{};
            float frameScale = 1.0f;
            RE::NiPoint3 meshPointBody{};
        };
        PullSeat _pullSeat;
        struct LibraryGrabPose
        {
            std::uint32_t baseFormId = 0;
            float scale = 1.0f;
            std::uint8_t ammoVariant = 0;
            bool found = false;
            saved_grab_offset::HandOffset offset{};
        };
        static constexpr std::size_t kMaxLibraryGrabPoses = 48;
        std::vector<LibraryGrabPose> _libraryGrabPoses;
        std::size_t _libraryGrabPoseNext = 0;
        struct LibraryGrabPoseJob;
        std::shared_ptr<LibraryGrabPoseJob> _libraryGrabPoseJob;
        // Identity only, never dereferenced.
        const RE::TESObjectREFR* _libraryPrewarmRef = nullptr;
        PullCatchIntent _pullCatchIntent{};
        ExtractedItemHandoff _extractedItemHandoff{};

        static constexpr int MAX_HELD_BODIES = 64;
        std::atomic<std::uint32_t> _heldBodyIdsSnapshot[MAX_HELD_BODIES]{};
        std::atomic<std::uint32_t> _heldBodyIdsSequence{ 0 };
        std::atomic<int> _heldBodyIdsCount{ 0 };

        std::atomic<bool> _isHoldingFlag{ false };

        VatsSelectionHighlight _selectionHighlight;

    public:
        bool playSelectionHighlightCandidate(RE::TESObjectREFR* refr, RE::NiAVObject* node,
            selection_highlight_policy::VatsHighlightSource source)
        {
            if (!node) {
                return false;
            }

            return _selectionHighlight.play(refr, node, g_rockConfig.rockHighlightEnabled, handName(),
                selection_highlight_policy::vatsHighlightSourceName(source));
        }

        bool playSelectionHighlight(const SelectedObject& selection)
        {
            if (!selection_highlight_policy::shouldUseVatsHighlightForSelection(selection.isFarSelection)) {
                stopSelectionHighlight();
                return false;
            }

            auto* referenceRoot = selection.refr ? selection.refr->Get3D() : nullptr;
            _selectionHighlightRefreshFrames = 0;
            if (selection.targetKind == grab_target::Kind::ExtractableItem) {
                if (playSelectionHighlightCandidate(selection.refr, selection.visualNode,
                        selection_highlight_policy::VatsHighlightSource::VisualNode)) {
                    return true;
                }
                if (selection.hitNode != selection.visualNode &&
                    playSelectionHighlightCandidate(selection.refr, selection.hitNode,
                        selection_highlight_policy::VatsHighlightSource::HitNode)) {
                    return true;
                }
                if (playSelectionHighlightCandidate(selection.refr, referenceRoot,
                        selection_highlight_policy::VatsHighlightSource::ReferenceRoot)) {
                    return true;
                }
                return false;
            }
            if (playSelectionHighlightCandidate(selection.refr, referenceRoot,
                    selection_highlight_policy::VatsHighlightSource::ReferenceRoot)) {
                return true;
            }
            if (selection.visualNode != selection.hitNode &&
                playSelectionHighlightCandidate(selection.refr, selection.visualNode,
                    selection_highlight_policy::VatsHighlightSource::VisualNode)) {
                return true;
            }
            if (selection.hitNode != referenceRoot &&
                playSelectionHighlightCandidate(selection.refr, selection.hitNode,
                    selection_highlight_policy::VatsHighlightSource::HitNode)) {
                return true;
            }

            return false;
        }

        void refreshSelectionHighlight(const SelectedObject& selection)
        {
            if (!g_rockConfig.rockHighlightEnabled || !selection.isValid() ||
                !selection_highlight_policy::shouldUseVatsHighlightForSelection(selection.isFarSelection)) {
                stopSelectionHighlight();
                return;
            }

            ++_selectionHighlightRefreshFrames;
            if (!selection_highlight_policy::shouldRefreshVatsHighlightAttempt(g_rockConfig.rockHighlightEnabled,
                    selection.refr != nullptr, _selectionHighlightRefreshFrames,
                    selection_highlight_policy::kVatsHighlightRefreshIntervalFrames)) {
                return;
            }

            if (_selectionHighlight.isActiveForReference(selection.refr)) {
                _selectionHighlight.refreshActive(g_rockConfig.rockHighlightEnabled, handName());
            } else {
                playSelectionHighlight(selection);
            }
            _selectionHighlightRefreshFrames = 0;
        }

        void stopSelectionHighlight()
        {
            _selectionHighlightRefreshFrames = 0;
            _selectionHighlight.stop();
        }
    };
}
