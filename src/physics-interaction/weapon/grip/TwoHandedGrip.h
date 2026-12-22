// Equipped-weapon grip controller (firing grip, support/part grips, part carry, recoil, scope).
#pragma once
#include "physics-interaction/weapon/authored/AuthoredWeaponGripPose.h"
#include "physics-interaction/weapon/grip/WeaponGripTransfer.h"
#include "physics-interaction/weapon/handling/GunstockDebug.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <source_location>
#include <span>

#include "api/FRIKApiV2.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/grab/MeshGrab.h"
#include "physics-interaction/hand/HandFrame.h"
#include "physics-interaction/hand/HandVisual.h"
#include "physics-interaction/native/havok/PhysicsUtils.h"
#include "physics-interaction/visual/HandWorldClaimRegistryPolicy.h"
#include "physics-interaction/weapon/authored/AuthoredSupportGrabPolicy.h"
#include "physics-interaction/weapon/authored/AuthoredWeaponGripActivationPolicy.h"
#include "physics-interaction/weapon/collision/DynamicWeaponCollisionPolicy.h"
#include "physics-interaction/weapon/collision/WeaponCollision.h"
#include "physics-interaction/weapon/equip/EquippedWeaponDropPolicy.h"
#include "physics-interaction/weapon/equip/EquippedWeaponToggleGrabPolicy.h"
#include "physics-interaction/weapon/grip/FiringGripReattachZonePolicy.h"
#include "physics-interaction/weapon/grip/WeaponAuthority.h"
#include "physics-interaction/weapon/grip/WeaponNodeWriteBlockPolicy.h"
#include "physics-interaction/weapon/grip/WeaponSupport.h"
#include "physics-interaction/weapon/handling/EquippedWeaponHandlingSettings.h"
#include "physics-interaction/weapon/parts/WeaponInteraction.h"
#include "physics-interaction/weapon/parts/WeaponPartGripReportPolicy.h"
#include "physics-interaction/weapon/recoil/RecoilController.h"
#include "physics-interaction/weapon/scope/NativeScopeSightAnchorPolicy.h"

#include "RE/NetImmerse/NiAVObject.h"
#include "RE/NetImmerse/NiNode.h"

namespace RE
{
    class TESObjectWEAP;
}

#include "RE/NetImmerse/NiTransform.h"

namespace rock
{
    class DynamicWeaponCollisionRuntime;

    namespace authored_weapon_grip_library
    {
        struct FiringFingerPose;
    }

    namespace grab_finger_pose_runtime
    {
        struct SolvedGrabFingerPose;
    }

    enum class TwoHandedState
    {
        Inactive,
        Touching,
        Gripping,
        PartCarry,
        PrimaryOnly,
        SurfaceSupported,
    };

    struct EquippedWeaponPrimaryGripInput
    {
        bool held{ false };
        bool pressed{ false };
        bool released{ false };
    };

    struct EquippedWeaponScopeHandDriverFrame
    {
        bool valid{ false };
        RE::NiTransform world{};
        bool nodeAvailable{ false };
        bool worldFinite{ false };
    };

    struct EquippedWeaponGripFrameInput
    {
        bool leftGripHeld{ false };
        bool rightGripHeld{ false };
        bool leftHandHoldingObject{ false };
        bool rightHandHoldingObject{ false };
        bool leftHandAvailableForAcquisition{ false };
        bool rightHandAvailableForAcquisition{ false };
        bool leftReattachEligible{ false };
        bool rightReattachEligible{ false };
        // FO4VR may keep ScopeMenu open outside an active sight; renderer request is the entry/exit authority.
        bool scopeMenuOpen{ false };
        bool manualScopeActivationRequested{ false };
        bool nativeScopeRequestStateValid{ false };
        bool nativeScopeRequestActive{ false };
        EquippedWeaponScopeHandDriverFrame leftHandDriverFrame{};
        EquippedWeaponScopeHandDriverFrame rightHandDriverFrame{};
        EquippedWeaponPrimaryGripInput primaryGripInput{};
        EquippedWeaponPrimaryGripInput leftPhysicalGripInput{};
        EquippedWeaponPrimaryGripInput rightPhysicalGripInput{};
        RE::NiPoint3 hmdPositionWorld{};
        equipped_weapon_toggle_grab_policy::Mode weaponGrabMode{ equipped_weapon_toggle_grab_policy::Mode::HoldBoth };
        bool animationBoundaryActive{ false };
        bool hasHmdFrame{ false };
        weapon_recoil_policy::WeaponEvidence recoilWeapon{};
    };

    using EquippedWeaponHandGripOccupancy = equipped_weapon_toggle_grab_policy::HandGripOccupancy;
    using EquippedWeaponGripOccupancy = equipped_weapon_toggle_grab_policy::GripOccupancy;

    struct EquippedWeaponGripReleaseRetention
    {
        bool left{ false };
        bool right{ false };
    };

    struct TwoHandedGripUpdateResult
    {
        EquippedWeaponGripOccupancy before{};
        EquippedWeaponGripOccupancy after{};
        EquippedWeaponGripReleaseRetention releaseRetained{};
    };

    struct AuthoredSupportGripIndicatorFrame
    {
        RE::NiPoint3 positionWeaponLocal{};
        std::uint64_t weaponGenerationKey{ 0 };
        bool supportHandIsLeft{ true };
        bool weaponLocalValid{ false };
        bool visible{ false };
    };

    struct FiringGripReattachIndicatorFrame
    {
        RE::NiPoint3 positionWeaponLocal{};
        std::uint64_t weaponGenerationKey{ 0 };
        bool handIsLeft{ false };
        bool weaponLocalValid{ false };
        bool visible{ false };
    };

    struct FiringGripReattachZoneDebugSnapshot
    {
        struct HandSample
        {
            RE::NiPoint3 palmWorld{};
            float alongAxisGameUnits{ 0.0f };
            float perpendicularDistanceGameUnits{ 0.0f };
            float radialDistanceGameUnits{ 0.0f };
            float downGameUnits{ 0.0f };
            float forwardGameUnits{ 0.0f };
            firing_grip_reattach_zone_policy::Side side{ firing_grip_reattach_zone_policy::Side::None };
            bool evaluated{ false };
            bool gripHeld{ false };
            bool reachPass{ false };
            bool radiusPass{ false };
            bool inside{ false };
        };

        RE::NiPoint3 gripWorld{};
        RE::NiPoint3 weaponLeftAxisWorld{};
        RE::NiPoint3 weaponDownAxisWorld{};
        float reachGameUnits{ 0.0f };
        float cylinderRadiusGameUnits{ 0.0f };
        firing_grip_reattach_zone_policy::Shape shape{ firing_grip_reattach_zone_policy::Shape::Sector };
        // 0 = left, 1 = right.
        std::array<HandSample, 2> hands{};
        bool valid{ false };
    };

    struct TwoHandedGripDebugSnapshot
    {
        RE::NiTransform weaponWorld{};
        RE::NiTransform rightRequestedHandWorld{};
        RE::NiTransform leftRequestedHandWorld{};
        RE::NiPoint3 rightGripWorld{};
        RE::NiPoint3 leftGripWorld{};
    };

    struct AuthoredSupportGripDebugSnapshot
    {
        static constexpr std::size_t kPoseLandmarkCount = 6;

        RE::NiTransform weaponWorld{};
        RE::NiPoint3 authoredPalmSeatWeaponLocal{};
        RE::NiPoint3 authoredPalmSeatWorld{};
        RE::NiPoint3 liveTouchProbeWeaponLocal{};
        RE::NiPoint3 liveTouchProbeWorld{};
        RE::NiPoint3 supportSideAxisWorld{};
        RE::NiPoint3 downAxisWorld{};
        RE::NiPoint3 referenceAxisWorld{};
        RE::NiPoint3 approachDirectionWorld{};
        std::array<RE::NiPoint3, kPoseLandmarkCount> poseLandmarksWorld{};
        std::array<RE::NiPoint3, kPoseLandmarkCount> poseSurfaceWitnessWorld{};
        std::array<float, kPoseLandmarkCount> poseSurfaceDistanceGameUnits{};
        float weaponRelativeDistanceGameUnits{ 0.0f };
        float worldReadbackDistanceGameUnits{ 0.0f };
        float frameAgreementErrorGameUnits{ 0.0f };
        float touchRadiusGameUnits{ 0.0f };
        float radialCapGameUnits{ 0.0f };
        float supportSideDot{ -1.0f };
        float downDot{ -1.0f };
        float sweptArcDot{ -1.0f };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t captureSequence{ 0 };
        std::uint32_t weaponFormID{ 0 };
        std::uint32_t effectiveEquipSlotFormID{ 0 };
        std::uint32_t baseEquipSlotFormID{ 0 };
        authored_weapon_grip_activation_policy::WeaponFamily weaponFamily{
            authored_weapon_grip_activation_policy::WeaponFamily::Unknown
        };
        authored_weapon_grip_activation_policy::HandTopology handTopology{
            authored_weapon_grip_activation_policy::HandTopology::Invalid
        };
        authored_weapon_grip_activation_policy::ActivationRegion selectedRegion{
            authored_weapon_grip_activation_policy::ActivationRegion::None
        };
        std::uint8_t poseSurfaceWitnessMask{ 0 };
        std::uint8_t poseSurfaceWitnessCount{ 0 };
        bool supportHandIsLeft{ true };
        bool insideTouchRadius{ false };
        bool effectiveEquipSlotUsesInstanceData{ false };
        bool classifierSupported{ false };
        bool canonicalAxesValid{ false };
        bool sharedFiringZone{ false };
        bool directionUsedLastStableSample{ false };
        bool radialPass{ false };
        bool directionPass{ false };
        bool topologyPass{ false };
        bool activationSpatialPass{ false };
        bool poseEvidenceEvaluated{ false };
        bool poseEvidencePass{ false };
        authored_support_grab_policy::Capability authoredCapability{
            authored_support_grab_policy::Capability::Pending
        };
        authored_support_grab_policy::CapabilityReason authoredCapabilityReason{
            authored_support_grab_policy::CapabilityReason::AwaitingIdentity
        };
        authored_support_grab_policy::Selection lastSelection{ authored_support_grab_policy::Selection::None };
        authored_support_grab_policy::SelectionReason lastSelectionReason{
            authored_support_grab_policy::SelectionReason::None
        };
        float authoredCapabilityReadySeconds{ 0.0f };
        bool currentSupportGripActive{ false };
        bool currentAuthoredSupportGripActive{ false };
        bool valid{ false };
    };

    enum class NativeScopeCameraWriteSource : std::uint8_t
    {
        None,
        PostFrikPresentationSync,
        WeaponVisualAuthority,
    };

    struct NativeScopeCameraDebugSnapshot
    {
        std::uint64_t applySequence{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint32_t framesSinceApply{ 0xFFFF'FFFFu };
        NativeScopeCameraWriteSource writeSource{ NativeScopeCameraWriteSource::None };
        bool captureValid{ false };
        bool targetValid{ false };
        bool writeApplied{ false };
        bool immediateReadbackValid{ false };
        native_scope_sight_anchor_policy::AnchorSource anchorSource{
            native_scope_sight_anchor_policy::AnchorSource::None
        };
        RE::NiTransform cameraWorldBefore{};
        RE::NiTransform targetCameraWorld{};
        RE::NiTransform immediateCameraWorldAfter{};
    };

    struct NativeScopeCameraTargetPreviewSnapshot
    {
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t equippedWeaponOwnershipKey{ 0 };
        std::uint32_t weaponFormID{ 0 };
        native_scope_sight_anchor_policy::AnchorSource anchorSource{
            native_scope_sight_anchor_policy::AnchorSource::None
        };
        RE::NiTransform cameraWeaponLocal{};
        bool valid{ false };
    };

    struct NativeScopeResolvedAnchorSnapshot
    {
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t equippedWeaponOwnershipKey{ 0 };
        std::uint32_t weaponFormID{ 0 };
        RE::NiPoint3 anchorWeaponLocal{};
        native_scope_sight_anchor_policy::AnchorSource source{ native_scope_sight_anchor_policy::AnchorSource::None };
        bool valid{ false };
    };

    struct NativeScopeActivationDebugSnapshot
    {
        std::uint64_t publicationSequence{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        native_scope_sight_anchor_policy::AnchorSource anchorSource{
            native_scope_sight_anchor_policy::AnchorSource::None
        };
        bool manualInputRequested{ false };
        bool rendererStateValid{ false };
        bool rendererActive{ false };
    };

    struct SelectedAuthoredGripPoseSnapshot
    {
        enum class Source : std::uint8_t
        {
            Unknown = 0,
            LiveEquippedGraph = 1,
            NativeIdlePreharvest = 2,
            RuntimeCanonical = 3,
        };

        bool valid{ false };
        bool rightHandValid{ false };
        bool leftHandValid{ false };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t variantKey{ 0 };
        std::uint64_t captureSequence{ 0 };
        Source source{ Source::Unknown };
        RE::NiTransform rightHandWeaponLocal{};
        RE::NiTransform leftHandWeaponLocal{};
        std::array<RE::NiTransform, 15> rightFingerLocalTransforms{};
        std::array<RE::NiTransform, 15> leftFingerLocalTransforms{};
        std::uint16_t rightFingerLocalTransformMask{ 0 };
        std::uint16_t leftFingerLocalTransformMask{ 0 };
    };

    struct NativeScopeRigidFrameState
    {
        std::uint64_t weaponGenerationKey{ 0 };
        RE::NiNode* weaponNodeIdentity{ nullptr };
        RE::NiNode* scopeCameraIdentity{ nullptr };
        RE::NiNode* cameraParentIdentity{ nullptr };
        RE::NiTransform nativeCameraLocal{};
        RE::NiTransform lastAppliedCameraLocal{};
        bool hasAppliedLocal{ false };
        RE::NiTransform nativeCameraWeaponLocal{};
        RE::NiTransform cameraWeaponLocal{};
        bool valid{ false };
    };

    struct NativeScopeOverlayCalibrationState
    {
        std::uint64_t weaponGenerationKey{ 0 };
        RE::NiNode* scopeParentIdentity{ nullptr };
        RE::NiNode* scopeModelRootIdentity{ nullptr };
        RE::NiNode* scopeParentParentIdentity{ nullptr };
        RE::NiTransform scopeModelRootLocal{};
        RE::NiTransform scopeModelRootCalibrationInCameraLocal{};
        RE::NiTransform nativeScopeParentLocal{};
        RE::NiTransform lastAppliedScopeParentLocal{};
        bool valid{ false };
        bool hasAppliedLocal{ false };
    };

    struct EquippedWeaponManualDropRequest
    {
        bool requested{ false };
        equipped_weapon_drop_policy::SourceHand sourceHand{ equipped_weapon_drop_policy::SourceHand::None };
        equipped_weapon_drop_policy::Mode mode{ equipped_weapon_drop_policy::Mode::Off };
        std::uint32_t weaponFormId{};
        std::uint64_t weaponGenerationKey{};
        std::uint64_t weaponOwnershipKey{};
        AuthoredWeaponGripPose pose{};
        RE::NiTransform weaponWorld{};
    };

    struct TwoHandedGripHapticEvents
    {
        bool firingGripAttached{ false };
        bool firingGripAttachedHandIsLeft{ false };
        bool firingGripDetached{ false };
        bool firingGripDetachedHandIsLeft{ false };
        bool leftPartGripCaptured{ false };
        bool rightPartGripCaptured{ false };
    };

    struct HandGripReport
    {
        weapon_part_grip_report_policy::HandGripKind kind{ weapon_part_grip_report_policy::HandGripKind::None };
        bool active{ false };
        bool attachOnly{ false };
        bool authoredSupportGrip{ false };
        std::uint64_t gripSequence{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint32_t bodyId{ 0x7FFF'FFFFu };
        std::uint32_t partKind{ 0 };
        std::uint32_t reloadRole{ 0 };
        std::uint32_t supportRole{ 0 };
        std::uint32_t socketRole{ 0 };
        std::uint32_t actionRole{ 0 };
        std::uintptr_t sourceRoot{ 0 };
        std::uint64_t providerOwnerToken{ 0 };
        std::uint32_t providerGroupId{ 0 };
        std::uint32_t providerGrabMode{ 0 };
        bool hasHandPartLocal{ false };
        bool handPartLocalIsSourceLocal{ false };
        RE::NiTransform handPartLocal{};
        std::array<char, kWeaponProviderSourceNameCapacity> sourceName{};
        std::uint32_t omodFormId{ 0 };
        std::uint32_t attachPointFormId{ 0 };
        std::uint32_t classificationSource{ 0 };
    };

    class TwoHandedGrip
    {
    public:
        using WeaponVisualIntentObserver = void (*)(void* context, RE::NiNode* weaponNode,
            const RE::NiTransform& requestedWeaponWorld, std::uint64_t weaponGenerationKey,
            dynamic_weapon_collision_policy::VisualIntentSource source, const RE::NiTransform* physicalDriverWorld);

        TwoHandedGrip();
        ~TwoHandedGrip();

        TwoHandedGrip(const TwoHandedGrip&) = delete;
        TwoHandedGrip& operator=(const TwoHandedGrip&) = delete;
        TwoHandedGrip(TwoHandedGrip&&) = delete;
        TwoHandedGrip& operator=(TwoHandedGrip&&) = delete;

        TwoHandedGripUpdateResult update(RE::NiNode* weaponNode, const WeaponInteractionContact& leftWeaponContact,
            const WeaponInteractionContact& rightWeaponContact, const EquippedWeaponGripFrameInput& frameInput,
            float dt, std::uint64_t currentWeaponGenerationKey, std::uint64_t currentEquippedWeaponOwnershipKey,
            const WeaponCollision& weaponCollision, const WeaponInteractionRuntimeState& leftRuntimeState,
            const WeaponInteractionRuntimeState& rightRuntimeState,
            weapon_support_authority_policy::WeaponSupportAuthorityMode supportAuthorityMode,
            bool firingGripProximityAuthorityEnabled, const EquippedWeaponHandlingSettings& handlingSettings);

        [[nodiscard]] EquippedWeaponGripOccupancy getGripOccupancy() const noexcept;
        [[nodiscard]] EquippedWeaponGripOccupancy getGrabInputOccupancy() const noexcept;
        void observeEquippedOwnership(std::uint64_t ownershipKey, std::uint64_t gripGenerationKey,
            bool acquisitionPending);

        [[nodiscard]] AuthoredSupportGripIndicatorFrame getAuthoredSupportGripIndicatorFrame(bool isLeft) const noexcept
        {
            return authoredSupportHand(isLeft).authoredIndicatorFrame;
        }

        [[nodiscard]] FiringGripReattachIndicatorFrame getFiringGripReattachIndicatorFrame() const noexcept
        {
            return _firing.reattachIndicatorFrame;
        }

        std::size_t collectGripZonePreviewMarkers(RE::NiNode* weaponNode, std::uint64_t weaponGenerationKey,
            std::uint64_t weaponOwnershipKey, std::span<RE::NiPoint3> outWeaponLocal) const;
        bool tryGetFiringGripReachZone(RE::NiNode* weaponNode, std::uint64_t weaponGenerationKey,
            std::uint64_t weaponOwnershipKey, firing_grip_reattach_zone_policy::ZoneInput& outZone) const;

        void synchronizeNativeScopePresentationAfterFrikUpdate(RE::NiNode* weaponNode,
            std::uint64_t currentWeaponGenerationKey);
        void synchronizeSecondaryScopePresentation(RE::NiNode* model, std::uint64_t generation,
            const RE::NiPoint3& anchorModelLocal);

        bool applyAuthoredPrimaryGripWeaponAlignment(RE::NiNode* weaponNode, const RE::NiTransform& solvedWeaponWorld,
            const RE::NiTransform& solvedFiringHandWorld, std::uint64_t currentWeaponGenerationKey);

        void beginAuthoredPrimaryFiringGripFrame();
        void finishAuthoredPrimaryFiringGripFrame();

        static bool tryGetRightWeaponAimWorld(float weaponScale, RE::NiTransform& outWorld);
        static bool tryGetLeftWeaponAimWorld(float weaponScale, RE::NiTransform& outWorld);
        static bool tryGetMeleeWeaponAimWorld(bool isLeft, const RE::NiTransform& physicalHandWorld,
            const RE::NiTransform& authoredHandWeaponLocal, float weaponScale, RE::NiTransform& outWorld);
        bool tryGetAuthoredPrimaryTrackedFiringHandWorld(RE::NiTransform& outHandWorld) const;

        bool tryGetPhysicalHandWorld(bool isLeft, RE::NiTransform& outHandWorld) const;

        bool tryResolveAuthoredPositionOnlySeatWorld(RE::NiTransform& outHandWorld) const;

        bool setAuthoredPrimaryFiringGripCanonical(RE::NiNode* weaponNode, const RE::NiTransform& rightHandWeaponLocal,
            std::uint64_t weaponGenerationKey, std::uint64_t weaponOwnershipKey, std::uint64_t weaponInstanceContentKey,
            std::uint64_t captureSequence,
            const authored_weapon_grip_library::FiringFingerPose* rightFingerPose = nullptr,
            const authored_weapon_grip_library::FiringFingerPose* leftFingerPose = nullptr);
        void clearAuthoredPrimaryFiringGripCanonical(const char* reason);

        void setHoldingGripInputs(const RE::NiTransform& nativeRight, const RE::NiTransform* explicitLeft,
            bool rightCustom)
        {
            _holdingNativeRight = nativeRight;
            _holdingHasNative = rightCustom;
            _holdingHasLeft = explicitLeft != nullptr;
            if (explicitLeft)
                _holdingLeft = *explicitLeft;
        }

        bool publishAuthoredPrimaryFiringGripFingerPose(bool isLeft);
        bool retainAuthoredPrimaryFiringGripFingerPoseForHandoff(RE::NiNode* weaponNode,
            std::uint64_t weaponGenerationKey, std::uint64_t weaponOwnershipKey);

        [[nodiscard]] bool hasPublishedAuthoredPrimaryFiringGripFingerPose(const bool isLeft) const noexcept
        {
            return _firing.authoredFingerPosePublished && _firing.publishedFingerPoseIsLeft == isLeft;
        }

        void clearAuthoredPrimaryFiringGripFingerPose();
        void setAuthoredPrimaryFiringGripFingerPoseSuppressed(bool suppressed);
        void setGrabbedObjectHandPoseOwnership(bool leftHandHoldingObject, bool rightHandHoldingObject);

        [[nodiscard]] bool requiresWeaponContactQueries(RE::NiNode* weaponNode, std::uint64_t authoredGenerationKey,
            bool authoredOnlyModeEnabled, bool providerTargetsActive) const noexcept;
        void clearAuthoredSupportGripCandidate();
        bool setAuthoredSupportGripAbsent(RE::NiNode* weaponNode, std::uint64_t generation, std::uint64_t capture);
        bool setAuthoredSupportGripCandidate(RE::NiNode* weaponNode, const RE::NiTransform& handWeaponLocal,
            const std::array<RE::NiTransform, 15>& fingerLocalTransforms, std::uint16_t fingerLocalTransformMask,
            std::uint64_t weaponGenerationKey, std::uint64_t captureSequence);

        void reset();

        enum class DrawPoseReport : std::uint8_t
        {
            Accepted,
            NotPending,
            AimUnavailable,
        };
        void armDrawPresentationBlend(std::uint32_t weaponFormId, bool isLeft, std::uint64_t owner,
            std::uint64_t commandId);
        DrawPoseReport reportDrawPresentationPose(std::uint64_t owner, std::uint64_t commandId,
            const RE::NiTransform& weaponWorld);
        bool resolveDrawPresentationBlend(std::uint32_t weaponFormId, bool isLeft,
            const RE::NiTransform& aimWeaponWorld, const RE::NiTransform& trackedHandWorld,
            RE::NiTransform& inOutWeaponWorld, RE::NiTransform& inOutHandWorld);

        bool resolveFiringHandoffBlend(bool isLeft, RE::NiTransform& inOutWeaponWorld, RE::NiTransform& inOutHandWorld);

        void setWeaponVisualIntentObserver(void* context, WeaponVisualIntentObserver observer)
        {
            _visuals.weaponIntentObserverContext = context;
            _visuals.weaponIntentObserver = observer;
        }

        void setSurfaceSupportRuntime(const DynamicWeaponCollisionRuntime* runtime) noexcept
        {
            _surfaceSupportRuntime = runtime;
        }

        void beginWeaponCollisionPresentationFrame();

        bool applyWeaponCollisionResolvedAuthority(RE::NiNode* weaponNode, const RE::NiTransform& resolvedWeaponWorld,
            std::uint64_t authorityGenerationKey);

        bool tryGetSurfaceSupportPrimaryGripLocal(RE::NiNode* weaponNode, std::uint64_t generation,
            RE::NiPoint3& outLocal) const;

        bool isGripping() const
        {
            return _session.state == TwoHandedState::Gripping || _session.state == TwoHandedState::PartCarry;
        }

        bool isManualOwnershipActive() const
        {
            return _session.state == TwoHandedState::Gripping || _session.state == TwoHandedState::PartCarry ||
                _session.state == TwoHandedState::PrimaryOnly || isHandsFreeRetained();
        }

        bool isLiveGripPresenting() const { return _firing.authoredHandWorldActive || isManualOwnershipActive(); }

        bool isWeaponVisualReturnActive() const;

        bool isPartCarryActive() const { return _session.state == TwoHandedState::PartCarry; }

        struct PartGripVisualTrace
        {
            std::uint64_t frameIndex = 0;
            std::uint64_t gripSequence = 0;
            const char* branch = "none";
            bool lerpStarted = false;
            float lerpAlpha = 1.0f;
            float appliedVsSeatGameUnits = 0.0f;
            float appliedVsSeatDegrees = 0.0f;
            float seatLocalStepGameUnits = -1.0f;
            float seatLocalStepDegrees = -1.0f;
        };

        const PartGripVisualTrace& partGripVisualTrace(bool isLeft) const
        {
            return _partGripVisualTrace[isLeft ? 0u : 1u];
        }

        bool isSurfaceSupported() const { return _session.state == TwoHandedState::SurfaceSupported; }

        bool isHandsFreeRetained() const { return isSurfaceSupported(); }

        bool isFiringGripDetached() const { return isPartCarryActive() || isHandsFreeRetained(); }

        bool retainHandsFree(const RE::NiTransform& pose, bool releaseBoth);
        bool canRetainOnSurface() const;
        bool retainOnSurface(bool releaseBoth);
        bool publishHandsFreeWeaponPose(RE::NiNode* weaponNode, float dt);

        void finishHandsFreeRetirement()
        {
            clearWeaponVisualReturn("bipod-retired", true, true);
            transitionToInactive(false);
        }

        void recordWeaponPlacedHaptic() noexcept { recordFiringGripDetachedHaptic(); }

        bool isPrimaryOnlyActive() const { return _session.state == TwoHandedState::PrimaryOnly; }

        bool isHandPartGripping(bool isLeft) const { return partGrip(isLeft).active; }

        bool isGunstockAimActive() const
        {
            const WeaponPartGrip& support = partGrip(isSupportHandLeft());
            return support.active && support.gunstockAimSelected && _hasSolvedWeaponTransform;
        }

        bool isHandPartCarryGripping(bool isLeft) const
        {
            const WeaponPartGrip& grip = partGrip(isLeft);
            return weapon_part_grip_report_policy::partGripCountsAsCarry(grip.active, grip.attachOnly);
        }

        bool isFiringGripOccupied() const
        {
            if (isHandsFreeRetained())
                return false;
            return equipped_weapon_toggle_grab_policy::confirmedFiringGripOccupied(_confirmedEquippedOwnershipKey,
                _session.equippedWeaponOwnershipKey, isPartCarryActive(), _equippedGripAcquisitionPending,
                isManualOwnershipActive());
        }

        bool isFiringGripReattachHoverInsideZone() const { return _firing.reattachHoverInsideZone; }

        bool isFiringGripReattachHoverHandLeft() const { return _firing.reattachHoverHandIsLeft; }

        bool canUseFiringGripInput() const
        {
            return _session.state == TwoHandedState::Gripping || _session.state == TwoHandedState::PartCarry ||
                _session.state == TwoHandedState::PrimaryOnly || isHandsFreeRetained();
        }

        bool isFiringHandLeft() const { return _session.firingHandIsLeft; }

        bool weaponCarrierIsLeft() const
        {
            if (_session.state == TwoHandedState::PartCarry) {
                return _partCarry.pivotIsLeft;
            }
            return isFiringHandLeft();
        }

        [[nodiscard]] std::uint64_t nativeRecoilKickSequence() const noexcept { return _recoil.nativeKickSequence; }

        [[nodiscard]] bool hasSolvedLeftFiringCarryPose() const noexcept
        {
            return _session.firingHandIsLeft && isManualOwnershipActive() && _hasSolvedWeaponTransform;
        }

        // FRIK re-glues Weapon to the right hand before ROCK runs; use this instead of sampling the node early.
        [[nodiscard]] bool tryGetSolvedLeftFiringWeaponWorld(RE::NiTransform& outWeaponWorld) const noexcept
        {
            if (!hasSolvedLeftFiringCarryPose()) {
                return false;
            }
            outWeaponWorld = _lastSolvedWeaponTransform;
            return true;
        }

        TwoHandedState getState() const { return _session.state; }

        bool ownsWeaponTransform() const;

        void finalizeFrikWeaponOwnershipForFrame(std::uint64_t equippedWeaponOwnershipKey);

        void syncFrikOffHandGripReport();

        bool blocksAuthoredPrimaryGripWeaponAlignment() const;

        bool getSolvedWeaponTransform(RE::NiTransform& outTransform) const;

        bool getManualCycleRockGripBaselines(RE::NiTransform& outRightHandInWeapon,
            RE::NiTransform& outLeftHandInWeapon) const;

        bool getDebugAuthoritySnapshot(TwoHandedGripDebugSnapshot& outSnapshot) const;

        const gunstock_debug::Sample& gunstockDebugSample() const { return _gunstockSample; }

        const gunstock_debug::Sample& gunstockGrabSample() const { return _gunstockGrabSample; }

        void beginGunstockDebug(std::uint32_t form);
        void finishGunstockDebug(RE::NiNode* weaponNode);
        void publishGunstockRenderDebug(RE::NiNode* weaponNode);

        bool getAuthoredSupportGripDebugSnapshot(bool isLeft, AuthoredSupportGripDebugSnapshot& outSnapshot) const;

        bool getFiringGripReattachZoneDebugSnapshot(FiringGripReattachZoneDebugSnapshot& outSnapshot) const;

        NativeScopeCameraDebugSnapshot getNativeScopeCameraDebugSnapshot() const { return _scope.cameraDebugSnapshot; }

        NativeScopeCameraTargetPreviewSnapshot getNativeScopeCameraTargetPreviewSnapshot() const;

        NativeScopeActivationDebugSnapshot getNativeScopeActivationDebugSnapshot() const
        {
            return _scope.activationDebugSnapshot;
        }

        NativeScopeResolvedAnchorSnapshot getNativeScopeResolvedAnchorSnapshot() const
        {
            return NativeScopeResolvedAnchorSnapshot{
                .weaponGenerationKey = _scope.anchorGenerationKey,
                .equippedWeaponOwnershipKey = _scope.anchorOwnershipKey,
                .weaponFormID = _scope.anchorWeaponFormID,
                .anchorWeaponLocal = _scope.anchorWeaponLocal,
                .source = _scope.anchorSource,
                .valid = _scope.anchorValid,
            };
        }

        bool getSelectedAuthoredGripPoseSnapshot(SelectedAuthoredGripPoseSnapshot& outSnapshot) const;

        bool isScopeMenuOpenThisFrame() const { return _scope.menuOpenThisFrame; }

        bool hasVisualAuthorityForHand(bool isLeft) const;
        bool isHandVisualReturnActive(bool isLeft) const;
        void cancelHandVisualReturn(bool isLeft, const char* reason);

        bool beginPrimaryOnlyGrip(RE::NiNode* weaponNode, std::uint64_t currentWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey, bool firingHandIsLeft,
            const RE::NiTransform* capturedFiringHandWeaponLocal, const RE::NiPoint3* capturedFiringGripWeaponLocal,
            bool retainUntilPhysicalGrip = false, bool emitAttachHaptic = true,
            const char** outFailureReason = nullptr);

        bool commitPersistentEquippedCarryInputAcquisition(bool handIsLeft) noexcept;

        void clearPersistentEquippedCarry(const char* reason);
        void restoreNativeRightEquippedCarry(const char* reason);

        bool isPersistentEquippedCarryInputAcquisitionPending() const
        {
            return _firing.persistentCarryInputAcquisitionPending;
        }

        static bool canBeginPrimaryOnlyGripForHand(bool isLeft);

        bool tryBuildCurrentLeftFiringGripCapture(RE::NiNode* weaponNode, std::uint64_t currentWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey, RE::NiTransform& outFiringHandWeaponLocal,
            RE::NiPoint3& outFiringGripWeaponLocal, const char** outFailureReason = nullptr);

        bool tryCaptureLeftFiringGripTransfer(RE::NiNode* weaponNode, std::uint64_t currentWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey, RE::NiTransform& outFiringHandWeaponLocal,
            RE::NiPoint3& outFiringGripWeaponLocal);

        static bool tryBuildMirroredSupportHandWeaponLocal(const RE::NiTransform& leftHandWeaponLocal,
            RE::NiTransform& outRightHandWeaponLocal, holding_grip_math::MirrorPlane mirrorPlane = {});

        static bool tryResolveAuthoredActivationAxes(const RE::NiTransform& rightHandWeaponLocal,
            const RE::NiTransform& weaponWorld, authored_weapon_grip_activation_policy::HandTopology topology,
            RE::NiPoint3& outSide, RE::NiPoint3& outDown, RE::NiPoint3& outReference);

        // Weapon node does not keep ROCK's pose across frames; republish before any weapon-relative probes.
        bool publishLeftFiringFeedForwardWeaponPose(RE::NiNode* weaponNode);
        bool republishPartCarryWeaponTransform(RE::NiNode* weaponNode);

        bool requestEquippedWeaponDrop(const char* reason, equipped_weapon_drop_policy::SourceHand sourceHand,
            equipped_weapon_drop_policy::Mode mode, float dt, bool allCarriersReleased = false,
            bool allowSurfaceRetention = false);
        EquippedWeaponManualDropRequest consumeEquippedWeaponDropRequest();
        bool beginTransferredTwoHandGrip(RE::NiNode* weaponNode, std::uint64_t generation, std::uint64_t ownership,
            const weapon_grip_transfer::Pair& grips, const char** failure);
        bool beginTransferredSupportGrip(RE::NiNode* weaponNode, std::uint64_t generation, std::uint64_t ownership,
            const weapon_grip_transfer::Support& grip, const char** failure,
            const weapon_grip_transfer::Support* second = nullptr);
        bool captureMenuCarry(weapon_grip_transfer::HandGrip& firing, weapon_grip_transfer::Pair& paired,
            weapon_grip_transfer::Support& support, weapon_grip_transfer::Support& second, bool& carrierLeft,
            const char** failure = nullptr, weapon_grip_transfer::Pair* supportAttach = nullptr) const;
        void prepareEquippedWeaponDropCommit();
        void completeEquippedWeaponDrop(const EquippedWeaponManualDropRequest& request, bool committed);

        void getHandGripReport(bool isLeft, HandGripReport& outReport) const;

        TwoHandedGripHapticEvents consumeHapticEvents();

        static bool tryCaptureRootFlattenedPalmWorld(bool isLeft, RE::NiPoint3& outPalmWorld,
            RE::NiTransform& outHandWorld);

    private:
        gunstock_debug::Sample _gunstockSample{}, _gunstockGrabSample{};
        std::uint64_t _gunstockMark{}, _gunstockLastGrip{};
        bool _gunstockWasSupporting{};
        struct FingerPoseSolveScratch;

        static bool FRIK_CALL controlWeaponHandRecoil(const frik::api::FRIKApiV2::RecoilSample* sample,
            frik::api::FRIKApiV2::RecoilResponse* outResponse, void* userData) noexcept;

        [[nodiscard]] bool hasVisualOnlySupportRecoilAssist() const noexcept;

        [[nodiscard]] weapon_recoil_policy::SampleIdentity recoilSampleIdentity(
            bool nativePrimaryIsLeft) const noexcept;
        [[nodiscard]] bool captureOwnedWeaponRecoil(const RE::NiTransform& controlledKickLocal,
            const weapon_recoil_policy::SampleIdentity& identity) noexcept;
        [[nodiscard]] bool consumeOwnedWeaponRecoil(RE::NiTransform& outWorldDelta) noexcept;
        [[nodiscard]] bool canUseRightOneHandRecoil() const noexcept;
        [[nodiscard]] bool isOneHandRecoilEnvelopeActive() const noexcept;
        void clearOneHandRecoilClaim();
        bool applyRightOneHandRecoil(RE::NiNode* weaponNode);
        void warnDeferredRightRecoilAcquisition() const;

        struct LockedHandVisualLerpState
        {
            bool initialized = false;
            RE::NiTransform startWorld{};
            float elapsedSeconds = 0.0f;
            float durationSeconds = 0.0f;
            float lastAlpha = 1.0f;
        };

        struct DynamicSupportAcquisitionState
        {
            bool active{ false };
            bool durationInitialized{ false };
            bool firstPublicationRecorded{ false };
            bool supportHandIsLeft{ false };
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t gripSequence{ 0 };
            RE::NiTransform primaryStartWorld{};
            RE::NiTransform supportStartWorld{};
            float elapsedSeconds{ 0.0f };
            float durationSeconds{ 0.0f };
            float rawAlpha{ 0.0f };
            float easedAlpha{ 0.0f };
            float fullCorrectionRadians{ 0.0f };
            float axisCorrectionRadians{ 0.0f };
            float twistContributionRadians{ 0.0f };
            float initialSeatDistanceGameUnits{ 0.0f };
            float lastAppliedRotationRadians{ 0.0f };
            float lastPrimaryPivotError{ 0.0f };
            float lastSupportTargetError{ 0.0f };
        };

        struct ReturningHandVisualState
        {
            hand_visual_lerp_math::VisualReturnTransition<RE::NiTransform> transition{};
        };

        struct ReturningWeaponVisualState
        {
            hand_visual_lerp_math::VisualReturnTransition<RE::NiTransform> localTransition{};
            RE::NiNode* weaponNode{ nullptr };
            RE::NiNode* nativeParent{ nullptr };
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t equippedWeaponOwnershipKey{ 0 };
            RE::NiTransform nativeBaselineLocal{};
            RE::NiTransform lastTargetLocal{};
            RE::NiTransform firingHandWeaponLocal{};
            bool retainPrimaryPoseBlocker{ false };
            bool followsAuthoredPrimaryGrip{ false };
            bool keepFiringHandAttached{ false };
            RE::NiNode* carryParent{ nullptr };
            std::uint8_t framesUnderCarryParent{ 0 };
        };

        struct WeaponPoseHandoffBlendState
        {
            hand_visual_lerp_math::VisualReturnTransition<RE::NiTransform> residual{};
            std::uint64_t weaponGenerationKey{ 0 };
            bool armed{ false };
        };

        struct FiringHandoffBlendState
        {
            RE::NiTransform startWeaponWorld{};
            RE::NiTransform startSeatInWeapon{};
            RE::NiTransform weaponResidualLocal{};
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t lastFrame{ 0 };
            float elapsedSeconds{ 0.0f };
            float durationSeconds{ 0.0f };
            bool handIsLeft{ false };
            bool armed{ false };
            bool active{ false };
        };

        struct ScopeSafeHandFrameState
        {
            RE::NiTransform driverToHandLocal{};
            RE::NiTransform currentHandWorld{};
            RE::NiTransform lastHandWorld{};
            RE::NiTransform rootRebaseLocalStart{};
            float rootRebaseElapsedSeconds{ 0.0f };
            std::uint32_t consecutiveDriverMissFrames{ 0 };
            bool hasDriverToHandLocal{ false };
            bool currentHandWorldValid{ false };
            bool hasLastHandWorld{ false };
            bool rootRebaseActive{ false };
        };

        enum class SupportInputBaselineKind : std::uint8_t
        {
            None = 0,
            Dynamic = 1,
            PartCarry = 2,
        };

        struct SupportInputBaselineState
        {
            RE::NiTransform inputToGripTargetLocal{};
            RE::NiTransform inputToWeaponLocal{};
            RE::NiTransform primaryInputToGripTargetLocal{};
            RE::NiTransform weaponWorldAtCapture{};
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t equippedWeaponOwnershipKey{ 0 };
            std::uint64_t gripSequence{ 0 };
            bool supportHandIsLeft{ false };
            SupportInputBaselineKind kind{ SupportInputBaselineKind::None };
            bool active{ false };
            bool pairedDynamicDrivers{ false };
            bool firstPublicationPending{ false };
            float alignmentBlend{ 0.0f };
        };

        struct WeaponPartGrip
        {
            bool transferredLooseGrip{ false };
            bool active{ false };
            bool releaseRequiresNewHold{ false };
            RE::NiPoint3 gripLocal{};
            RE::NiPoint3 grabNormalWorld{};
            RE::NiPoint3 normalLocal{};
            RE::NiPoint3 gripSourceLocal{};
            RE::NiPoint3 normalSourceLocal{};
            RE::NiTransform handWeaponLocal{};
            RE::NiTransform handSourceLocal{};
            RE::NiTransform attachmentWeaponLocal{};
            bool hasHandWeaponLocal{ false };
            bool hasSourceFrames{ false };
            bool hasAttachmentWeaponLocal{ false };
            RE::NiAVObject* attachmentRoot{ nullptr };
            WeaponGripPoseId gripPose{ WeaponGripPoseId::BarrelWrap };
            WeaponPartKind partKind{ WeaponPartKind::Other };
            WeaponProviderPartAuthority providerPartAuthority{};
            bool authoredSupportGrip{ false };
            bool gunstockAimSelected{ false };
            loose_weapon_authored_grab_policy::Role authoredRole{ loose_weapon_authored_grab_policy::Role::None };
            WeaponInteractionAcquisitionSource acquisitionSource{ WeaponInteractionAcquisitionSource::None };
            bool disableAuthoredSupportNormalTwist{ false };
            std::uint64_t authoredSupportCaptureSequence{ 0 };
            bool attachOnly{ false };
            std::uint32_t contactBodyId{ 0x7FFF'FFFFu };
            WeaponReloadRole reloadRole{ WeaponReloadRole::None };
            WeaponSupportGripRole supportRole{ WeaponSupportGripRole::None };
            WeaponSocketRole socketRole{ WeaponSocketRole::None };
            WeaponActionRole actionRole{ WeaponActionRole::None };
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t gripSequence{ 0 };
            std::array<char, kWeaponProviderSourceNameCapacity> sourceName{};
            std::uint32_t omodFormId{ 0 };
            std::uint32_t attachPointFormId{ 0 };
            WeaponPartClassificationSource classificationSource{ WeaponPartClassificationSource::NameToken };
            std::array<float, 15> fingerPose{};
            std::array<float, 5> fingerSplayRadians{};
            std::array<RE::NiTransform, 15> fingerLocalTransforms{};
            std::uint16_t fingerLocalTransformMask{ 0 };
            bool hasFingerPose{ false };
            bool hasFingerSplay{ false };
            bool hasFingerLocalTransforms{ false };
            LockedHandVisualLerpState visualLerp{};
            SupportInputBaselineState supportInputBaseline{};
            float surfaceSeatRotationRadians{ 0.0f };
            bool pinchHold{ false };
        };

        struct AuthoredSupportGripCandidate
        {
            RE::NiNode* weaponNode{ nullptr };
            RE::NiTransform leftHandWeaponLocal{};
            RE::NiTransform rightHandWeaponLocal{};
            std::array<RE::NiTransform, 15> leftFingerLocalTransforms{};
            std::array<RE::NiTransform, 15> rightFingerLocalTransforms{};
            std::uint16_t leftFingerLocalTransformMask{ 0 };
            std::uint16_t rightFingerLocalTransformMask{ 0 };
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t captureSequence{ 0 };
            bool rightMirrorValid{ false };
            bool valid{ false };
            bool poseAbsent{ false };
        };

        struct AuthoredSupportCapabilityState
        {
            RE::NiNode* weaponNodeIdentity{ nullptr };
            std::uint64_t weaponOwnershipKey{ 0 };
            std::uint64_t weaponGenerationKey{ 0 };
            authored_weapon_grip_activation_policy::HandTopology handTopology{
                authored_weapon_grip_activation_policy::HandTopology::Invalid
            };
            authored_support_grab_policy::Capability capability{ authored_support_grab_policy::Capability::Pending };
            authored_support_grab_policy::CapabilityReason reason{
                authored_support_grab_policy::CapabilityReason::AwaitingIdentity
            };
            float readySeconds{ 0.0f };
            float usableCandidateMissingSeconds{ 0.0f };
            bool initialized{ false };
        };

        WeaponPartGrip& partGrip(bool isLeft) { return _support.partGrips[isLeft ? 0u : 1u]; }

        void adoptTransferredSupportGrip(bool isLeft, RE::NiNode* weaponNode, std::uint64_t generation,
            const weapon_grip_transfer::HandGrip& captured);

        const WeaponPartGrip& partGrip(bool isLeft) const { return _support.partGrips[isLeft ? 0u : 1u]; }

        [[nodiscard]] bool isFiringHand(bool isLeft) const noexcept { return isLeft == _session.firingHandIsLeft; }

        [[nodiscard]] bool isSupportHandLeft() const noexcept { return !_session.firingHandIsLeft; }

        [[nodiscard]] bool usesLeftFiringCarry() const noexcept { return _session.firingHandIsLeft; }

        [[nodiscard]] bool usesNativeRightCarry() const noexcept { return !_session.firingHandIsLeft; }

        [[nodiscard]] const char* firingHandName() const noexcept
        {
            return _session.firingHandIsLeft ? "left" : "right";
        }

        [[nodiscard]] WeaponPartGrip& supportPartGrip() noexcept { return partGrip(!_session.firingHandIsLeft); }

        [[nodiscard]] const WeaponPartGrip& supportPartGrip() const noexcept
        {
            return partGrip(!_session.firingHandIsLeft);
        }

        bool clearWeaponCollisionHandAuthority(bool isLeft);

        void transitionToTouching(RE::NiNode* weaponNode, const WeaponInteractionDecision& decision);
        void transitionToGripping(RE::NiNode* weaponNode, const WeaponInteractionDecision& decision,
            const WeaponCollision& weaponCollision,
            weapon_support_authority_policy::WeaponSupportAuthorityMode supportAuthorityMode,
            bool firingGripProximityAuthorityEnabled, std::uint64_t currentEquippedWeaponOwnershipKey,
            const WeaponProviderPartAuthority& providerPartAuthority);
        void transitionToInactive(bool publishRestoredWeaponTransform);

        void updateGripping(RE::NiNode* weaponNode, float dt);

        void logGripFailureIncident(const char* reason);

        bool providerPartAuthorityStillCurrent(WeaponPartGrip& grip, std::uint64_t currentWeaponGenerationKey);

        bool providerPartTargetNewlyMatchesGrip(const WeaponPartGrip& grip,
            std::uint64_t currentWeaponGenerationKey) const;

        void updateFullWeaponAuthorityGrip(RE::NiNode* weaponNode, float dt);

        void updatePartCarryGrip(RE::NiNode* weaponNode, float dt, const EquippedWeaponGripFrameInput& frameInput,
            const WeaponInteractionContact& leftWeaponContact, const WeaponInteractionContact& rightWeaponContact,
            const WeaponCollision& weaponCollision, std::uint64_t currentWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey, const WeaponInteractionRuntimeState& leftRuntimeState,
            const WeaponInteractionRuntimeState& rightRuntimeState,
            const WeaponInteractionDecision& supportAcquisitionDecision);

        bool solvePartCarryWeaponAuthority(RE::NiNode* weaponNode, float dt);

        float partCarryGripSeparation(RE::NiNode* weaponNode) const;

        void updateVisualOnlySupportGrip(RE::NiNode* weaponNode, float dt);

        bool transitionToPartCarry();

        bool tryBuildPartCarryInputBaseline(bool carryHandIsLeft, SupportInputBaselineState& outBaseline,
            const char*& outFailureReason) const;

        bool transitionToPrimaryOnly(RE::NiNode* weaponNode, std::uint64_t currentWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey, const char* reason);

        bool reconcileCollisionGeneration(RE::NiNode* currentWeaponNode, std::uint64_t currentWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey, const WeaponCollision& weaponCollision);

        bool tryRebindPartGripToCurrentGeneration(WeaponPartGrip& grip, std::uint64_t currentWeaponGenerationKey,
            const WeaponCollision& weaponCollision);

        void recordFiringGripDetachedHaptic() noexcept;
        void recordGripReleaseRetained(bool isLeft, const char* reason);
        bool captureDropGripPose(bool isLeft, AuthoredWeaponGripPose& out) const;
        [[nodiscard]] loose_weapon_authored_grab_policy::Arrangement authoredGripArrangement(RE::NiNode* weaponNode,
            std::uint64_t generation) const;

        void updatePrimaryOnlyGrip(RE::NiNode* weaponNode, std::uint64_t currentEquippedWeaponOwnershipKey,
            const EquippedWeaponPrimaryGripInput& primaryGripInput, bool primaryDetachEnabled, float dt);

        bool solveLeftFiringWeaponCarry(RE::NiNode* weaponNode, float dt);

        void beginLeftFiringSupportReleaseReturn(const char* reason);
        void clearLeftFiringSupportReleaseReturn(const char* reason);
        RE::NiTransform resolveLeftFiringSupportReleaseReturn(const RE::NiTransform& physicalHandWorld,
            const RE::NiTransform& positionOnlyWeaponWorld, float advanceSeconds);

        void rebindCarryFramesToWeapon(RE::NiNode* currentWeaponNode, std::uint64_t targetWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey);

        weapon_support_authority_policy::FiringGripPromotionResult tryPromoteSupportGripToFiringGrip(
            RE::NiNode* weaponNode, float dt, const char*& outReason);

        void releaseFiringHandWeaponNodeOwnership(RE::NiNode* weaponNode);

        void rememberRightFiringHandCanonicalFrame(std::uint64_t weaponInstanceContentKey);
        bool tryResolveRightWeaponAimInWand(const RE::NiNode* weaponNode, std::uint64_t weaponGenerationKey,
            std::uint64_t weaponOwnershipKey, RE::NiTransform& outWeaponInRightWand) const;
        bool tryResolveLeftPositionOnlyCarryFrames(RE::NiNode* weaponNode, RE::NiTransform& outPhysicalHandWorld,
            RE::NiTransform& outPresentedHandWorld, RE::NiTransform& outWeaponWorld,
            float supportReleaseReturnAdvanceSeconds, RE::NiTransform* outDampedAimCarrierWorld = nullptr);
        bool captureLeftFiringDampedFollowFrame(RE::NiNode* weaponNode, const RE::NiTransform& leftWandWorld,
            const RE::NiTransform& physicalLeftHandWorld);
        bool hasLeftFiringDampedFollowFrame(const RE::NiNode* weaponNode, std::uint64_t weaponGenerationKey,
            std::uint64_t weaponOwnershipKey) const;
        void refreshNaturalHandInWandFrames();
        void clearRightFiringHandCanonicalFrame();
        bool hasRightFiringHandCanonicalFrame(const RE::NiNode* weaponNode, std::uint64_t weaponGenerationKey,
            std::uint64_t weaponOwnershipKey) const;

        holding_grip_math::MirrorPlane _holdingMirrorPlane{};
        std::uint32_t _holdingMirrorFormID{};
        bool _holdingMirrorMelee{};
        std::array<PartGripVisualTrace, 2> _partGripVisualTrace{};
        std::array<RE::NiTransform, 2> _partGripVisualTraceLastLocal{};
        std::array<std::uint64_t, 2> _partGripVisualTraceLastSequence{};
        RE::NiTransform _holdingNativeRight{}, _holdingLeft{};
        bool _holdingHasNative{ false }, _holdingHasLeft{ false };
        bool resolveLeftFiringSeatLocal(RE::NiTransform& outHandWeaponLocal,
            bool* outUsedAuthoredCanonical = nullptr) const;
        bool tryComputeMirroredLeftFiringHandWeaponLocal(RE::NiTransform& outHandWeaponLocal,
            bool* outUsedAuthoredCanonical = nullptr, bool logDiagnostic = true) const;

        bool tryResolveNaturalWandHandOrientationFrame(bool isLeft, RE::NiTransform& outHandWorld) const;

        void refreshAuthoredSupportRightMirror();

        bool tryResolveAuthoredSupportGripCandidateForHand(bool isLeft, RE::NiNode* weaponNode,
            std::uint64_t weaponGenerationKey, RE::NiTransform& outHandWeaponLocal,
            std::array<RE::NiTransform, 15>& outFingerLocalTransforms,
            std::uint16_t& outFingerLocalTransformMask) const;
        bool tryResolveAuthoredSupportActivationAxes(RE::NiNode* weaponNode, const RE::NiTransform& weaponWorld,
            std::uint64_t currentWeaponGenerationKey, authored_weapon_grip_activation_policy::HandTopology handTopology,
            RE::NiPoint3& outSupportSideAxisWorld, RE::NiPoint3& outDownAxisWorld,
            RE::NiPoint3& outReferenceAxisWorld) const;
        void refreshAuthoredSupportGripActivationState(bool isLeft, RE::NiNode* weaponNode,
            std::uint64_t currentWeaponGenerationKey, const WeaponCollision& weaponCollision);
        void resetAuthoredSupportCapability(bool isLeft, const char* reason);
        void resetAuthoredSupportCapabilities(const char* reason);
        void synchronizeAuthoredSupportCapabilityIdentity(bool isLeft, RE::NiNode* weaponNode,
            std::uint64_t weaponOwnershipKey, std::uint64_t weaponGenerationKey);
        void advanceAuthoredSupportCapabilityQualification(bool isLeft, bool ready, float deltaSeconds);
        void observeAuthoredSupportCapability(bool isLeft, RE::NiNode* weaponNode,
            std::uint64_t currentWeaponGenerationKey);
        void setAuthoredSupportCapability(bool isLeft, authored_support_grab_policy::Capability capability,
            authored_support_grab_policy::CapabilityReason reason);
        void recordSupportGrabSelection(const authored_support_grab_policy::SelectionDecision& decision, bool isLeft,
            std::uint64_t weaponGenerationKey);
        [[nodiscard]] bool authoredSupportSeatAvailable(bool isLeft, std::uint64_t generation,
            const WeaponInteractionRuntimeState& runtime) const;
        [[nodiscard]] bool hasAuthoredSupportCarryPair() const noexcept;
        bool handoffAuthoredSupportCarry(bool releasingHandIsLeft);

        bool tryReattachFiringGrip(bool handIsLeft, RE::NiNode* weaponNode,
            const WeaponInteractionContact& handWeaponContact, bool authoredProviderAuthorityActive,
            bool authoredAttachOnlyAuthorityActive);

        bool tryResolveAuthoredFiringHandCanonicalForProbe(bool handIsLeft, RE::NiTransform& outHandWeaponLocal,
            const char*& outSource) const;

        bool firingGripContactMatchesCapturedGrip(RE::NiNode* weaponNode,
            const WeaponInteractionContact& handWeaponContact, const RE::NiTransform& handTransform,
            bool handIsLeft) const;

        bool tryBuildFiringGripZoneInput(RE::NiNode* weaponNode, std::uint64_t weaponGenerationKey,
            std::uint64_t weaponOwnershipKey, float reachGameUnits,
            firing_grip_reattach_zone_policy::ZoneInput& outInput) const;
        bool tryEvaluateFiringGripZoneForHand(bool handIsLeft, const firing_grip_reattach_zone_policy::ZoneInput& input,
            firing_grip_reattach_zone_policy::ZoneResult& outZone);
        void updateFiringGripZoneIndicator(RE::NiNode* weaponNode, std::uint64_t weaponGenerationKey, bool handIsLeft,
            const firing_grip_reattach_zone_policy::ZoneResult& zone);

        void setFiringHand(bool isLeft, const char* reason);

        void syncFiringHandWeaponNodeOwnership(RE::NiNode* weaponNode);
        void noteFrikWeaponNodeWrite();
        void noteFrikRecoilWeaponNodeWrite();
        void engageFrikWeaponNodeWriteBlock();
        void releaseFrikWeaponNodeWriteBlock(const char* reason);
        void resetFrikWeaponOwnership();
        static RE::NiNode* resolveFirstPersonHandNode(bool isLeft);

        authored_support_grab_policy::Selection capturePartGrip(bool isLeft, RE::NiNode* weaponNode,
            const WeaponInteractionDecision& decision, const WeaponCollision& weaponCollision,
            const WeaponProviderPartAuthority& providerPartAuthority, bool firingGripProximityAuthorityEnabled,
            bool ambidextrousHandoffCaptureContext, RE::NiTransform* outCapturedHandWorld = nullptr);

        void solveSupportGripFingerPose(bool isLeft, RE::NiNode* weaponNode, const WeaponInteractionDecision& decision,
            const WeaponCollision& weaponCollision, const RE::NiTransform& handTransform,
            const RE::NiTransform& adjustedHandTransform, const RE::NiPoint3& gripWorldPoint, bool cachedTrianglesFound,
            const WeaponCollision::SupportGripEvidenceView& evidenceView, WeaponPartGrip& grip);

        void lockPartGripToWeaponRoot(bool isLeft);

        void releasePartGrip(bool isLeft, const char* reason, bool smoothHandReturn = false);

        enum class SupportGripPoseFallback : std::uint8_t
        {
            SelectedClose = 0,
            FullyClosed = 1,
        };

        void setSupportGripPose(bool isLeft, const grab_finger_pose_runtime::SolvedGrabFingerPose* meshFingerPose,
            const std::array<float, 5>* capturedSplayRadians,
            SupportGripPoseFallback fallback = SupportGripPoseFallback::SelectedClose);

        void clearSupportGripPose(bool isLeft);

        void clearPrimaryDetachVisualAuthority(bool isLeft);

        void deferScopeHandAuthorityClear(scope_safe_hand_frame_math::HandAuthorityRole role, bool isLeft);

        void recordScopeHandAuthorityPublication(scope_safe_hand_frame_math::HandAuthorityRole role, bool isLeft);

        bool clearHandAuthorityRoleNow(scope_safe_hand_frame_math::HandAuthorityRole role, bool isLeft);

        void reconcileDeferredScopeHandAuthority(RE::NiNode* weaponNode);

        // recordRenderedWeaponWorld=false for pre-writes so returns and handoffs ignore them.
        bool applyWeaponVisualAuthority(RE::NiNode* weaponNode, const RE::NiTransform& solvedWeaponWorld,
            std::uint64_t authorityGenerationKey = 0, bool notifyVisualIntentObserver = true,
            bool recordRenderedWeaponWorld = true,
            dynamic_weapon_collision_policy::VisualIntentSource intentSource =
                dynamic_weapon_collision_policy::VisualIntentSource::ManagedGrip);

        [[nodiscard]] bool isDynamicSupportBaselineActive(bool supportHandIsLeft,
            const WeaponPartGrip& supportGrip) const;
        [[nodiscard]] bool isPartCarryInputBaselineActive(bool pivotHandIsLeft, const WeaponPartGrip& pivotGrip) const;
        [[nodiscard]] bool isSupportInputBaselineActive(bool supportHandIsLeft, const WeaponPartGrip& supportGrip,
            SupportInputBaselineKind kind) const;
        bool initializeDynamicSupportBaseline(RE::NiNode* weaponNode, bool supportHandIsLeft, const char* reason);
        void clearSupportInputBaselines(const char* site);
        void clearSupportInputBaseline(WeaponPartGrip& grip, const char* site);
        bool tryResolvePhysicalHandFrame(bool isLeft, RE::NiTransform& outHandWorld,
            RE::NiTransform& outDriverWorld) const;

        bool applyFiringHandLockedVisual(RE::NiNode* weaponNode, float dt, const RE::NiTransform* liveHandWorld);
        bool presentedPrimaryHandWeaponLocal(RE::NiTransform& outSeat) const;

        bool applyPartGripLockedVisual(bool isLeft, RE::NiNode* weaponNode, float dt,
            const RE::NiTransform* liveHandWorld);

        bool applyLockedHandVisualAuthority(RE::NiNode* weaponNode, bool applyPrimaryHand, bool applySupportHand,
            float dt, const RE::NiTransform* livePrimaryHandWorld = nullptr,
            const RE::NiTransform* liveSupportHandWorld = nullptr);

        void publishGripHandPoses(bool isLeft);

        void clearPrimaryGripFingerPose(bool isLeft, bool preserveAuthoredFingerPose = false);
        void clearPrimaryGripWorldAuthority(bool isLeft);
        void clearAuthoredPrimaryFiringHandWorldAuthority();

        static bool blockFrikPrimaryWeaponPose();

        static void restoreFrikPrimaryWeaponPose();

        static RE::NiPoint3 worldToWeaponLocal(const RE::NiPoint3& worldPos, const RE::NiAVObject* weaponNode);

        static RE::NiPoint3 weaponLocalToWorld(const RE::NiPoint3& localPos, const RE::NiAVObject* weaponNode);

        RE::NiPoint3 resolvePartGripWorld(const WeaponPartGrip& grip, RE::NiNode* weaponNode) const;

        RE::NiPoint3 resolvePartGripWeaponLocal(const WeaponPartGrip& grip, RE::NiNode* weaponNode) const;

        RE::NiPoint3 resolvePartGripNormalWeaponLocal(const WeaponPartGrip& grip, RE::NiNode* weaponNode) const;

        RE::NiTransform resolvePartGripHandWorld(const WeaponPartGrip& grip, RE::NiNode* weaponNode) const;

        RE::NiAVObject* resolveCurrentSupportAttachmentRoot(const WeaponPartGrip& grip, RE::NiNode* weaponNode) const;

        void resetLockedHandVisualLerp();
        void beginDynamicSupportAcquisition(bool supportHandIsLeft, const WeaponPartGrip& supportGrip,
            const RE::NiTransform& primaryStartWorld, const RE::NiTransform& supportStartWorld);
        void clearDynamicSupportAcquisition(const char* reason, bool logCancellation);
        [[nodiscard]] bool dynamicSupportAcquisitionMatches(bool supportHandIsLeft,
            const WeaponPartGrip& supportGrip) const;
        RE::NiTransform resolveDynamicSupportAcquisitionHandTarget(const RE::NiTransform& targetWorld,
            LockedHandVisualLerpState& visualState);
        void recordPublishedHandWorld(bool isLeft, const RE::NiTransform& appliedWorld);
        void beginHandVisualReturn(bool isLeft, const char* reason);
        void updateHandVisualReturns(float dt);
        void clearHandVisualReturn(bool isLeft, const char* reason, bool logCancellation);
        void beginWeaponVisualReturn(const char* reason, bool keepFiringHandAttached = false);
        bool applyWeaponReturnVisualAuthority(const ReturningWeaponVisualState& state,
            const RE::NiTransform& weaponWorld);
        void updateWeaponVisualReturn(RE::NiNode* currentWeaponNode, std::uint64_t currentWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey, float dt);
        void clearWeaponVisualReturn(const char* reason, bool logCancellation, bool restoreBlockers,
            bool preserveAuthoredPrimaryPose = false);
        void clearAllVisualReturns(const char* reason, bool logCancellation, bool restoreBlockers);
        void armWeaponPoseHandoffBlend(const char* reason);
        [[nodiscard]] RE::NiTransform resolveWeaponPoseHandoffBlend(const RE::NiTransform& solvedWeaponWorld, float dt);
        void clearWeaponPoseHandoffBlend(const char* reason, bool logCancellation);
        void armFiringHandoffBlend(RE::NiNode* weaponNode, bool receivingHandIsLeft);
        void holdRightFiringHandoffStart(RE::NiNode* weaponNode);
        bool presentNativeRightFiringHandoff(RE::NiNode* weaponNode);
        bool publishRightFiringHandoffPose(RE::NiNode* weaponNode, const RE::NiTransform& weaponWorld,
            const RE::NiTransform& handWorld);
        void clearFiringHandoffBlend(const char* reason, bool logCancellation);
        bool tryResolveAuthoredPrimaryWeaponReturnTargetLocal(RE::NiNode* weaponNode, RE::NiNode* nativeParent,
            const RE::NiTransform& nativeBaselineLocal, std::uint64_t weaponGenerationKey,
            std::uint64_t equippedWeaponOwnershipKey, RE::NiTransform& outTargetLocal) const;
        void clearNativeScopeOverlayAuthority(bool restoreNativeLocal);
        void clearNativeScopeRigidFrame(bool restoreNativeLocal = false);
        void clearImmersiveScopePresentation();
        bool rebuildNativeScopeRigidFrameTarget();
        bool capturePostFrikNativeScopeRigidFrame(RE::NiNode* weaponNode, std::uint64_t currentWeaponGenerationKey,
            RE::NiNode* scopeCamera, const RE::NiTransform& nativeCameraWorld);
        bool captureNativeScopeOverlayCalibration(const RE::NiTransform& nativeCameraWorld,
            std::uint64_t currentWeaponGenerationKey);
        void observeNativeScopeRigRest();
        void synchronizeFrikScopeWidgetProvider();
        bool applyNativeScopeOverlayTarget(const RE::NiTransform& correctedCameraWorld,
            std::uint64_t currentWeaponGenerationKey);
        void refreshNativeScopeAnchor(RE::NiNode* weaponNode, std::uint64_t currentWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey, std::uint32_t currentEquippedWeaponFormID,
            const WeaponCollision& weaponCollision);
        void refreshScopeSafeHandFrames(RE::NiNode* weaponNode, const EquippedWeaponGripFrameInput& frameInput,
            float dt);
        void publishPhysicalRightNativeWeaponIntent(RE::NiNode* weaponNode, std::uint64_t currentWeaponGenerationKey);
        bool tryGetSolverHandTransform(bool isLeft, RE::NiTransform& outTransform) const;
        RE::NiTransform resolveLockedHandVisualTarget(const RE::NiTransform& targetWorld,
            const RE::NiTransform* liveHandWorld, float dt, LockedHandVisualLerpState& state);

        static constexpr float TOUCH_TIMEOUT_SECONDS = 5.0f / 90.0f;
        static constexpr float ROTATION_BLEND_SPEED = 8.0f;

        struct GripSession
        {
            TwoHandedState state{ TwoHandedState::Inactive };
            bool firingHandIsLeft{ false };
            weapon_support_authority_policy::WeaponSupportAuthorityMode authorityMode{
                weapon_support_authority_policy::WeaponSupportAuthorityMode::FullTwoHandedSolver
            };
            RE::NiNode* weaponNode{ nullptr };
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t equippedWeaponOwnershipKey{ 0 };
            std::uint64_t gripCaptureSequence{ 0 };
            std::uint64_t firingGripSequence{ 0 };
        };

        enum class RightFiringCanonicalSource : std::uint8_t
        {
            None,
            NativeCarry,
            AuthoredAnimation,
        };

        struct LeftFiringDampedFollowFrame
        {
            RE::NiTransform handInWandOrientation{};
            RE::NiNode* weaponNodeIdentity{ nullptr };
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t weaponOwnershipKey{ 0 };
            bool valid{ false };
        };

        struct FiringGripState
        {
            weapon_grip_transfer::HandGrip transferredPrimaryGrip{};
            RE::NiTransform rightCanonicalHandWeaponLocal{};
            RE::NiPoint3 rightCanonicalGripWeaponLocal{};
            RE::NiNode* rightCanonicalWeaponNode{ nullptr };
            std::uint64_t rightCanonicalGenerationKey{ 0 };
            std::uint64_t rightCanonicalOwnershipKey{ 0 };
            std::uint64_t rightCanonicalInstanceContentKey{ 0 };
            std::uint64_t rightCanonicalCaptureSequence{ 0 };
            RightFiringCanonicalSource rightCanonicalSource{ RightFiringCanonicalSource::None };
            bool hasRightCanonicalHandWeaponLocal{ false };

            LeftFiringDampedFollowFrame leftDampedFollowFrame{};

            std::array<RE::NiTransform, 15> rightFingerLocalTransforms{};
            std::array<RE::NiTransform, 15> leftFingerLocalTransforms{};
            std::uint16_t rightFingerLocalTransformMask{ 0 };
            std::uint16_t leftFingerLocalTransformMask{ 0 };
            bool publishedFingerPoseIsLeft{ false };
            bool authoredFingerPosePublished{ false };
            bool authoredFingerPoseBlockEngaged{ false };
            bool authoredFingerPoseSuppressed{ false };
            bool authoredHandWorldActive{ false };
            bool authoredHandWorldRefreshed{ false };
            bool leftHandWorldActive{ false };
            bool leftHandHoldingObjectForPose{ false };
            bool rightHandHoldingObjectForPose{ false };

            RE::NiTransform rightNaturalBoneInWand{};
            RE::NiTransform leftNaturalBoneInWand{};
            bool hasRightNaturalBoneInWand{ false };
            bool hasLeftNaturalBoneInWand{ false };

            RE::NiPoint3 primaryGripLocal{};
            RE::NiTransform primaryHandWeaponLocal{};
            bool hasPrimaryHandWeaponLocal{ false };
            float primaryGripConfidence{ 0.0f };

            equipped_weapon_manual_ownership_policy::GripReleaseDebounceState primaryReleaseDebounce{};
            equipped_weapon_manual_ownership_policy::PrimaryReleaseIntentState primaryReleaseIntent{};
            bool persistentCarryActive{ false };
            bool persistentCarryDetachArmed{ false };
            bool persistentCarryInputAcquisitionPending{ false };

            bool reattachHoverInsideZone{ false };
            bool reattachHoverHandIsLeft{ false };
            FiringGripReattachIndicatorFrame reattachIndicatorFrame{};
            FiringGripReattachZoneDebugSnapshot reattachDebugSnapshot{};
        };

        struct AuthoredSupportHandState
        {
            AuthoredSupportCapabilityState authoredCapability{};
            authored_support_grab_policy::SelectionDecision lastSelection{};
            std::uint64_t lastSelectionGenerationKey{ 0 };
            bool lastSelectionValid{ false };
            AuthoredSupportGripIndicatorFrame authoredIndicatorFrame{};
            AuthoredSupportGripDebugSnapshot authoredDebugSnapshot{};
            RE::NiPoint3 lastStableApproachDirectionWorld{};
            std::uint64_t lastStableDirectionGenerationKey{ 0 };
            std::uint64_t lastStableDirectionCaptureSequence{ 0 };
            authored_weapon_grip_activation_policy::HandTopology lastStableDirectionHandTopology{
                authored_weapon_grip_activation_policy::HandTopology::Invalid
            };
            bool lastStableApproachDirectionValid{ false };
        };

        AuthoredSupportHandState& authoredSupportHand(bool isLeft) { return _support.authoredHands[isLeft ? 0u : 1u]; }

        const AuthoredSupportHandState& authoredSupportHand(bool isLeft) const
        {
            return _support.authoredHands[isLeft ? 0u : 1u];
        }

        struct SupportGripState
        {
            std::array<WeaponPartGrip, 2> partGrips{};
            AuthoredSupportGripCandidate authoredCandidate{};
            std::array<AuthoredSupportHandState, 2> authoredHands{};
            DynamicSupportAcquisitionState dynamicAcquisition{};
            float lockedGripSeparationWorld{ 0.0f };
            float rotationBlend{ 0.0f };
        };

        struct PartCarryState
        {
            bool pivotIsLeft{ true };
            immersive_weapon_policy::DetachAuthority detachAuthority{ immersive_weapon_policy::DetachAuthority::None };
            float gripSeparationWorld{ 0.0f };
            const char* lastSolveSource{ nullptr };
            bool lastSolvePivotIsLeft{ false };
            RE::NiTransform driverInWandAtCalibration{};
            RE::NiTransform lastDriverInWand{};
            bool driverInWandValid{ false };
        };

        struct FrikWeaponNodeOwnershipState
        {
            bool writeBlockEngaged{ false };
            bool writtenThisFrame{ false };
            std::uint32_t framesSinceWrite{ 0xFFFFFFFFu };
            bool recoilWrittenThisFrame{ false };
            float secondsSinceRecoilWrite{ weapon_node_write_block_policy::kNeverWrittenSeconds };
            weapon_node_write_block_policy::HoldReason lastHoldReason{
                weapon_node_write_block_policy::HoldReason::None
            };
            std::uint64_t ownershipKey{ 0 };
            bool gripReported{ false };
            bool gripReportedSupportIsLeft{ false };
            std::uint64_t gripReportedWeaponKey{ 0 };
        };

        struct LeftFiringCarryState
        {
            bool weaponNodeOwnershipBlockEngaged{ false };
            bool weaponNodeReparented{ false };
            const char* framesFailure{ "none" };
            hand_visual_lerp_math::VisualReturnTransition<RE::NiTransform> supportReleaseReturn{};
        };

        struct WeaponRecoilState
        {
            RE::NiTransform worldDelta{};
            RE::NiTransform carrierLocalDelta{};
            bool carrierLocalDeltaValid = false;
            weapon_recoil_policy::SampleTicket ticket{};
            weapon_recoil_policy::SampleIdentity equippedIdentity{};
            weapon_recoil_policy::WeaponEvidence weaponEvidence{};
            RE::NiTransform rightWeaponBase{};
            RE::NiTransform rightHandBase{};
            dynamic_weapon_collision_policy::VisualIntentSource rightBaseSource{
                dynamic_weapon_collision_policy::VisualIntentSource::None
            };
            bool rightBaseValid{ false };
            bool rightHandClaimActive{ false };
            bool rightNeedsNeutralFrame{ false };
            bool controlledKickActive{ false };
            bool controllerRegistered{ false };
            std::uint64_t nativeKickSequence{ 0 };
        };

        struct HandVisualTransitionState
        {
            std::array<ReturningHandVisualState, 2> returningHands{};
            std::array<RE::NiTransform, 2> lastPublishedHandWorld{};
            std::array<bool, 2> hasLastPublishedHandWorld{};
            // 0 = left, 1 = right.
            std::array<bool, 2> weaponCollisionHandAuthorityLive{};
            bool weaponFilteringHandAuthorityLive = false;
            std::array<bool, 2> weaponCollisionHandPresentationFromPreviousFrame{};
            ReturningWeaponVisualState returningWeapon{};
            WeaponPoseHandoffBlendState weaponHandoff{};
            FiringHandoffBlendState firingHandoff{};
            RE::NiTransform lastRenderedWeaponWorld{};
            std::uint64_t lastRenderedWeaponFrame{ 0 };
            bool hasLastRenderedWeaponWorld{ false };
            LockedHandVisualLerpState primaryHandLerp{};
            void* weaponIntentObserverContext{ nullptr };
            WeaponVisualIntentObserver weaponIntentObserver{ nullptr };
        };

        struct ScopePresentationState
        {
            std::array<ScopeSafeHandFrameState, 2> safeHandFrames{};
            std::array<EquippedWeaponScopeHandDriverFrame, 2> currentHandDriverFrames{};
            bool menuOpenThisFrame{ false };
            bool menuClosedThisFrame{ false };
            bool nativeRequestStateValid{ false };
            bool nativeRequestActive{ false };
            bool manualActivationRequested{ false };
            bool driverFrameAuthorityActive{ false };
            std::array<scope_safe_hand_frame_math::HandAuthorityRoleMask, 2> deferredHandAuthorityClears{};
            std::array<scope_safe_hand_frame_math::HandAuthorityRoleMask, 2> handAuthorityPublishedThisFrame{};

            RE::NiNode* anchorWeaponNode{ nullptr };
            std::uint64_t anchorGenerationKey{ 0 };
            std::uint64_t anchorOwnershipKey{ 0 };
            std::uint32_t anchorWeaponFormID{ 0 };
            RE::NiPoint3 anchorWeaponLocal{};
            native_scope_sight_anchor_policy::AnchorSource anchorSource{
                native_scope_sight_anchor_policy::AnchorSource::None
            };
            bool anchorValid{ false };
            RE::NiPoint3 firingGripRotationDegrees{};
            NativeScopeCameraDebugSnapshot cameraDebugSnapshot{};
            NativeScopeActivationDebugSnapshot activationDebugSnapshot{};
            NativeScopeRigidFrameState rigidFrame{};
            std::uint64_t rejectedRigidFrameGeneration{ 0 };
            NativeScopeOverlayCalibrationState overlayCalibration{};

            struct
            {
                const RE::NiNode* scopeParentIdentity{ nullptr };
                const RE::NiNode* scopeCameraIdentity{ nullptr };
                RE::NiTransform scopeParentLocal{};
                float cameraScale{ 1.0f };
                bool valid{ false };
            } nativeRigRest{};
            // PlacesScopeWidget (FRIK v2.4): keeps ScopeParent on the wand in left carry so the widget renders.
            enum class FrikWidgetProvider : std::uint8_t
            {
                Unregistered,
                Registered,
                Unavailable
            };
            FrikWidgetProvider frikWidgetProvider{ FrikWidgetProvider::Unregistered };
            NativeScopeRigidFrameState secondaryCamera{};
            bool secondaryOwnsPresentation{ false };
        };

        std::uint64_t _confirmedEquippedOwnershipKey{ 0 };
        std::uint64_t _confirmedEquippedGripGenerationKey{ 0 };
        bool _equippedGripAcquisitionPending{ false };
        GripSession _session{};
        FiringGripState _firing{};
        SupportGripState _support{};
        PartCarryState _partCarry{};
        LeftFiringCarryState _leftCarry{};
        FrikWeaponNodeOwnershipState _frikWeaponNode{};
        WeaponRecoilState _recoil{};
        const DynamicWeaponCollisionRuntime* _surfaceSupportRuntime{ nullptr };
        RE::NiTransform _retainedWeaponWorld{};
        HandVisualTransitionState _visuals{};

        struct DrawPresentationBlend
        {
            std::uint32_t weaponFormId{ 0 };
            std::uint64_t armedFrame{ 0 };
            float elapsedSeconds{ 0.0f };
            float durationSeconds{ 0.0f };
            bool isLeft{ false };
            bool armed{ false };
            bool active{ false };
            std::uint64_t owner{ 0 };
            std::uint64_t commandId{ 0 };
            std::uint64_t reportedFrame{ 0 };
            RE::NiTransform reportedInAim{};
            bool reported{ false };
            bool fromReport{ false };
        };

        DrawPresentationBlend _drawPresentation{};
        ScopePresentationState _scope{};
        std::uint64_t _gripFailureIncidentSequence{ 0 };

        std::unique_ptr<FingerPoseSolveScratch> _fingerPoseSolveScratch;
        float _touchAbsentSeconds{ 0.0f };
        int _gripLogCounter{ 0 };
        RE::NiTransform _lastSolvedWeaponTransform{};
        bool _hasSolvedWeaponTransform{ false };
        RE::NiTransform _weaponNodeLocalBaseline{};
        bool _hasWeaponNodeLocalBaseline{ false };
        EquippedWeaponManualDropRequest _equippedWeaponDropRequest{};
        TwoHandedGripHapticEvents _hapticEvents{};
        EquippedWeaponGripReleaseRetention _gripReleaseRetained{};
        // 0 = right, 1 = left.
        std::array<bool, 2> _gripReleaseRetainedLogged{};
        EquippedWeaponHandlingSettings _handlingSettings{};
    };

}
