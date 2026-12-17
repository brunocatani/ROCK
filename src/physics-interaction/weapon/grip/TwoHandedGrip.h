// TwoHandedGrip: the equipped weapon's grip controller. Owns the firing grip,
// each hand's part grips, part carry, recoil, scope hand authority and the grip
// reports, and solves the weapon pose from the hands each frame.
// Implementation files: grip/TwoHandedGripController.cpp (lifecycle and state
// dispatch), FiringGrip.cpp, SupportGrip.cpp, SupportGripFingerSolve.cpp,
// PartCarry.cpp, LeftFiringCarry.cpp, HandVisualTransitions.cpp,
// GripReports.cpp, FrikWeaponNodeOwnership.cpp, TwoHandedGripDebug.cpp,
// recoil/RecoilController.cpp, scope/NativeScopePresentation.cpp and
// scope/ScopeSafeHandFrames.cpp.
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

    /*
     * Equipped-weapon grip is modeled as two stations plus the free state:
     * the firing grip (game/FRIK weapon ownership follows this hand) and
     * per-hand part grips (ROCK-owned mesh grips on generated weapon parts).
     * The weapon itself owns collision and firing authority; whichever hand
     * occupies the firing grip carries firing input authority. PartCarry is
     * the state where no hand occupies the firing grip and the weapon is
     * carried entirely by one or two part grips.
     */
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
        // Diagnostic witnesses preserve why capture failed without changing
        // the existing validity contract consumed by the solver.
        bool nodeAvailable{ false };
        bool worldFinite{ false };
    };

    struct EquippedWeaponGripFrameInput
    {
        bool leftGripHeld{ false };
        bool rightGripHeld{ false };
        bool leftHandHoldingObject{ false };
        bool rightHandHoldingObject{ false };
        // New acquisitions respect loose grabs, touch grabs, pulls, pending
        // commands and disabled hands. Existing grips keep their release path.
        bool leftHandAvailableForAcquisition{ false };
        bool rightHandAvailableForAcquisition{ false };
        bool leftReattachEligible{ false };
        bool rightReattachEligible{ false };
        // Menu-open state and renderer-request state are deliberately separate.
        // FO4VR may keep WSScope presentation alive outside an active sight;
        // the renderer request is the authority for actual scope entry/exit.
        bool scopeMenuOpen{ false };
        bool manualScopeActivationRequested{ false };
        bool nativeScopeRequestStateValid{ false };
        bool nativeScopeRequestActive{ false };
        EquippedWeaponScopeHandDriverFrame leftHandDriverFrame{};
        EquippedWeaponScopeHandDriverFrame rightHandDriverFrame{};
        // Grab state of the CURRENT firing hand (debounced release), read by
        // the caller from whichever physical hand isFiringHandLeft() reports.
        EquippedWeaponPrimaryGripInput primaryGripInput{};
        // Failure-only telemetry inputs. They never participate in grip
        // decisions; they let an involuntary teardown distinguish physical
        // input, toggle translation, animation boundaries, and tracking.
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

    // Hands whose release was refused by the carry or transfer policy this frame.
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
        // Generation-bound anchor. The final presentation pass
        // resolves it through the weapon transform that will actually render.
        RE::NiPoint3 positionWeaponLocal{};
        std::uint64_t weaponGenerationKey{ 0 };
        bool supportHandIsLeft{ true };
        bool weaponLocalValid{ false };
        bool visible{ false };
    };

    struct FiringGripReattachIndicatorFrame
    {
        // Same render-current contract as the support-seat marker above.
        RE::NiPoint3 positionWeaponLocal{};
        std::uint64_t weaponGenerationKey{ 0 };
        bool handIsLeft{ false };
        bool weaponLocalValid{ false };
        bool visible{ false };
    };

    /*
     * Main-thread diagnostic record of the firing-grip reattach zone for the
     * debug overlay: the zone shape, where it starts, its axes and size, plus
     * each evaluated free palm's verdict. Values only, never engine pointers.
     */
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
        // Index 0 left hand, 1 right hand.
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

    // Frame-local authored support-seat diagnostics. Both palm points are
    // expressed in the exact current Weapon frame; world values exist only
    // for renderer visualization/readback.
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

    /*
     * Main-thread diagnostic record for the native scope camera handoff. It
     * deliberately stores transform values instead of engine pointers so the
     * renderer-side overlay cannot retain a transient scene-graph reference.
     */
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

    /*
     * Read-only view of the exact generation-bound camera target ROCK would
     * publish from the current weapon transform. The debug overlay resolves
     * this retained frame without touching the live camera, so ScopeMenu does
     * not need to be open while tuning fallback position or rotation.
     */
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
        // Identity only; reacquire the live camera/parent before restoration.
        RE::NiNode* cameraParentIdentity{ nullptr };
        RE::NiTransform nativeCameraLocal{};
        RE::NiTransform lastAppliedCameraLocal{};
        bool hasAppliedLocal{ false };
        // Immutable optical direction/scale with weapon-relative roll, captured
        // at AfterWeaponPosition before fallback rotation tuning.
        RE::NiTransform nativeCameraWeaponLocal{};
        // Resolved anchor plus any fallback-only weapon-axis correction.
        RE::NiTransform cameraWeaponLocal{};
        bool valid{ false };
    };

    struct NativeScopeOverlayCalibrationState
    {
        std::uint64_t weaponGenerationKey{ 0 };

        /*
         * Non-owning identity witnesses only. They are never dereferenced
         * unless the current PlayerNodes hierarchy resolves the same nodes.
         */
        RE::NiNode* scopeParentIdentity{ nullptr };
        RE::NiNode* scopeModelRootIdentity{ nullptr };
        // FRIK re-parents ScopeParent for a left carry; its native local
        // belongs to the parent it was captured under.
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

    /*
     * One-shot grip transition events for controller haptics. TwoHandedGrip
     * never talks to the VR controllers directly; PhysicsInteraction consumes
     * these once per frame right after update() and queues the pulses.
     */
    struct TwoHandedGripHapticEvents
    {
        bool firingGripAttached{ false };
        bool firingGripAttachedHandIsLeft{ false };
        bool firingGripDetached{ false };
        bool firingGripDetachedHandIsLeft{ false };
        bool leftPartGripCaptured{ false };
        bool rightPartGripCaptured{ false };
    };

    /*
     * Value snapshot of what one physical hand currently holds on the equipped
     * weapon, published to the provider API each frame. sourceRoot is a
     * non-owning engine pointer valid only within the reported
     * weaponGenerationKey; handPartLocal is the hand frame captured at grip
     * start, in part-source-local space when handPartLocalIsSourceLocal is set
     * and weapon-root-local space otherwise.
     */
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
        // Record-authored identity of the gripped part (0 when unpaired).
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
        // Publish only identity read from the actual drawn inventory item.
        void observeEquippedOwnership(std::uint64_t ownershipKey, std::uint64_t gripGenerationKey,
            bool acquisitionPending);

        [[nodiscard]] AuthoredSupportGripIndicatorFrame getAuthoredSupportGripIndicatorFrame(bool isLeft) const noexcept
        {
            return authoredSupportHand(isLeft).authoredIndicatorFrame;
        }

        // Marker for the firing-grip reattach zone: visible while an open
        // free palm hovers inside a lateral cylinder during part carry.
        [[nodiscard]] FiringGripReattachIndicatorFrame getFiringGripReattachIndicatorFrame() const noexcept
        {
            return _firing.reattachIndicatorFrame;
        }

        std::size_t collectGripZonePreviewMarkers(RE::NiNode* weaponNode, std::uint64_t weaponGenerationKey,
            std::uint64_t weaponOwnershipKey, std::span<RE::NiPoint3> outWeaponLocal) const;
        bool tryGetFiringGripReachZone(RE::NiNode* weaponNode, std::uint64_t weaponGenerationKey,
            std::uint64_t weaponOwnershipKey, firing_grip_reattach_zone_policy::ZoneInput& outZone) const;

        /*
         * Called after hFRIK's weapon pass. FO4VR has already completed its
         * activation update earlier in PlayerCharacter::Update; this method
         * synchronizes the mono camera and native presentation to the current
         * weapon before the later render pass.
         */
        void synchronizeNativeScopePresentationAfterFrikUpdate(RE::NiNode* weaponNode,
            std::uint64_t currentWeaponGenerationKey);
        // The scope camera and overlay on equipment index 1's presented model
        // while its scope is held (model non-null); null hands them back.
        void synchronizeSecondaryScopePresentation(RE::NiNode* model, std::uint64_t generation,
            const RE::NiPoint3& anchorModelLocal);

        /*
         * Baseline one-hand calibration derived from Bethesda's native
         * primary grip. This intentionally reuses the complete equipped-
         * weapon visual path so the scope camera and later manual-grip state
         * observe the same corrected frame. It fails closed while a ROCK
         * conflicting weapon-transform authority or its return transition
         * owns the node.
         */
        bool applyAuthoredPrimaryGripWeaponAlignment(RE::NiNode* weaponNode, const RE::NiTransform& solvedWeaponWorld,
            const RE::NiTransform& solvedFiringHandWorld, std::uint64_t currentWeaponGenerationKey);

        /*
         * Position-only frame contract: the authored runtime must republish
         * the right firing-hand world every frame it stays active. A frame
         * that ends without a refresh releases the hand back to hFRIK.
         */
        void beginAuthoredPrimaryFiringGripFrame();
        void finishAuthoredPrimaryFiringGripFrame();

        /*
         * Controller intent for the position-only authored solve. Resolves
         * the physical damped-driver wrist frame; once ROCK owns the right
         * firing-hand presentation it fails closed instead of reading the
         * presented hand back as solver input.
         */
        static bool tryGetRightWeaponAimWorld(float weaponScale, RE::NiTransform& outWorld);
        // The left firing aim: ROCK's controller basis mirrored laterally,
        // with the left aim trim, on the left equipped-weapon wand.
        static bool tryGetLeftWeaponAimWorld(float weaponScale, RE::NiTransform& outWorld);
        static bool tryGetMeleeWeaponAimWorld(bool isLeft, const RE::NiTransform& physicalHandWorld,
            const RE::NiTransform& authoredHandWeaponLocal, float weaponScale, RE::NiTransform& outWorld);
        bool tryGetAuthoredPrimaryTrackedFiringHandWorld(RE::NiTransform& outHandWorld) const;

        /*
         * Physical hand frame for consumers outside this session that must
         * not read ROCK's presented hand back: hFRIK's damped driver composed
         * with the natural bone relation cached while the hand was native.
         * Unavailable until that relation exists; never falls back to the
         * rendered bone, which is ROCK's own output while a support lock,
         * part carry, or authored seat presents the hand.
         */
        bool tryGetPhysicalHandWorld(bool isLeft, RE::NiTransform& outHandWorld) const;

        /*
         * Authored seat on the live weapon while a position-only carry will
         * resume; the right-hand visual return targets it so the hand lands
         * where the session re-seats it instead of flashing the physical
         * wrist first.
         */
        bool tryResolveAuthoredPositionOnlySeatWorld(RE::NiTransform& outHandWorld) const;

        /*
         * Binds Bethesda's exact RArm_Hand-in-Weapon relation to ROCK's
         * existing firing canonical by node identity, collision generation,
         * and equipped ownership. When a complete firing-finger pose is
         * available, the right animation locals and hFRIK's anatomy-correct
         * left mirror are retained only for the matching weapon identity.
         * Generation zero is a provisional equip-only publication: it can
         * preserve the exact firing pose before collision is ready, but the
         * manual grip paths reject it until a nonzero generation is bound.
         * The node pointer is comparison-only and is never dereferenced after
         * publication.
         */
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

        /*
         * Ephemeral pre-update candidate derived from Bethesda's paired
         * support-arm pass. AuthoredPrimaryFiringGripRuntime clears it at the
         * start of every frame and republishes one identity/generation-bound
         * relation. During physical-left firing, that relation comes from the
         * last topology-valid value snapshot captured before ROCK reparented
         * Weapon. capturePartGrip latches it only during acquisition; it never
         * changes an already-active grip.
         */
        // Reads this frame's identity-bound authored publication; never treats
        // a pending or failed authored capture as dynamic-grab permission.
        [[nodiscard]] bool requiresWeaponContactQueries(RE::NiNode* weaponNode, std::uint64_t authoredGenerationKey,
            bool authoredOnlyModeEnabled, bool providerTargetsActive) const noexcept;
        void clearAuthoredSupportGripCandidate();
        bool setAuthoredSupportGripAbsent(RE::NiNode* weaponNode, std::uint64_t generation, std::uint64_t capture);
        bool setAuthoredSupportGripCandidate(RE::NiNode* weaponNode, const RE::NiTransform& handWeaponLocal,
            const std::array<RE::NiTransform, 15>& fingerLocalTransforms, std::uint16_t fingerLocalTransformMask,
            std::uint64_t weaponGenerationKey, std::uint64_t captureSequence);

        void reset();

        /*
         * Consumer draw (Weapon requestInventoryDraw): until ROCK revealed
         * the incoming firearm, the consumer showed it at the hand's firing
         * aim. The first firing publication of that weapon in that hand (the
         * right authored grip or the left firing carry) therefore starts from
         * the aim pose (weapon) and the tracked hand, and both ease into the
         * seat with one alpha over the equipped-weapon return timing, instead
         * of snapping. Expires unused after kDrawPresentationArmFrames.
         *
         * A consumer whose stand-in is not at the aim yet (still on its way
         * from a holster) reports where it shows it each frame (Weapon
         * setInventoryDrawPose). The blend then starts from the latest fresh
         * report, kept as an offset from the hand's aim so it travels with the
         * hand, and lasts long enough for that distance.
         */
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

        /*
         * Firing-grip takeover presentation (FiringHandoffBlendState). The
         * receiving hand's carry passes its solved weapon and hand poses
         * through here before publishing them. Returns true while the blend
         * owns this frame's presentation, including its completing frame.
         */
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

        // Releases last frame's collision hand tags before new claims arrive.
        // Physical weapon intent does not depend on whether these tags existed.
        void beginWeaponCollisionPresentationFrame();

        // Republishes a physics-resolved visual pose without feeding that
        // correction back into the next dynamic-weapon drive target.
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

        // A live grip holds the hand and places the weapon: the right hand's
        // authored firing alignment or a manual session.
        bool isLiveGripPresenting() const { return _firing.authoredHandWorldActive || isManualOwnershipActive(); }

        bool isWeaponVisualReturnActive() const;

        bool isPartCarryActive() const { return _session.state == TwoHandedState::PartCarry; }

        // Diagnostic (support-hand twitch on firing-grip reattach):
        // how applyPartGripLockedVisual placed a hand's part grip last time.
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

        // A weapon leaving a native carry ends no grip session to report it.
        void recordWeaponPlacedHaptic() noexcept { recordFiringGripDetachedHaptic(); }

        bool isPrimaryOnlyActive() const { return _session.state == TwoHandedState::PrimaryOnly; }

        bool isHandPartGripping(bool isLeft) const { return partGrip(isLeft).active; }

        // The support hand aims the weapon in gunstock mode: its part grip chose gunstock aim and the weapon
        // transform is solved this frame.
        bool isGunstockAimActive() const
        {
            const WeaponPartGrip& support = partGrip(isSupportHandLeft());
            return support.active && support.gunstockAimSelected && _hasSolvedWeaponTransform;
        }

        /*
         * True only for part grips that hold weapon transform authority.
         * AttachOnly glue grips report isHandPartGripping (the hand is
         * occupied) but never count as a carry anchor.
         */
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

        /*
         * True while an OPEN free palm hovers inside the firing-grip reattach
         * zone during part carry: squeezing the grab right now would re-take
         * the firing grip. Recomputed every update(); PhysicsInteraction
         * consumes it each frame to drive continuous hover haptics on that
         * hand.
         */
        bool isFiringGripReattachHoverInsideZone() const { return _firing.reattachHoverInsideZone; }

        // Which physical hand the hover above refers to (either free hand can
        // hover the firing grip when ambidextrous takeover is available).
        bool isFiringGripReattachHoverHandLeft() const { return _firing.reattachHoverHandIsLeft; }

        bool canUseFiringGripInput() const
        {
            return _session.state == TwoHandedState::Gripping || _session.state == TwoHandedState::PartCarry ||
                _session.state == TwoHandedState::PrimaryOnly || isHandsFreeRetained();
        }

        bool isFiringHandLeft() const { return _session.firingHandIsLeft; }

        /*
         * The physical hand whose wand moves the weapon node this frame: the
         * firing hand while it occupies the firing grip, the carry anchor of
         * a part carry once it has detached. The weapon intent observer reads
         * this hand's solver frame as the weapon's driver.
         */
        bool weaponCarrierIsLeft() const
        {
            if (_session.state == TwoHandedState::PartCarry) {
                return _partCarry.pivotIsLeft;
            }
            return isFiringHandLeft();
        }

        [[nodiscard]] std::uint64_t nativeRecoilKickSequence() const noexcept { return _recoil.nativeKickSequence; }

        /*
         * True while a manual left-firing carry has published a solved weapon
         * pose in the latest grip update. The equip visual bridge keys its
         * rotation carrier on this: before the first solve, the native weapon
         * root still holds the right-hand glue or draw-animation orientation.
         */
        [[nodiscard]] bool hasSolvedLeftFiringCarryPose() const noexcept
        {
            return _session.firingHandIsLeft && isManualOwnershipActive() && _hasSolvedWeaponTransform;
        }

        /*
         * Latest solved LEFT-carry weapon world - the pose the weapon node is
         * actually rendered at. The equip visual bridge must use this as its
         * rotation carrier instead of sampling the node early in the frame:
         * FRIK re-glues the node to the RIGHT hand before ROCK runs, so an
         * early-frame read returns the right-glue orientation (~180 degrees
         * from the mirrored left carry) even while the carry owns the node.
         */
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

        /*
         * End of ROCK's frame (FRIK's AfterArmSolve phase): hold or release
         * FRIK's weapon-node write block for this frame's ownership.
         * FRIK's own weapon pass runs after this callback, so the block must
         * be current before it. equippedWeaponOwnershipKey identifies the
         * equipped weapon; a change ends the write tails of the previous one.
         */
        void finalizeFrikWeaponOwnershipForFrame(std::uint64_t equippedWeaponOwnershipKey);

        // AfterWeaponPosition: FRIK has finished clearing grips for weapon changes.
        void syncFrikOffHandGripReport();

        /*
         * The manual-ownership state machine also tracks right-hand
         * PrimaryOnly input ownership, but that state deliberately leaves the
         * weapon transform with hFRIK. Authored calibration must continue to
         * correct that native carry. Only a ROCK weapon solve or left-firing
         * topology conflicts with the authored right-hand alignment.
         */
        bool blocksAuthoredPrimaryGripWeaponAlignment() const;

        bool getSolvedWeaponTransform(RE::NiTransform& outTransform) const;

        /*
         * Returns the exact ROCK-authored right firing-hand and left support-
         * hand targets in the final solved Weapon frame. Native cycle motion
         * uses these as its neutral pose instead of reading hFRIK's residual
         * IK result back from the skeleton.
         */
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

        /*
         * A persistent carry is a PrimaryOnly session that survives without
         * a physical grab hold (started by beginPrimaryOnlyGrip with
         * retainUntilPhysicalGrip, e.g. after a committed equip transfer or
         * shoulder retrieval) until the selected stack is unequipped or the
         * player deliberately acquires and releases the firing-hand grab.
         */
        bool commitPersistentEquippedCarryInputAcquisition(bool handIsLeft) noexcept;

        void clearPersistentEquippedCarry(const char* reason);
        void restoreNativeRightEquippedCarry(const char* reason);

        bool isPersistentEquippedCarryInputAcquisitionPending() const
        {
            return _firing.persistentCarryInputAcquisitionPending;
        }

        // Left-hand primary ownership requires ROCK's hFRIK weapon-pose and
        // node-ownership blockers; right-hand native ownership is always
        // eligible. Native Fallout/FRIK handedness is deliberately irrelevant.
        static bool canBeginPrimaryOnlyGripForHand(bool isLeft);

        bool tryBuildCurrentLeftFiringGripCapture(RE::NiNode* weaponNode, std::uint64_t currentWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey, RE::NiTransform& outFiringHandWeaponLocal,
            RE::NiPoint3& outFiringGripWeaponLocal, const char** outFailureReason = nullptr);

        /*
         * Captures a left-hand transfer frame before a native transition can
         * clear manual ownership or retire the current collision generation.
         * An active left carry is copied directly; native-right carry falls
         * back to the canonical mirrored frame for the same equipped owner.
         */
        bool tryCaptureLeftFiringGripTransfer(RE::NiNode* weaponNode, std::uint64_t currentWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey, RE::NiTransform& outFiringHandWeaponLocal,
            RE::NiPoint3& outFiringGripWeaponLocal);

        /*
         * Legacy loose-model hold resolver. It mirrors the canonical right
         * hand relation and applies the effective left-aim trim because loose
         * weapons have no native equipped weapon-in-wand baseline. Equipped
         * carry uses the untrimmed authored-seat variant privately and applies
         * aim trim to the separately mirrored native weapon orientation.
         */
        // Shared authored support contact; controller frames never change its fit.
        static bool tryBuildMirroredSupportHandWeaponLocal(const RE::NiTransform& leftHandWeaponLocal,
            RE::NiTransform& outRightHandWeaponLocal, holding_grip_math::MirrorPlane mirrorPlane = {});

        static bool tryResolveAuthoredActivationAxes(const RE::NiTransform& rightHandWeaponLocal,
            const RE::NiTransform& weaponWorld, authored_weapon_grip_activation_policy::HandTopology topology,
            RE::NiPoint3& outSide, RE::NiPoint3& outDown, RE::NiPoint3& outReference);

        /*
         * Publishes the left-firing canonical carry pose (firing hand o
         * inverse(captured hold)) onto the weapon node. The node does not keep
         * the pose ROCK wrote across frames (observed about 180 degrees off
         * under LArm_Hand at the next AfterArmSolve), so any world<->node-local
         * math run before this publish mixes frames. update() calls it
         * internally before its grip math; PhysicsInteraction MUST also call
         * it before the frame's weapon interaction probes (ranked part
         * selection converts the real palm point into node-local space). Safe
         * pre-update: it reads the previous frame's scope-safe hand frame, a
         * millimeter-scale error against the displacement it removes. No-op
         * unless left-firing with a valid captured hold on the current weapon.
         */
        bool publishLeftFiringFeedForwardWeaponPose(RE::NiNode* weaponNode);

        /*
         * Part-carry counterpart: the weapon node does not keep ROCK's solved
         * part-carry pose across frames either. Callers must republish it
         * before reading the weapon node (probes, grip-zone checks, capture
         * frames), or every weapon-relative computation sees a stale pose.
         */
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
        // supportAttach: with a firing-only carry, the same carry with the other
        // hand on its authored support grip (a Pip-Boy support attach).
        bool captureMenuCarry(weapon_grip_transfer::HandGrip& firing, weapon_grip_transfer::Pair& paired,
            weapon_grip_transfer::Support& support, weapon_grip_transfer::Support& second, bool& carrierLeft,
            const char** failure = nullptr, weapon_grip_transfer::Pair* supportAttach = nullptr) const;
        void prepareEquippedWeaponDropCommit();
        void completeEquippedWeaponDrop(const EquippedWeaponManualDropRequest& request, bool committed);

        /*
         * Per-hand grip report for the provider API. Always succeeds; an idle
         * hand reports kind None. Main-thread only (reads live grip state).
         */
        void getHandGripReport(bool isLeft, HandGripReport& outReport) const;

        TwoHandedGripHapticEvents consumeHapticEvents();

        /*
         * Shared raw palm capture for external grip-point consumers. Outside
         * ScopeMenu this uses the same root-flattened frame and palm-pivot
         * formula as the internal grip capture. Internal two-hand authority
         * switches to its hFRIK-arm-driver-relative cached frame while hFRIK
         * hides that root in ScopeMenu.
         */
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
        // The right one-hand recoil pose is away from rest: a kick is live or its neutral frame is pending.
        [[nodiscard]] bool isOneHandRecoilEnvelopeActive() const noexcept;
        void clearOneHandRecoilClaim();
        bool applyRightOneHandRecoil(RE::NiNode* weaponNode);
        void warnDeferredRightRecoilAcquisition() const;

        struct LockedHandVisualLerpState
        {
            // The start relation remains initialized for the grip lifetime
            // after interpolation reaches alpha 1. This prevents the tracked
            // hand from restarting acquisition every frame.
            bool initialized = false;
            RE::NiTransform startWorld{};
            float elapsedSeconds = 0.0f;
            float durationSeconds = 0.0f;
            float lastAlpha = 1.0f;
        };

        /*
         * Value-only acquisition transaction for a normal, non-authored
         * support grip. It owns no scene/provider pointers: generation and
         * grip-sequence witnesses make every later use fail closed if the
         * weapon or captured part changes.
         */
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
            // The parent the left carry left the node under. FRIK restores the
            // game's parent hand in its next skeleton pass after the parent
            // request clears; until then the node legitimately hangs here.
            RE::NiNode* carryParent{ nullptr };
            // Diagnostic only: consecutive return frames still under carryParent.
            std::uint8_t framesUnderCarryParent{ 0 };
        };

        /*
         * Residual blend from the last rendered weapon pose into a replacement
         * solve (firing-grip detach into part carry, reattach into the
         * two-hand solve). Armed by the transition, captured by the first
         * solved publication, value-only: the generation witness fails it
         * closed when the weapon changes underneath.
         */
        struct WeaponPoseHandoffBlendState
        {
            hand_visual_lerp_math::VisualReturnTransition<RE::NiTransform> residual{};
            std::uint64_t weaponGenerationKey{ 0 };
            bool armed{ false };
        };

        /*
         * Firing-grip takeover: the support hand at the firing station takes
         * the firing grip when the old firing hand lets go. Its new carry
         * (left carry, right authored seat or right native carry) places the
         * weapon and the receiving hand away from the pose on screen. The
         * promotion arms this with that rendered weapon pose and the receiving
         * hand's rendered seat on it; the carry's first presentation captures
         * the weapon as a residual in its solved frame. The residual decays to
         * identity while the seat slides onto the carry seat with one eased
         * alpha, so the hand stays on the weapon and both follow the live
         * controller. Value-only: the generation witness and the missed-frame
         * check fail it closed when another owner presents meanwhile.
         */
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
            // PartCarry only: direct raw-driver-to-weapon relation avoids
            // inverting the authored wrist frame during the one-anchor solve.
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
            /*
             * 0 -> 1 ramp that retargets the calibrated support solver input
             * from the captured tandem-delta target onto the true physical
             * support hand, closing the controller-to-seat gap frozen in at
             * capture. Stays 0 on the attach frame so the first publication
             * cannot move the weapon. PartCarry intentionally leaves this at
             * zero for the entire detached carry.
             */
            float alignmentBlend{ 0.0f };
        };

        /*
         * One hand's captured part grip on the equipped weapon. Both
         * weapon-root-local and dynamic part-source-local frames are stored so the
         * grip survives moving mod parts. attachmentRoot is a non-owning engine
         * pointer and must be validated against the current weapon tree
         * (resolveCurrentSupportAttachmentRoot) before every dereference.
         */
        struct WeaponPartGrip
        {
            // Loose captures have root-local seats even when the pose is dynamic.
            bool transferredLooseGrip{ false };
            bool active{ false };
            // A refused open-hand release needs a new hold before it may recur.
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
            // Both authored support topologies keep axis aiming and the
            // primary-anchored solve but never apply palm-normal twist.
            bool disableAuthoredSupportNormalTwist{ false };
            std::uint64_t authoredSupportCaptureSequence{ 0 };
            /*
             * AttachOnly glue: the hand stays visually attached to the part
             * (source frames survive part-carry so it follows provider-driven
             * part motion) but the grip never holds weapon pivot authority.
             * Resolved once at capture from the provider whitelist grab mode.
             */
            bool attachOnly{ false };
            /*
             * Contact identity captured at grip start for the provider API
             * grip report. Distinct from providerPartAuthority, which only
             * exists when a consumer whitelist matched the part.
             */
            std::uint32_t contactBodyId{ 0x7FFF'FFFFu };
            WeaponReloadRole reloadRole{ WeaponReloadRole::None };
            WeaponSupportGripRole supportRole{ WeaponSupportGripRole::None };
            WeaponSocketRole socketRole{ WeaponSocketRole::None };
            WeaponActionRole actionRole{ WeaponActionRole::None };
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t gripSequence{ 0 };
            std::array<char, kWeaponProviderSourceNameCapacity> sourceName{};
            // Record-authored identity from the evidence descriptor at capture.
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
            // A grab point found between thumb and index: the hand holds it
            // there with a thumb-index pinch instead of seating it in the palm.
            bool pinchHold{ false };
        };

        struct AuthoredSupportGripCandidate
        {
            // Non-owning identity witness, valid only for the current ROCK
            // pre-update/update pair. It is never dereferenced after the
            // candidate is cleared or across a weapon-generation boundary.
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

        /*
         * Authored-only support acquisition cannot use the frame-scoped
         * candidate as capability authority: the native graph intentionally
         * invalidates and republishes that candidate around its arm passes.
         * This identity-bound state latches positive capture and qualifies
         * persistent absence in measured ready-state time. weaponNodeIdentity
         * is a non-owning witness and is never dereferenced from the cache.
         */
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

        /*
         * Role predicates. Grip math is weapon-relative and hands own roles;
         * these name the two carry programs so call sites read as intent
         * instead of flag algebra. usesNativeRightCarry: FRIK native carry
         * stays authoritative and ROCK applies position-only authored
         * alignment. usesLeftFiringCarry: ROCK owns the weapon node
         * end-to-end (reparent, pose blockers, feed-forward publish, left
         * recoil route). _session.firingHandIsLeft itself is written only by
         * setFiringHand() and reset().
         */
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

        // Upgrade twin of the check above: a grip captured without provider
        // authority whose part now resolves to a matched provider target
        // (consumer armed its whitelist mid-hold) releases to recapture.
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
        // Marks a refused last-carrier release for this update and logs the
        // first refusal of each open-hand episode.
        void recordGripReleaseRetained(bool isLeft, const char* reason);
        bool captureDropGripPose(bool isLeft, AuthoredWeaponGripPose& out) const;
        [[nodiscard]] loose_weapon_authored_grab_policy::Arrangement authoredGripArrangement(RE::NiNode* weaponNode,
            std::uint64_t generation) const;

        void updatePrimaryOnlyGrip(RE::NiNode* weaponNode, std::uint64_t currentEquippedWeaponOwnershipKey,
            const EquippedWeaponPrimaryGripInput& primaryGripInput, bool primaryDetachEnabled, float dt);

        // Position-only left-firing carry. The actual native right
        // weapon-in-wand orientation is mirrored to the left wand, translated
        // to the physical left firing point, and then the authored left wrist
        // is published separately. Used by PrimaryOnly and VisualOnlySupport.
        bool solveLeftFiringWeaponCarry(RE::NiNode* weaponNode, float dt);

        /*
         * Support-release weapon return for the left carry: eases the last
         * rendered two-hand pose into the wand-aimed pose in the physical
         * firing-hand frame (see left_firing_position_only_math). Begun on
         * "support released, primary held" under full weapon authority; a
         * new support grip, part carry, hand switch, or inactive session
         * cancels it. advanceSeconds=0 evaluates the current blend without
         * advancing it (basis pre-writes).
         */
        void beginLeftFiringSupportReleaseReturn(const char* reason);
        void clearLeftFiringSupportReleaseReturn(const char* reason);
        RE::NiTransform resolveLeftFiringSupportReleaseReturn(const RE::NiTransform& physicalHandWorld,
            const RE::NiTransform& positionOnlyWeaponWorld, float advanceSeconds);

        // Left-carry owner for weapon identity changes: rebinds the damped
        // follow frame to the new node and generation, or drops it when the
        // equipped owner changed.
        void rebindCarryFramesToWeapon(RE::NiNode* currentWeaponNode, std::uint64_t targetWeaponGenerationKey,
            std::uint64_t currentEquippedWeaponOwnershipKey);

        weapon_support_authority_policy::FiringGripPromotionResult tryPromoteSupportGripToFiringGrip(
            RE::NiNode* weaponNode, float dt, const char*& outReason);

        void releaseFiringHandWeaponNodeOwnership(RE::NiNode* weaponNode);

        /*
         * Canonical right-hand firing seat. It retains authored wrist/position
         * data and is mirrored only for left-hand presentation. Left weapon
         * aim comes from the separate weapon-in-wand orientation below; the
         * canonical wrist must never become weapon rotation authority again.
         */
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

        // Hand frame composed from the wand and the cached natural
        // bone-in-wand map (orientation only). Transient-free input for the
        // equip-takeover seat conjugation; the damped weapon-offset drivers
        // ride the draw/equip animation and must not feed it.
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

        /*
         * Reattach validates the hand first and only then commits; a takeover
         * by the non-firing hand flips the firing-hand role inside the commit
         * (setFiringHand), reusing the SAME captured weapon-relative grip
         * frames - the hands only choose who fires, the grip stays
         * weapon-relative.
         */
        bool tryReattachFiringGrip(bool handIsLeft, RE::NiNode* weaponNode,
            const WeaponInteractionContact& handWeaponContact, bool authoredProviderAuthorityActive,
            bool authoredAttachOnlyAuthorityActive);

        bool tryResolveAuthoredFiringHandCanonicalForProbe(bool handIsLeft, RE::NiTransform& outHandWeaponLocal,
            const char*& outSource) const;

        bool firingGripContactMatchesCapturedGrip(RE::NiNode* weaponNode,
            const WeaponInteractionContact& handWeaponContact, const RE::NiTransform& handTransform,
            bool handIsLeft) const;

        /*
         * Evaluates the firing-grip handoff/reattach zone for one free hand: its palm
         * pivot against the lateral cylinders that start at the captured grip
         * point. The lateral axis is the seated canonical right palm normal on
         * the current weapon; without that canonical hold the zone fails
         * closed. Records the overlay sample for that hand.
         */
        bool tryBuildFiringGripZoneInput(RE::NiNode* weaponNode, std::uint64_t weaponGenerationKey,
            std::uint64_t weaponOwnershipKey, float reachGameUnits,
            firing_grip_reattach_zone_policy::ZoneInput& outInput) const;
        bool tryEvaluateFiringGripZoneForHand(bool handIsLeft, const firing_grip_reattach_zone_policy::ZoneInput& input,
            firing_grip_reattach_zone_policy::ZoneResult& outZone);
        void updateFiringGripZoneIndicator(RE::NiNode* weaponNode, std::uint64_t weaponGenerationKey, bool handIsLeft,
            const firing_grip_reattach_zone_policy::ZoneResult& zone);

        /*
         * Firing-hand role transition. Clears role-tagged FRIK publications of
         * the old hand and resets firing-hand transient state; callers own the
         * grip-frame capture for the new hand.
         */
        void setFiringHand(bool isLeft, const char* reason);

        /*
         * While the LEFT hand occupies the firing grip, ROCK owns the equipped
         * weapon node end to end: FRIK's per-frame weapon glue is blocked
         * (blockPrimaryWeaponNodeOwnership) and FRIK is asked to parent the
         * node under LArm_Hand (setWeaponNodeParentHand, applied in its next
         * skeleton pass) so the scene graph keeps the weapon riding the firing
         * hand at every point in the frame (native fire/aim sampling included).
         * Right-firing states keep today's FRIK-native ownership exactly.
         * Idempotent; call after every state/role transition.
         */
        void syncFiringHandWeaponNodeOwnership(RE::NiNode* weaponNode);
        // The first weapon-node write of a frame engages the block at once, so
        // FRIK's re-glue and weapon pass are skipped from that write on.
        void noteFrikWeaponNodeWrite();
        // A one-hand recoil pose was written; recoil writes hold the block for a longer tail.
        void noteFrikRecoilWeaponNodeWrite();
        void engageFrikWeaponNodeWriteBlock();
        void releaseFrikWeaponNodeWriteBlock(const char* reason);
        void resetFrikWeaponOwnership();
        static RE::NiNode* resolveFirstPersonHandNode(bool isLeft);

        authored_support_grab_policy::Selection capturePartGrip(bool isLeft, RE::NiNode* weaponNode,
            const WeaponInteractionDecision& decision, const WeaponCollision& weaponCollision,
            const WeaponProviderPartAuthority& providerPartAuthority, bool firingGripProximityAuthorityEnabled,
            bool ambidextrousHandoffCaptureContext, RE::NiTransform* outCapturedHandWorld = nullptr);

        // Per-finger surface solve for a freshly seated support grip: selects
        // evidence triangles, solves the frozen-mesh finger pose, and
        // publishes the resulting pose and full-hand local transforms into
        // the grip.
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

        /*
         * recordRenderedWeaponWorld=false marks a basis pre-write: the
         * left-firing feed-forward pose published so in-frame math has a
         * real-space weapon frame. The state handler republishes the final
         * pose afterwards, so a pre-write never counts as the rendered
         * weapon that visual returns, the part-carry handoff, and the seat
         * overlay start from.
         */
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
        // Every clear goes through here so a dropped part-carry zero is logged with its site.
        void clearSupportInputBaseline(WeaponPartGrip& grip, const char* site);
        bool tryResolvePhysicalHandFrame(bool isLeft, RE::NiTransform& outHandWorld,
            RE::NiTransform& outDriverWorld) const;

        bool applyFiringHandLockedVisual(RE::NiNode* weaponNode, float dt, const RE::NiTransform* liveHandWorld);
        // The firing seat every firing-hand placement presents: the captured
        // seat, or its reverse one-handed melee grip (knife_reverse_grip).
        // Returns true when reversed.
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
        /*
         * Weapon pose handoff blend. Arm at the grip transition; the solve
         * that publishes next resolves its pose through the blend, which
         * captures the residual against the last rendered pose on that first
         * call and slerps it out over the shared equipped-weapon return
         * timing. A residual inside the exact-handoff tolerance never blends.
         */
        void armWeaponPoseHandoffBlend(const char* reason);
        [[nodiscard]] RE::NiTransform resolveWeaponPoseHandoffBlend(const RE::NiTransform& solvedWeaponWorld, float dt);
        void clearWeaponPoseHandoffBlend(const char* reason, bool logCancellation);
        /*
         * Firing-grip takeover blend (FiringHandoffBlendState). Arm after the
         * firing role switches and before transitionToPrimaryOnly drops the
         * support presentation it reads. A right receiving hand has no carry
         * presenter on the promotion frame, so it holds the start pose then;
         * native right carry is presented by ROCK until the blend completes.
         */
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
        // Every skeleton frame, before any scope write: see nativeRigRest
        // and frikWidgetProvider.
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

        /*
         * ---- Partitioned member state ----
         * Each implementation module (grip/*.cpp, scope/*.cpp,
         * telemetry/*.cpp) owns one state struct below; GripSession is the
         * only state every module shares. Genuinely cross-module values (the
         * solved-weapon product, the native weapon-node baseline, outbound
         * one-shot queues, the handling-settings snapshot) remain direct
         * members at the end.
         */

        static constexpr float TOUCH_TIMEOUT_SECONDS = 5.0f / 90.0f;
        static constexpr float ROTATION_BLEND_SPEED = 8.0f;

        /*
         * Core grip session: the manual-ownership state machine, the
         * firing-hand role, the identity of the weapon the session is bound
         * to, the support authority mode, and the monotonic capture
         * sequences.
         *
         * Legal combinations:
         * - Inactive: no grip authority anywhere; weaponNode and the identity
         *   keys are stale bookkeeping and must be revalidated before use.
         * - Touching: support hand hovers the weapon; no transform authority.
         * - Gripping: firing grip and a support part grip are both occupied;
         *   authorityMode selects the active two-hand solver flavor.
         * - PartCarry: the firing grip is vacant and the weapon is carried by
         *   one or two part grips; firingHandIsLeft still names the hand that
         *   would re-take the firing grip.
         * - PrimaryOnly: the firing grip alone is occupied. With the right
         *   role the weapon transform stays native (FRIK); with the left role
         *   ROCK owns the weapon node end to end (LeftFiringCarryState).
         */
        struct GripSession
        {
            TwoHandedState state{ TwoHandedState::Inactive };

            /*
             * Physical hand that owns the firing grip when occupied. Seeded
             * right (false) and reset to right whenever authority clears
             * (weapon change, holster, drop, teardown). Flipped only through
             * setFiringHand() from a hand-specific loose-weapon equip or the
             * two takeover paths (free-hand firing-grip squeeze in PartCarry,
             * support-grip promotion on firing-hand release); PhysicsInteraction
             * and InputRemap read isFiringHandLeft() each frame to route input
             * and ownership per role. Read only through the role predicates;
             * written only by setFiringHand() and reset().
             */
            bool firingHandIsLeft{ false };

            weapon_support_authority_policy::WeaponSupportAuthorityMode authorityMode{
                weapon_support_authority_policy::WeaponSupportAuthorityMode::FullTwoHandedSolver
            };

            // Weapon identity the session is bound to. The node is a
            // non-owning identity witness for the currently published grip
            // math; generation and ownership keys make later use fail closed
            // when the weapon or equip changes.
            RE::NiNode* weaponNode{ nullptr };
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t equippedWeaponOwnershipKey{ 0 };

            /*
             * Monotonic capture sequences so API consumers can detect a
             * re-grab of the same part without frame-edge callbacks. One
             * counter for part grips (stamped per capture) and one for fresh
             * firing-grip captures.
             */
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
            // Non-owning identity witness only; compared, never dereferenced.
            RE::NiNode* weaponNodeIdentity{ nullptr };
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t weaponOwnershipKey{ 0 };
            bool valid{ false };
        };

        // State owned by the FiringGrip module: the canonical right firing
        // seat and its mirrors, published finger poses, authored primary
        // presentation flags, natural hand-in-wand calibration, the captured
        // firing-grip frames, persistent-carry bookkeeping, and the
        // reattach-hover witness.
        struct FiringGripState
        {
            weapon_grip_transfer::HandGrip transferredPrimaryGrip{};
            // Canonical right-hand firing hold, keyed by node identity,
            // collision generation, and equipped ownership; see
            // rememberRightFiringHandCanonicalFrame().
            RE::NiTransform rightCanonicalHandWeaponLocal{};
            RE::NiPoint3 rightCanonicalGripWeaponLocal{};
            // Non-owning identity witness only; compared, never dereferenced.
            RE::NiNode* rightCanonicalWeaponNode{ nullptr };
            std::uint64_t rightCanonicalGenerationKey{ 0 };
            std::uint64_t rightCanonicalOwnershipKey{ 0 };
            // A collision rebuild may rebind the seat only for known,
            // unchanged instance content on the same node and ownership.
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
            // Position-only authored presentation: ROCK owns the right
            // firing-hand world (weapon-relative authored wrist) while the
            // weapon keeps its native rotation. Cleared whenever the authored
            // runtime skips a frame.
            bool authoredHandWorldActive{ false };
            bool authoredHandWorldRefreshed{ false };
            // Left position-only carry owns the authored firing wrist
            // separately from the mirrored native weapon orientation.
            bool leftHandWorldActive{ false };
            bool leftHandHoldingObjectForPose{ false };
            bool rightHandHoldingObjectForPose{ false };

            /*
             * Natural hand relations in the raw wand, used for opposite-hand
             * grip mirroring. Refresh from the isolated physical hand while
             * no visual authority is active. World-space weapon targets read
             * the shared hand service directly, never a cached native offset.
             */
            RE::NiTransform rightNaturalBoneInWand{};
            RE::NiTransform leftNaturalBoneInWand{};
            bool hasRightNaturalBoneInWand{ false };
            bool hasLeftNaturalBoneInWand{ false };

            // Captured firing-grip frames on the current weapon.
            RE::NiPoint3 primaryGripLocal{};
            RE::NiTransform primaryHandWeaponLocal{};
            bool hasPrimaryHandWeaponLocal{ false };
            float primaryGripConfidence{ 0.0f };

            equipped_weapon_manual_ownership_policy::GripReleaseDebounceState primaryReleaseDebounce{};
            equipped_weapon_manual_ownership_policy::PrimaryReleaseIntentState primaryReleaseIntent{};
            bool persistentCarryActive{ false };
            bool persistentCarryDetachArmed{ false };
            bool persistentCarryInputAcquisitionPending{ false };

            // Per-frame hover state; only ever true in PartCarry (see getter).
            bool reattachHoverInsideZone{ false };
            bool reattachHoverHandIsLeft{ false };
            // Per-frame indicator and overlay records; rebuilt every update().
            FiringGripReattachIndicatorFrame reattachIndicatorFrame{};
            FiringGripReattachZoneDebugSnapshot reattachDebugSnapshot{};
        };

        // Activation and qualification belong to physical hands, independently
        // of which hand currently occupies the firing grip or carries the gun.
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

        // Per-hand grips and acquisition state share one identity-bound pose pair.
        struct SupportGripState
        {
            std::array<WeaponPartGrip, 2> partGrips{};
            AuthoredSupportGripCandidate authoredCandidate{};
            std::array<AuthoredSupportHandState, 2> authoredHands{};

            DynamicSupportAcquisitionState dynamicAcquisition{};

            // Separation between primary and support grips captured when the
            // two-hand solve locks.
            float lockedGripSeparationWorld{ 0.0f };

            float rotationBlend{ 0.0f };

            /*
             * Whole frames spent in Gripping since the support grab was
             * captured. Gates promotion/detach on a confirmed firing-grip
             * release: a release that confirms while this is still fresh is
             * the same gesture (or a grab-synchronized grip flicker) and is
             * deferred.
             */
        };

        // State owned by the PartCarry module: which grip anchors the
        // detached carry and the captured carry contracts.
        struct PartCarryState
        {
            /*
             * Which active part grip anchors the part-carry solve. The older
             * grip carries the weapon (translation pivot); the newer grip
             * aims it.
             */
            bool pivotIsLeft{ true };

            // Captured when PartCarry begins so a later provider/config
            // snapshot cannot silently change which detach contract owns the
            // live carry.
            immersive_weapon_policy::DetachAuthority detachAuthority{ immersive_weapon_policy::DetachAuthority::None };

            float gripSeparationWorld{ 0.0f };

            // Diagnostic: the solve path last used, logged when it changes
            // (a calibrated carry falling to an uncalibrated path is the reset).
            const char* lastSolveSource{ nullptr };
            bool lastSolvePivotIsLeft{ false };
            // Diagnostic: the pivot driver in its controller wand at
            // calibration and last frame, to see the driver move off the controller.
            RE::NiTransform driverInWandAtCalibration{};
            RE::NiTransform lastDriverInWand{};
            bool driverInWandValid{ false };
        };

        /*
         * FRIK API v2.3 weapon-node ownership. While ROCK writes the primary
         * weapon node (two-hand authority, part carry, left carry, return
         * blends, the authored primary alignment, the one-hand recoil) FRIK's
         * own weapon pass, which runs after ROCK's AfterArmSolve callback,
         * must write nothing to it; blockPrimaryWeaponNodeOwnership is a pure
         * write block since v2.3. The left-carry parent request is separate
         * (LeftFiringCarryState).
         */
        struct FrikWeaponNodeOwnershipState
        {
            bool writeBlockEngaged{ false };
            // applyWeaponVisualAuthority wrote the node this frame.
            bool writtenThisFrame{ false };
            // Frames since the last write. The block is a state, not a
            // per-frame flag: every engage edge runs FRIK's reposition reset
            // and every release edge lets FRIK re-apply its offset local, so
            // it is held for a window after the last write.
            std::uint32_t framesSinceWrite{ 0xFFFFFFFFu };
            // The one-hand recoil pose was written this frame, and seconds since its last write.
            bool recoilWrittenThisFrame{ false };
            float secondsSinceRecoilWrite{ weapon_node_write_block_policy::kNeverWrittenSeconds };
            // Why the block was held at the end of the last ROCK frame; a tail
            // is logged once per episode when it holds without a predicate.
            weapon_node_write_block_policy::HoldReason lastHoldReason{
                weapon_node_write_block_policy::HoldReason::None
            };
            // The equipped weapon the write tails belong to; a change ends them.
            std::uint64_t ownershipKey{ 0 };
            // The two-handed grip as last reported to FRIK (setOffHandGripping).
            bool gripReported{ false };
            bool gripReportedSupportIsLeft{ false };
            std::uint64_t gripReportedWeaponKey{ 0 };
        };

        // State owned by the LeftFiringCarry module: FRIK weapon-node
        // ownership blocking and the LArm_Hand parent request.
        struct LeftFiringCarryState
        {
            // FRIK weapon-node write block + parent-hand request bookkeeping
            // for left-firing carry; see syncFiringHandWeaponNodeOwnership().
            // FRIK applies the parent request in its next skeleton pass.
            bool weaponNodeOwnershipBlockEngaged{ false };
            bool weaponNodeReparented{ false };
            // The check that last refused the carry frames (a string literal), for the clear warning.
            const char* framesFailure{ "none" };

            // Support-release weapon return: the last rendered two-hand pose
            // in the physical firing-hand frame, eased into the wand-aimed
            // pose over the shared equipped-weapon return timing.
            hand_visual_lerp_math::VisualReturnTransition<RE::NiTransform> supportReleaseReturn{};
        };

        // The recoil controller shares TwoHandedGrip's skeleton lifetime. It
        // retains values/identity witnesses only, never transient engine nodes.
        struct WeaponRecoilState
        {
            RE::NiTransform worldDelta{};
            RE::NiTransform carrierLocalDelta{};
            bool carrierLocalDeltaValid = false;
            weapon_recoil_policy::SampleTicket ticket{};
            // Current equipped identity also covers native carry without a
            // manual grip session. The callback sees the previous frame's
            // identity; consumption compares against the current frame.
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
            // Only actual FRIK hand kicks inhibit raw-hand calibration; owned
            // carry incorporates its sample into the published seat instead.
            std::uint64_t nativeKickSequence{ 0 };
        };

        // State owned by the HandVisualTransitions module: hand and weapon
        // visual return transitions, published-world witnesses, and the
        // collision-presentation frame tags.
        struct HandVisualTransitionState
        {
            std::array<ReturningHandVisualState, 2> returningHands{};
            std::array<RE::NiTransform, 2> lastPublishedHandWorld{};
            std::array<bool, 2> hasLastPublishedHandWorld{};
            // Per physical hand (left index 0, right index 1). A collision
            // target survives only through the render interval that follows
            // post-solve.
            std::array<bool, 2> weaponCollisionHandAuthorityLive{};
            bool weaponFilteringHandAuthorityLive = false;
            // Captured before those tags are cleared. Because ROCK runs after
            // FRIK, this identifies current root/weapon poses that already
            // include the previous render interval's collision presentation.
            std::array<bool, 2> weaponCollisionHandPresentationFromPreviousFrame{};
            ReturningWeaponVisualState returningWeapon{};
            WeaponPoseHandoffBlendState weaponHandoff{};
            FiringHandoffBlendState firingHandoff{};
            RE::NiTransform lastRenderedWeaponWorld{};
            // Frame of that record: FRIK-native carry leaves it unrefreshed.
            std::uint64_t lastRenderedWeaponFrame{ 0 };
            bool hasLastRenderedWeaponWorld{ false };
            LockedHandVisualLerpState primaryHandLerp{};
            void* weaponIntentObserverContext{ nullptr };
            WeaponVisualIntentObserver weaponIntentObserver{ nullptr };
        };

        // State owned by the scope modules (NativeScopePresentation and
        // ScopeSafeHandFrames): scope-safe hand frames, ScopeMenu edges, the
        // native scope request witness, transition traces, deferred hand
        // authority clears, the resolved sight anchor, and the camera/overlay
        // calibration.
        struct ScopePresentationState
        {
            std::array<ScopeSafeHandFrameState, 2> safeHandFrames{};
            // Frame-scoped hFRIK/controller drivers captured by
            // PhysicsInteraction before ROCK publishes any hand visuals.
            std::array<EquippedWeaponScopeHandDriverFrame, 2> currentHandDriverFrames{};
            bool menuOpenThisFrame{ false };
            // True only for the first visible frame after ScopeMenu. Role
            // clears on this edge use the same deferred transaction as
            // hidden-frame clears so a same-frame handoff can publish its
            // replacement first.
            bool menuClosedThisFrame{ false };
            // Presentation inputs.
            bool nativeRequestStateValid{ false };
            bool nativeRequestActive{ false };
            bool manualActivationRequested{ false };
            // Latched across a manual grip session after its first scoped
            // frame so ScopeMenu presentation edges cannot reselect the
            // weapon-solver basis.
            bool driverFrameAuthorityActive{ false };
            // Per physical hand (left index 0, right index 1). Clears
            // requested while hFRIK's root is collapsed remain role-specific
            // so scope exit never tears down authority that the current
            // weapon state still owns.
            std::array<scope_safe_hand_frame_math::HandAuthorityRoleMask, 2> deferredHandAuthorityClears{};
            std::array<scope_safe_hand_frame_math::HandAuthorityRoleMask, 2> handAuthorityPublishedThisFrame{};

            // Generation-bound resolved anchor. Generated sight evidence
            // remains preferred; malformed/missing optics use the current
            // firing-grip origin plus the configured Weapon-local offset. The
            // pointer is an identity witness only and is never dereferenced
            // from this cache.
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

            /*
             * The scope rig's native rest on the wand chain: ScopeParent's
             * local under primaryUIAttachNode and the camera's local scale
             * under primaryWeaponOffsetNOde. Observed once per rig, before
             * ROCK writes either node, so the overlay calibrates against the
             * live wand chain wherever FRIK hangs the rig (a left-held weapon
             * carries it), without needing an earlier right-hand scope.
             */
            struct
            {
                const RE::NiNode* scopeParentIdentity{ nullptr };
                const RE::NiNode* scopeCameraIdentity{ nullptr };
                RE::NiTransform scopeParentLocal{};
                float cameraScale{ 1.0f };
                bool valid{ false };
            } nativeRigRest{};
            /*
             * ROCK's registration as a FRIK scope provider declaring
             * PlacesScopeWidget (FRIK API v2.4), held while immersive scopes
             * place the widget. FRIK then hangs ScopeParent under the holding
             * hand's wand during a left-hand carry: under the first-person
             * skeleton the widget is not drawn and the scope view is black.
             */
            enum class FrikWidgetProvider : std::uint8_t
            {
                Unregistered,
                Registered,
                Unavailable
            };
            FrikWidgetProvider frikWidgetProvider{ FrikWidgetProvider::Unregistered };
            // Equipment index 1's held scope owns the camera and overlay;
            // index 0's presentation stands down meanwhile.
            NativeScopeRigidFrameState secondaryCamera{};
            bool secondaryOwnsPresentation{ false };
        };

        // Value-only equipped identity, independent of the grab-session state.
        std::uint64_t _confirmedEquippedOwnershipKey{ 0 };
        std::uint64_t _confirmedEquippedGripGenerationKey{ 0 };
        bool _equippedGripAcquisitionPending{ false }; // Frame input from the transfer coordinator.
        GripSession _session{};
        FiringGripState _firing{};
        SupportGripState _support{};
        PartCarryState _partCarry{};
        LeftFiringCarryState _leftCarry{};
        FrikWeaponNodeOwnershipState _frikWeaponNode{};
        WeaponRecoilState _recoil{};
        // Non-owning sibling service. PhysicsInteraction declares the surface
        // runtime first, so our recoil registration ends before it is destroyed.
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
            // The consumer's pending draw, and where it last showed the
            // weapon: an offset from the hand's firing aim (scale 1).
            std::uint64_t owner{ 0 };
            std::uint64_t commandId{ 0 };
            std::uint64_t reportedFrame{ 0 };
            RE::NiTransform reportedInAim{};
            bool reported{ false };
            // Latched when the blend starts: it starts from the report.
            bool fromReport{ false };
        };

        DrawPresentationBlend _drawPresentation{};
        ScopePresentationState _scope{};
        // Numbers the one-line grip failure warnings within a session.
        std::uint64_t _gripFailureIncidentSequence{ 0 };

        // ---- Shared cross-module members ----

        // Reused one-shot solve storage. It owns no engine pointers and keeps
        // bounded vector/BVH capacity across re-grabs without polluting the
        // per-frame WeaponPartGrip state.
        std::unique_ptr<FingerPoseSolveScratch> _fingerPoseSolveScratch;

        /*
         * Elapsed time the support hand has been off the weapon while in the
         * Touching state. An elapsed contract (the historical 5-frame window
         * at the 90 Hz tuning baseline), rate-independent in seconds.
         */
        float _touchAbsentSeconds{ 0.0f };

        // Rate limiter shared by the support/part-carry diagnostics.
        int _gripLogCounter{ 0 };

        // Solved-weapon product of the active carry program, consumed by
        // every module and the debug snapshots.
        RE::NiTransform _lastSolvedWeaponTransform{};
        bool _hasSolvedWeaponTransform{ false };

        // Native local transform of the weapon node captured before ROCK's
        // first write, restored when manual ownership ends.
        RE::NiTransform _weaponNodeLocalBaseline{};
        bool _hasWeaponNodeLocalBaseline{ false };

        // Outbound one-shot queues consumed by PhysicsInteraction each frame.
        EquippedWeaponManualDropRequest _equippedWeaponDropRequest{};
        TwoHandedGripHapticEvents _hapticEvents{};

        // Refused last-carrier releases: rebuilt every update() and returned
        // in the update result. The logged flags (index 0 right, 1 left)
        // mark one open-hand episode and clear when that hand's logical grip
        // closes again.
        EquippedWeaponGripReleaseRetention _gripReleaseRetained{};
        std::array<bool, 2> _gripReleaseRetainedLogged{};

        // Per-update snapshot of the configured handling settings.
        EquippedWeaponHandlingSettings _handlingSettings{};
    };

}
