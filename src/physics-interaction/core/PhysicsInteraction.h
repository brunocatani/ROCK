// PhysicsInteraction: ROCK's runtime for one FRIK skeleton. ROCKMain creates it
// once FRIK reports the skeleton ready and destroys it when the skeleton or the
// session goes away. It owns both Hands, every generated collision body (hand,
// body bone, weapon), grabbing, equipped-weapon handling and the data published
// to provider API consumers.
//
// The implementation is split by topic across core/interaction/:
//
//   PhysicsInteractionLifecycle  construction, init/shutdown, world and generation
//                                tracking, hand and body collider creation
//   PhysicsInteractionUpdate     update(): the per-frame pipeline, final pose
//                                publication and physics-step callbacks
//   FrameContext                 buildFrameContext: one snapshot of both hands
//   ContactEvents                Havok contact signal subscription and routing
//   GrabInput                    grab buttons, selection, touch grab, grab commit
//   GrabEventsAndHaptics         grab events and controller haptics
//   HeldPlacement                provider-driven placement of held objects
//   ForceGrabAndGrenades         deferred force grabs, grenade quick draw and fuses
//   ObjectClaims                 which objects ROCK or a provider client holds
//   ObjectRestFrame              provider object-rest watches
//   EjectionContactsFrame        provider shell-ejection contact requests
//   EquippedWeaponFrame          the equipped weapon each frame: grips, firing hand,
//                                shoulder stash, handling settings
//   EquippedWeaponDrop           dropping, storing and promoting equipped weapons
//   InventoryWeaponEquip         provider inventory equip requests
//   LooseWeaponCollisionFrame    release of a loose weapon's collision
//   HandCollisionSuppression     when hand colliders and native player collision
//                                are switched off, and contact evidence ownership
//   NativeGrenadeCollision       collision protection for native grenade throws
//   AmmoCounterFrame             ammo counters on the firing hands
//   TransitionSeamTrace          equip/drop seam diagnostic
//   EquippedWeaponWorldBounds    world bounds of the presented equipped weapons
//   WeaponVisibilityTrace        why an equipped weapon would not render
//   ProviderCommands             provider interaction commands and part drives
//   ProviderQueries              provider snapshot and query answers
//   ProviderEventDispatch        grab events delivered to provider clients
//   ProviderWeaponSources        provider weapon source node catalog
//   DebugOverlayPublish          debug collider overlay publication
//   DevBenchState                hands and weapons for the devbench tool's state
//                                and hand actions
//
// Shared helpers for those files are in PhysicsInteractionInternal.h.
#pragma once
#include <nlohmann/json_fwd.hpp>

#include "api/EjectionContactRequests.h"
#include "api/HandInteractionPublication.h"
#include "api/ObjectRestRequests.h"
#include "api/WeaponPartRequests.h"

#include "physics-interaction/grenade/LooseMolotovVisual.h"

#include "physics-interaction/collision/CollisionSuppressionRegistry.h"
#include "rock_support/TestbenchTelemetry.h"

#include <ROCK/Hands.h>
#include <array>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>

#include <ROCK/Animation.h>
#include <ROCK/Grab.h>
#include <ROCK/Input.h>
#include <ROCK/Touch.h>
#include <ROCK/Weapon.h>
#include <ROCK/WeaponParts.h>
#include "api/ProviderPublication.h"
#include "api/WeaponSourceCatalogRuntime.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/body/BodyBoneColliderSet.h"
#include "physics-interaction/body/BodyContactRuntime.h"
#include "physics-interaction/consume/MouthConsumeDetector.h"
#include "physics-interaction/contact/ContactClock.h"
#include "physics-interaction/contact/GeneratedBodyContactRegistry.h"
#include "physics-interaction/core/ForceGrabPolicy.h"
#include "physics-interaction/core/PendingForceGrabCommit.h"
#include "physics-interaction/core/PhysicsFrameContext.h"
#include "physics-interaction/core/PhysicsLifecycleState.h"
#include "physics-interaction/feedback/FeedbackHaptics.h"
#include "physics-interaction/grab/GrabEvent.h"
#include "physics-interaction/grab/HeldPlacementPolicy.h"
#include "physics-interaction/grab/SavedGrabOffsetStore.h"
#include "physics-interaction/grab/TouchGrabRuntime.h"
#include "physics-interaction/grenade/LooseGrenadeRuntime.h"
#include "physics-interaction/hand/DynamicHandCollision.h"
#include "physics-interaction/hand/Hand.h"
#include "physics-interaction/hand/HandLifecycle.h"
#include "physics-interaction/hand/HandSkeleton.h"
#include "physics-interaction/hand/SkeletonBoneNameIndex.h"
#include "physics-interaction/input/GrabInputIntentPolicy.h"
#include "physics-interaction/input/TransferredWeaponGrabPolicy.h"
#include "physics-interaction/core/PhysicsStepDriveCoordinator.h"
#include "physics-interaction/core/NativePlayerCollisionFilter.h"
#include "physics-interaction/object/CountBasedAmmoRootSync.h"
#include "physics-interaction/stash/ShoulderStashDetector.h"
#include "physics-interaction/stash/ShoulderStashPolicy.h"
#include "physics-interaction/visual/AmmoCounterPose.h"
#include "physics-interaction/weapon/authored/AuthoredPrimaryFiringGrip.h"
#include "physics-interaction/weapon/collision/DynamicWeaponCollision.h"
#include "physics-interaction/weapon/collision/LooseWeaponCollision.h"
#include "physics-interaction/weapon/equip/LodgedWeapons.h"
#include "physics-interaction/weapon/collision/WeaponCollision.h"
#include "physics-interaction/weapon/equip/BareFistGuardPolicy.h"
#include "physics-interaction/weapon/equip/EquippedWeaponDropMomentum.h"
#include "physics-interaction/weapon/equip/EquippedWeaponDropPolicy.h"
#include "physics-interaction/weapon/equip/EquippedWeaponDropVisual.h"
#include "physics-interaction/weapon/equip/EquippedWeaponRoster.h"
#include "physics-interaction/weapon/equip/EquippedWeaponShoulderCoordinator.h"
#include "physics-interaction/weapon/equip/EquippedWeaponToggleGrabPolicy.h"
#include "physics-interaction/weapon/equip/EquippedWeaponTransitionCoordinator.h"
#include "physics-interaction/weapon/equip/InventoryWeaponEquipRuntime.h"
#include "physics-interaction/weapon/grip/TwoHandedGrip.h"
#include "physics-interaction/weapon/parts/WeaponPartDrivePose.h"

namespace RE
{
    class bhkWorld;
    class hknpWorld;
    class NiAVObject;
    class NiCollisionObject;
    class TESAmmo;
    class TESObjectREFR;
}

namespace rock::devbench
{
    struct RockState;
}

namespace rock::provider_state_policy
{
    struct WeaponHandling;
}

namespace rock
{
    namespace physics_interaction_internal
    {
        struct GrabButtonState;
    }

    enum class PhysicsObjectClaimOwner : std::uint8_t
    {
        External = 0,
        RightHand = 1,
        LeftHand = 2,
    };

    class PhysicsInteraction
    {
    public:
        static inline std::atomic<PhysicsInteraction*> s_instance{ nullptr };

        static inline std::atomic<bool> s_hooksEnabled{ false };

        static inline std::atomic<bool> s_rightHandDisabled{ false };
        static inline std::atomic<bool> s_leftHandDisabled{ false };

        PhysicsInteraction(std::uint32_t skeletonGeneration = 1, std::uint32_t providerGeneration = 1);
        ~PhysicsInteraction();

        void init();

        void synchronizeNativeScopePresentationAfterFrikUpdate();

        /*
         * FRIK writes its stored weapon offset after ROCK's AfterArmSolve
         * work. The latch (AfterWeaponPosition) keeps the local FRIK wrote;
         * present applies it to the Weapon node for ROCK's frame, and restore
         * hands FRIK back the re-glue local when that frame ends.
         */
        // End of ROCK's tick: settle FRIK's weapon-node write block before FRIK's weapon pass.
        void finalizeFrikWeaponOwnershipForFrame();
        // AfterWeaponPosition: report the two-handed grip to FRIK after its own grip invalidation.
        void syncFrikOffHandGripReport();
        /*
         * AfterWeaponPosition, before the offset latch: FRIK's weapon pass
         * writes the whole Weapon local, so the presentation scale baseline
         * (animation graph scale or unit default) is re-applied after it,
         * where the render and the next frame's latch both see it.
         */
        void normalizeWeaponPresentationScaleAfterFrikWeaponPass();
        void applyWeaponPresentationScale(bool userOffsetOnly);
        void synchronizeEquipVisualBridgeAfterFrikWeaponPass();
        void finalizeEquipVisualBridgePresentation();
        // AfterWorldFinal, after the last weapon placement (EquippedWeaponWorldBounds.cpp).
        void refreshEquippedWeaponWorldBounds() noexcept;
        // Equip/drop seamlessness diagnostic (TransitionSeamTrace.cpp): a
        // transition arms it; AfterWorldFinal samples the rendered frame.
        void armTransitionSeamTrace(const char* event) noexcept;
        void sampleTransitionSeam() noexcept;
        // Developer weapon visibility trace (WeaponVisibilityTrace.cpp), sampled
        // at AfterWorldFinal on the presented frame.
        void sampleWeaponVisibility() noexcept;

        [[nodiscard]] bool tryGetManualScopePresentationTarget(std::uint64_t& outWeaponGenerationKey,
            std::uint32_t& outNativeOverlayIndex, bool& outDirectTransitionRequired,
            const void* expectedWeapon = nullptr, const void* expectedInstance = nullptr) const;
        // Equipment index 1's scope: its generated sight, overlay and ZOOM.
        [[nodiscard]] bool tryGetSecondaryScopeTarget(std::uint64_t& outWeaponGenerationKey,
            std::uint32_t& outNativeOverlayIndex, float& outMagnification,
            RE::NiPoint3* outAnchorModelLocal = nullptr) const;
        // Index 0 or 1 offers a scope; native admission and the button decision
        // follow it so a scope never opens for a weapon without one.
        [[nodiscard]] bool isScopeEligible(std::int32_t slot) const;
        // AfterWorldFinal, after the second model's final placement: the scope
        // camera and overlay follow index 1 while its scope is held.
        void synchronizeSecondaryScopePresentation();

        void update();

        // Publishes grip indicators after every animation phase has
        // committed, immediately before the frame's later VR render submit.
        void publishGripZoneIndicatorRenderFrame(std::uint64_t gameFrameIndex);
        // AfterWorldFinal: ROCK's ammo counters on the firing hands.
        void publishAmmoCounters();

        // Observes and repairs native equipped-weapon presentation before any
        // weapon-relative ROCK authority reads the first-person graph.
        void updateEquippedWeaponTransition();
        // Value-only continuity belongs to this game session, independently
        // of the scene nodes and Havok bodies retired by shutdown().
        [[nodiscard]] EquippedWeaponTransitionCoordinator::PendingGrip equippedWeaponContinuity() const;
        void restoreEquippedWeaponContinuity(const EquippedWeaponTransitionCoordinator::PendingGrip& grip);
        void captureEquippedWeaponContinuity();
        // Apply a Pip-Boy support attach/detach: in menus to the menu carry; for
        // a weapon equipped in that menu, to its carry once it starts.
        void applyPipboySupportRequest();
        // FRIK weapon/final passes: in menus the first weapon stays at its
        // grip on the rendered hand with that grip's fingers; outside menus
        // this releases the finger pose.
        void holdEquippedWeaponInMenu();
        // The frame FRIK's weapon adjustment opens: the first weapon is hidden
        // from FRIK's weapon pass (begin: end of AfterArmSolve; end:
        // AfterWeaponPosition and FrameEnd), so FRIK sees it drawn afresh on a
        // node it owns and loads the weapon's offset again.
        void beginFrikWeaponAdjustmentHandoff();
        void endFrikWeaponAdjustmentHandoff();
        // Called before a final hand release, while the exact world reference
        // and native body set still exist. A failed restore retains the grab.
        bool prepareLooseWeaponRelease(RE::TESObjectREFR* reference, RE::hknpWorld* world, bool physicalDrop);

        api::Status watchObjectRest(api::OwnerToken owner, const api::collision::ObjectRestRequest& request,
            api::collision::ObjectRestState& state)
        {
            return _objectRestRequests.watch(owner, request, state);
        }

        api::Status requestEjectionContacts(api::OwnerToken owner,
            const api::collision::EjectionClearanceRequest& request)
        {
            return _ejectionContacts.request(owner, request);
        }

        void cancelEjectionContacts(api::OwnerToken owner, std::uint32_t reference)
        {
            _ejectionContacts.cancel(owner, reference);
        }

        void cancelObjectRest(api::OwnerToken owner, std::uint32_t reference)
        {
            _objectRestRequests.cancel(owner, reference);
        }

        // Runs before the normal ROCK interaction frame so weapon-relative
        // consumers see one authored primary-grip frame. Runtime eligibility
        // failures clear the tagged hand authority deterministically.
        void updateAuthoredPrimaryFiringGrip();

        void shutdown(api::core::LifecycleReason reason = api::core::LifecycleReason::Shutdown,
            bool clearProviderLoss = true);

        bool isInitialized() const { return _lifecycle.initialized; }

        void queryPlacementClickState(api::input::PlacementClickState& out) const;
        api::Status queryHeldPlacementState(api::grab::HeldPlacementState& out) const;
        api::Status submitHeldPlacementIntent(api::OwnerToken owner, const api::grab::HeldPlacementIntent& intent);
        void clearHeldPlacementIntent(api::OwnerToken owner);
        api::Status setHeldObjectTarget(api::OwnerToken, const api::grab::HeldObjectTarget&);
        api::Status clearHeldObjectTarget(api::OwnerToken, api::Hand);
        api::Status getHeldObjectPose(api::OwnerToken, api::Hand, api::grab::HeldObjectPose&) const;
        api::Status getHeldBodyTouch(api::OwnerToken, api::Hand, api::grab::HeldBodyTouch&) const;
        api::Status driveReleasedObject(const api::grab::ReleasedObjectDrive&, api::grab::ReleasedObjectProgress&);

        bool isProviderReady() const
        {
            return _lifecycle.initialized.load(std::memory_order_acquire) &&
                ::rock::provider::hasLifecycleFlag(_lifecycle.flagsAtomic.load(std::memory_order_acquire),
                    api::core::LifecycleFlag::ProviderReady);
        }

        void requestWeaponCollisionRebuildAfterWorkbenchExit(const char* sourceMenuName);

        void requestWeaponCollisionRefresh() { _weaponCollision.requestExternalVisualRebuild(); }

        void noteSkeletonLifecycle(std::uint32_t skeletonGeneration, api::core::LifecycleReason reason);
        void noteProviderLifecycle(std::uint32_t providerGeneration, api::core::LifecycleReason reason);

        bool physicsModOwnsObject(RE::TESObjectREFR* ref) const;
        bool physicsModOwnsObject(RE::TESObjectREFR* ref, PhysicsObjectClaimOwner owner) const;
        void claimObject(RE::TESObjectREFR* ref, PhysicsObjectClaimOwner owner = PhysicsObjectClaimOwner::External);
        void releaseObject(RE::TESObjectREFR* ref, PhysicsObjectClaimOwner owner = PhysicsObjectClaimOwner::External);
        void releaseAllObjects();

        // Native input dispatch runs on the game thread. Complete collision
        // protection before the native handler can create its grenade/preview.
        bool protectNativeGrenadeThrow();

        bool storageHandoffPending(std::uint32_t reference) const;
        RE::NiAVObject* storageEquippedVisual(bool left, std::uint32_t expectedBase) const;
        api::Status extractEquippedForStorage(bool left, std::uint32_t weapon, std::uint32_t& reference);

        Hand& getRightHand() { return _rightHand; }

        Hand& getLeftHand() { return _leftHand; }

        const Hand& getRightHand() const { return _rightHand; }

        const Hand& getLeftHand() const { return _leftHand; }

        bool tryGetRootFlattenedHandTransform(bool isLeft, RE::NiTransform& outTransform) const;
        void refreshProviderWeaponSources();
        api::Status collectProviderWeaponCollisionBodies(std::uint64_t generation,
            std::span<const std::uint64_t> sources, std::span<std::uint32_t> bodies, std::uint32_t& count) const;
        api::Status queryProviderWeaponSourcePath(std::uint64_t generation, std::uint64_t key, std::uint64_t& parentKey,
            std::uint32_t& childIndex) const;
        api::Status queryProviderWeaponSourcePose(std::uint64_t generation, std::uint64_t key,
            provider::WeaponSourcePose&) const;
        std::uintptr_t resolveProviderWeaponSource(std::uint64_t generation, std::uint64_t key) const;
        std::uint64_t providerWeaponSourceKey(std::uint64_t generation, std::uintptr_t node) const;
        std::uint64_t providerWeaponSourceKeyForBody(std::uint64_t generation, std::uint32_t body) const;
        api::Status copyProviderWeaponSources(std::uint64_t generation, std::uint32_t offset,
            provider::WeaponSourceRecord*, std::uint32_t capacity, std::uint32_t& copied, std::uint32_t& total) const;
        std::uintptr_t resolveProviderWeaponSourceName(std::uint64_t generation, const char* name) const;
        void fillProviderFrameSnapshot(::rock::provider::Publication& outSnapshot) const;
        bool isProviderWeaponBodyCurrent(std::uint64_t weaponGenerationKey, std::uint32_t bodyId) const;
        bool queryProviderWeaponContactAtPoint(const api::weaponparts::ContactQuery& query,
            api::weaponparts::ContactResult& outResult) const;
        std::uint32_t copyProviderWeaponEvidenceDetails(api::weaponparts::EvidenceDetail* outDetails,
            std::uint32_t maxDetails, std::uint32_t weaponSlot) const;
        // Slot 1's sources and bone drives, for its current generation.
        api::Status copyProviderSecondaryWeaponSources(std::uint64_t generation, api::weaponparts::Source* outSources,
            std::uint32_t capacity, std::uint32_t& outCount) const;
        api::Status queryProviderSecondaryWeaponSourcePose(std::uint64_t generation, std::uint64_t key,
            provider::WeaponSourcePose& outPose) const;
        api::Status setProviderSecondaryWeaponDrives(std::uint64_t ownerToken,
            const api::weaponparts::DriveTarget* targets, std::uint32_t count) const;
        void clearProviderSecondaryWeaponDrives(std::uint64_t ownerToken) const;
        std::uint32_t copyProviderWeaponEvidencePoints(std::uint32_t bodyId, api::Point3* outPoints,
            std::uint32_t maxPoints) const;
        // Slot 0 reads the primary weapon's collision, slot 1 the second's.
        std::uint32_t getProviderWeaponEmitterCount(std::uint32_t weaponSlot) const;
        std::uint32_t copyProviderWeaponEmitters(std::uint32_t weaponSlot, api::weapon::Emitter* outEmitters,
            std::uint32_t maxEmitters) const;
        bool queryProviderWorldRaycast(const api::collision::WorldRaycastRequest& request,
            api::collision::WorldRaycastResult& outResult) const;
        bool queryProviderSurfaceRaycast(const api::collision::WorldRaycastRequest& request, const RE::NiPoint3& start,
            const RE::NiPoint3& direction, api::collision::WorldRaycastResult& outResult) const;
        bool queryProviderSurfaceTriangles(const api::collision::SurfaceTrianglesRequest& request,
            api::collision::SurfaceTriangle* outTriangles, std::uint32_t capacity,
            api::collision::SurfaceTrianglesResult& outResult) const;
        void releaseProviderPowerArmorGrabs(std::uint64_t ownerToken);
        bool getProviderHandTargetDetails(const provider::HandInteractionPublication& handState,
            api::grab::HandTargetDetails& outDetails) const;
        std::uint32_t copyProviderBodyContacts(api::collision::BodyContact* outContacts,
            std::uint32_t maxContacts) const;
        bool queryProviderWeaponClassification(api::weapon::Classification& outResult, std::uint32_t weaponSlot) const;
        bool queryProviderWeaponGrip(api::weapon::Grip& outState) const;
        // Slot 1: the presented second weapon and its own projectile node.
        // Frame thread, after that weapon's placement.
        bool queryProviderSlotOneWeaponGrip(api::weapon::Grip& outState) const;
        bool queryProviderWeaponHandling(::rock::provider_state_policy::WeaponHandling& outState) const;
        void fillProviderWeaponPartGripStates(std::array<api::weaponparts::GripState, 2>& outStates) const;
        void fillProviderHandInteractionStates(std::array<provider::HandInteractionPublication, 2>& outStates) const;
        bool queryProviderWeaponState(api::weapon::WeaponState& outState) const;
        std::uint64_t queryProviderWeaponInteractionKey(std::uint32_t weaponSlot) const;
        void queryProviderSlotOneWeaponState(api::weapon::WeaponState& outState) const;
        static void fillProviderWeaponAmmo(api::weapon::WeaponState& state);
        api::Status captureProviderInventoryWeapon(std::uint32_t form, std::uint32_t stack,
            api::weapon::InventoryWeapon& output) const;
        // presentedAtFiringAim: Weapon requestInventoryDraw.
        api::Status requestProviderInventoryEquip(api::OwnerToken owner, const api::weapon::EquipRequest& request,
            std::uint64_t& command, bool presentedAtFiringAim = false);
        // Weapon setInventoryDrawPose: where the consumer shows the weapon of
        // its pending draw this frame.
        api::Status setProviderInventoryDrawPose(api::OwnerToken owner, std::uint64_t command,
            const api::Transform& weaponWorld);
        api::Status getProviderInventoryEquipResult(api::OwnerToken owner, std::uint64_t command,
            api::weapon::EquipResult& output) const;
        api::Status cancelProviderInventoryEquip(api::OwnerToken owner, std::uint64_t command);
        api::Status unequipProviderWeapon(std::uint32_t weaponSlot, std::uint32_t expectedFormId);
        api::Status setProviderWarmInventoryWeapons(api::OwnerToken owner, const api::weapon::InventoryWeapon* items,
            std::uint32_t count);
        std::uint32_t copyProviderWeaponPartPoses(api::weaponparts::PartPose* outParts, std::uint32_t maxParts) const;
        std::uint32_t copyProviderWeaponPartDriveResults(std::uint64_t ownerToken,
            api::weaponparts::DriveResult* outResults, std::uint32_t maxResults) const;
        bool queryProviderScopeSightState(api::weapon::ScopeSightState& outState) const;
        bool queryProviderWeaponCompositionState(api::weapon::CompositionState& outState) const;
        std::uint32_t copyProviderWeaponCompositionEntries(api::weapon::CompositionEntry* outEntries,
            std::uint32_t maxEntries) const;
        bool queryProviderAuthoredGripPose(api::weapon::AuthoredGripPose& outPose) const;
        bool queryProviderPresentedHandPose(::rock::api::Hand hand, ::rock::api::hands::PresentedHandPose& outPose,
            ::rock::provider::Publication* outMetadata = nullptr) const;
        std::uint32_t copyProviderSemanticHandContacts(api::Hand hand, std::uint32_t maxFramesSinceContact,
            api::collision::SemanticHandContact* outContacts, std::uint32_t maxContacts) const;
        std::uint32_t copyProviderPlayerColliderDescriptors(api::collision::PlayerColliderDescriptor* outDescriptors,
            std::uint32_t maxDescriptors) const;
        bool queryProviderHandCollisionAvailability(api::Hand hand,
            api::collision::HandCollisionAvailability& outState) const;

        /*
         * Resolve this frame's hand bone cache and isolated controller hands.
         * FRIK's AfterArmSolve phase calls it right after the arm solve so the
         * provider callbacks that run before update() read this frame's
         * hands; update() refreshes again (same inputs).
         */
        void resolveFrameHands() { (void)refreshHandBoneCache(); }

        /*
         * FRIK's AfterWorldFinal phase: the rendered hand bones are final.
         * Latch them, and FRIK's verdict on each claimed hand, for the next
         * frame's controller-hand isolation and chain transport.
         */
        void captureRenderedHands();
        void finalizeFramePose();
        void discardUnfinishedFramePose();
        void captureProviderPresentedHandPoses();
        // Developer test-bench telemetry: the skeleton captured just above, when enabled.
        void publishTestbenchSkeleton() const;
        // Developer test-bench telemetry: one frame record per game frame, from FRIK's
        // FrameEnd, so menus (where the physics update does not run) are recorded too.
        void publishTestbenchFrame();
        // The devbench tool's state of hands and weapons, from FRIK's FrameEnd while the tool is armed.
        void captureDevBenchState(devbench::RockState& state) const;
        // The devbench tool's hand action: one hand's poses, selection and grab in detail, from FRIK's FrameEnd.
        nlohmann::json describeHandForDevBench(bool isLeft);
        // The devbench tool's weapon action: the equipped weapons, their grips and transitions, from FRIK's FrameEnd.
        nlohmann::json describeWeaponsForDevBench() const;
        // The devbench tool's weaponModel action: every node and mesh under the first-person Weapon bone, with the
        // skeleton bone each bone-named node answers to, from FRIK's FrameEnd.
        nlohmann::json describeWeaponModelForDevBench() const;
        void publishDebugRenderFrame();

    private:
        provider::WeaponSourceCatalog _providerSources{};
        struct EquippedWeaponNativeHandoff;

        bool validateCriticalOffsets() const;

        bool refreshHandBoneCache();

        RE::NiTransform getInteractionHandTransform(bool isLeft) const;

        RE::NiNode* getInteractionHandNode(bool isLeft) const;

        RE::bhkWorld* getPlayerBhkWorld() const;

        static RE::hknpWorld* getHknpWorld(RE::bhkWorld* bhk);
        // The world ROCK's bodies were made in (heldBhkWorld) while it still holds the hknpWorld
        // ROCK used, whether or not the player is in it; both null otherwise.
        struct OwnedWorld
        {
            RE::bhkWorld* bhk = nullptr;
            RE::hknpWorld* hknp = nullptr;
        };
        OwnedWorld ownedLiveWorld() const;

        PhysicsFrameContext buildFrameContext(RE::bhkWorld* bhk, RE::hknpWorld* hknp);

        bool generatedBodiesExistForConfig() const;
        bool generatedBodiesLiveIn(RE::bhkWorld* bhk, RE::hknpWorld* hknp) const;
        void markGeneratedBodiesRebuilt(RE::bhkWorld* bhk, RE::hknpWorld* hknp);
        void markGeneratedBodiesInvalidated();
        void clearGeneratedBodyContactRegistry();
        void refreshGeneratedBodyContactRegistry();
        void observeLifecycleFrame(RE::bhkWorld* bhk, RE::hknpWorld* hknp, api::core::LifecycleReason reasonHint);
        bool physicsWritesAllowedForWorld(RE::hknpWorld* world) const;
        void interruptInteractionFrame(const char* reason);
        void updateCountBasedAmmoRootSync(const PhysicsFrameContext& frame);

        void registerCollisionLayer(RE::hknpWorld* world);

        bool createHandCollisions(RE::hknpWorld* world, void* bhkWorld);

        void destroyHandCollisions(void* bhkWorld);

        void updateHandCollisions(const PhysicsFrameContext& frame);
        void captureHandColliderBones();

        bool createBodyBoneCollisions(RE::hknpWorld* world, void* bhkWorld);

        void destroyBodyBoneCollisions(void* bhkWorld);

        void updateBodyBoneCollisions(const PhysicsFrameContext& frame);

        void updateNativePlayerCollisionFilter(RE::bhkWorld* bhk, RE::hknpWorld* hknp, float deltaSeconds);

        void clearNativePlayerCollisionFilter(RE::hknpWorld* hknp);

        bool isNativePlayerCollisionBody(RE::bhkWorld* bhk, RE::hknpWorld* hknp, std::uint32_t bodyId) const;

        void driveGeneratedCollidersFromPhysicsSubstep(RE::hknpWorld* world,
            const havok_physics_timing::PhysicsTimingSample& timing);
        void driveCustomGrabAuthorityFromBetweenStep(RE::hknpWorld* world,
            const havok_physics_timing::PhysicsTimingSample& timing);
        void observeCustomGrabAuthorityAfterSolve(RE::hknpWorld* world,
            const havok_physics_timing::PhysicsTimingSample& timing);

        static void onGeneratedColliderPhysicsSubstep(void* userData, RE::hknpWorld* world,
            const havok_physics_timing::PhysicsTimingSample& timing);
        static void onCustomGrabAuthorityBetweenStep(void* userData, RE::hknpWorld* world,
            const havok_physics_timing::PhysicsTimingSample& timing);
        static void onCustomGrabAuthorityAfterSolve(void* userData, RE::hknpWorld* world,
            const havok_physics_timing::PhysicsTimingSample& timing);

        // Second weapon dynamic proxy: frame-thread correction for the
        // presentation, and the final-pose drive after it placed the model.
        static bool resolveSecondaryWeaponCollision(void* context, const RE::NiTransform& modelIntentWorld,
            RE::NiTransform& resolvedModelWorld);
        void finalizeSecondaryWeaponCollisionPose(const PhysicsFrameContext& frame, RE::hknpWorld* world,
            bool weaponDrawn);

        void updateSelection(const PhysicsFrameContext& frame);
        // The equipped-weapon frame (EquippedWeaponFrame.cpp): the pipeline
        // calls beginEquippedWeaponFrame before the collider update and
        // updateEquippedWeaponFrame after it, which runs the stages below.
        struct EquippedWeaponFramePreparation;
        struct EquippedWeaponFrameWork;
        struct EquippedWeaponFrameResult;
        using GrabButtonState = physics_interaction_internal::GrabButtonState;
        EquippedWeaponFramePreparation beginEquippedWeaponFrame(const PhysicsFrameContext& frame, RE::hknpWorld* hknp);
        EquippedWeaponFrameResult updateEquippedWeaponFrame(const PhysicsFrameContext& frame, RE::bhkWorld* bhk,
            RE::hknpWorld* hknp, const EquippedWeaponFramePreparation& prepared);
        void observeEquippedWeapon(EquippedWeaponFrameWork& w);
        void routeEquippedWeaponPrimaryHand(EquippedWeaponFrameWork& w);
        void resolveEquippedWeaponFiringHand(EquippedWeaponFrameWork& w);
        void probeEquippedWeaponContacts(EquippedWeaponFrameWork& w);
        void readEquippedWeaponGripButtons(EquippedWeaponFrameWork& w);
        void resolveEquippedWeaponPartAuthority(EquippedWeaponFrameWork& w);
        void startEquippedWeaponGrips(EquippedWeaponFrameWork& w);
        void updateEquippedWeaponGrips(EquippedWeaponFrameWork& w);
        void queueEquippedWeaponGripHaptics();
        void commitEquippedWeaponStashAndDrop(EquippedWeaponFrameWork& w);
        EquippedWeaponFrameResult publishEquippedWeaponGripOwnership(EquippedWeaponFrameWork& w);
        void finishDynamicWeaponCollision(EquippedWeaponFrameWork& w);
        void publishWeaponInteractionContact(bool isLeft, WeaponInteractionContact& contact);
        void consumeWeaponContactForHand(RE::NiNode* weaponNode, bool isLeft, const HandFrameInput& handInput,
            bool probeAllowed, WeaponInteractionContact& outContact,
            WeaponCollision::InteractionQueryBatch& interactionQueries,
            const weapon_drive_pose::NativeFrame* operatingPose);
        void rearmResumedGripHold(bool isLeft, GrabButtonState& button);
        void maskShoulderGestureGripInput(const EquippedWeaponFrameWork& w, bool isLeft, GrabButtonState& button) const;
        const GrabButtonState& readPrimaryGrabState(EquippedWeaponFrameWork& w);
        void consumeToggleAcquisitionPress(bool isLeft, bool acquired);
        void finalizeInteractionFrame(const PhysicsFrameContext& frame, RE::hknpWorld* hknp,
            const EquippedWeaponFrameResult& equippedWeaponFrame);
        void captureTestbenchFrame(const PhysicsFrameContext& frame);
        GrabReleaseContext makeGrabReleaseContext(const Hand& hand, bool isLeft) const;
        GrabSharedObjectContext makeGrabSharedObjectContext(const Hand& hand, bool isLeft) const;

        struct GrabInputHandContext;
        struct GrabInputHandPrelude;
        struct HeldWeaponEquipRequest;
        enum class HeldWeaponEquipOutcome : std::uint8_t
        {
            ContinueHeldUpdate,
            DeferredAfterHeldUpdate,
            AbortedAfterHeldUpdate,
            Equipped,
        };
        void dispatchHeldObjectEvent(GrabEventType type, RE::TESObjectREFR* refr, std::uint32_t formID,
            std::uint32_t primaryBodyId, bool eventIsLeft);
        void dispatchHeldGestureEvent(GrabEventType type, RE::TESObjectREFR* refr, std::uint32_t formID,
            std::uint32_t primaryBodyId, bool eventIsLeft, std::uint32_t secondaryBodyId,
            const RE::NiPoint3& positionGame, float speedGameUnitsPerSecond, float confidence);
        HeldWeaponEquipOutcome tryEquipHeldWeaponFromHand(const PhysicsFrameContext& frame, Hand& hand, bool isLeft,
            const GrabInputHandContext& context, const GrabInputHandPrelude& prelude,
            const HeldWeaponEquipRequest& request);
        void clearShoulderStashForHand(Hand& hand, bool isLeft);
        void clearMouthConsumeForHand(Hand& hand, bool isLeft);
        void clearGameplayCandidatesForHand(Hand& hand, bool isLeft);
        void publishHandInputOwnership(const Hand& hand, bool isLeft);
        void releaseSuppressedHeldObject(RE::hknpWorld* world, Hand& hand, bool isLeft, const char* reason);
        void updateHeldObjectForHand(const PhysicsFrameContext& frame, Hand& hand, bool isLeft);
        void cancelPeerHeldJoinRetry(Hand& hand, peer_held_join_retry_policy::RuntimeState& retryState,
            const char* reason, bool logCancellation);
        bool prepareGrabInputHand(const PhysicsFrameContext& frame, Hand& hand, bool isLeft,
            const GrabInputHandContext& context, GrabInputHandPrelude& outPrelude);
        bool processTouchGrabInput(const PhysicsFrameContext& frame, Hand& hand, bool isLeft,
            const GrabInputHandContext& context, const GrabInputHandPrelude& prelude);
        void processGrabIntentAndCommit(const PhysicsFrameContext& frame, Hand& hand, bool isLeft,
            const GrabInputHandContext& context, const GrabInputHandPrelude& prelude);
        void processGrabInputHand(const PhysicsFrameContext& frame, Hand& hand, bool isLeft,
            const GrabInputHandContext& context);
        void cancelLockedFarSelection(Hand& hand, bool isLeft, const char* reason);
        void updateGrabInput(const PhysicsFrameContext& frame);
        void updateEjectionContacts(const PhysicsFrameContext& frame);
        void clearEjectionContacts(RE::hknpWorld* world);
        void updateObjectRest(const PhysicsFrameContext& frame);
        // A hand holding formId has its click reserved and offers it for placement.
        bool heldPlacementEligible(RE::hknpWorld* world, std::uint32_t formId) const;
        [[nodiscard]] bool placementReservesClick(bool left) const noexcept
        {
            return (_placementReservedHands & held_placement_policy::handBit(left)) != 0;
        }
        // The hand whose stick click is the bipod's, chosen once per update
        // before any input reads it (updateBipodInputHand).
        void updateBipodInputHand();
        [[nodiscard]] bool bipodInputIsLeft() const noexcept { return _bipodInputLeft; }
        void beginHeldPlacementFrame();
        void resetHeldPlacement();
        void commitHeldPlacement(const PhysicsFrameContext& frame);
        api::grab::HeldPlacementHand queryEquippedWeaponPlacement() const;
        // Lets go of a weapon whose placement was requested. True when it must
        // now retire in place, at the end of this frame's weapon update.
        bool beginEquippedWeaponPlacement(const PhysicsFrameContext& frame, RE::NiNode* weaponNode);
        void processProviderInteractionCommands(const PhysicsFrameContext& frame);
        void processProviderInventoryEquip(const PhysicsFrameContext& frame);
        void clearProviderInventoryEquip();
        // Weapon Drop Mode for the second weapon (native index 1), released
        // from the hand that carries it. Frame thread.
        bool dropSecondaryWeaponToWorld(const PhysicsFrameContext& frame);
        // After the primary leaves index 0: the second weapon becomes the
        // primary in the hand that holds it. Frame thread. False when the
        // native re-equip failed and index 1 still holds the weapon.
        bool promoteSecondaryWeapon(RE::TESObjectWEAP* weapon, std::uintptr_t instance, bool left);
        std::uint32_t forceGrabHandBlockerMask(const Hand& hand, bool isLeft, bool handDisabled,
            bool includePendingCommit) const;
        void sampleEquippedSlotOne();
        equipped_weapon_roster::Roster equippedWeaponRoster() const;
        bool canHandAcceptForceGrab(const Hand& hand, bool isLeft, bool handDisabled) const;
        bool handHoldsLooseGrenade(const Hand& hand) const;
        bool hasActiveLooseGrenadeCommit() const;
        bool isPendingForceGrabTarget(RE::TESObjectREFR* ref) const;
        void pruneInactiveProviderForceGrabCommits();
        void serviceLooseGrenadeQuickDraw(const PhysicsFrameContext& frame);
        void serviceWorkshopHoldEntry(const PhysicsFrameContext& frame);
        // False when the drawn grenade is armed and stays in the hand.
        bool returnQuickDrawnGrenade(const PhysicsFrameContext& frame);
        void servicePendingForceGrabCommits(const PhysicsFrameContext& frame);
        void clearPendingForceGrabCommits();
        void cancelEquippedWeaponTransfersForMenu();
        void updateSavedGrabOffsetGesture(const PhysicsFrameContext& frame);
        // True when this hand's offset was written.
        bool saveGrabOffsetForHand(Hand& hand, bool isLeft, RE::hknpWorld* hknpWorld);
        void armEquippedWeaponNativeHandoff(const RE::ObjectRefHandle& handle, std::uint32_t droppedFormId,
            equipped_weapon_drop_policy::SourceHand sourceHand,
            const WeaponCollision::ReleaseGeometrySnapshot& releaseGeometry, DroppedWeaponCollision collision,
            const Hand::CarriedWeaponThrow& thrown, const LodgedWeapons::Capture& lodge = {});
        // What each hand has taken, is taking or pulls, for the lodged weapons.
        std::array<const RE::TESObjectREFR*, 2> lodgedWeaponHandReferences() const;
        bool hasAvailableEquippedWeaponDropHandoff() const;
        void serviceEquippedWeaponNativeHandoff(const PhysicsFrameContext& frame);
        // leavesWithHandMotion: an Auto Drop is thrown by the hand's motion. A
        // provider extracting the weapon for storage places it still.
        bool dropEquippedWeaponToWorld(const PhysicsFrameContext& frame, const EquippedWeaponManualDropRequest& request,
            equipped_weapon_drop_policy::Mode mode, bool leavesWithHandMotion);
        // The slot-0 parts consumers drive this frame (an open bolt), by their
        // path below the weapon node, for the reference the weapon becomes
        // when it is dropped (loose_weapon_state::carry). Null with none.
        std::unique_ptr<api::weaponparts::ItemState> captureDrivenWeaponPartState(
            const RE::NiNode* weaponNode) const;
        bool retireHandsFreeWeapon(const PhysicsFrameContext& frame, RE::NiNode* weaponNode);
        bool retireEquippedWeaponInPlace(const PhysicsFrameContext& frame, RE::NiNode* weaponNode, const char* reason);
        void updateEquippedWeaponDropVisuals(const PhysicsFrameContext& frame);
        void finishEquippedWeaponHandPoseHandoff();
        void serviceEquippedWeaponNativeTransaction(EquippedWeaponNativeHandoff& handoff,
            const PhysicsFrameContext& frame);
        bool armHeldLooseGrenade(Hand& hand, const PhysicsFrameContext& frame);
        void updateLooseGrenadeFuses(const PhysicsFrameContext& frame);
        void clearLooseGrenadeImpactWatches();
        void clearLooseGrenadeRuntimeState();
        void enforceNoBareFistState(bool forceRecheck);

        RE::NiAVObject* resolveProviderWeaponPartDriveNode(RE::NiNode*, std::uint64_t, const provider::PartDrive&,
            const WeaponEvidenceSnapshot&) const;
        weapon_drive_pose::NativeFrame captureProviderPartQueryPose(RE::NiNode*, std::uint64_t) const;
        std::size_t applyProviderWeaponPartDrives(RE::NiNode* weaponNode, std::uint64_t currentWeaponGenerationKey,
            const PhysicsFrameContext& frame,
            std::array<const RE::NiAVObject*, api::weaponparts::kMaxDrives>& outDrivenSourceNodes);

        void restoreExpiredProviderWeaponPartDriveNodes(RE::NiNode* weaponNode,
            std::uint64_t currentWeaponGenerationKey);

        void updateHeldMassMovementSlowdown(RE::hknpWorld* hknp, float deltaSeconds);
        void restoreHeldMassMovementSlowdown(const char* reason);

        void resolveContacts(const PhysicsFrameContext& frame);

        void publishDebugBodyOverlay(const PhysicsFrameContext& frame);

        void clearLeftWeaponContact();
        void clearRightWeaponContact();

        void refreshEquippedWeaponHandlingSettings();
        void reconcileEquippedWeaponHandlingMode();

        struct EquippedWeaponShoulderFrameResult
        {
            equipped_weapon_shoulder::Decision decision{};
            equipped_weapon_drop_policy::SourceHand sourceHand{ equipped_weapon_drop_policy::SourceHand::None };
            shoulder_stash::Decision detectorDecision{};
        };

        // Returns the weapon at native equipment index 0 or 1 to the inventory
        // from the shoulder. True once that index is empty. Frame owner.
        bool stashEquippedWeaponAtShoulder(const PhysicsFrameContext& frame, std::uint32_t index, bool left,
            const shoulder_stash::Decision& stashDecision);
        // The second weapon's hand: detector per frame, stash on its release.
        void updateSecondWeaponShoulderStash(const PhysicsFrameContext& frame, bool left, bool handlingEnabled);
        [[nodiscard]] bool trySecondWeaponShoulderStash(const PhysicsFrameContext& frame, bool left);
        void queueShoulderStashCandidateHaptic(bool isLeft, const shoulder_stash::Decision& decision,
            shoulder_stash::RuntimeState& detectorState);
        EquippedWeaponShoulderFrameResult advanceEquippedWeaponShoulderCoordinator(const PhysicsFrameContext& frame,
            bool handlingEnabled, bool menuInputActive, RE::NiNode* weaponNode,
            std::uint64_t currentEquippedWeaponOwnershipKey, bool firingHandIsLeft);
        enum class WeaponHandReason : std::uint8_t
        {
            Dominant = 1u << 0, // right hand owns the equipped weapon's aim
            Grip = 1u << 1, // support, part or left firing grip
            Drop = 1u << 2, // hand (and arm) just released the weapon
            SecondWeapon = 1u << 3, // hand holds the second weapon (equip slot 1)
            FiringDetach = 1u << 4, // hand just let go of a firing grip: its dynamic proxy only
        };
        void setWeaponHandSuppression(RE::hknpWorld* world, bool isLeft, WeaponHandReason reason, bool active,
            float restoreDelaySeconds = 0.0f);
        void leaseHandProxyOffWeapon(RE::hknpWorld* world, bool isLeft);
        void setRightFiringWeaponOwnership(RE::hknpWorld* world, bool active, bool weaponEquipped);
        void clearWeaponHandSuppression(RE::hknpWorld* world, bool isLeft);
        void abandonWeaponHandSuppression();
        void publishWeaponHandExclusion(RE::hknpWorld* world);
        void publishHeldProxyExclusion(RE::hknpWorld* world);
        void publishHeldBodyExclusion(RE::hknpWorld* world, float deltaSeconds);
        void updateWeaponHandSuppression(RE::hknpWorld* world, float deltaSeconds);
        void refreshWeaponHandSuppression(RE::hknpWorld* world, bool isLeft);

        [[nodiscard]] bool weaponHandSuppressedFor(bool isLeft, WeaponHandReason reason) const
        {
            return (_suppression.weaponHands[isLeft ? 1 : 0].published.load(std::memory_order_acquire) &
                       static_cast<std::uint8_t>(reason)) != 0;
        }

        // The reason holds now, not in its delay after letting go. Frame owner only.
        [[nodiscard]] bool weaponHandActiveFor(bool isLeft, WeaponHandReason reason) const
        {
            return (_suppression.weaponHands[isLeft ? 1 : 0].active & static_cast<std::uint8_t>(reason)) != 0;
        }

        bool refreshNativeGrenadeCollisionSuppression(RE::hknpWorld* world);
        void updateNativeGrenadeCollisionSuppression(RE::hknpWorld* world, float deltaSeconds);
        void restoreNativeGrenadeCollisionSuppression(RE::hknpWorld* world);

        void subscribeContactEvents(RE::hknpWorld* world);
        void unsubscribeContactEvents(RE::hknpWorld* liveWorld);

        api::Sample providerEventSample() const;
        void dispatchGrabEvent(GrabEventData eventData);
        void dispatchSimpleGrabEvent(GrabEventType type, bool isLeft, RE::TESObjectREFR* refr,
            std::uint32_t primaryBodyId = ROCK_GRAB_EVENT_INVALID_BODY_ID, std::uint32_t flags = 0);
        void dispatchGrabCommittedEvent(bool isLeft, RE::TESObjectREFR* refr, std::uint32_t primaryBodyId,
            RE::hknpWorld* world);
        void dispatchHeldImpactGrabEvent(bool isLeft, RE::TESObjectREFR* refr, std::uint32_t heldBodyId,
            std::uint32_t otherBodyId, float mass, float speedGameUnitsPerSecond);
        void handleGrabEventHaptics(const GrabEventData& eventData);
        void updateFeedbackHaptics(float deltaSeconds);
        void pruneHeldImpactHapticCooldowns();

        static void onContactCallback(void* userData, void** worldPtrHolder, void* contactEventData);
        static void onContactCallbackSeh(void* userData, void** worldPtrHolder, void* contactEventData);
        static void onContactCallbackUnsafe(void* userData, void** worldPtrHolder, void* contactEventData);
        static void onContactCallbackException();

        void handleContactEvent(RE::hknpWorld* world, void* contactEventData);
        void handleManifoldProcessedEvent(RE::hknpWorld* world, void* eventData);
        bool isHandContactEvidenceSuppressed(bool isLeft) const;
        void clearContactEvidenceForHand(bool isLeft);
        void synchronizeContactEvidenceOwnership(bool rightHandWeaponAuthorityActive, bool leftSupportGripActive,
            bool rightPartGripActive);

        /*
         * ---- Partitioned member state ----
         * Each interaction/ module owns one state struct below. Long-lived
         * subsystem objects (hands, grips, collision runtimes, caches,
         * haptics) remain direct members at the end; nested types and
         * constants stay at class scope so implementation references remain
         * unqualified.
         */

        static constexpr std::size_t kGeneratedBodyContactRegistryCapacity =
            (hand_collider_semantics::kHandColliderBodyCountPerHand * 2u) + MAX_WEAPON_COLLISION_BODIES +
            kBodyBoneColliderBodyCount;
        static constexpr std::uint64_t INVALID_HELD_IMPACT_PAIR = 0xFFFF'FFFF'FFFF'FFFFull;
        static constexpr std::uint32_t INVALID_CONTACT_BODY_ID = 0x7FFF'FFFF;
        static constexpr std::uint32_t WEAPON_CONTACT_TIMEOUT_FRAMES = 5;
        // Placed mines remain active after release, so retain a bounded pool
        // larger than the original simultaneous hand-grenade fuse budget.
        static constexpr std::size_t kArmedLooseGrenadeFuseCapacity = 8;
        static constexpr std::size_t kEquippedWeaponDropBodySnapshotCapacity = 32;
        static constexpr std::size_t kEquippedWeaponDropHandoffCapacity = 4;

        struct HeldWeaponTriggerEquipIntent
        {
            bool pending{ false };
            std::uint32_t formID{ 0 };
            // Zero only while a same-frame selection is awaiting its first grab.
            std::uint64_t grabIdentity{ 0 };
            float remainingSeconds{ 0.0f };
        };

        /*
         * Loose-to-equipped handoff state. The loose root disappears during
         * inventory transfer, so the physical hand and its weapon-local frame
         * are retained by value until the equipped node becomes observable.
         */
        using PendingEquippedWeaponPrimaryOnlyGripStart = EquippedWeaponTransitionCoordinator::PendingGrip;

        struct ArmedLooseGrenadeFuseState
        {
            bool active{ false };
            RE::ObjectRefHandle handle{};
            std::uint32_t refFormID{ 0 };
            loose_grenade_runtime::GrenadeRuntimeData runtime{};
            float remainingSeconds{ 0.0f };
            std::uint32_t impactBodyId{ INVALID_CONTACT_BODY_ID };
            bool releasedSinceArming{ false };
            std::unique_ptr<LooseMolotovVisual> visual;
        };

        enum class EquippedWeaponDropHandoffStage : std::uint8_t
        {
            ResolvingBodies,
            WaitingForSettleStep,
        };

        struct EquippedWeaponDropBodySnapshot
        {
            bool valid{ false };
            equipped_weapon_drop_momentum::BodyIdentityKey identity{};
        };

        /*
         * Deferred native-drop transaction. RemoveItem can publish the ref and
         * body tree asynchronously, so ROCK first resolves exact-ref bodies,
         * enables collision, places every native motion at the mode's placement
         * pose with zero velocity, and waits for one completed native
         * solve before the exact-reference force grab takes ownership. The
         * held-object release path owns any later throw momentum.
         */
        struct EquippedWeaponNativeHandoff
        {
            bool active{ false };
            bool referenceResolvedOnce{ false };
            bool threeDResolvedOnce{ false };
            RE::ObjectRefHandle handle{};
            std::uint32_t droppedFormId{ 0 };
            float elapsedSeconds{ 0.0f };
            std::uint32_t identityRestartCount{ 0 };
            bool hasReleaseWeaponWorld{ false };
            RE::NiTransform releaseWeaponWorld{};
            // The motion the loose bodies leave with; not available means they
            // are placed still.
            Hand::CarriedWeaponThrow thrown{};
            bool thrownByLeft{ false };
            EquippedWeaponDropHandoffStage stage{ EquippedWeaponDropHandoffStage::ResolvingBodies };
            std::uint64_t progressSolveSequence{ 0 };
            std::uint64_t bodyDiscoverySolveSequence{ 0 };
            std::array<EquippedWeaponDropBodySnapshot, kEquippedWeaponDropBodySnapshotCapacity> bodySnapshots{};
            std::size_t bodySnapshotCount{ 0 };
            // The equipped hulls this drop's native bodies adopt before their
            // placement solve. Body identities include the shape, so adoption
            // never happens while those identities await the settle step.
            DroppedWeaponCollision collision{};
            bool collisionAdopted{ false };
            // The body the driver held the weapon in (WeaponCommand lodged):
            // placed without a throw, keeps native collision, and the lodge
            // takes its bodies over at placement.
            LodgedWeapons::Capture lodge{};
            // Value-only terminal evidence. waitReason points only to literals;
            // no scene/body pointers survive the service callback.
            const char* waitReason{ "not-serviced" };
            std::uint32_t visitedNodes{ 0 };
            std::uint32_t collisionObjects{ 0 };
            std::uint32_t scannedBodies{ 0 };
            std::uint32_t acceptedBodies{ 0 };
            std::uint32_t uniqueMotions{ 0 };
            std::uint32_t scanFailures{ 0 };
            std::uint32_t invalidSystems{ 0 };
            std::uint32_t depthSkips{ 0 };
            std::uint32_t foreignRefSkips{ 0 };
            std::uint64_t rejectionMask{ 0 };
            std::uint32_t inspectedBodyId{ 0x7FFFFFFF };
            std::uint32_t identityProofMask{ 0 };
            std::uint64_t observedSolveSequence{ 0 };
        };

        void reportEquippedWeaponPlacementFailure(const EquippedWeaponNativeHandoff& handoff, const char* reason) const;

        /*
         * Single-consumption snapshot of the firing hand's grab button. The
         * equipped-weapon manual ownership path consumes the raw edges once per
         * frame; the normal grab pipeline must reuse this snapshot instead of
         * re-reading, or it sees cleared press/release edges.
         */
        struct SharedGrabButtonFrameState
        {
            bool valid{ false };
            // Physical hand the snapshot was consumed from (the CURRENT
            // firing hand); the normal grab pipeline matches on it.
            bool isLeft{ false };
            bool held{ false };
            bool pressed{ false };
            bool released{ false };
        };

        struct ProviderWeaponPartDriveNodeState
        {
            RE::NiAVObject* node{ nullptr };
            RE::NiTransform baselineLocal{};
            std::uint64_t ownerToken{ 0 };
            std::uint32_t bodyId{ 0x7FFF'FFFFu };
            std::uint32_t groupId{ 0 };
            std::uint32_t priority{ 0 };
            std::array<char, weapon_part_runtime::kMaxSourceName> sourceName{};
            RE::NiTransform drivenLocal{};
            bool activeThisFrame{ false };
        };

        struct ProviderHandInputSuppressionRuntimeState
        {
            bool deferredGrabRelease = false;
        };

        /*
         * Cross-thread contact witness of which generated weapon part one
         * physical hand currently touches. Written by the contact callback,
         * aged by the frame update, consumed by suppression and the equipped
         * weapon frame.
         */
        struct WeaponContactWitness
        {
            std::atomic<std::uint32_t> bodyId{ INVALID_CONTACT_BODY_ID };
            std::atomic<std::uint32_t> partKind{ static_cast<std::uint32_t>(WeaponPartKind::Other) };
            std::atomic<std::uint32_t> reloadRole{ static_cast<std::uint32_t>(WeaponReloadRole::None) };
            std::atomic<std::uint32_t> supportRole{ static_cast<std::uint32_t>(WeaponSupportGripRole::None) };
            std::atomic<std::uint32_t> socketRole{ static_cast<std::uint32_t>(WeaponSocketRole::None) };
            std::atomic<std::uint32_t> actionRole{ static_cast<std::uint32_t>(WeaponActionRole::None) };
            std::atomic<std::uint32_t> gripPose{ static_cast<std::uint32_t>(WeaponGripPoseId::None) };
            std::atomic<std::uint32_t> sequence{ 0 };
            std::atomic<std::uint32_t> missedFrames{ WEAPON_CONTACT_TIMEOUT_FRAMES + 1 };
        };

        // State owned by the PhysicsInteractionLifecycle module: init state,
        // the published lifecycle state and its atomic mirrors, cross-thread
        // generation counters, the bound Havok worlds, the world the generated
        // bodies were built in, and collider-creation retry backoff.
        struct LifecycleState
        {
            std::atomic<bool> initialized{ false };
            physics_lifecycle::RuntimeState state{};
            std::atomic<std::uint32_t> flagsAtomic{ 0 };
            std::atomic<std::uint32_t> lastReasonAtomic{ static_cast<std::uint32_t>(api::core::LifecycleReason::None) };
            std::atomic<std::uint32_t> worldGenerationAtomic{ 1 };
            std::atomic<std::uint32_t> skeletonGenerationAtomic{ 1 };
            std::atomic<std::uint32_t> providerGenerationAtomic{ 1 };
            std::atomic<std::uint32_t> collisionGenerationAtomic{ 1 };
            std::atomic<std::uint32_t> stableFrameCountAtomic{ 0 };
            std::atomic<RE::hknpWorld*> hknpWorldAtomic{ nullptr };
            RE::bhkWorld* cachedBhkWorld = nullptr;
            // The world ROCK's bodies were created in, held from init() to the end of shutdown():
            // a worldspace's world outlives the player's visit (Diamond City keeps one address across
            // cell changes and save loads), so its bodies must be removed there even when the
            // teardown runs after the player has moved on. The reference keeps its memory alive;
            // the bhkWorld destructor (141DF6AD0) is what releases its hknpWorld at +0x60.
            RE::NiPointer<RE::bhkWorld> heldBhkWorld;
            RE::hknpWorld* cachedHknpWorld = nullptr;
            RE::bhkWorld* generatedBodiesBhkWorld = nullptr;
            RE::hknpWorld* generatedBodiesHknpWorld = nullptr;
            // Pause after a native creation failure only. A skeleton pose that
            // is not readable yet is retried on the next frame.
            static constexpr float kColliderCreateRetryPauseSeconds = 1.0f;
            float handColliderCreateRetrySeconds = 0.0f;
            float bodyBoneColliderCreateRetrySeconds = 0.0f;
        };

        // Collision-layer registration and the config inputs it was built
        // from; the layer policy is re-applied only when those inputs change.
        struct CollisionLayerRegistrationState
        {
            bool registered = false;
            bool handStaticWorld = false;
            bool weaponBlocksProjectiles = false;
            bool weaponBlocksSpells = false;
            bool handToHand = false;
            bool handToEquippedWeapon = false;
            std::uint64_t extensionObstacleLayers = 0;
        };

        // State owned by the contact callbacks (interaction/ContactEvents.cpp):
        // event registration witnesses, the shared contact clock, contact
        // stores and last-contact witnesses.
        struct ContactEvidenceState
        {
            std::atomic<RE::hknpWorld*> eventWorld{ nullptr };
            std::atomic<void*> eventSignal{ nullptr };
            std::atomic<RE::hknpWorld*> manifoldEventWorld{ nullptr };
            std::atomic<void*> manifoldEventSignal{ nullptr };
            contact_clock::ContactClock clock;
            body_contact_runtime::BodyContactRuntime bodyRuntime;
            generated_body_contact_registry::Registry<kGeneratedBodyContactRegistryCapacity> generatedBodyRegistry;
            std::atomic<std::uint64_t> lastHeldImpactPairRight{ INVALID_HELD_IMPACT_PAIR };
            std::atomic<std::uint64_t> lastHeldImpactPairLeft{ INVALID_HELD_IMPACT_PAIR };
            // Monotonic game-frame clock for haptic pulse and cooldown schedules.
            float hapticClockSeconds = 0.0f;
        };

        struct WeaponContactWitnessPair
        {
            WeaponContactWitness left;
            WeaponContactWitness right;
        };

        // State owned by the EquippedWeaponFrame module: handling settings,
        // the transition coordinator, the authored primary grip runtime,
        // the shoulder stash of both weapons, toggle grab, and the pending
        // loose-to-equipped handoff.
        struct EquippedWeaponFrameState
        {
            EquippedWeaponTransitionCoordinator transition;
            AuthoredPrimaryFiringGripRuntime authoredPrimaryFiringGrip;
            EquippedWeaponHandlingSettings handlingSettings{};
            bool handlingModeInitialized{ false };
            bool handlingModeReconcilePending{ false };
            bool menuReconcilePending = false;
            std::uint64_t defaultEquipObservedOwnershipKey{ 0 };
            EquippedWeaponTransitionCoordinator::PendingGrip continuityGrip{};
            // Native carry resumes natively after a menu; this capture is only
            // the base a Pip-Boy support attach turns into a two-handed resume.
            EquippedWeaponTransitionCoordinator::PendingGrip nativeCarryCapture{};
            // The last native weapon state seen and when it began (change
            // trace: the timing of every holster, put-away and draw).
            std::uint32_t tracedNativeWeaponState{ 0xFFFFFFFFu };
            std::chrono::steady_clock::time_point tracedNativeWeaponStateAt{};
            // Hand whose finger pose the menu weapon hold claims; -1 none.
            int menuHoldFingerHand{ -1 };
            // Hand whose world transform the menu weapon hold claims; -1 none.
            int menuHoldHandClaim{ -1 };
            // Support hand the menu weapon hold places on a two-handed carry; -1 none.
            int menuHoldSupportHand{ -1 };

            // The hand that last fired the item of this ownership key.
            struct FiringHandMemory
            {
                std::uint64_t ownershipKey{ 0 };
                bool left{ false };
            } firingHandMemory{};

            // The menu hold blocks FRIK's primary weapon hand pose and node ownership.
            bool menuHoldPoseBlocked{ false };
            // The hold presents the first weapon this frame, decided once per
            // frame: a menu, its exit draw, then until the live grip takes over.
            bool menuHolding{ false };
            std::uint64_t menuHoldDecidedFrame{ 0 };
            float menuHoldHandoffSeconds{ 0.0f };

            // FRIK's weapon adjustment handoff: last frame's open state, and
            // the weapon node hidden for this frame's FRIK weapon pass.
            bool frikAdjustmentWasOpen{ false };
            RE::NiPointer<RE::NiAVObject> frikAdjustmentHidden{};

            // The first weapon's part bones as last shown in the menu, restored
            // during the exit draw. Strong references, cleared with the hold.
            struct MenuHoldPart
            {
                RE::NiPointer<RE::NiAVObject> node;
                RE::NiTransform local{};
            };

            std::vector<MenuHoldPart> menuHoldParts;
            std::uintptr_t menuHoldPartsRoot{ 0 };

            // A weapon equipped inside a menu while the game runs, kept hidden
            // by the menu hold until its draw has posed its parts.
            struct MenuEquipReveal
            {
                std::uint32_t formID{ 0 };
                std::uintptr_t instance{ 0 };
                // Wall clock, as the draw lease it waits on: menu frame deltas
                // do not measure real time.
                std::chrono::steady_clock::time_point seenAt{};
                // The native state left Drawn after this weapon was seen.
                bool drawStarted{ false };
                bool revealed{ false };
                // The node the hold hid itself (native had not); restored when
                // the gate ends without a reveal.
                RE::NiPointer<RE::NiAVObject> culled{};
            } menuEquipReveal{};

            // A Pip-Boy support attach on a weapon equipped in that menu waits
            // for the weapon's carry after the menu (bounded).
            std::uint64_t deferredSupportSequence{ 0 };
            float deferredSupportSeconds{ 0.0f };
            bool gripResumePending{ false };
            std::array<bool, 2> resumeAwaitingHold{};
            // Dedicated stash detector states for the equipped-weapon carry
            // gesture so dwell/hysteresis never mixes with a loose object
            // held by the same hand.
            std::array<shoulder_stash::RuntimeState, 2> stashStates{};
            // The second weapon's hand; it never carries the primary, so its
            // detector is separate from the primary carry's.
            std::array<shoulder_stash::RuntimeState, 2> secondWeaponStashStates{};
            std::array<shoulder_stash::Decision, 2> secondWeaponStashDecisions{};
            equipped_weapon_shoulder::RuntimeState shoulderCoordinator{};
            std::array<bool, 2> shoulderGestureConsumedThisFrame{};
            equipped_weapon_toggle_grab_policy::RuntimeState toggleGrabState{};
            std::array<bool, 2> toggleGrabReleasePressConsumedThisFrame{};
            std::array<weapon_interaction_acquisition_policy::State, 2> weaponInteractionAcquisitionStates{};
            // Left/right candidates from the actual grab probes, valid only for
            // this frame and weapon generation. No scene pointers cross phases.
            std::array<std::uint32_t, 2> partIndicatorBodyIds{ weapon_part_runtime::kInvalidBodyId,
                weapon_part_runtime::kInvalidBodyId };
            std::array<WeaponGrabPointLocation, 2> partIndicatorPoints{};
            std::array<bool, 2> partIndicatorPointCandidates{};
            std::uint64_t partIndicatorFrame{ 0 };
            std::uint64_t partIndicatorGeneration{ 0 };
            std::uint64_t weaponInteractionKey{ 0 };
            // Per-instance seam-trace latches (reset on shutdown/recreate).
            bool seamMenuBlocking{ false };
            std::uint64_t seamTransitionSequence{ 0 };
            std::uint8_t seamGripState{ 0 };
        };

        // State owned by the EquippedWeaponDrop module.
        struct EquippedWeaponDropState
        {
            std::array<EquippedWeaponDropVisual, 2> visuals{};
            std::array<EquippedWeaponNativeHandoff, kEquippedWeaponDropHandoffCapacity> nativeHandoffs{};
        };

        // State owned by the GrabInput module: grab intents, the shared
        // firing-hand button snapshot, bare-fist guard, provider input
        // suppression, peer-join retries, and the loose-object mouth/shoulder
        // gestures.
        struct GrabInputState
        {
            std::array<grab_input_intent_policy::RuntimeState, 2> intentStates{};
            std::array<HeldWeaponTriggerEquipIntent, 2> heldWeaponTriggerEquipIntents{};
            SharedGrabButtonFrameState firingHandButtonFrame{};
            bare_fist_guard_policy::RecheckState bareFistGuardState{};
            std::array<ProviderHandInputSuppressionRuntimeState, 2> providerHandInputSuppressionStates{};
            std::array<peer_held_join_retry_policy::RuntimeState, 2> peerHeldJoinRetryStates{};
            std::array<mouth_consume::RuntimeState, 2> mouthConsumeStates{};
            std::array<shoulder_stash::RuntimeState, 2> shoulderStashStates{};
            std::array<shoulder_stash::LootActivatorMemo, 2> lootActivatorMemos{};
        };

        // State owned by the ForceGrabAndGrenades module.
        struct ForceGrabState
        {
            struct RetainedWeaponGrab
            {
                // Native handles belong to pending reference resolution. Once
                // committed, the Hand's acquisition identity owns retention.
                std::uint64_t grabIdentity{ 0 };
                transferred_weapon_grab_policy::State inputState{};
            };

            std::array<PendingForceGrabCommit, 2> pendingCommits{};
            std::array<RetainedWeaponGrab, 2> retainedWeaponGrabs{};
            std::array<bool, 2> committedThisFrame{};
            std::array<ArmedLooseGrenadeFuseState, kArmedLooseGrenadeFuseCapacity> grenadeFuses{};
            // The grenade the last B hold drew; the Workshop hold puts it back.
            RE::ObjectRefHandle quickDrawnGrenade{};
            std::array<std::atomic<std::uint32_t>, kArmedLooseGrenadeFuseCapacity> grenadeImpactBodyIds{};
            std::atomic<std::uint64_t> pendingGrenadeImpactPair{ INVALID_HELD_IMPACT_PAIR };
        };

        // State owned by the GrabEventsAndHaptics module.
        struct GrabEventState
        {
            std::uint64_t frameCounter = 0;
            std::unordered_map<std::uint64_t, float> heldImpactHapticCooldownUntil;
        };

        // State owned by the ProviderCommands module and the provider API
        // queries (interaction/ProviderQueries.cpp).
        struct ProviderDriveState
        {
            std::array<ProviderWeaponPartDriveNodeState, api::weaponparts::kMaxDrives> nodeStates{};
            std::uint64_t generationKey{ 0 };
            std::array<api::weaponparts::DriveResult, api::weaponparts::kMaxDrives> results{};
            std::uint32_t resultCount{ 0 };
            SkeletonBoneNameIndex presentedPoseNames{};
            std::array<::rock::api::hands::PresentedHandPose, 2> presentedPoses{};
            ::rock::provider::Publication presentedMetadata{};
        };

        // State owned by the HandCollisionSuppression module: grenade lease
        // set, per-hand weapon-ownership reasons and their hand/weapon pair
        // exclusion, and native player body suppression.
        struct HandSuppressionState
        {
            collision_suppression_registry::SuppressionLeaseSet<kGeneratedBodyContactRegistryCapacity + 3>
                nativeGrenadeLeases{ collision_suppression_registry::CollisionSuppressionOwner::NativeGrenadeThrow };

            struct WeaponHand
            {
                // Bodies whose pairs with weapon bodies are excluded now.
                std::array<native_player_collision::WeaponHandBody, kGrabCollisionSuppressionBodyCountPerHand> bodies{};
                std::size_t bodyCount = 0;
                std::uint8_t active = 0; // reasons requested now
                std::uint8_t lingering = 0; // released reasons waiting out restoreSeconds
                float restoreSeconds = 0.0f;
                std::atomic<std::uint8_t> published{ 0 }; // active | lingering, for contact callbacks
            };

            std::array<WeaponHand, 2> weaponHands{};

            // The held bodies each hand's arm must not touch: refreshed while
            // holding, kept through the hand colliders' delayed restore.
            struct HeldBodyExclusion
            {
                std::array<std::uint32_t, 64> heldBodies{};
                std::size_t heldCount = 0;
                bool looseWeapon = false;
                // heldBodies are a weapon this hand just threw, for this long.
                float thrownSeconds = 0.0f;
            };

            std::array<HeldBodyExclusion, 2> heldBodyExclusions{};
            float nativePlayerRefreshSeconds = 0.0f;
            bool nativePlayerOverflowLogged = false;
        };

        // Frame clock and per-frame products owned by the update module.
        struct FrameClockState
        {
            // Main-thread eligibility only; never retain frame-local engine pointers.
            std::uint64_t debugOverlayFrameIndex = 0;
            std::uint64_t gripZoneIndicatorFrameIndex = 0;
            std::uint64_t poseFrameIndex = 0;
            // The grip reset of the current interruption ran; cleared by the
            // next frame that passes every update gate.
            bool interruptionGripResetDone = false;
            // Central sanitized game delta captured each update; zero until
            // the first frame is measured.
            float deltaTime = 0.0f;
            std::atomic<std::uint64_t> palmClockGameFrameIndex{ 0 };
            std::atomic<float> palmClockGameDeltaSeconds{ 0.0f };
            // Written only by the post-solve callback and sampled by the
            // main-frame equipped-drop service. This explicit atomic is the
            // cross-thread settle barrier; PhysicsStepDriveCoordinator's
            // internal counter is not read across threads.
            std::atomic<std::uint64_t> completedPhysicsSolveSequence{ 0 };
            RE::NiPoint3 prevSmoothedPos;
            bool hasPrevPositions = false;
            float heldMassSpeedReduction = 0.0f;
            float heldMassFadeStartReduction = 0.0f;
            float heldMassFadeElapsedSeconds = 0.0f;
        };

        // Physics object claims (ObjectClaims module).
        struct ObjectClaimsState
        {
            mutable std::mutex mutex;
            std::unordered_map<std::uint32_t, std::uint32_t> owned;
        };

        // Diagnostic counters and one-shot log latches.
        struct InteractionDiagnosticsState
        {
            std::atomic<int> contactLogCounter{ 0 };
            int deltaLogCounter = 0;
            int weaponInteractionProbeLogCounter = 0;
            int wpnNodeLogCounter = 0;
        };

        LifecycleState _lifecycle;
        CollisionLayerRegistrationState _layers;
        ContactEvidenceState _contacts;
        WeaponContactWitnessPair _weaponContact;
        EquippedWeaponFrameState _equipped;
        InventoryWeaponEquipRuntime _inventoryEquip;
        EquippedWeaponDropState _drop;
        EquippedWeaponDropVisual _bipodRetirementVisual;
        RE::ObjectRefHandle _bipodRetirementHandle{};
        GrabInputState _grabInput;
        ForceGrabState _forceGrab;
        GrabEventState _grabEvents;
        ProviderDriveState _providerDrives;
        HandSuppressionState _suppression;
        FrameClockState _frame;
        ObjectClaimsState _claims;
        InteractionDiagnosticsState _diagnostics;

        // ---- Long-lived subsystem objects ----
        HandBoneCache _handBoneCache;
        // Game-thread scratch, recaptured immediately before the two collider
        // updates. Never shared with rendered-space body or presentation reads.
        DirectSkeletonBoneReader _handColliderBoneReader;
        DirectSkeletonBoneSnapshot _handColliderBoneSnapshot;
        // A separate cache keeps early hand-only and final full-body topology
        // stable. API readback and both collider owners share this final copy.
        DirectSkeletonBoneReader _finalPoseBoneReader;
        DirectSkeletonBoneSnapshot _finalPoseBoneSnapshot;
        // This frame's physics fields for publishTestbenchFrame(); frame thread only.
        testbench_telemetry::FrameSample _testbenchPhysicsSample{};
        HandFrameResolver _handFrameResolver;
        // Last native recoil kick the FRIK recoil controller saw; a change
        // marks a frame whose rendered hand carries a composed kick.
        std::uint64_t _observedNativeRecoilKickSequence = 0;
        Hand _rightHand{ false, _contacts.clock };
        Hand _leftHand{ true, _contacts.clock };
        TouchGrabRuntime _touchGrabRuntime;
        std::array<TouchGrabRuntime::PowerArmorCandidate, 2> _powerArmorCandidates{};
        std::array<TouchGrabRuntime::PowerArmorProbeDiagnostics, 2> _powerArmorProbeDiagnostics{};
        std::uint64_t _powerArmorCandidateFrame = 0;
        BodyBoneColliderSet _bodyBoneColliders;
        WeaponCollision _weaponCollision;
        // Second equipped weapon (equipment index 1), layer 53. Built and
        // posed in finalizeFramePose, after its hand placement is final.
        WeaponCollision _secondaryWeaponCollision;
        DynamicWeaponCollisionRuntime _dynamicWeaponCollision;
        // Second weapon's dynamic proxy (layer 56): driven in finalizeFramePose
        // from the presented model's collision-free pose; its post-solve
        // correction is applied by native_secondary_presentation.
        DynamicWeaponCollisionRuntime _secondaryDynamicWeaponCollision;
        PhysicsStepDriveCoordinator _generatedBodyStepDrive;
        LooseWeaponCollision _looseWeaponCollision{ LooseWeaponCollision::Pool::Weapons };
        LodgedWeapons _lodgedWeapons;
        // Independent capacity; native magazine shapes stay intact.
        LooseWeaponCollision _objectRestCollision{ LooseWeaponCollision::Pool::ObjectRest };
        count_based_ammo::RootBodySync _countBasedAmmoRootSync;
        object_rest_service::Requests _objectRestRequests;
        EjectionContactRequests _ejectionContacts;
        api::grab::HeldPlacementIntent _placementIntent{};
        held_placement_policy::FrameLease _placementLease;
        api::OwnerToken _placementActiveOwner{}, _placementPendingOwner{};
        std::uint64_t _placementLastRequestToken{};
        api::grab::PlacementResult _placementLastResult{};
        std::uint32_t _placementRequestedForm{}, _placementPendingForm{}, _placementLastRequestForm{},
            _placementEquippedRequestedForm{};
        // Stick clicks the placement owner reserved this update (bit per hand,
        // held_placement_policy::handBit).
        std::uint32_t _placementReservedHands{};
        bool _placementEquippedHold{}, _placementEquippedRetiring{};
        bool _bipodInputLeft{}; // Game frame owner: updateBipodInputHand.
        float _placementScriptWait{};
        // Slot 1's native equipment, sampled by the frame owner
        // (sampleEquippedSlotOne) for every roster query this frame.
        equipped_weapon_roster::SlotOneFacts _equippedSlotOne{};

        // The index-1 weapon whose promotion failed; retried only after
        // index 0 or 1 changes, never every frame.
        struct FailedPromotion
        {
            std::uint32_t formID{};
            std::uintptr_t instance{};
        } _failedPromotion{};

        TwoHandedGrip _twoHandedGrip;
        DynamicHandCollisionRuntime _dynamicHandCollision{ _contacts.clock };
        feedback_haptics::FeedbackHaptics _feedbackHaptics;
    };
}
