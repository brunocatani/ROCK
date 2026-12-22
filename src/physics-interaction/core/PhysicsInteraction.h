// Per-skeleton ROCK runtime: hands, colliders, grabbing, equipped weapons, and provider state.
#pragma once

#include "api/EjectionContactRequests.h"
#include "api/HandInteractionPublication.h"
#include "api/ObjectRestRequests.h"
#include "api/WeaponPartRequests.h"

#include "physics-interaction/grenade/LooseMolotovVisual.h"

#include "physics-interaction/collision/CollisionSuppressionRegistry.h"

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

namespace rock::interaction_observers
{
    struct Access;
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

        void finalizeFrikWeaponOwnershipForFrame();
        void syncFrikOffHandGripReport();
        void normalizeWeaponPresentationScaleAfterFrikWeaponPass();
        void applyWeaponPresentationScale(bool userOffsetOnly);
        void synchronizeEquipVisualBridgeAfterFrikWeaponPass();
        void finalizeEquipVisualBridgePresentation();
        void refreshEquippedWeaponWorldBounds() noexcept;

        [[nodiscard]] bool tryGetManualScopePresentationTarget(std::uint64_t& outWeaponGenerationKey,
            std::uint32_t& outNativeOverlayIndex, bool& outDirectTransitionRequired,
            const void* expectedWeapon = nullptr, const void* expectedInstance = nullptr) const;
        [[nodiscard]] bool tryGetSecondaryScopeTarget(std::uint64_t& outWeaponGenerationKey,
            std::uint32_t& outNativeOverlayIndex, float& outMagnification,
            RE::NiPoint3* outAnchorModelLocal = nullptr) const;
        [[nodiscard]] bool isScopeEligible(std::int32_t slot) const;
        void synchronizeSecondaryScopePresentation();

        void update();

        void publishGripZoneIndicatorRenderFrame(std::uint64_t gameFrameIndex);
        void publishAmmoCounters();

        void updateEquippedWeaponTransition();
        [[nodiscard]] EquippedWeaponTransitionCoordinator::PendingGrip equippedWeaponContinuity() const;
        void restoreEquippedWeaponContinuity(const EquippedWeaponTransitionCoordinator::PendingGrip& grip);
        void captureEquippedWeaponContinuity();
        void applyPipboySupportRequest();
        void holdEquippedWeaponInMenu();
        void beginFrikWeaponAdjustmentHandoff();
        void endFrikWeaponAdjustmentHandoff();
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
        api::Status copyProviderSecondaryWeaponSources(std::uint64_t generation, api::weaponparts::Source* outSources,
            std::uint32_t capacity, std::uint32_t& outCount) const;
        api::Status queryProviderSecondaryWeaponSourcePose(std::uint64_t generation, std::uint64_t key,
            provider::WeaponSourcePose& outPose) const;
        api::Status setProviderSecondaryWeaponDrives(std::uint64_t ownerToken,
            const api::weaponparts::DriveTarget* targets, std::uint32_t count) const;
        void clearProviderSecondaryWeaponDrives(std::uint64_t ownerToken) const;
        std::uint32_t copyProviderWeaponEvidencePoints(std::uint32_t bodyId, api::Point3* outPoints,
            std::uint32_t maxPoints) const;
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
        api::Status requestProviderInventoryEquip(api::OwnerToken owner, const api::weapon::EquipRequest& request,
            std::uint64_t& command, bool presentedAtFiringAim = false);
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

        void resolveFrameHands() { (void)refreshHandBoneCache(); }

        void captureRenderedHands();
        void finalizeFramePose();
        void discardUnfinishedFramePose();
        void captureProviderPresentedHandPoses();
        void publishDebugRenderFrame();

    private:
        friend struct interaction_observers::Access;

        provider::WeaponSourceCatalog _providerSources{};
        struct EquippedWeaponNativeHandoff;

        bool validateCriticalOffsets() const;

        bool refreshHandBoneCache();

        RE::NiTransform getInteractionHandTransform(bool isLeft) const;

        RE::NiNode* getInteractionHandNode(bool isLeft) const;

        RE::bhkWorld* getPlayerBhkWorld() const;

        static RE::hknpWorld* getHknpWorld(RE::bhkWorld* bhk);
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

        static bool resolveSecondaryWeaponCollision(void* context, const RE::NiTransform& modelIntentWorld,
            RE::NiTransform& resolvedModelWorld);
        void finalizeSecondaryWeaponCollisionPose(const PhysicsFrameContext& frame, RE::hknpWorld* world,
            bool weaponDrawn);

        void updateSelection(const PhysicsFrameContext& frame);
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
        bool heldPlacementEligible(RE::hknpWorld* world, std::uint32_t formId) const;
        [[nodiscard]] bool placementReservesClick(bool left) const noexcept
        {
            return (_placementReservedHands & held_placement_policy::handBit(left)) != 0;
        }
        void updateBipodInputHand();
        [[nodiscard]] bool bipodInputIsLeft() const noexcept { return _bipodInputLeft; }
        void beginHeldPlacementFrame();
        void resetHeldPlacement();
        void commitHeldPlacement(const PhysicsFrameContext& frame);
        api::grab::HeldPlacementHand queryEquippedWeaponPlacement() const;
        bool beginEquippedWeaponPlacement(const PhysicsFrameContext& frame, RE::NiNode* weaponNode);
        void processProviderInteractionCommands(const PhysicsFrameContext& frame);
        void processProviderInventoryEquip(const PhysicsFrameContext& frame);
        void clearProviderInventoryEquip();
        bool dropSecondaryWeaponToWorld(const PhysicsFrameContext& frame);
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
        bool returnQuickDrawnGrenade(const PhysicsFrameContext& frame);
        void servicePendingForceGrabCommits(const PhysicsFrameContext& frame);
        void clearPendingForceGrabCommits();
        void cancelEquippedWeaponTransfersForMenu();
        void updateSavedGrabOffsetGesture(const PhysicsFrameContext& frame);
        bool saveGrabOffsetForHand(Hand& hand, bool isLeft, RE::hknpWorld* hknpWorld);
        void armEquippedWeaponNativeHandoff(const RE::ObjectRefHandle& handle, std::uint32_t droppedFormId,
            equipped_weapon_drop_policy::SourceHand sourceHand,
            const WeaponCollision::ReleaseGeometrySnapshot& releaseGeometry, DroppedWeaponCollision collision,
            const Hand::CarriedWeaponThrow& thrown, const LodgedWeapons::Capture& lodge = {});
        std::array<const RE::TESObjectREFR*, 2> lodgedWeaponHandReferences() const;
        bool hasAvailableEquippedWeaponDropHandoff() const;
        void serviceEquippedWeaponNativeHandoff(const PhysicsFrameContext& frame);
        bool dropEquippedWeaponToWorld(const PhysicsFrameContext& frame, const EquippedWeaponManualDropRequest& request,
            equipped_weapon_drop_policy::Mode mode, bool leavesWithHandMotion);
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

        bool stashEquippedWeaponAtShoulder(const PhysicsFrameContext& frame, std::uint32_t index, bool left,
            const shoulder_stash::Decision& stashDecision);
        void updateSecondWeaponShoulderStash(const PhysicsFrameContext& frame, bool left, bool handlingEnabled);
        [[nodiscard]] bool trySecondWeaponShoulderStash(const PhysicsFrameContext& frame, bool left);
        void queueShoulderStashCandidateHaptic(bool isLeft, const shoulder_stash::Decision& decision,
            shoulder_stash::RuntimeState& detectorState);
        EquippedWeaponShoulderFrameResult advanceEquippedWeaponShoulderCoordinator(const PhysicsFrameContext& frame,
            bool handlingEnabled, bool menuInputActive, RE::NiNode* weaponNode,
            std::uint64_t currentEquippedWeaponOwnershipKey, bool firingHandIsLeft);
        enum class WeaponHandReason : std::uint8_t
        {
            Dominant = 1u << 0,
            Grip = 1u << 1,
            Drop = 1u << 2,
            SecondWeapon = 1u << 3,
            FiringDetach = 1u << 4, // dynamic proxy only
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

        static constexpr std::size_t kGeneratedBodyContactRegistryCapacity =
            (hand_collider_semantics::kHandColliderBodyCountPerHand * 2u) + MAX_WEAPON_COLLISION_BODIES +
            kBodyBoneColliderBodyCount;
        static constexpr std::uint64_t INVALID_HELD_IMPACT_PAIR = 0xFFFF'FFFF'FFFF'FFFFull;
        static constexpr std::uint32_t INVALID_CONTACT_BODY_ID = 0x7FFF'FFFF;
        static constexpr std::uint32_t WEAPON_CONTACT_TIMEOUT_FRAMES = 5;
        static constexpr std::size_t kArmedLooseGrenadeFuseCapacity = 8;
        static constexpr std::size_t kEquippedWeaponDropBodySnapshotCapacity = 32;
        static constexpr std::size_t kEquippedWeaponDropHandoffCapacity = 4;

        struct HeldWeaponTriggerEquipIntent
        {
            bool pending{ false };
            std::uint32_t formID{ 0 };
            std::uint64_t grabIdentity{ 0 };
            float remainingSeconds{ 0.0f };
        };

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
            Hand::CarriedWeaponThrow thrown{};
            bool thrownByLeft{ false };
            EquippedWeaponDropHandoffStage stage{ EquippedWeaponDropHandoffStage::ResolvingBodies };
            std::uint64_t progressSolveSequence{ 0 };
            std::uint64_t bodyDiscoverySolveSequence{ 0 };
            std::array<EquippedWeaponDropBodySnapshot, kEquippedWeaponDropBodySnapshotCapacity> bodySnapshots{};
            std::size_t bodySnapshotCount{ 0 };
            // Adopted before placement solve; body identities include the shape.
            DroppedWeaponCollision collision{};
            bool collisionAdopted{ false };
            LodgedWeapons::Capture lodge{};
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

        // Consumed once per frame by the equipped-weapon path; normal grab reuses it.
        struct SharedGrabButtonFrameState
        {
            bool valid{ false };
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
            // Held until shutdown: a worldspace's bhkWorld outlives the player's visit,
            // and ~bhkWorld (0x141DF6AD0) is what releases its hknpWorld at +0x60.
            RE::NiPointer<RE::bhkWorld> heldBhkWorld;
            RE::hknpWorld* cachedHknpWorld = nullptr;
            RE::bhkWorld* generatedBodiesBhkWorld = nullptr;
            RE::hknpWorld* generatedBodiesHknpWorld = nullptr;
            static constexpr float kColliderCreateRetryPauseSeconds = 1.0f;
            float handColliderCreateRetrySeconds = 0.0f;
            float bodyBoneColliderCreateRetrySeconds = 0.0f;
        };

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
            float hapticClockSeconds = 0.0f;
        };

        struct WeaponContactWitnessPair
        {
            WeaponContactWitness left;
            WeaponContactWitness right;
        };

        struct EquippedWeaponFrameState
        {
            EquippedWeaponTransitionCoordinator transition;
            AuthoredPrimaryFiringGripRuntime authoredPrimaryFiringGrip;
            EquippedWeaponHandlingSettings handlingSettings{};
            bool handlingModeInitialized{ false };
            bool handlingModeReconcilePending{ false };
            bool menuReconcilePending = false;
            std::uint64_t defaultEquipObservedOwnershipKey{ 0 };
            std::uint32_t tracedNativeWeaponState{ 0xFFFFFFFFu };
            std::chrono::steady_clock::time_point tracedNativeWeaponStateAt{};
            // -1 = none.
            int menuHoldFingerHand{ -1 };
            int menuHoldHandClaim{ -1 };
            int menuHoldSupportHand{ -1 };

            struct FiringHandMemory
            {
                std::uint64_t ownershipKey{ 0 };
                bool left{ false };
            } firingHandMemory{};

            bool menuHoldPoseBlocked{ false };
            bool menuHolding{ false };
            std::uint64_t menuHoldDecidedFrame{ 0 };
            float menuHoldHandoffSeconds{ 0.0f };

            bool frikAdjustmentWasOpen{ false };
            RE::NiPointer<RE::NiAVObject> frikAdjustmentHidden{};

            struct MenuHoldPart
            {
                RE::NiPointer<RE::NiAVObject> node;
                RE::NiTransform local{};
            };

            std::vector<MenuHoldPart> menuHoldParts;
            std::uintptr_t menuHoldPartsRoot{ 0 };

            struct MenuEquipReveal
            {
                std::uint32_t formID{ 0 };
                std::uintptr_t instance{ 0 };
                // Wall clock: menu frame deltas do not measure real time.
                std::chrono::steady_clock::time_point seenAt{};
                bool drawStarted{ false };
                bool revealed{ false };
                RE::NiPointer<RE::NiAVObject> culled{};
            } menuEquipReveal{};

            std::uint64_t deferredSupportSequence{ 0 };
            float deferredSupportSeconds{ 0.0f };
            std::array<bool, 2> resumeAwaitingHold{};
            std::array<shoulder_stash::RuntimeState, 2> stashStates{};
            std::array<shoulder_stash::RuntimeState, 2> secondWeaponStashStates{};
            std::array<shoulder_stash::Decision, 2> secondWeaponStashDecisions{};
            equipped_weapon_shoulder::RuntimeState shoulderCoordinator{};
            std::array<bool, 2> shoulderGestureConsumedThisFrame{};
            equipped_weapon_toggle_grab_policy::RuntimeState toggleGrabState{};
            std::array<bool, 2> toggleGrabReleasePressConsumedThisFrame{};
            std::array<weapon_interaction_acquisition_policy::State, 2> weaponInteractionAcquisitionStates{};
            std::array<std::uint32_t, 2> partIndicatorBodyIds{ weapon_part_runtime::kInvalidBodyId,
                weapon_part_runtime::kInvalidBodyId };
            std::array<WeaponGrabPointLocation, 2> partIndicatorPoints{};
            std::array<bool, 2> partIndicatorPointCandidates{};
            std::uint64_t partIndicatorFrame{ 0 };
            std::uint64_t partIndicatorGeneration{ 0 };
            std::uint64_t weaponInteractionKey{ 0 };
            bool seamMenuBlocking{ false };
            std::uint64_t seamTransitionSequence{ 0 };
            std::uint8_t seamGripState{ 0 };
        };

        struct EquippedWeaponDropState
        {
            std::array<EquippedWeaponDropVisual, 2> visuals{};
            std::array<EquippedWeaponNativeHandoff, kEquippedWeaponDropHandoffCapacity> nativeHandoffs{};
        };

        struct GrabInputState
        {
            std::array<grab_input_intent_policy::RuntimeState, 2> intentStates{};
            std::array<HeldWeaponTriggerEquipIntent, 2> heldWeaponTriggerEquipIntents{};
            SharedGrabButtonFrameState firingHandButtonFrame{};
            struct BareFistGuardState
            {
                bool initialized{ false };
                bool weaponDrawn{ false };
                std::uint32_t equippedWeaponFormId{ 0 };
                bool actorUsingMelee{ false };
            } bareFistGuardState{};
            std::array<ProviderHandInputSuppressionRuntimeState, 2> providerHandInputSuppressionStates{};
            std::array<peer_held_join_retry_policy::RuntimeState, 2> peerHeldJoinRetryStates{};
            std::array<mouth_consume::RuntimeState, 2> mouthConsumeStates{};
            std::array<shoulder_stash::RuntimeState, 2> shoulderStashStates{};
            std::array<shoulder_stash::LootActivatorMemo, 2> lootActivatorMemos{};
        };

        struct ForceGrabState
        {
            struct RetainedWeaponGrab
            {
                std::uint64_t grabIdentity{ 0 };
                transferred_weapon_grab_policy::State inputState{};
            };

            std::array<PendingForceGrabCommit, 2> pendingCommits{};
            std::array<RetainedWeaponGrab, 2> retainedWeaponGrabs{};
            std::array<bool, 2> committedThisFrame{};
            std::array<ArmedLooseGrenadeFuseState, kArmedLooseGrenadeFuseCapacity> grenadeFuses{};
            RE::ObjectRefHandle quickDrawnGrenade{};
            std::array<std::atomic<std::uint32_t>, kArmedLooseGrenadeFuseCapacity> grenadeImpactBodyIds{};
            std::atomic<std::uint64_t> pendingGrenadeImpactPair{ INVALID_HELD_IMPACT_PAIR };
        };

        struct GrabEventState
        {
            std::uint64_t frameCounter = 0;
            std::unordered_map<std::uint64_t, float> heldImpactHapticCooldownUntil;
        };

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

        struct HandSuppressionState
        {
            collision_suppression_registry::SuppressionLeaseSet<kGeneratedBodyContactRegistryCapacity + 3>
                nativeGrenadeLeases{ collision_suppression_registry::CollisionSuppressionOwner::NativeGrenadeThrow };

            struct WeaponHand
            {
                std::array<native_player_collision::WeaponHandBody, kGrabCollisionSuppressionBodyCountPerHand> bodies{};
                std::size_t bodyCount = 0;
                std::uint8_t active = 0;
                std::uint8_t lingering = 0;
                float restoreSeconds = 0.0f;
                std::atomic<std::uint8_t> published{ 0 };
            };

            std::array<WeaponHand, 2> weaponHands{};

            struct HeldBodyExclusion
            {
                std::array<std::uint32_t, 64> heldBodies{};
                std::size_t heldCount = 0;
                bool looseWeapon = false;
                float thrownSeconds = 0.0f;
            };

            std::array<HeldBodyExclusion, 2> heldBodyExclusions{};
            float nativePlayerRefreshSeconds = 0.0f;
            bool nativePlayerOverflowLogged = false;
        };

        struct FrameClockState
        {
            std::uint64_t debugOverlayFrameIndex = 0;
            std::uint64_t gripZoneIndicatorFrameIndex = 0;
            std::uint64_t poseFrameIndex = 0;
            bool interruptionGripResetDone = false;
            float deltaTime = 0.0f;
            std::atomic<std::uint64_t> palmClockGameFrameIndex{ 0 };
            std::atomic<float> palmClockGameDeltaSeconds{ 0.0f };
            // Written by post-solve callback; cross-thread settle barrier for equipped drops.
            std::atomic<std::uint64_t> completedPhysicsSolveSequence{ 0 };
            RE::NiPoint3 prevSmoothedPos;
            bool hasPrevPositions = false;
            float heldMassSpeedReduction = 0.0f;
            float heldMassFadeStartReduction = 0.0f;
            float heldMassFadeElapsedSeconds = 0.0f;
        };

        struct ObjectClaimsState
        {
            mutable std::mutex mutex;
            std::unordered_map<std::uint32_t, std::uint32_t> owned;
        };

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

        HandBoneCache _handBoneCache;
        DirectSkeletonBoneReader _handColliderBoneReader;
        DirectSkeletonBoneSnapshot _handColliderBoneSnapshot;
        DirectSkeletonBoneReader _finalPoseBoneReader;
        DirectSkeletonBoneSnapshot _finalPoseBoneSnapshot;
        HandFrameResolver _handFrameResolver;
        std::uint64_t _observedNativeRecoilKickSequence = 0;
        Hand _rightHand{ false, _contacts.clock };
        Hand _leftHand{ true, _contacts.clock };
        TouchGrabRuntime _touchGrabRuntime;
        std::array<TouchGrabRuntime::PowerArmorCandidate, 2> _powerArmorCandidates{};
        std::array<TouchGrabRuntime::PowerArmorProbeDiagnostics, 2> _powerArmorProbeDiagnostics{};
        std::uint64_t _powerArmorCandidateFrame = 0;
        BodyBoneColliderSet _bodyBoneColliders;
        WeaponCollision _weaponCollision;
        WeaponCollision _secondaryWeaponCollision;
        DynamicWeaponCollisionRuntime _dynamicWeaponCollision;
        DynamicWeaponCollisionRuntime _secondaryDynamicWeaponCollision;
        PhysicsStepDriveCoordinator _generatedBodyStepDrive;
        LooseWeaponCollision _looseWeaponCollision{ LooseWeaponCollision::Pool::Weapons };
        LodgedWeapons _lodgedWeapons;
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
        std::uint32_t _placementReservedHands{};
        bool _placementEquippedHold{}, _placementEquippedRetiring{};
        bool _bipodInputLeft{};
        float _placementScriptWait{};
        equipped_weapon_roster::SlotOneFacts _equippedSlotOne{};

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
