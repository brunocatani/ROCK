#pragma once

#include <ROCK/Grab.h>

#include "physics-interaction/hand/DynamicHandCollisionFeedbackPolicy.h"
#include "physics-interaction/hand/DynamicHandCollisionTelemetry.h"
#include "physics-interaction/hand/DynamicHandSurfaceContactState.h"
#include "physics-interaction/hand/DynamicHandTwinTargets.h"
#include "physics-interaction/hand/SurfaceFingerCollisionPolicy.h"
#include "physics-interaction/native/havok/BethesdaPhysicsBody.h"
#include "physics-interaction/native/havok/GeneratedKeyframedBodyDrive.h"
#include "physics-interaction/native/havok/HavokCompoundShapeBuilder.h"
#include "physics-interaction/native/havok/HavokPairCollisionFilter.h"
#include "physics-interaction/native/havok/HavokPhysicsTiming.h"
#include "physics-interaction/native/havok/PhysicsCallbackQuiescenceGate.h"

#include "RE/Havok/hknpShape.h"
#include "RE/Havok/hknpWorld.h"
#include "RE/NetImmerse/NiTransform.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>

namespace RE
{
    class NiCollisionObject;
}

namespace rock
{
    class BodyBoneColliderSet;
    class Hand;
    enum class HandState : std::uint8_t;
    struct PhysicsFrameContext;
    struct HandFrameInput;

    class DynamicHandCollisionRuntime
    {
    public:
        explicit DynamicHandCollisionRuntime(const contact_clock::ContactClock& contactClock) noexcept :
            _surfaceContacts(contactClock)
        {}

        static constexpr std::size_t kPalmSlot = dynamic_hand_collision_telemetry::kPalmSlot;
        static constexpr std::size_t kFirstForearmSlot = dynamic_hand_collision_telemetry::kFirstForearmSlot;
        static constexpr std::size_t kBodiesPerHand = dynamic_hand_collision_telemetry::kBodiesPerHand;

        void setPhysicsCallbackGate(PhysicsCallbackQuiescenceGate* gate) { _physicsCallbackGate = gate; }

        void updateFrame(const PhysicsFrameContext& frame, bool physicsWritesAllowed, const Hand& rightHand,
            const Hand& leftHand, const BodyBoneColliderSet& bodyBoneColliders, bool rightHandWeaponOwned,
            bool leftHandWeaponOwned, std::uint32_t dynamicWeaponBodyId, bool rightVisualReturnActive,
            bool leftVisualReturnActive);
        void flushPendingPhysicsDrive(RE::hknpWorld* world, const havok_physics_timing::PhysicsTimingSample& timing);
        void finalizePose(const PhysicsFrameContext& frame, const Hand& rightHand, const Hand& leftHand,
            const BodyBoneColliderSet& bodyBoneColliders);
        // Physics thread (after-solve): detects contact against commanded target, publishes depth against pre-limit target.
        void samplePostSolveDeviations(RE::hknpWorld* world, const havok_physics_timing::PhysicsTimingSample& timing);
        void retireAll(void* bhkWorld);
        void refreshCollisionFilters(RE::hknpWorld* world);
        void reset();
        [[nodiscard]] bool getTelemetrySnapshot(dynamic_hand_collision_telemetry::Snapshot& outSnapshot) const;

        [[nodiscard]] bool isTransitionCollisionSuppressedAtomic() const
        {
            return _transitionCollisionSuppressedAtomic.load(std::memory_order_acquire);
        }

        [[nodiscard]] std::uint32_t proxyBodyIdAtomic(bool isLeft) const
        {
            return _hands[isLeft ? 1 : 0].bodies[0].bodyIdAtomic.load(std::memory_order_acquire);
        }

        [[nodiscard]] dynamic_hand_collision_telemetry::HapticEvents consumeHapticEvents();

        struct DynamicBodyContactSource
        {
            bool valid{ false };
            bool isLeft{ false };
            std::uint8_t slot{ 0 };
            std::uint32_t bodyId{ hand_semantic_contact_state::kInvalidBodyId };
        };

        [[nodiscard]] bool tryClassifyDynamicBodyContactSourceAtomic(std::uint32_t bodyId, std::uint32_t shapeKey,
            DynamicBodyContactSource& outSource) const noexcept;
        void recordDynamicBodyContactCallback(const DynamicBodyContactSource& source, bool otherIsHand,
            bool otherIsWeapon) noexcept;

        [[nodiscard]] static bool classifySurfaceContactSource(const DynamicBodyContactSource& bodySource,
            dynamic_hand_surface_contact_state::ContactSource& outSource) noexcept;
        void recordSurfaceContactCallback(const dynamic_hand_surface_contact_state::ContactSource& source,
            std::uint32_t otherBodyId, const hand_semantic_contact_state::SemanticContactVector* contactPointGame,
            const hand_semantic_contact_state::SemanticContactVector* contactNormalGame) noexcept;
        void recordSurfaceManifoldProcessedCallback(const dynamic_hand_surface_contact_state::ContactSource& source,
            std::uint32_t otherBodyId, bool otherLayerRead, std::uint32_t otherLayer,
            const hand_semantic_contact_state::SemanticContactVector* contactPointGame = nullptr,
            const hand_semantic_contact_state::SemanticContactVector* contactNormalGame = nullptr) noexcept;
        [[nodiscard]] hand_semantic_contact_state::SemanticContactCollection collectFreshSurfaceContacts(bool isLeft,
            float maximumAgeSeconds) const noexcept;

        enum class SurfaceLatchFailure : std::uint8_t
        {
            None,
            PrerequisiteUnavailable,
            ContactSourceMismatch,
            HandTransformUnavailable,
            TargetTransformUnavailable,
            SourceProxyUnavailable,
        };

        struct SurfaceLatchPresentation
        {
            RE::NiTransform handWorld{};
            RE::NiPoint3 meshAnchorWorld{};
            RE::NiPoint3 meshNormalWorld{};
            float shellToMeshDistanceGameUnits = 0.0f;
            bool valid = false;
            std::uint32_t animatedReferenceFormId = 0;
            std::uint32_t animatedReferenceNativeHandle = 0;
            api::PowerArmorPoint animatedPoint{};
        };

        [[nodiscard]] bool beginSurfaceLatch(const dynamic_hand_surface_contact_state::ContactSource& source,
            std::uint32_t targetBodyId, RE::hknpWorld* world, const SurfaceLatchPresentation* presentation = nullptr,
            SurfaceLatchFailure* outFailure = nullptr);
        void endSurfaceLatch(bool isLeft) noexcept;
        [[nodiscard]] bool isSurfaceLatchActive(bool isLeft) const noexcept;
        [[nodiscard]] bool isSurfaceLatchMeshAuthoritative(bool isLeft) const noexcept;
        [[nodiscard]] bool getLastPresentedHandWorld(bool isLeft, RE::NiTransform& outHandWorld) const noexcept;

        [[nodiscard]] RE::hknpBodyId proxyBodyIdForDebug(bool isLeft, std::size_t bodyIndex) const
        {
            if (bodyIndex != 0) {
                return RE::hknpBodyId{ 0x7FFF'FFFF };
            }
            const auto& slot = _hands[isLeft ? 1u : 0u].bodies[0];
            return slot.created ? slot.body.getBodyId() : RE::hknpBodyId{ 0x7FFF'FFFF };
        }

    private:
        struct PhysicsTelemetrySample
        {
            RE::NiPoint3 requestedTargetWorldGame{};
            RE::NiPoint3 liveBodyWorldGame{};
            bool valid = false;
            bool contactActive = false;
            bool worldContactActive = false;
        };

        // Odd/even sequence seqlock written by physics thread, read by main thread.
        struct AtomicPhysicsTelemetry
        {
            std::atomic<std::uint64_t> sequence{ 0 };
            std::atomic<float> requestedX{ 0.0f };
            std::atomic<float> requestedY{ 0.0f };
            std::atomic<float> requestedZ{ 0.0f };
            std::atomic<float> liveX{ 0.0f };
            std::atomic<float> liveY{ 0.0f };
            std::atomic<float> liveZ{ 0.0f };
            std::atomic<bool> valid{ false };
            std::atomic<bool> contactActive{ false };
            std::atomic<bool> worldContactActive{ false };
        };

        struct ProxySlot
        {
            BethesdaPhysicsBody body{};
            RE::hknpShape* shape = nullptr;
            GeneratedKeyframedBodyDriveState driveState{};
            RE::hknpWorld* createdWorld = nullptr;
            void* createdBhkWorld = nullptr;
            std::uint64_t createdGeometryGeneration = 0;
            bool created = false;
            std::atomic<std::uint32_t> bodyIdAtomic{ hand_semantic_contact_state::kInvalidBodyId };
            bool droveThisSubstep = false;
            RE::NiTransform requestedTargetWorld{};
            RE::NiPoint3 lastPostSolveDeviationGame{};
            bool lastPostSolveDeviationValid = false;
            RE::NiPoint3 droveTargetVelocityGameUnitsPerSecond{};
            bool droveTargetVelocityValid = false;
            bool droveRecoveryTeleport = false;
            // Dwell prevents wall-fighting limit cycles (teleport -> ejection -> re-teleport).
            float divergenceDwellSeconds = 0.0f;
            std::atomic<bool> teleportedAtomic{ false };
            std::atomic<bool> rebuildRequestedAtomic{ false };
            AtomicPhysicsTelemetry physicsTelemetry{};
        };

        struct HandSlots
        {
            struct SurfaceFingerResponse
            {
                std::array<RE::NiPoint3, hand_collider_semantics::kHandFingerRoleCount> baselineCentersInHand{};
                std::array<RE::NiPoint3, hand_collider_semantics::kHandFingerRoleCount> closingProbeTravelInHand{};
                std::array<RE::NiPoint3, hand_collider_semantics::kHandFingerRoleCount> openingProbeTravelInHand{};
                std::array<float, hand_collider_semantics::kHandFingerCount> baselineOpenValues{ 1.0f, 1.0f, 1.0f, 1.0f,
                    1.0f };
                std::array<float, hand_collider_semantics::kHandFingerCount> currentOpenValues{ 1.0f, 1.0f, 1.0f, 1.0f,
                    1.0f };
                std::array<std::int8_t, hand_collider_semantics::kHandFingerCount> lastDirections{};
                std::uint32_t lastHelpfulDynamicSlotMask = 0;
                float noContactSeconds = 0.0f;
                bool active = false;
                bool posePublished = false;
            };

            struct SurfaceLatch
            {
                bool active = false;
                std::uint32_t animatedReferenceFormId = 0;
                std::uint32_t animatedReferenceNativeHandle = 0;
                api::PowerArmorPoint animatedPoint{};
                RE::NiAVObject* animatedRootIdentity = nullptr;
                std::uint32_t targetBodyId = hand_semantic_contact_state::kInvalidBodyId;
                RE::hknpBody* targetBodyIdentity = nullptr;
                RE::NiCollisionObject* targetCollisionIdentity = nullptr;
                RE::NiTransform handInTargetBody{};
                RE::NiTransform lastHandWorld{};
                std::array<RE::NiTransform, kBodiesPerHand> proxyInTargetBody{};
                std::array<RE::NiTransform, kBodiesPerHand> lastProxyWorld{};
                std::array<bool, kBodiesPerHand> proxyRelationshipValid{};
                RE::NiPoint3 meshAnchorWorld{};
                RE::NiPoint3 meshNormalWorld{};
                RE::NiPoint3 meshAnchorInTargetBody{};
                RE::NiPoint3 meshNormalInTargetBody{};
                float shellToMeshDistanceGameUnits = 0.0f;
                bool meshAuthoritative = false;
                bool posePublished = false;
            };

            std::array<ProxySlot, kBodiesPerHand> bodies{};
            havok_compound_shape_builder::DynamicCompoundShape compoundShape{};
            std::mutex compoundPoseMutex{};
            std::array<havok_compound_shape_builder::ChildTransform, kBodiesPerHand> pendingCompoundChildTransforms{};
            std::array<RE::NiTransform, kBodiesPerHand> childInCompound{};
            std::array<RE::NiTransform, kBodiesPerHand> consumedChildInCompound{};
            std::uint64_t queuedCompoundPoseSequence = 0;
            std::uint64_t consumedCompoundPoseSequence = 0;
            std::uint64_t compoundGeometryGeneration = 0;
            RE::NiPoint3 appliedDeviation{};
            bool visualActive = false;
            std::uint64_t poseFrame = 0;
            RE::NiTransform lastPresentedHandWorld{};
            bool lastPresentedHandWorldValid = false;
            SurfaceLatch surfaceLatch{};
            SurfaceFingerResponse surfaceFingerResponse{};
            float teleportRecoverySecondsRemaining = 0.0f;
            bool physicsContactActive = false;
            std::atomic<std::uint64_t> contactEntrySequenceAtomic{ 0 };
            std::atomic<float> contactEntryApproachSpeedAtomic{ 0.0f };
            std::atomic<std::uint32_t> contactEntryMaskAtomic{ 0 };
            std::atomic<std::uint32_t> pendingOtherHandContactMaskAtomic{ 0 };
            std::atomic<std::uint32_t> pendingWeaponContactMaskAtomic{ 0 };
            std::atomic<std::uint32_t> pendingSolverContactMaskAtomic{ 0 };
            std::atomic<std::uint32_t> pendingWorldContactMaskAtomic{ 0 };
            std::uint32_t retainedSolverContactMask = 0;
            std::uint32_t retainedWorldContactMask = 0;
            std::array<float, kBodiesPerHand> solverContactRetentionSeconds{};
            std::array<float, kBodiesPerHand> worldContactRetentionSeconds{};
            std::uint32_t otherHandContactMask{ 0 };
            std::uint32_t weaponContactMask{ 0 };
            std::uint8_t otherHandContactGraceFrames{ 0 };
            std::uint8_t weaponContactGraceFrames{ 0 };
            dynamic_hand_collision_feedback::ContactPulseState hapticState{};
        };

        bool ensureHandCreated(HandSlots& handSlots, bool isLeft, const PhysicsFrameContext& frame, const Hand& hand,
            const BodyBoneColliderSet& bodyBoneColliders,
            const std::array<const dynamic_hand_twin::TwinSlotFrame*, kBodiesPerHand>& twinFrames,
            const RE::NiTransform& compoundRootTarget, const std::array<RE::NiTransform, kBodiesPerHand>& driveTargets,
            std::uint64_t geometryGeneration);
        [[nodiscard]] bool queueCompoundPose(HandSlots& handSlots, const RE::NiTransform& compoundRootTarget,
            const std::array<RE::NiTransform, kBodiesPerHand>& driveTargets);
        void retireSlot(ProxySlot& slot, void* bhkWorld);
        void retireHand(HandSlots& handSlots, void* bhkWorld, bool isLeft);
        void clearVisual(HandSlots& handSlots, bool isLeft);
        void clearSurfaceFingerResponse(HandSlots& handSlots, bool isLeft);
        void applySurfaceLatchPose(HandSlots& handSlots, bool isLeft);
        void clearSurfaceLatchPose(HandSlots& handSlots, bool isLeft);
        [[nodiscard]] bool captureSurfaceFingerResponse(HandSlots& handSlots, bool isLeft, HandState handState,
            const RE::NiTransform& rawHandWorld, const dynamic_hand_twin::TwinTargets& handTwins);
        [[nodiscard]] std::uint32_t updateSurfaceFingerResponse(HandSlots& handSlots, bool isLeft, HandState handState,
            const RE::NiTransform& rawHandWorld, const dynamic_hand_twin::TwinTargets& handTwins,
            const dynamic_hand_collision_telemetry::HandSample& handTelemetry, float deltaSeconds);
        void applyWeaponOwnershipCollisionSuppression(RE::hknpWorld* world, bool rightHandWeaponOwned,
            bool leftHandWeaponOwned);
        void applyTransitionCollisionSuppression(RE::hknpWorld* world, bool suppressCollision);
        static void publishPhysicsTelemetry(ProxySlot& slot, const PhysicsTelemetrySample& sample);
        [[nodiscard]] static bool readPhysicsTelemetry(const ProxySlot& slot, PhysicsTelemetrySample& outSample);
        static void clearPhysicsContactState(ProxySlot& slot);
        void updateHandHaptic(HandSlots& handSlots, dynamic_hand_collision_telemetry::HandSample& handTelemetry,
            bool authorityAllowsFeedback, float deltaSeconds);

        std::array<HandSlots, 2> _hands{};
        dynamic_hand_surface_contact_state::State _surfaceContacts;
        std::atomic<std::uint64_t> _surfaceImpulsePairSequenceAtomic{ 0 };
        std::atomic<std::uint64_t> _surfaceProcessedPairSequenceAtomic{ 0 };
        std::atomic<std::uint64_t> _surfaceEligiblePairSequenceAtomic{ 0 };
        std::atomic<std::uint64_t> _surfaceContactPublishSequenceAtomic{ 0 };
        dynamic_hand_collision_telemetry::Snapshot _telemetrySnapshot{};
        dynamic_hand_collision_telemetry::HapticEvents _pendingHapticEvents{};
        std::uint64_t _telemetryUpdateSequence = 0;
        std::uint32_t _logCounter = 0;
        PhysicsCallbackQuiescenceGate* _physicsCallbackGate = nullptr;
        bool _transitionCollisionSuppressed = false;
        std::atomic<bool> _transitionCollisionSuppressedAtomic{ false };
        std::array<bool, 2> _weaponOwnershipCollisionSuppressed{};
        std::atomic<std::uint32_t> _desiredWeaponBodyIdAtomic{ hand_semantic_contact_state::kInvalidBodyId };
        std::array<std::atomic<bool>, 2> _weaponOwnedAtomic{};
        std::atomic<bool> _pairFilterReadyAtomic{ false };
        std::array<std::atomic<std::uint32_t>, 2> _suppressedWeaponPairCountAtomic{};
        HavokPairCollisionLeaseSet _weaponPairLeases{};
    };
}
