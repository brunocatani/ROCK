#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <source_location>
#include <vector>

namespace rock::performance_profiler
{
    enum class Scope : std::uint8_t
    {
        FrameUpdate = 0,
        RuntimePreparation,
        WeaponEquipTransition,
        AuthoredPrimaryGrip,
        InteractionUpdate,
        EquippedWeaponInteraction,
        InteractionFinalize,
        RenderedHandCapture,
        ProviderPublication,
        HandColliderUpdate,
        BodyColliderUpdate,
        GeneratedColliderPhysicsFlush,
        WeaponCollision,
        WeaponCollisionTransforms,
        WeaponContactProbe,
        WeaponEmitterRefresh,
        WeaponIdentityRead,
        WeaponVisualObservation,
        GeneratedBodyContactRegistry,
        WeaponColliderBuild,
        WeaponColliderCreate,
        WeaponGapDecomposition,
        WeaponMeshExtraction,
        WeaponPointFitting,
        WeaponGapColliderBuild,
        WeaponGapColliderCreate,
        TwoHandedGripStart,
        EquippedWeaponFingerPoseCapture,
        EquippedWeaponFingerTriangleSelection,
        SupportGripSuppression,
        SelectionCasts,
        DynamicHandCollisionFrame,
        DynamicHandCollisionPhysicsDrive,
        DynamicHandCollisionPostSolve,
        DebugOverlayPublish,
        DebugOverlayRender,
        ContactResolve,
        NativeContactCallback,
        NativeMeleeCallback,
        NativeMeleeDispatch,
        GrabAcquisitionBodyScan,
        GrabAcquisitionActivePrep,
        GrabMeshExtraction,
        GrabHeldObjectUpdate,
        GrabAuthorityFlush,
        FramePrelude,
        FrameBeginPreparation,
        WeaponPresentation,
        FinalPresentation,
        HandFrameResolve,
        HandBoneCapture,
        BodyBoneCapture,
        FingerBoneCapture,
        SelectionHitProcessing,
        PhysicsSystemBodyScan,
        NativePlayerRefresh,
        NativePlayerPairFilter,
        HeldSceneWriter,
        ProviderFrameDispatch,
        ProviderFrameConsumer,
        ProviderAnimationDispatch,
        ProviderAnimationConsumer,
        NativeWorldReadWait,
        CallbackQuiescenceWait,
        NearbyDampingWait,
        NativeIdleGripHarvest,
        UnattributedMemoryQueries,
        GrabAcquisition,
        GrabSurfaceResolution,
        GrabFingerSolve,
        GrabFingerIndexBuild,
        GrabFingerPadProbes,
        NativePhysicsUpdate,
        NativePhysicsCollideInterval,
        NativePhysicsSolveInterval,
        GrabSelectionValidation,
        GrabBodyPreparation,
        GrabProxyPreparation,
        GrabMeshCapturePreparation,
        GrabBodyResolution,
        GrabResolvedBodyCapture,
        GrabPivotEvidence,
        GrabPinchPocket,
        GrabCommitPreparation,
        GrabBodyFrameCapture,
        GrabSeatCapture,
        GrabFrozenCommit,
        GrabPostFreeze,
        GrabConstraintCommit,
        GrabLocalTriangleCapture,
        GrabTriangleSelection,
        MeshStaticExtraction,
        MeshDynamicExtraction,
        MeshSkinnedExtraction,
        MeshPointQuery,
        MeshDirectionalQuery,
        GrabMeshQueryIndexBuild,
        NativeSimulationPairFilter,
        NativePairProfileBatch,
        NativeImpactListener,
        NativeImpactDispatch,
        NativeImpactConsumer,
        NativeImpactManifoldObserve,
        RagdollComponentRead,
        RagdollBodyRefresh,
        GrabAuthoredPreparation,
        GrabProbeContact,
        GrabProbeMeshRead,
        GrabProbeIndex,
        GrabProbeSolve,
        GrabLibraryPose,
        EquippedGripController,
        EquippedGripScopeFrames,
        EquippedGripActivation,
        EquippedGripSolve,
        EquippedGripVisualReturn,
        EquippedNativeScopeRead,
        EquippedNativeScopeAnchor,
        WeaponProbePoseCapture,
        WeaponSourcePoseUpdate,
        WeaponCompoundPoseUpdate,
        WeaponKinematicDrive,
        WeaponDynamicDrive,
        LooseWeaponCollision,
        LooseWeaponLayerRepair,
        FinalizeGrabInput,
        FinalizeHeldObjects,
        FinalizeHandFeedback,
        FinalizeConsumers,
        FinalizeHandoff,
        EquippedObserve,
        EquippedRouting,
        EquippedContacts,
        EquippedGripStart,
        EquippedGripUpdate,
        EquippedStashDrop,
        EquippedPublish,
        PresentedHandPoseCapture,
        FinalPoseCommit,
        PresentationPublish,
        FlushHands,
        FlushBody,
        FlushWeapons,
        FlushDynamicHands,
        FlushConsumers,
        FinalizeSelection,
        FinalizeContacts,
        HeldLooseWeapons,
        HeldObjectRest,
        HeldExclusions,
        PrepSettings,
        PrepRuntimeState,
        PrepGates,
        HarvestGraphHolderStart,
        HarvestSubgraphRequest,
        HarvestClipSample,
        HarvestLoadPoll,
        HarvestJobRelease,
        HarvestWarmRelease,
        HarvestSubgraphRelease,
        HarvestHolderDestroy,
        Count
    };

    enum class Counter : std::uint8_t
    {
        WeaponRebuildQueued = 0,
        WeaponRebuildCanceled,
        WeaponRebuildCompleted,
        WeaponRebuildVisualRootDeferred,
        WeaponRebuildVisualStableWait,
        WeaponRebuildVisualSourceUnavailableRetained,
        WeaponRebuildVisualSourceUnavailableRetainExpired,
        WeaponRebuildReasonDriveRequested,
        WeaponRebuildReasonKeyChanged,
        WeaponRebuildReasonMissingBodies,
        WeaponKeyChangeVisualOnly,
        WeaponKeyChangeIdentityOnly,
        WeaponKeyChangeVisualAndIdentity,
        GrabAcquisitionCachePrewarm,
        GrabAcquisitionCacheHit,
        GrabAcquisitionCacheMiss,
        GrabAcquisitionCacheInvalidated,
        NativeMeleeRockPartnerDropped,
        NativeMeleeDecodeFailed,
        NativeReadRangeRejected,
        NativeWriteRangeRejected,
        PhysicsTimingSubstepsIncreased,
        GrabAcquisitionPeerHeld,
        GrabAcquisitionEquippedTransfer,
        GrabAcquisitionSucceeded,
        GrabSingleBodyVisualOwnerAccepted,
        GrabAuthoredPositionsOnly,
        GrabAuthoredArrivalDynamicFallback,
        GrabAuthoredSurfaceWorkSkipped,
        GrabAuthoredSurfaceWorkRequired,
        GrabAuthoredPreparationInvalidated,
        WeaponProbeFramesEnabled,
        WeaponProbeFramesSkipped,
        WeaponProbePoseBatches,
        WeaponProbeBatchReuses,
        ContactPairBatchTruncated,
        NativeWeaponSelfPairsRejected,
        NativeWeaponOwnerUnresolved,
        NativeWeaponOwnerResolvedOther,
        Count
    };

    enum class ValueMetric : std::uint8_t
    {
        WeaponBuildVisibleTriShapes = 0,
        WeaponBuildGeneratedSources,
        WeaponBuildBodiesCreated,
        WeaponBuildTransientReloadSources,
        WeaponBuildBodyCount,
        WeaponBuildGapMode,
        WeaponBuildConvexes,
        WeaponBuildPoints,
        GrabAcquisitionVisitedNodes,
        GrabAcquisitionCollisionObjects,
        GrabAcquisitionBodyIds,
        GrabMeshTriangles,
        EquippedWeaponFingerPoseSourceTriangles,
        EquippedWeaponFingerPoseSelectedTriangles,
        EquippedWeaponFingerSelectionMeasuredTriangles,
        EquippedWeaponFingerSelectionNodeVisits,
        EquippedWeaponFingerPoseSpatialNodeVisits,
        EquippedWeaponFingerPoseTriangleTests,
        NativeMeleeCallbacksPerFrame,
        RenderedSkeletonBones,
        ControllerSkeletonBones,
        SelectionRawHits,
        PhysicsOriginalSubsteps,
        PhysicsRequestedSubsteps,
        PhysicsCompletedSubsteps,
        PhysicsRawDeltaMicroseconds,
        GeneratedHandBodies,
        GeneratedBodyBodies,
        GeneratedWeaponBodies,
        FingerPadCandidateTriangles,
        FingerPadTriangleTests,
        GrabMeshStaticTriangles,
        GrabMeshDynamicTriangles,
        GrabMeshSkinnedTriangles,
        GrabMeshCaptureAttempts,
        GrabMeshPayloadBytes,
        MeshPointQueryTriangles,
        MeshDirectionalQueryTriangles,
        MeshPointQueryTriangleTests,
        GrabTriangleSelectionTests,
        MeshStaticVerticesTransformed,
        SimulationPairsInput,
        SimulationPairsNative,
        SimulationPairsKept,
        RagdollSystemBodies,
        RagdollSystemConstraints,
        RagdollConnectedBodies,
        MeshSkinnedVerticesSource,
        MeshSkinnedVerticesEvaluated,
        MeshSkinnedBonesSource,
        MeshSkinnedBonesEvaluated,
        WeaponProbePoseParts,
        WeaponProbeBoundsCandidates,
        WeaponProbeSurfaceCandidates,
        WeaponColliderDriveBodies,
        Count
    };

    void refreshSettings(bool enabled, int logIntervalFrames, int warmupFrames) noexcept;
    bool enabled() noexcept;

    void setDevBenchCollection(bool on) noexcept;

    struct WindowScope
    {
        const char* name;
        std::uint64_t samples;
        std::uint64_t events;
        double totalMs;
        double maxMs;
    };

    struct WindowCounter
    {
        const char* name;
        std::uint64_t count;
    };

    struct WindowValue
    {
        const char* name;
        std::uint64_t samples;
        std::uint64_t total;
        std::uint64_t max;
    };

    struct DevBenchWindow
    {
        double windowMs{ 0.0 };
        std::uint64_t frames{ 0 };
        bool collecting{ false };
        bool logging{ false };
        std::vector<WindowScope> scopes;
        std::vector<WindowCounter> counters;
        std::vector<WindowValue> values;
    };

    DevBenchWindow readDevBenchWindow(bool reset);
    void beginFrame() noexcept;
    void endFrame() noexcept;
    void addEventCount(Scope scope, std::uint64_t count = 1) noexcept;
    void addCounter(Counter counter, std::uint64_t count = 1) noexcept;
    void observeValue(ValueMetric metric, std::uint64_t value) noexcept;
    struct ContactPair;
    enum class ContactStage : std::uint8_t;
    void observeContactPair(ContactPair pair, ContactStage stage) noexcept;

    enum class MemoryQueryKind : std::uint8_t
    {
        Read,
        Write
    };

    struct MemoryQuerySample
    {
        std::uint64_t startTicks{ 0 };
        Scope scope{ Scope::UnattributedMemoryQueries };
        bool active{ false };
    };

    MemoryQuerySample beginMemoryQuery() noexcept;
    void endMemoryQuery(MemoryQuerySample sample, MemoryQueryKind kind) noexcept;

    void countGuardedRead(const std::source_location& site) noexcept;

    struct IntervalSample
    {
        std::uint64_t startTicks{ 0 };
        std::uint64_t generation{ 0 };
    };

    IntervalSample beginInterval() noexcept;
    bool endInterval(Scope scope, IntervalSample& sample) noexcept;

    class ScopedTimer
    {
    public:
        explicit ScopedTimer(Scope scope) noexcept;
        ~ScopedTimer();

        ScopedTimer(const ScopedTimer&) = delete;
        ScopedTimer& operator=(const ScopedTimer&) = delete;
        ScopedTimer(ScopedTimer&&) = delete;
        ScopedTimer& operator=(ScopedTimer&&) = delete;

        void stop() noexcept;

    private:
        Scope _scope{ Scope::Count };
        std::uint64_t _startTicks{ 0 };
        bool _active{ false };
        // Value, not pointer to stack timer: SEH recovery can bypass C++ unwinding.
        Scope _parentScope{ Scope::UnattributedMemoryQueries };
    };

    enum class ConsumerKind : std::uint8_t
    {
        Frame,
        Animation
    };

    class ConsumerTimer
    {
    public:
        ConsumerTimer(ConsumerKind kind, const void* callback) noexcept;
        ~ConsumerTimer();

        ConsumerTimer(const ConsumerTimer&) = delete;
        ConsumerTimer& operator=(const ConsumerTimer&) = delete;
        ConsumerTimer(ConsumerTimer&&) = delete;
        ConsumerTimer& operator=(ConsumerTimer&&) = delete;

    private:
        std::uint64_t _key{ 0 };
        std::uint64_t _startTicks{ 0 };
    };
}
