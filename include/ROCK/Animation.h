#pragma once
#include "Abi.h"

// See docs/api/Animation.md.
#pragma pack(push, 8)
namespace rock::api::animation {
    inline constexpr InterfaceId kInterfaceId = InterfaceId::Animation;
    inline constexpr std::uint32_t kMajor = 2;
    inline constexpr std::uint32_t kMinor = 0;
    inline constexpr std::uint32_t kMaxNativeAuthorityOwners = 64;
    inline constexpr std::uint32_t kMaxNativeAuthorityLeaseFrames = 1200;
    inline constexpr std::uint32_t kMaxHandVisualLeaseFrames = 120;
    inline constexpr std::uint32_t kMaxRuntimePublicationLeaseFrames = 120;
    inline constexpr std::uint32_t kMaxPhaseCallbacks = 16;
    inline constexpr std::uint32_t kFingerLocalTransformCount = 15;

    enum class NativeAnimationAuthorityFlag : std::uint32_t
    {
        None = 0,
        Arms = 1u << 0,
        Hands = 1u << 1,
        Weapon = 1u << 2,
        ReloadPose = (1u << 0) | (1u << 1) | (1u << 2),
    };

    enum class NativeAnimationAuthorityStatusFlag : std::uint32_t
    {
        None = 0,
        HookInstalled = 1u << 0,
        RuntimeEnabled = 1u << 1,
        CaptureValid = 1u << 2,
        LocalReloadTestLeaseActive = 1u << 3,
        HookInstallFailed = 1u << 4,
        ThreadMismatch = 1u << 5,
        CaptureFault = 1u << 6,
        RuntimeProviderAvailable = 1u << 7,
    };

    enum class HandVisualAuthorityFlag : std::uint32_t
    {
        None = 0,
        WorldTransform = 1u << 0,
        FingerLocalTransforms = 1u << 1,
    };

    enum class AnimationPhase : std::uint32_t
    {
        BeforeRock = 1,
        AfterRock = 2,
        Complete = 3,
        NativeGraphOutput = 4,
        Presented = 5,
    };

    enum class AnimationPhaseContextFlag : std::uint32_t
    {
        None = 0,
        RockEnabled = 1u << 0,
        ProviderReady = 1u << 1,
        SkeletonReady = 1u << 2,
        MenuBlocking = 1u << 3,
        ConfigBlocking = 1u << 4,
        VisualWritesAllowed = 1u << 5,
    };

    struct AnimationPhaseContext
    {
        std::uint32_t size{ sizeof(AnimationPhaseContext) };
        std::uint32_t version{ 1 };
        AnimationPhase phase{ AnimationPhase::BeforeRock };
        std::uint32_t flags{ 0 };
        std::uint64_t frameIndex{ 0 };
        float deltaSeconds{ 0.0f };
        std::uint32_t worldGeneration{ 0 };
        std::uint32_t skeletonGeneration{ 0 };
        std::uint32_t providerGeneration{ 0 };
    };

    using PhaseCallback = void(ROCK_CALL*)(const AnimationPhaseContext*, void*);

    constexpr std::uint32_t phaseBit(AnimationPhase phase) noexcept { return 1u << static_cast<std::uint32_t>(phase); }
    inline constexpr std::uint32_t kAllPhases = phaseBit(AnimationPhase::BeforeRock) | phaseBit(AnimationPhase::AfterRock) |
        phaseBit(AnimationPhase::Complete) | phaseBit(AnimationPhase::NativeGraphOutput) | phaseBit(AnimationPhase::Presented);

    struct PhaseCallbackRegistration
    {
        std::uint32_t size{ sizeof(PhaseCallbackRegistration) };
        std::uint32_t version{ 1 };
        std::uint32_t phaseMask{ 0 };
        PhaseCallback callback{ nullptr };
        void* userData{ nullptr };
    };

    struct NativeAnimationAuthorityRequest
    {
        std::uint32_t size{ sizeof(NativeAnimationAuthorityRequest) };
        std::uint32_t version{ 1 };
        std::uint32_t flags{ 0 };
        std::uint32_t weaponSlot{ 0 };
        std::uint32_t leaseFrames{ 0 };
        std::uint32_t worldGeneration{ 0 };
        std::uint32_t skeletonGeneration{ 0 };
        std::uint32_t providerGeneration{ 0 };
    };

    struct NativeAnimationAuthorityState
    {
        std::uint32_t size{ sizeof(NativeAnimationAuthorityState) };
        std::uint32_t version{ 1 };
        std::uint32_t activeFlags{ 0 };
        std::uint32_t weaponSlotMask{ 0 };
        std::uint32_t statusFlags{ 0 };
        std::uint32_t activeOwnerCount{ 0 };
        std::uint32_t capturedTransformCount{ 0 };
        std::uint64_t captureSequence{ 0 };
    };

    struct HandVisualAuthorityRequest
    {
        std::uint32_t size{ sizeof(HandVisualAuthorityRequest) };
        std::uint32_t version{ 1 };
        Hand hand{ Hand::None };
        std::uint32_t flags{ 0 };
        std::int32_t priority{ 0 };
        std::uint32_t fingerLocalTransformMask{ 0 };
        Transform worldTransform{};
        Transform fingerLocalTransforms[kFingerLocalTransformCount]{};
        std::uint32_t leaseFrames{ 0 };
        std::uint32_t worldGeneration{ 0 };
        std::uint32_t skeletonGeneration{ 0 };
        std::uint32_t providerGeneration{ 0 };
    };

    struct NativeAnimationRuntimePublication
    {
        std::uint32_t size{ sizeof(NativeAnimationRuntimePublication) };
        std::uint32_t version{ 1 };
        std::uint32_t statusFlags{ 0 };
        std::uint32_t capturedTransformCount{ 0 };
        std::uint64_t captureSequence{ 0 };
        std::uint32_t leaseFrames{ 0 };
        std::uint32_t worldGeneration{ 0 };
        std::uint32_t skeletonGeneration{ 0 };
        std::uint32_t providerGeneration{ 0 };
    };

    enum class Permission : std::uint32_t { Read = 1, Write = 2, Callbacks = 4 };
    inline constexpr std::uint32_t kSupportedPermissions = 7;

    // Game thread unless noted.
    struct Api
    {
        static constexpr InterfaceId interfaceId = kInterfaceId;
        static constexpr std::uint32_t majorVersion = kMajor;
        static constexpr std::uint32_t minorVersion = kMinor;
        Status(ROCK_CALL* setNativeAnimationAuthority)(OwnerToken owner, const NativeAnimationAuthorityRequest* request) noexcept;
        Status(ROCK_CALL* clearNativeAnimationAuthority)(OwnerToken owner) noexcept;
        Status(ROCK_CALL* getNativeAnimationAuthorityState)(OwnerToken owner, NativeAnimationAuthorityState* outState) noexcept;
        Status(ROCK_CALL* setHandVisualAuthority)(OwnerToken owner, const HandVisualAuthorityRequest* request) noexcept;
        Status(ROCK_CALL* clearHandVisualAuthority)(OwnerToken owner, Hand hand) noexcept;
        Status(ROCK_CALL* publishNativeAnimationRuntime)(OwnerToken owner, const NativeAnimationRuntimePublication* publication) noexcept;
        Status(ROCK_CALL* clearNativeAnimationRuntime)(OwnerToken owner) noexcept;
        Status(ROCK_CALL* registerAnimationPhaseCallback)(OwnerToken owner, const PhaseCallbackRegistration* registration, std::uint64_t* outCallbackToken) noexcept;
        Status(ROCK_CALL* unregisterAnimationPhaseCallback)(OwnerToken owner, std::uint64_t callbackToken) noexcept;
        // Any thread.
        Status(ROCK_CALL* getSample)(OwnerToken owner, Sample* outSample) noexcept;
    };
}

#pragma pack(pop)
