#pragma once
#include "Abi.h"

// See docs/api/Input.md.
#pragma pack(push, 8)
namespace rock::api::input {
    inline constexpr InterfaceId kInterfaceId = InterfaceId::Input;
    inline constexpr std::uint32_t kMajor = 2;
    inline constexpr std::uint32_t kMinor = 1;
    inline constexpr std::uint32_t kMaxSuppressions = 32;
    inline constexpr std::uint32_t kMaxSuppressionLeaseFrames = 120;
    inline constexpr std::uint32_t kMaxWeaponInputLeaseFrames = 120;

    enum class HandInputSuppressionFlag : std::uint32_t
    {
        None = 0,
        SuppressNormalGrabPress = 1u << 0,
        SuppressGrabRelease = 1u << 1,
        SuppressHeldWeaponTriggerEquip = 1u << 2,
        SuppressGameplayCandidates = 1u << 3,
        SuppressOpenVrGameInput = 1u << 4,
        SuppressNativeVats = 1u << 5,
        SuppressNativeVans = 1u << 6,
        SuppressGrenadeQuickDraw = 1u << 7,
        ReserveTriggerGripChord = 1u << 8,
        ReserveButtonChord = 1u << 9,
        SuppressConfigModeChord =
            static_cast<std::uint32_t>(SuppressNormalGrabPress) |
            static_cast<std::uint32_t>(SuppressGrabRelease) |
            static_cast<std::uint32_t>(SuppressHeldWeaponTriggerEquip) |
            static_cast<std::uint32_t>(SuppressGameplayCandidates),
    };

    enum class InputAvailabilityReason : std::uint32_t
    {
        Available = 0,
        HookNotSampled = 1,
        BlockingMenu = 2,
        ReleaseToRearm = 3,
        InvalidButton = 4,
    };

    enum class LogicalInputAction : std::uint32_t
    {
        Jump = 1,
        PalmWheel = 2,
    };

    enum class SuppressionInvalidationReason : std::uint32_t
    {
        None = 0,
        Expired = 1,
        GenerationChanged = 2,
        OwnerUnregistered = 3,
        ProviderLost = 4,
        ExplicitClear = 5,
        CallbackFault = 6,
    };

    enum class NativeInputContextFlag : std::uint32_t
    {
        Available = 1u << 0,
        MenuActive = 1u << 1,
        PrimaryActivationTarget = 1u << 2,
    };

    // chordButtons[0] = left wand, [1] = right wand (OpenVR button bitmasks).
    struct HandInputSuppressionRequest
    {
        std::uint32_t size{ sizeof(HandInputSuppressionRequest) };
        std::uint32_t version{ 1 };
        Hand hand{ Hand::None };
        std::uint32_t flags{ 0 };
        std::uint32_t leaseFrames{ 0 };
        std::uint32_t worldGeneration{ 0 };
        std::uint32_t skeletonGeneration{ 0 };
        std::uint32_t providerGeneration{ 0 };
        std::uint64_t chordButtons[2]{};
    };

    struct HandInputSuppressionState
    {
        std::uint32_t size{ sizeof(HandInputSuppressionState) };
        std::uint32_t version{ 1 };
        Sample sample{};
        std::uint64_t leaseFrameIndex{ 0 };
        std::uint64_t callerExpiresAfterFrame{ 0 };
        Hand hand{ Hand::None };
        std::uint32_t callerFlags{ 0 };
        std::uint32_t effectiveFlags{ 0 };
        std::uint32_t callerLeaseActive{ 0 };
        std::uint32_t callerRemainingFrames{ 0 };
        SuppressionInvalidationReason lastInvalidationReason{ SuppressionInvalidationReason::None };
    };

    struct RawWandButtonState
    {
        std::uint32_t size{ sizeof(RawWandButtonState) };
        std::uint32_t version{ 1 };
        std::uint32_t available{ 0 };
        std::uint32_t held{ 0 };
        std::uint64_t sampleSequence{ 0 };
        std::uint32_t sampleAgeMilliseconds{ 0 };
        InputAvailabilityReason availabilityReason{ InputAvailabilityReason::HookNotSampled };
    };

    struct LogicalInputActionState
    {
        std::uint32_t size{ sizeof(LogicalInputActionState) };
        std::uint32_t version{ 1 };
        Sample sample{};
        std::uint64_t sampleSequence{ 0 };
        std::uint64_t pressSequence{ 0 };
        LogicalInputAction action{ LogicalInputAction::Jump };
        std::uint32_t available{ 0 };
        std::uint32_t held{ 0 };
        InputAvailabilityReason availabilityReason{ InputAvailabilityReason::HookNotSampled };
        std::uint32_t sampleAgeMilliseconds{ 0 };
    };

    // Bits 0 and 1 retired; never reuse.
    enum class PlacementClickFlag : std::uint32_t { RightInputReserved = 4, LeftInputReserved = 8 };

    struct PlacementClickState
    {
        std::uint32_t size{ sizeof(PlacementClickState) };
        std::uint32_t version{ 1 };
        std::uint32_t flags{ 0 };
        Sample sample{};
    };

    enum class ReloadGestureFlag : std::uint32_t
    {
        BlockFire = 1u << 0,
        GameplayPriority = 1u << 1,
        KeepAcceptNative = 1u << 2,
    };

    struct ReloadGestureRequest
    {
        std::uint32_t size{ sizeof(ReloadGestureRequest) };
        std::uint32_t version{ 1 };
        std::uint32_t weaponSlot{ 0 };
        std::uint32_t weaponFormId{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        Sample sample{};
        Hand hand{ Hand::None };
        std::uint32_t leaseFrames{ 2 };
        std::uint32_t flags{ 0 };
    };

    struct ReloadGestureState
    {
        std::uint32_t size{ sizeof(ReloadGestureState) };
        std::uint32_t version{ 1 };
        OwnerToken owner{ 0 };
        std::uint64_t tapSequence{ 0 };
        std::uint64_t expiresAfterFrame{ 0 };
        Sample sample{};
        std::uint32_t active{ 0 };
        Hand hand{ Hand::None };
        std::uint32_t held{ 0 };
        std::uint32_t scopeHeld{ 0 };
        std::uint32_t weaponSlot{ 0 };
    };

    struct SupportTriggerRequest
    {
        std::uint32_t size{ sizeof(SupportTriggerRequest) };
        std::uint32_t version{ 1 };
        std::uint32_t weaponSlot{ 0 };
        std::uint32_t weaponFormId{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        Sample sample{};
        Hand hand{ Hand::None };
        std::uint32_t leaseFrames{ 2 };
    };

    struct SupportTriggerState
    {
        std::uint32_t size{ sizeof(SupportTriggerState) };
        std::uint32_t version{ 1 };
        OwnerToken owner{ 0 };
        std::uint64_t pressSequence{ 0 };
        std::uint64_t expiresAfterFrame{ 0 };
        Sample sample{};
        std::uint32_t active{ 0 };
        Hand hand{ Hand::None };
        std::uint32_t held{ 0 };
        std::uint32_t weaponSlot{ 0 };
    };

    enum class Permission : std::uint32_t { Read = 1, Write = 2 };
    inline constexpr std::uint32_t kSupportedPermissions = 3;

    // Game thread unless noted.
    struct Api
    {
        static constexpr InterfaceId interfaceId = kInterfaceId;
        static constexpr std::uint32_t majorVersion = kMajor;
        static constexpr std::uint32_t minorVersion = kMinor;
        Status(ROCK_CALL* setHandInputSuppression)(OwnerToken owner, const HandInputSuppressionRequest* request) noexcept;
        Status(ROCK_CALL* clearHandInputSuppression)(OwnerToken owner, Hand hand) noexcept;
        Status(ROCK_CALL* getHandInputSuppressionState)(OwnerToken owner, Hand hand, HandInputSuppressionState* outState) noexcept;
        Status(ROCK_CALL* getRawWandButtonState)(OwnerToken owner, Hand hand, std::uint32_t buttonId, RawWandButtonState* outState) noexcept;
        Status(ROCK_CALL* getRawWandThumbstick)(OwnerToken owner, Hand hand, float* outX, float* outY) noexcept;
        Status(ROCK_CALL* isNativePipboyInputSuppressed)(OwnerToken owner, std::uint32_t* outValue) noexcept;
        Status(ROCK_CALL* getNativeInputContext)(OwnerToken owner, std::uint32_t* outValue) noexcept;
        Status(ROCK_CALL* getLogicalInputActionState)(OwnerToken owner, LogicalInputAction action, LogicalInputActionState* outState) noexcept;
        Status(ROCK_CALL* getPlacementClickState)(OwnerToken owner, PlacementClickState* outState) noexcept;
        Status(ROCK_CALL* setReloadGesture)(OwnerToken owner, const ReloadGestureRequest* request) noexcept;
        Status(ROCK_CALL* clearReloadGesture)(OwnerToken owner) noexcept;
        Status(ROCK_CALL* getReloadGesture)(OwnerToken owner, ReloadGestureState* outState) noexcept;
        Status(ROCK_CALL* setSupportTrigger)(OwnerToken owner, const SupportTriggerRequest* request) noexcept;
        Status(ROCK_CALL* clearSupportTrigger)(OwnerToken owner) noexcept;
        Status(ROCK_CALL* getSupportTrigger)(OwnerToken owner, SupportTriggerState* outState) noexcept;
        // Any thread.
        Status(ROCK_CALL* getSample)(OwnerToken owner, Sample* outSample) noexcept;
        Status(ROCK_CALL* getWandPickReference)(OwnerToken owner, Hand hand, std::uint32_t* outReferenceFormId) noexcept;
    };
}

#pragma pack(pop)
