#pragma once
#include "Abi.h"

// See docs/api/Hands.md.
#pragma pack(push, 8)
namespace rock::api::hands {
    inline constexpr InterfaceId kInterfaceId = InterfaceId::Hands;
    inline constexpr std::uint32_t kMajor = 2;
    inline constexpr std::uint32_t kMinor = 0;
    inline constexpr std::uint32_t kFingerLocalTransformCount = 15;

    // Bits 2, 3, and 4 retired; never reuse.
    enum class HandFrameFlag : std::uint32_t
    {
        None = 0,
        Valid = 1u << 0,
        Left = 1u << 1,
        RootFlattenedAuthority = 1u << 5,
        PresentedVisual = 1u << 6,
    };

    enum class PresentedHandPoseFlag : std::uint32_t
    {
        None = 0,
        Valid = 1u << 0,
        HandWorldValid = 1u << 1,
        FingerLocalsValid = 1u << 2,
        RootFlattenedReadback = 1u << 3,
    };

    struct HandFrame
    {
        std::uint32_t size{ sizeof(HandFrame) };
        std::uint32_t version{ 1 };
        Hand hand{ Hand::None };
        std::uint32_t flags{ 0 };
        Transform transform{};
        Sample sample{};
    };

    struct PresentedHandPose
    {
        std::uint32_t size{ sizeof(PresentedHandPose) };
        std::uint32_t version{ 1 };
        Hand hand{ Hand::None };
        std::uint32_t flags{ 0 };
        Transform handWorld{};
        std::uint32_t fingerLocalTransformMask{ 0 };
        Transform fingerLocalTransforms[kFingerLocalTransformCount]{};
        std::uint64_t frameIndex{ 0 };
        std::uint64_t presentationSequence{ 0 };
        std::uint32_t worldGeneration{ 0 };
        std::uint32_t skeletonGeneration{ 0 };
        std::uint32_t providerGeneration{ 0 };
    };

    enum class HeadPoseFlag : std::uint32_t
    {
        None = 0,
        TransformValid = 1u << 0,
        ForwardValid = 1u << 1,
    };

    struct HeadPose
    {
        std::uint32_t size{ sizeof(HeadPose) };
        std::uint32_t version{ 1 };
        Sample sample{};
        std::uint32_t flags{ 0 };
        Transform transform{};
        float forwardWorld[3]{};
    };

    inline constexpr std::uint32_t kNoWeaponSlot = 0xFFFFFFFFu;

    enum class HandRole : std::uint32_t
    {
        None = 0,
        Firing = 1,
        Support = 2,
    };

    struct HandWeaponRole
    {
        std::uint32_t weaponSlot{ kNoWeaponSlot };
        HandRole role{ HandRole::None };
    };

    struct Roles
    {
        std::uint32_t size{ sizeof(Roles) };
        std::uint32_t version{ 1 };
        Sample sample{};
        HandWeaponRole right{};
        HandWeaponRole left{};
    };

    enum class Permission : std::uint32_t { Read = 1 };
    inline constexpr std::uint32_t kSupportedPermissions = 1;

    // Any thread unless noted.
    struct Api
    {
        static constexpr InterfaceId interfaceId = kInterfaceId;
        static constexpr std::uint32_t majorVersion = kMajor;
        static constexpr std::uint32_t minorVersion = kMinor;
        Status(ROCK_CALL* getHandFrame)(OwnerToken owner, Hand hand, HandFrame* outFrame) noexcept;
        // Game thread.
        Status(ROCK_CALL* getPresentedHandFrame)(OwnerToken owner, Hand hand, HandFrame* outFrame) noexcept;
        // Game thread.
        Status(ROCK_CALL* getPresentedHandPose)(OwnerToken owner, Hand hand, PresentedHandPose* outPose) noexcept;
        Status(ROCK_CALL* getHeadPose)(OwnerToken owner, HeadPose* outPose) noexcept;
        Status(ROCK_CALL* getRoles)(OwnerToken owner, Roles* outRoles) noexcept;
        Status(ROCK_CALL* getSample)(OwnerToken owner, Sample* outSample) noexcept;
    };
}

#pragma pack(pop)
