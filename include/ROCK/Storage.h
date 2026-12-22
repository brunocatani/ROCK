#pragma once
#include "Abi.h"
#include "Grab.h"
#include "Weapon.h"

// See docs/api/Storage.md. Game thread only.
#pragma pack(push, 8)
namespace rock::api::storage
{
    inline constexpr InterfaceId kInterfaceId = InterfaceId::Storage;
    inline constexpr std::uint32_t kMajor = 2;
    inline constexpr std::uint32_t kMinor = 0;
    inline constexpr std::uint32_t kMaxClaims = 256;
    inline constexpr std::uint32_t kClaimReservationFrames = 120;
    inline constexpr std::uint32_t kMaxLeaseFrames = 3;
    inline constexpr std::uint32_t kMaxDisplays = 32;
    inline constexpr std::uint32_t kMaxRoutingOwners = 8;
    inline constexpr std::uint32_t kMaxConverters = 8;
    inline constexpr std::uint32_t kFingerLocalTransformCount = 15;

    struct Target
    {
        std::uint32_t size{ sizeof(Target) };
        std::uint32_t version{ 1 };
        ReferenceKey reference{};
        Hand hand{ Hand::None };
        std::uint64_t gripSequence{ 0 };
    };

    struct EquippedExtraction
    {
        std::uint32_t size{ sizeof(EquippedExtraction) };
        std::uint32_t version{ 1 };
        Hand hand{ Hand::None };
        std::uint32_t weaponFormId{ 0 };
        std::uint32_t worldGeneration{ 0 };
        std::uint32_t skeletonGeneration{ 0 };
        std::uint32_t providerGeneration{ 0 };
    };

    struct Candidate
    {
        std::uint32_t size{ sizeof(Candidate) };
        std::uint32_t version{ 1 };
        Hand hand{ Hand::None };
        std::uint32_t reference{ 0 };
        std::uint32_t expectedBase{ 0 };
        std::uint32_t worldGeneration{ 0 };
        std::uint32_t skeletonGeneration{ 0 };
        std::uint32_t providerGeneration{ 0 };
        std::uint64_t gripSequence{ 0 };
    };

    struct Selection
    {
        std::uint32_t size{ sizeof(Selection) };
        std::uint32_t version{ 1 };
        Hand hand{ Hand::None };
        std::uint32_t parentReference{ 0 };
        std::uint32_t storedReference{ 0 };
        std::uint32_t worldGeneration{ 0 };
        std::uint32_t skeletonGeneration{ 0 };
        std::uint32_t providerGeneration{ 0 };
        char nodeName[64]{};
    };

    enum class HighlightFlag : std::uint32_t
    {
        Ghost = 1u << 0,
        Pulse = 1u << 1,
    };
    inline constexpr std::uint32_t kSupportedHighlightFlags = 3;
    inline constexpr std::uint32_t kMaxHighlights = 8;

    struct Highlight
    {
        std::uint32_t size{ sizeof(Highlight) };
        std::uint32_t version{ 1 };
        std::uint64_t highlightId{ 0 };
        ReferenceKey reference{};
        std::uint32_t expectedBase{ 0 };
        std::uint32_t leaseFrames{ 3 };
        std::uint32_t flags{ 0 };
        Transform ghostWorld{};
    };

    enum class DisplayFlag : std::uint32_t
    {
        NoCollision = 1u << 0,
    };

    struct Display
    {
        std::uint32_t size{ sizeof(Display) };
        std::uint32_t version{ 1 };
        std::uint64_t displayId{ 0 };
        weapon::InventoryWeapon item{};
        std::uint32_t parentReference{ 0 };
        std::uint32_t leaseFrames{ 3 };
        std::uint32_t flags{ 0 };
        char nodeName[64]{};
    };

    struct Contact
    {
        std::uint32_t size{ sizeof(Contact) };
        std::uint32_t version{ 1 };
        Sample sample{};
        std::uint64_t displayId{ 0 };
        std::uint64_t contactFrame{ 0 };
        weapon::InventoryWeapon item{};
        Hand hand{ Hand::None };
        std::uint32_t valid{ 0 };
    };

    enum class GripRole : std::uint32_t
    {
        Nearest = 0,
        Firing = 1,
        Support = 2,
    };

    struct GripRequest
    {
        std::uint32_t size{ sizeof(GripRequest) };
        std::uint32_t version{ 1 };
        Sample sample{};
        std::uint64_t displayId{ 0 };
        Hand hand{ Hand::None };
        GripRole role{ GripRole::Nearest };
    };

    struct GripPose
    {
        std::uint32_t size{ sizeof(GripPose) };
        std::uint32_t version{ 1 };
        Sample sample{};
        std::uint64_t displayId{ 0 };
        std::uint64_t poseSequence{ 0 };
        weapon::InventoryWeapon item{};
        std::uint32_t valid{ 0 };
        Hand hand{ Hand::None };
        GripRole role{ GripRole::Nearest };
        std::uint32_t fingerMask{ 0 };
        Transform displayWorld{};
        Transform handInDisplay{};
        Transform fingerLocals[kFingerLocalTransformCount]{};
        Point3 controllerInDisplay{};
        Point3 controllerInTracking{};
        Point3 gripInDisplay{};
        float distanceGame{ 0.0f };
        float acquisitionRadiusGame{ 0.0f };
    };

    // handMask: right = 1, left = 2; 0 clears.
    struct ShoulderRouting
    {
        std::uint32_t size{ sizeof(ShoulderRouting) };
        std::uint32_t version{ 1 };
        std::uint32_t handMask{ 0 };
        std::uint32_t leaseFrames{ 3 };
        std::uint32_t worldGeneration{ 0 };
        std::uint32_t skeletonGeneration{ 0 };
        std::uint32_t providerGeneration{ 0 };
    };

    enum class StashDecision : std::uint32_t
    {
        Pass = 0,
        Reject = 1,
        Consumed = 2,
    };

    struct StashResult
    {
        StashDecision decision{ StashDecision::Reject };
        std::uint32_t inventoryFormId{ 0 };
        std::uint32_t count{ 0 };
    };

    // Never call ROCK inside the converter.
    using StashConverter = StashResult(ROCK_CALL*)(std::uint32_t referenceFormId, std::uint32_t baseFormId, void* userData) noexcept;

    enum class Permission : std::uint32_t { Read = 1, Write = 2, Callbacks = 4 };
    inline constexpr std::uint32_t kSupportedPermissions = 7;

    struct Api
    {
        static constexpr InterfaceId interfaceId = kInterfaceId;
        static constexpr std::uint32_t majorVersion = kMajor;
        static constexpr std::uint32_t minorVersion = kMinor;
        Status(ROCK_CALL* claim)(OwnerToken owner, const Target* target, std::uint64_t* outLease) noexcept;
        Status(ROCK_CALL* commit)(OwnerToken owner, std::uint64_t lease) noexcept;
        Status(ROCK_CALL* release)(OwnerToken owner, std::uint64_t lease) noexcept;
        Status(ROCK_CALL* getClaimant)(OwnerToken owner, std::uint32_t referenceFormId, OwnerToken* outClaimant) noexcept;
        Status(ROCK_CALL* suppressHeldContacts)(OwnerToken owner, const Target* target) noexcept;
        Status(ROCK_CALL* clearHeldContacts)(OwnerToken owner) noexcept;
        Status(ROCK_CALL* extractEquipped)(OwnerToken owner, const EquippedExtraction* request, std::uint32_t* outReferenceFormId) noexcept;
        Status(ROCK_CALL* draw)(OwnerToken owner, const grab::ForceGrabRequest* request, std::uint64_t* outCommandId) noexcept;
        Status(ROCK_CALL* setCandidate)(OwnerToken owner, const Candidate* candidate) noexcept;
        Status(ROCK_CALL* clearCandidate)(OwnerToken owner, Hand hand) noexcept;
        Status(ROCK_CALL* setSelection)(OwnerToken owner, const Selection* selection) noexcept;
        Status(ROCK_CALL* clearSelection)(OwnerToken owner, Hand hand) noexcept;
        Status(ROCK_CALL* setDisplay)(OwnerToken owner, const Display* display) noexcept;
        Status(ROCK_CALL* clearDisplay)(OwnerToken owner, std::uint64_t displayId) noexcept;
        Status(ROCK_CALL* getDisplayContact)(OwnerToken owner, Hand hand, Contact* outContact) noexcept;
        Status(ROCK_CALL* getAuthoredGrip)(OwnerToken owner, const GripRequest* request, GripPose* outPose) noexcept;
        Status(ROCK_CALL* setShoulderRouting)(OwnerToken owner, const ShoulderRouting* routing) noexcept;
        Status(ROCK_CALL* clearDisplaysAndRouting)(OwnerToken owner) noexcept;
        Status(ROCK_CALL* registerStashConverter)(OwnerToken owner, StashConverter converter, void* userData) noexcept;
        Status(ROCK_CALL* setHighlight)(OwnerToken owner, const Highlight* highlight) noexcept;
        Status(ROCK_CALL* clearHighlight)(OwnerToken owner, std::uint64_t highlightId) noexcept;
    };
}
#pragma pack(pop)
