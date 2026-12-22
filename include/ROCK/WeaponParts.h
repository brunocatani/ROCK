#pragma once
#include "Abi.h"

// See docs/api/WeaponParts.md.
#pragma pack(push, 8)
namespace rock::api::weaponparts {
    inline constexpr InterfaceId kInterfaceId = InterfaceId::WeaponParts;
    inline constexpr std::uint32_t kMajor = 2;
    inline constexpr std::uint32_t kMinor = 1;
    inline constexpr std::uint32_t kMaxEvidenceDetails = 100;
    inline constexpr std::uint32_t kMaxEvidencePoints = 252;
    inline constexpr std::uint32_t kMaxPoses = 128;
    inline constexpr std::uint32_t kMaxTargets = 128;
    inline constexpr std::uint32_t kMaxDrives = 64;
    inline constexpr std::uint32_t kMaxDriveLeaseFrames = 120;
    inline constexpr std::uint32_t kMaxSources = 4096;
    inline constexpr std::uint32_t kMaxCollisionSources = 16;
    inline constexpr std::uint32_t kMaxGrabPoints = 32;
    inline constexpr std::uint32_t kMaxItemParts = 96;
    inline constexpr std::uint32_t kMaxLooseItemModels = 32768;
    inline constexpr std::uint32_t kNoBody = 0x7FFF'FFFF;

    enum class PartKind : std::uint32_t
    {
        Receiver = 0,
        Barrel = 1,
        Handguard = 2,
        Foregrip = 3,
        Pump = 4,
        Stock = 5,
        Grip = 6,
        Magazine = 7,
        Magwell = 8,
        Bolt = 9,
        Slide = 10,
        ChargingHandle = 11,
        BreakAction = 12,
        Cylinder = 13,
        Chamber = 14,
        Shell = 15,
        Round = 16,
        LaserCell = 17,
        Lever = 18,
        Sight = 19,
        Accessory = 20,
        CosmeticAmmo = 21,
        Other = 22,
        LaserSight = 23,
        Flashlight = 24,
        LaserFlashlightCombo = 25,
        Scope = 26,
        MuzzleDevice = 27,
        Bipod = 28,
    };

    enum class ActionRole : std::uint32_t
    {
        None = 0,
        Bolt = 1,
        Slide = 2,
        ChargingHandle = 3,
        Pump = 4,
        BreakAction = 5,
        Cylinder = 6,
        Lever = 7,
        Latch = 8,
    };

    enum class ClassificationSource : std::uint32_t
    {
        NameToken = 0,
        SlotAnchor = 1,
        RigAnchor = 2,
        AttachmentEvidence = 3,
    };

    struct ContactQuery
    {
        std::uint32_t size{ sizeof(ContactQuery) };
        std::uint32_t version{ 1 };
        Point3 pointGame{};
        float radiusGame{ 0.0f };
        std::uint32_t flags{ 0 };
    };

    struct ContactResult
    {
        std::uint32_t size{ sizeof(ContactResult) };
        std::uint32_t version{ 1 };
        std::uint32_t weaponSlot{ 0 };
        std::uint32_t valid{ 0 };
        std::uint32_t bodyId{ kNoBody };
        std::uint32_t partKind{ 0 };
        std::uint32_t reloadRole{ 0 };
        std::uint32_t supportRole{ 0 };
        std::uint32_t socketRole{ 0 };
        std::uint32_t actionRole{ 0 };
        std::uint64_t interactionKey{ 0 };
        std::uint64_t sourceKey{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        float probeDistanceGame{ 0.0f };
    };

    struct EvidenceDetail
    {
        std::uint32_t size{ sizeof(EvidenceDetail) };
        std::uint32_t version{ 1 };
        std::uint32_t bodyId{ kNoBody };
        std::uint32_t partKind{ 0 };
        std::uint32_t reloadRole{ 0 };
        std::uint32_t supportRole{ 0 };
        std::uint32_t socketRole{ 0 };
        std::uint32_t actionRole{ 0 };
        std::uint32_t fallbackGripPose{ 0 };
        std::uint32_t pointCount{ 0 };
        std::uint64_t interactionKey{ 0 };
        std::uint64_t sourceKey{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        Bounds3 localBoundsGame{};
        std::uint32_t omodFormId{ 0 };
        std::uint32_t attachPointFormId{ 0 };
        std::uint32_t classificationSource{ 0 };
        char sourceName[64]{};
    };

    enum class GrabMode : std::uint32_t
    {
        None = 0,
        FullTwoHandAuthority = 1,
        AttachOnly = 2,
    };

    enum class TargetFlag : std::uint32_t
    {
        None = 0,
        MatchBodyId = 1u << 0,
        MatchSourceKey = 1u << 1,
        MatchSourceName = 1u << 2,
        MatchPartKind = 1u << 3,
        MatchReloadRole = 1u << 4,
        MatchSupportRole = 1u << 5,
        MatchSocketRole = 1u << 6,
        MatchActionRole = 1u << 7,
        NonExclusive = 1u << 8,
    };

    struct Target
    {
        std::uint32_t size{ sizeof(Target) };
        std::uint32_t version{ 1 };
        std::uint32_t flags{ 0 };
        GrabMode grabMode{ GrabMode::None };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t sourceKey{ 0 };
        std::uint32_t bodyId{ kNoBody };
        std::uint32_t partKind{ 0 };
        std::uint32_t reloadRole{ 0 };
        std::uint32_t supportRole{ 0 };
        std::uint32_t socketRole{ 0 };
        std::uint32_t actionRole{ 0 };
        std::uint32_t groupId{ 0 };
        std::uint32_t priority{ 0 };
        char sourceName[64]{};
    };

    enum class DriveSpace : std::uint32_t
    {
        WeaponRootLocal = 0,
        SourceParentLocal = 1,
    };

    struct DriveTarget
    {
        std::uint32_t size{ sizeof(DriveTarget) };
        std::uint32_t version{ 1 };
        std::uint32_t flags{ 0 };
        DriveSpace driveSpace{ DriveSpace::WeaponRootLocal };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t sourceKey{ 0 };
        std::uint32_t bodyId{ kNoBody };
        std::uint32_t groupId{ 0 };
        std::uint32_t priority{ 0 };
        std::uint32_t leaseFrames{ 1 };
        Transform targetTransform{};
        char sourceName[64]{};
    };

    struct ResolutionQuery
    {
        std::uint32_t size{ sizeof(ResolutionQuery) };
        std::uint32_t version{ 1 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint32_t bodyId{ kNoBody };
        std::uint32_t partKind{ 0 };
        std::uint32_t reloadRole{ 0 };
        std::uint32_t supportRole{ 0 };
        std::uint32_t socketRole{ 0 };
        std::uint32_t actionRole{ 0 };
        std::uint64_t sourceKey{ 0 };
        char sourceName[64]{};
    };

    struct ResolutionResult
    {
        std::uint32_t size{ sizeof(ResolutionResult) };
        std::uint32_t version{ 1 };
        OwnerToken winningOwner{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t frameIndex{ 0 };
        std::uint32_t whitelistActive{ 0 };
        std::uint32_t matched{ 0 };
        GrabMode grabMode{ GrabMode::None };
        std::uint32_t groupId{ 0 };
        std::uint32_t priority{ 0 };
    };

    enum class DriveApplication : std::uint32_t
    {
        Unknown = 0,
        Applied = 1,
        Unresolved = 2,
        StaleGeneration = 3,
        MissingParent = 4,
        LostPriority = 5,
        InvalidTransform = 6,
        CapacityRejected = 7,
        Restored = 8,
    };

    struct DriveResult
    {
        std::uint32_t size{ sizeof(DriveResult) };
        std::uint32_t version{ 1 };
        std::uint64_t frameIndex{ 0 };
        OwnerToken owner{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint32_t bodyId{ kNoBody };
        std::uint32_t groupId{ 0 };
        std::uint32_t priority{ 0 };
        DriveApplication result{ DriveApplication::Unknown };
        Transform appliedSourceParentLocal{};
        char sourceName[64]{};
    };

    enum class GripKind : std::uint32_t
    {
        None = 0,
        FiringGrip = 1,
        SupportFullAuthority = 2,
        SupportVisualOnly = 3,
        PartCarry = 4,
        AttachOnly = 5,
    };

    enum class GripLocalSpace : std::uint32_t
    {
        WeaponRootLocal = 0,
        PartSourceLocal = 1,
    };

    struct GripState
    {
        std::uint32_t size{ sizeof(GripState) };
        std::uint32_t version{ 1 };
        Hand hand{ Hand::None };
        GripKind gripKind{ GripKind::None };
        std::uint32_t active{ 0 };
        std::uint32_t attachOnly{ 0 };
        std::uint64_t gripSequence{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint32_t weaponSlot{ 0 };
        std::uint32_t bodyId{ kNoBody };
        std::uint32_t partKind{ 0 };
        std::uint32_t reloadRole{ 0 };
        std::uint32_t supportRole{ 0 };
        std::uint32_t socketRole{ 0 };
        std::uint32_t actionRole{ 0 };
        std::uint32_t omodFormId{ 0 };
        std::uint64_t sourceKey{ 0 };
        OwnerToken targetOwner{ 0 };
        std::uint32_t targetGroupId{ 0 };
        GrabMode targetGrabMode{ GrabMode::None };
        std::uint32_t attachPointFormId{ 0 };
        std::uint32_t classificationSource{ 0 };
        std::uint32_t authoredSupportGrip{ 0 };
        std::uint32_t hasHandPartLocal{ 0 };
        GripLocalSpace handPartLocalSpace{ GripLocalSpace::WeaponRootLocal };
        Transform handPartLocal{};
        char sourceName[64]{};
    };

    enum class PoseFlag : std::uint32_t
    {
        None = 0,
        Valid = 1u << 0,
        SourceParentLocalValid = 1u << 1,
        WeaponRootLocalValid = 1u << 2,
    };

    struct PartPose
    {
        std::uint32_t size{ sizeof(PartPose) };
        std::uint32_t version{ 1 };
        std::uint64_t frameIndex{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t sourceKey{ 0 };
        std::uint32_t bodyId{ kNoBody };
        std::uint32_t partKind{ 0 };
        std::uint32_t omodFormId{ 0 };
        std::uint32_t attachPointFormId{ 0 };
        std::uint32_t flags{ 0 };
        std::uint32_t actionRole{ 0 };
        Transform sourceParentLocal{};
        Transform weaponRootLocal{};
        char sourceName[64]{};
    };

    struct Source
    {
        std::uint32_t size{ sizeof(Source) };
        std::uint32_t version{ 1 };
        std::uint32_t bodyId{ kNoBody };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t sourceKey{ 0 };
        std::uint64_t parentKey{ 0 };
        Transform sourceParentLocal{};
        char name[64]{};
    };

    struct SourcePose
    {
        std::uint32_t size{ sizeof(SourcePose) };
        std::uint32_t version{ 1 };
        Sample sample{};
        std::uint32_t valid{ 0 };
        std::uint32_t weaponSlot{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t sourceKey{ 0 };
        Transform sourceParentLocal{};
        Transform weaponRootLocal{};
        Transform world{};
    };

    struct CollisionSuppression
    {
        std::uint32_t size{ sizeof(CollisionSuppression) };
        std::uint32_t version{ 1 };
        std::uint32_t leaseFrames{ 2 };
        std::uint32_t sourceCount{ 0 };
        Sample sample{};
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t sourceKeys[kMaxCollisionSources]{};
    };

    // handMask: left = 1, right = 2.
    struct GrabPoint
    {
        std::uint32_t size{ sizeof(GrabPoint) };
        std::uint32_t version{ 1 };
        std::uint32_t pointId{ 0 };
        std::uint32_t groupId{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t sourceKey{ 0 };
        std::uint32_t handMask{ 3 };
        float radiusGame{ 3.0f };
        Point3 pointInSource{};
    };

    struct ItemKey
    {
        std::uint32_t weapon{ 0 };
        std::uint32_t owner{ 0 };
        std::uint32_t unique{ 0 };
        bool operator==(const ItemKey&) const = default;
    };

    struct ItemPart
    {
        char path[256]{};
        Transform local{};
        std::uint32_t hidden{ 0 };
    };

    struct ItemState
    {
        std::uint32_t size{ sizeof(ItemState) };
        std::uint32_t version{ 1 };
        std::uint32_t count{ 0 };
        ItemPart parts[kMaxItemParts]{};
    };

    struct LooseItemModel
    {
        std::uint32_t size{ sizeof(LooseItemModel) };
        std::uint32_t version{ 1 };
        std::uint32_t baseFormId{ 0 };
        std::uint32_t modelFormId{ 0 };
    };

    enum class Permission : std::uint32_t { Read = 1, Write = 2 };
    inline constexpr std::uint32_t kSupportedPermissions = 3;

    // Game thread unless noted.
    struct Api
    {
        static constexpr InterfaceId interfaceId = kInterfaceId;
        static constexpr std::uint32_t majorVersion = kMajor;
        static constexpr std::uint32_t minorVersion = kMinor;
        Status(ROCK_CALL* queryContact)(OwnerToken owner, std::uint32_t weaponSlot, const ContactQuery* query, ContactResult* outResult) noexcept;
        Status(ROCK_CALL* copyEvidenceDetails)(OwnerToken owner, std::uint32_t weaponSlot, EvidenceDetail* outDetails, std::uint32_t capacity, std::uint32_t* outCount) noexcept;
        Status(ROCK_CALL* copyEvidencePoints)(OwnerToken owner, std::uint32_t weaponSlot, std::uint32_t bodyId, Point3* outPoints, std::uint32_t capacity, std::uint32_t* outCount) noexcept;
        Status(ROCK_CALL* setPartTargets)(OwnerToken owner, std::uint32_t weaponSlot, const Target* targets, std::uint32_t count) noexcept;
        Status(ROCK_CALL* clearPartTargets)(OwnerToken owner, std::uint32_t weaponSlot) noexcept;
        Status(ROCK_CALL* setDriveTargets)(OwnerToken owner, std::uint32_t weaponSlot, const DriveTarget* targets, std::uint32_t count) noexcept;
        Status(ROCK_CALL* clearDriveTargets)(OwnerToken owner, std::uint32_t weaponSlot) noexcept;
        // Any thread.
        Status(ROCK_CALL* getGripState)(OwnerToken owner, Hand hand, GripState* outState) noexcept;
        Status(ROCK_CALL* queryTargetResolution)(OwnerToken owner, std::uint32_t weaponSlot, const ResolutionQuery* query, ResolutionResult* outResult) noexcept;
        Status(ROCK_CALL* copyPartPoses)(OwnerToken owner, std::uint32_t weaponSlot, PartPose* outPoses, std::uint32_t capacity, std::uint32_t* outCount) noexcept;
        Status(ROCK_CALL* copyDriveResults)(OwnerToken owner, std::uint32_t weaponSlot, DriveResult* outResults, std::uint32_t capacity, std::uint32_t* outCount) noexcept;
        Status(ROCK_CALL* copySources)(OwnerToken owner, std::uint32_t weaponSlot, std::uint64_t weaponGenerationKey, Source* outSources, std::uint32_t capacity, std::uint32_t* outCount) noexcept;
        Status(ROCK_CALL* querySourcePose)(OwnerToken owner, std::uint32_t weaponSlot, std::uint64_t weaponGenerationKey, std::uint64_t sourceKey, SourcePose* outPose) noexcept;
        Status(ROCK_CALL* querySourcePath)(OwnerToken owner, std::uint32_t weaponSlot, std::uint64_t weaponGenerationKey, std::uint64_t sourceKey, std::uint64_t* outParentKey, std::uint32_t* outChildIndex) noexcept;
        Status(ROCK_CALL* setCollisionSuppression)(OwnerToken owner, std::uint32_t weaponSlot, const CollisionSuppression* request) noexcept;
        Status(ROCK_CALL* clearCollisionSuppression)(OwnerToken owner, std::uint32_t weaponSlot) noexcept;
        Status(ROCK_CALL* setGrabPoints)(OwnerToken owner, std::uint32_t weaponSlot, const GrabPoint* points, std::uint32_t count) noexcept;
        Status(ROCK_CALL* clearGrabPoints)(OwnerToken owner, std::uint32_t weaponSlot) noexcept;
        // Any thread.
        Status(ROCK_CALL* setItemState)(OwnerToken owner, const ItemKey* key, const ItemState* state) noexcept;
        Status(ROCK_CALL* moveItemState)(OwnerToken owner, const ItemKey* from, const ItemKey* to) noexcept;
        Status(ROCK_CALL* clearItemStates)(OwnerToken owner) noexcept;
        // Any thread.
        Status(ROCK_CALL* getSample)(OwnerToken owner, Sample* outSample) noexcept;
        // Any thread.
        Status(ROCK_CALL* setLooseItemModels)(OwnerToken owner, const LooseItemModel* models, std::uint32_t count) noexcept;
        Status(ROCK_CALL* clearLooseItemModels)(OwnerToken owner) noexcept;
    };
}
#pragma pack(pop)
