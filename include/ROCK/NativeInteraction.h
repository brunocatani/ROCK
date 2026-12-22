#pragma once
#include "Abi.h"

// See docs/api/NativeInteraction.md.
#pragma pack(push, 8)
namespace rock::api::native_interaction {
    inline constexpr InterfaceId kInterfaceId = InterfaceId::NativeInteraction;
    inline constexpr std::uint32_t kMajor = 2;
    inline constexpr std::uint32_t kMinor = 1;
    inline constexpr std::uint32_t kSupportedPermissions = 3;
    inline constexpr std::uint32_t kInvalidBody = 0x7FFF'FFFF;
    inline constexpr std::uint32_t kMaxExtensions = 8;
    inline constexpr std::uint32_t kMaxWeaponSources = 128;
    inline constexpr std::uint32_t kPassiveObstacleLayer = 55;
    // Havok drops same-group pairs; ROCK dynamic proxies never use this group.
    inline constexpr std::uint32_t kPassiveObstacleGroup = 0x0010;
    inline constexpr std::uint32_t kMaxStaticContactPassBodies = 128;

    // NiMatrix3 rows carry a 4th padding lane; do not memcpy 9 floats.
    template <class NativeTransform> Transform packTransform(const NativeTransform& native) {
        Transform value{};
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column) value.rotate[row * 3 + column] = native.rotate.entry[row][column];
        value.translate[0] = native.translate.x;
        value.translate[1] = native.translate.y;
        value.translate[2] = native.translate.z;
        value.scale = native.scale;
        return value;
    }
    template <class NativeTransform> NativeTransform unpackTransform(const Transform& value) {
        NativeTransform native{};
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column) native.rotate.entry[row][column] = value.rotate[row * 3 + column];
        if constexpr (std::extent_v<decltype(native.rotate.entry), 1> > 3)
            for (int row = 0; row < 3; ++row) native.rotate.entry[row][3] = 0;
        native.translate = { value.translate[0], value.translate[1], value.translate[2] };
        native.scale = value.scale;
        return native;
    }

    // 3 retired; never reuse.
    enum class Phase : std::uint32_t
    {
        Update = 1,
        PreCollide = 2,
        Retire = 4,
        WeaponUpdate = 5,
        WeaponContact = 6,
        WeaponRetire = 7,
        Selection = 8,
        Extraction = 9,
        Gameplay = 10,
        HandContact = 11,
    };

    struct Frame
    {
        std::uint32_t size{ sizeof(Frame) };
        std::uint32_t version{ 1 };
        Phase phase{ Phase::Update };
        Sample sample{};
        std::uintptr_t world{ 0 };
        std::uintptr_t bhkWorld{ 0 };
        Point3 hmdPosition{};
        float deltaSeconds{ 0.0f };
        float gameToHavok{ 0.0f };
        float havokToGame{ 0.0f };
        float substepSeconds{ 0.0f };
        std::uint32_t worldReady{ 0 };
        std::uint32_t menuBlocked{ 0 };
        std::uint32_t hmdValid{ 0 };
        std::uint32_t timingValid{ 0 };
        std::uint32_t timingFallback{ 0 };
    };

    // group is filter >> 16.
    struct BodyIdentity
    {
        std::uint32_t body{ kInvalidBody };
        std::uint32_t motion{ kInvalidBody };
        std::uintptr_t collisionObject{ 0 };
        std::uintptr_t ownerNode{ 0 };
        std::uintptr_t shape{ 0 };
        std::uint32_t group{ 0 };
        bool operator==(const BodyIdentity&) const = default;
    };

    struct WeaponSource
    {
        std::uint32_t size{ sizeof(WeaponSource) };
        std::uint32_t version{ 1 };
        std::uint32_t body{ kInvalidBody };
        std::uint64_t generation{ 0 };
        char name[64]{};
    };

    struct SourceGeometry
    {
        std::uint32_t size{ sizeof(SourceGeometry) };
        std::uint32_t version{ 1 };
        std::uint32_t valid{ 0 };
        std::uint32_t triangleCount{ 0 };
        std::uint64_t generation{ 0 };
        Transform sourceInWeapon{};
        Bounds3 boundsLocal{};
        Point3 supportPointLocal{};
    };

    struct WeaponFrame
    {
        std::uint32_t size{ sizeof(WeaponFrame) };
        std::uint32_t version{ 1 };
        std::uint32_t weaponSlot{ 0 };
        std::uint32_t body{ kInvalidBody };
        Frame frame{};
        std::uint64_t generation{ 0 };
        std::uint32_t form{ 0 };
        std::uint32_t supportOwnsPose{ 0 };
        Transform requestedWeapon{};
        Point3 centerWeaponLocal{};
        Point3 primaryGripLocal{};
        std::uint32_t primaryGripValid{ 0 };
        float recoveryDistanceGame{ 0.0f };
    };

    // 2 retired; never reuse.
    enum class DriveResult : std::uint32_t
    {
        Unchanged = 0,
        Controlled = 1,
    };

    struct WeaponCommand
    {
        std::uint32_t size{ sizeof(WeaponCommand) };
        std::uint32_t version{ 1 };
        DriveResult result{ DriveResult::Unchanged };
        Transform requestedWeapon{};
        Transform presentation{};
        std::uint32_t lodged{ 0 };
        BodyIdentity lodgeTarget{};
    };

    struct Contact
    {
        std::uint32_t size{ sizeof(Contact) };
        std::uint32_t version{ 1 };
        std::uint32_t weaponSlot{ 0 };
        std::uint32_t weapon{ kInvalidBody };
        Frame frame{};
        std::uint32_t target{ kInvalidBody };
        std::uint32_t targetLayer{ 0 };
        Point3 pointWorld{};
        std::uint32_t normalValid{ 0 };
        Point3 normalWorld{};
        std::uint32_t pointCount{ 0 };
        std::uint32_t separationValid{ 0 };
        float separationGame{ 0.0f };
    };

    enum class HandPart : std::uint32_t
    {
        Palm = 0,
        Finger = 1,
        Forearm = 2,
    };

    // hand: 0 = right, 1 = left.
    struct HandContact
    {
        std::uint32_t size{ sizeof(HandContact) };
        std::uint32_t version{ 1 };
        std::uint32_t hand{ 0 };
        HandPart part{ HandPart::Palm };
        Frame frame{};
        std::uint32_t handBody{ kInvalidBody };
        std::uint32_t target{ kInvalidBody };
        std::uint32_t targetLayer{ 0 };
        Point3 pointWorld{};
        std::uint32_t normalValid{ 0 };
        Point3 normalWorld{};
        std::uint32_t pointCount{ 0 };
        std::uint32_t separationValid{ 0 };
        float separationGame{ 0.0f };
    };

    enum class SelectionKind : std::uint32_t
    {
        Unhandled = 0,
        Blocked = 1,
        DirectConnectedBody = 2,
        DirectDetachedBody = 3,
        ExtractableItem = 4,
        DirectLiveLimb = 5,
    };
    inline constexpr SelectionKind kLastSelectionKind = SelectionKind::DirectLiveLimb;
    enum class SelectionStage : std::uint32_t
    {
        BeforeCoreTypes = 0,
        AfterCoreTypes = 1,
    };

    struct SelectionQuery
    {
        std::uint32_t size{ sizeof(SelectionQuery) };
        std::uint32_t version{ 1 };
        std::uint32_t body{ kInvalidBody };
        std::uintptr_t reference{ 0 };
        std::uintptr_t world{ 0 };
        std::uintptr_t hitNode{ 0 };
        Point3 hitPoint{};
        std::uint32_t hasHitPoint{ 0 };
        std::uint32_t farSelection{ 0 };
        SelectionStage stage{ SelectionStage::BeforeCoreTypes };
    };

    struct SelectionReply
    {
        std::uint32_t size{ sizeof(SelectionReply) };
        std::uint32_t version{ 1 };
        SelectionKind kind{ SelectionKind::Unhandled };
        OwnerToken owner{ 0 };
        std::uintptr_t visualNode{ 0 };
        std::uint32_t ticket[8]{};
        char reason[64]{};
    };

    struct ExtractedReference
    {
        std::uint32_t size{ sizeof(ExtractedReference) };
        std::uint32_t version{ 1 };
        std::uint32_t nativeHandle{ 0 };
        std::uint32_t referenceForm{ 0 };
        std::uint32_t itemForm{ 0 };
    };

    struct ProximityQuery
    {
        std::uint32_t size{ sizeof(ProximityQuery) };
        std::uint32_t version{ 1 };
        float radiusGame{ 0.0f };
        std::uintptr_t reference{ 0 };
    };

    struct ProximityResult
    {
        std::uint32_t size{ sizeof(ProximityResult) };
        std::uint32_t version{ 1 };
        std::uint32_t handled{ 0 };
        std::uint32_t targetForm{ 0 };
        std::uint32_t scanned{ 0 };
        std::uint32_t truncated{ 0 };
    };

    struct ImpactQuery
    {
        std::uint32_t size{ sizeof(ImpactQuery) };
        std::uint32_t version{ 1 };
        float authoredDamage{ 0.0f };
        std::uintptr_t source{ 0 };
        std::uintptr_t target{ 0 };
    };

    struct ImpactResult
    {
        std::uint32_t size{ sizeof(ImpactResult) };
        std::uint32_t version{ 1 };
        std::uint32_t handled{ 0 };
        std::uint32_t targetForm{ 0 };
    };

    using ExtractionCallback = Status(ROCK_CALL*)(const SelectionQuery*, const SelectionReply*, ExtractedReference*, void*) noexcept;

    struct Callbacks
    {
        std::uint32_t size{ sizeof(Callbacks) };
        std::uint32_t version{ 1 };
        void* context{ nullptr };
        void(ROCK_CALL* update)(const Frame*, void*) noexcept {};
        void(ROCK_CALL* preCollide)(const Frame*, void*) noexcept {};
        void(ROCK_CALL* retire)(const Frame*, void*) noexcept {};
        void(ROCK_CALL* weaponUpdate)(const WeaponFrame*, WeaponCommand*, void*) noexcept {};
        std::uint32_t(ROCK_CALL* weaponPreCollide)(const Frame*, std::uint32_t weaponSlot, void*) noexcept {};
        void(ROCK_CALL* weaponContact)(const Contact*, void*) noexcept {};
        void(ROCK_CALL* weaponRetire)(const Frame*, std::uint32_t weaponSlot, void*) noexcept {};
        void(ROCK_CALL* classifySelection)(const SelectionQuery*, SelectionReply*, void*) noexcept {};
        ExtractionCallback extractSelection{};
        std::uint32_t(ROCK_CALL* validateSelection)(const SelectionQuery*, const SelectionReply*, void*) noexcept {};
        void(ROCK_CALL* proximityTarget)(const ProximityQuery*, ProximityResult*, void*) noexcept {};
        void(ROCK_CALL* impactEffect)(const ImpactQuery*, ImpactResult*, void*) noexcept {};
        void(ROCK_CALL* handContact)(const HandContact*, void*) noexcept {};
    };

    struct Api
    {
        static constexpr InterfaceId interfaceId = kInterfaceId;
        static constexpr std::uint32_t majorVersion = kMajor;
        static constexpr std::uint32_t minorVersion = kMinor;
        Status(ROCK_CALL* registerExtension)(OwnerToken owner, const Callbacks* callbacks) noexcept;
        Status(ROCK_CALL* unregisterExtension)(OwnerToken owner) noexcept;
        Status(ROCK_CALL* setDynamicObstacleLayers)(OwnerToken owner, std::uint64_t layerMask) noexcept;
        Status(ROCK_CALL* activateWeapon)(OwnerToken owner, std::uint32_t weaponSlot) noexcept;
        Status(ROCK_CALL* setWeaponContactExclusion)(OwnerToken owner, std::uint32_t weaponSlot, const BodyIdentity* target) noexcept;
        Status(ROCK_CALL* clearWeaponContactExclusion)(OwnerToken owner, std::uint32_t weaponSlot) noexcept;
        Status(ROCK_CALL* hasWeaponContactExclusion)(OwnerToken owner, std::uint32_t weaponSlot, const BodyIdentity* target, std::uint32_t* outExcluded) noexcept;
        Status(ROCK_CALL* copyWeaponSources)(OwnerToken owner, std::uint32_t weaponSlot, WeaponSource* outSources, std::uint32_t capacity, std::uint32_t* outCount) noexcept;
        Status(ROCK_CALL* getSourceGeometry)(OwnerToken owner, std::uint32_t weaponSlot, std::uint32_t body, const Point3* direction, SourceGeometry* outGeometry) noexcept;
        Status(ROCK_CALL* setStaticContactPass)(OwnerToken owner, const std::uint32_t* bodies, std::uint32_t count) noexcept;
        Status(ROCK_CALL* setWeaponContactExclusionLayers)(OwnerToken owner, std::uint32_t weaponSlot, std::uint64_t layerMask) noexcept;
    };
    static_assert(std::is_standard_layout_v<Api> && sizeof(Api) == 11 * sizeof(void*));
    static_assert(std::is_trivially_copyable_v<Callbacks> && std::is_trivially_copyable_v<BodyIdentity>);
}
#pragma pack(pop)
