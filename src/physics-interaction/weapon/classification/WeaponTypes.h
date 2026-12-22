#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>
#include "RE/NetImmerse/NiPoint.h"
#include "RE/NetImmerse/NiTransform.h"

namespace RE
{
    class NiAVObject;
}

namespace rock
{
    enum class WeaponPartKind : std::uint8_t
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
        Count = 29,
    };

    enum class WeaponSizeClass : std::uint8_t
    {
        Melee = 0,
        Pistol = 1,
        Rifle = 2,
        Heavy = 3,
    };

    enum class WeaponClassificationSource : std::uint8_t
    {
        None = 0,
        Keyword = 1,
        WeaponData = 2,
        EquipSlot = 3,
    };

    enum class WeaponKeywordFlag : std::uint64_t
    {
        None = 0,
        Pistol = 1ull << 0,
        Rifle = 1ull << 1,
        Shotgun = 1ull << 2,
        AssaultRifle = 1ull << 3,
        Sniper = 1ull << 4,
        GaussRifle = 1ull << 5,
        LaserMusket = 1ull << 6,
        HeavyGun = 1ull << 7,
        HandToHand = 1ull << 8,
        Melee1H = 1ull << 9,
        Melee2H = 1ull << 10,
        Unarmed = 1ull << 11,
        Minigun = 1ull << 12,
        Fatman = 1ull << 13,
        MissileLauncher = 1ull << 14,
        GatlingLaser = 1ull << 15,
        Flamer = 1ull << 16,
        Cryolater = 1ull << 17,
        JunkJet = 1ull << 18,
        RailwayRifle = 1ull << 19,
        Broadsider = 1ull << 20,
        Syringer = 1ull << 21,
        FlareGun = 1ull << 22,
        GammaGun = 1ull << 23,
        AlienBlaster = 1ull << 24,
        Ripper = 1ull << 25,
        Shishkebab = 1ull << 26,
        Laser = 1ull << 27,
        Plasma = 1ull << 28,
        Ballistic = 1ull << 29,
        Thrown = 1ull << 30,
        Grenade = 1ull << 31,
        Mine = 1ull << 32,
        Explosive = 1ull << 33,
        Automatic = 1ull << 34,
    };

    [[nodiscard]] inline constexpr bool hasWeaponKeywordFlag(std::uint64_t flags, WeaponKeywordFlag flag)
    {
        return (flags & static_cast<std::uint64_t>(flag)) != 0;
    }

    enum class WeaponReloadRole : std::uint8_t
    {
        None,
        MagazineBody,
        AmmoPiece,
        CosmeticAmmo,
        Receiver
    };

    enum class WeaponSupportGripRole : std::uint8_t
    {
        None,
        SupportSurface,
        Foregrip,
        PumpGrip,
        MagwellHold,
        StockForward,
        ReceiverSupport
    };

    enum class WeaponSocketRole : std::uint8_t
    {
        None,
        Magwell,
        Chamber,
        Cylinder,
        LaserCell,
        LoadingGate
    };

    enum class WeaponActionRole : std::uint8_t
    {
        None,
        Bolt,
        Slide,
        ChargingHandle,
        Pump,
        BreakAction,
        Cylinder,
        Lever,
        Latch
    };

    enum class WeaponGripPoseId : std::uint8_t
    {
        None,
        BarrelWrap,
        HandguardClamp,
        VerticalForegrip,
        AngledForegrip,
        PumpGrip,
        MagwellHold,
        ReceiverSupport
    };

    enum class WeaponInteractionKind : std::uint8_t
    {
        None,
        SupportGrip,
        PassiveTouch
    };

    enum class WeaponInteractionAcquisitionSource : std::uint8_t
    {
        None,
        PhysicalContact,
        ProximityProbe,
        AuthoredSeat,
        FiringGripZone,
    };

    enum class WeaponPartClassificationSource : std::uint8_t
    {
        NameToken = 0,
        SlotAnchor = 1,
        RigAnchor = 2,
        AttachmentEvidence = 3,
    };

    struct WeaponPartClassification
    {
        WeaponPartKind partKind{ WeaponPartKind::Other };
        WeaponReloadRole reloadRole{ WeaponReloadRole::None };
        WeaponSupportGripRole supportGripRole{ WeaponSupportGripRole::None };
        WeaponSocketRole socketRole{ WeaponSocketRole::None };
        WeaponActionRole actionRole{ WeaponActionRole::None };
        WeaponGripPoseId fallbackGripPose{ WeaponGripPoseId::None };
        std::uint8_t priority{ 10 };
        bool gameplayCritical{ false };
        bool cosmetic{ false };
        WeaponPartClassificationSource classificationSource{ WeaponPartClassificationSource::NameToken };
        std::uint32_t attachPointFormId{ 0 };
    };

    struct WeaponGrabPointLocation
    {
        std::uint64_t ownerToken{};
        std::uint32_t groupId{};
        std::uint64_t sourceKey{};
        std::uint32_t pointId{};
        RE::NiPoint3 pointInSource{};
        bool anchorAtPoint{};
        RE::NiPoint3 worldPoint{};
        RE::NiTransform attachmentWorld{};
        bool pinchFingersValid{};
        RE::NiPoint3 thumbTipHandLocal{};
        RE::NiPoint3 indexTipHandLocal{};
    };

    struct WeaponInteractionContact
    {
        bool valid{ false };
        std::uint32_t bodyId{ 0x7FFF'FFFF };
        WeaponPartKind partKind{ WeaponPartKind::Other };
        WeaponReloadRole reloadRole{ WeaponReloadRole::None };
        WeaponSupportGripRole supportGripRole{ WeaponSupportGripRole::None };
        WeaponSocketRole socketRole{ WeaponSocketRole::None };
        WeaponActionRole actionRole{ WeaponActionRole::None };
        WeaponGripPoseId fallbackGripPose{ WeaponGripPoseId::None };
        bool reloadActionAuthority{ false };
        RE::NiAVObject* interactionRoot{ nullptr };
        RE::NiAVObject* sourceRoot{ nullptr };
        std::uint64_t weaponGenerationKey{ 0 };
        float probeDistanceGame{ 0.0f };
        WeaponGrabPointLocation grabPoint;
        std::uint32_t sequence{ 0 };
        WeaponInteractionAcquisitionSource acquisitionSource{ WeaponInteractionAcquisitionSource::None };
    };

    struct WeaponInteractionDebugInfo
    {
        std::string weaponName;
        std::uint32_t weaponFormId{ 0 };
        std::string weaponNodeName;
        std::string sourceName;
        std::string interactionRootName;
        std::string sourceRootName;
    };

    struct WeaponInteractionDecision
    {
        WeaponInteractionKind kind{ WeaponInteractionKind::None };
        WeaponPartKind partKind{ WeaponPartKind::Other };
        WeaponReloadRole reloadRole{ WeaponReloadRole::None };
        WeaponSocketRole socketRole{ WeaponSocketRole::None };
        WeaponActionRole actionRole{ WeaponActionRole::None };
        WeaponGripPoseId gripPose{ WeaponGripPoseId::None };
        bool reloadActionAuthority{ false };
        WeaponGrabPointLocation grabPoint;
        std::uint32_t bodyId{ 0x7FFF'FFFF };
        RE::NiAVObject* interactionRoot{ nullptr };
        RE::NiAVObject* sourceRoot{ nullptr };
        std::uint64_t weaponGenerationKey{ 0 };
        WeaponInteractionAcquisitionSource acquisitionSource{ WeaponInteractionAcquisitionSource::None };
    };

    inline constexpr std::size_t kWeaponProviderSourceNameCapacity = 64;

    struct WeaponProviderPartAuthority
    {
        bool active{ false };
        std::uint64_t ownerToken{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint32_t bodyId{ 0x7FFF'FFFF };
        std::uintptr_t sourceRoot{ 0 };
        std::uint32_t partKind{ 0 };
        std::uint32_t reloadRole{ 0 };
        std::uint32_t supportRole{ 0 };
        std::uint32_t socketRole{ 0 };
        std::uint32_t actionRole{ 0 };
        std::uint32_t groupId{ 0 };
        std::uint32_t grabMode{ 0 };
        std::array<char, kWeaponProviderSourceNameCapacity> sourceName{};
    };

    struct WeaponInteractionRuntimeState
    {
        bool supportGripAllowed{ true };
        WeaponProviderPartAuthority providerPartAuthority{};
    };
}

namespace rock
{
    struct WeaponEvidencePoint3
    {
        float x{ 0.0f };
        float y{ 0.0f };
        float z{ 0.0f };
    };

    struct WeaponEvidenceBounds3
    {
        WeaponEvidencePoint3 min{};
        WeaponEvidencePoint3 max{};
        bool valid{ false };
    };

    struct WeaponCollisionProfileEvidenceDescriptor
    {
        bool valid{ false };
        std::uint32_t bodyId{ 0x7FFF'FFFF };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uintptr_t sourceRootAddress{ 0 };
        std::uintptr_t geometryRootAddress{ 0 };
        std::string sourceRootPath;
        std::string geometryRootPath;
        std::string sourceRootName;
        std::string geometryRootName;
        std::string sourceName;
        WeaponPartClassification semantic{};
        WeaponEvidenceBounds3 localBoundsGame{};
        std::vector<WeaponEvidencePoint3> localMeshPointsGame{};
        std::uint32_t pointCount{ 0 };
        std::uint32_t omodFormId{ 0 };
    };

    inline constexpr std::size_t MAX_WEAPON_EMITTERS = 32;

    struct WeaponEmitterDescriptor
    {
        bool valid{ false };
        bool active{ false };
        bool visible{ false };
        bool effectStateKnown{ false };
        bool hasAddOnNodeValue{ false };
        std::uint32_t kind{ 0 };
        std::uint32_t source{ 0 };
        std::uint32_t transformPriority{ 0 };
        std::uint32_t addOnNodeValue{ 0 };
        std::uint32_t omodFormId{ 0 };
        std::uint32_t attachPointFormId{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        // Identity tokens only; never dereference.
        std::uintptr_t transformNodeAddress{ 0 };
        std::uintptr_t effectNodeAddress{ 0 };
        std::uintptr_t ownerRootAddress{ 0 };
        bool ownerRootStructural{ false };
        std::array<float, 9> rotate{};
        std::array<float, 3> translate{};
        float scale{ 1.0f };
        std::array<float, 3> forwardWeaponLocal{};
        std::array<char, 64> sourceName{};
    };

    struct WeaponEmitterSnapshot
    {
        std::array<WeaponEmitterDescriptor, MAX_WEAPON_EMITTERS> emitters{};
        std::size_t count{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t equippedWeaponKey{ 0 };
        std::uint64_t rootSetKey{ 0 };
        std::uintptr_t weaponRootAddress{ 0 };
    };

    inline WeaponEvidencePoint3 makeWeaponEvidencePoint(float x, float y, float z)
    {
        return WeaponEvidencePoint3{ .x = x, .y = y, .z = z };
    }
}

namespace rock
{
    inline constexpr std::size_t MAX_WEAPON_COLLISION_BODIES = 100;
}
