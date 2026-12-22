#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include <RE/Fallout.h>
#include <REL/Relocation.h>

namespace rock::fo4vr
{
    inline constexpr std::uint32_t kPowerArmorKeywordFormId = 0x0004D8A1;
    inline constexpr std::uint32_t kPowerArmorFrameKeywordFormId = 0x0015503F;
    inline constexpr std::uint32_t kExplodableCarKeywordFormId = 0x0021C00D;

    // PlayerCharacter + 0x06E0
    struct PlayerNodes
    {
        RE::NiNode* playerworldnode;
        RE::NiNode* roomnode;
        RE::NiNode* primaryWandNode;
        RE::NiNode* primaryWandandTouchPad;
        RE::NiNode* primaryUIAttachNode;
        RE::NiNode* primaryWeapontoWeaponNode;
        RE::NiNode* primaryWeaponKickbackRecoilNode;
        RE::NiNode* primaryWeaponOffsetNOde;
        RE::NiNode* primaryWeaponScopeCamera;
        RE::NiNode* primaryVertibirdMinigunOffNOde;
        RE::NiNode* primaryMeleeWeaponOffsetNode;
        RE::NiNode* primaryUnarmedPowerArmorWeaponOffsetNode;
        RE::NiNode* primaryWandLaserPointer;
        RE::NiNode* PrimaryWandLaserPointerAdjuster;
        RE::NiNode* unk750;
        RE::NiNode* PrimaryMeleeWeaponOffsetNode;
        RE::NiNode* SecondaryMeleeWeaponOffsetNode;
        RE::NiNode* SecondaryWandNode;
        RE::NiNode* Point002Node;
        RE::NiNode* WorkshopPalletNode;
        RE::NiNode* WorkshopPallenSlide;
        RE::NiNode* SecondaryUIOffsetNode;
        RE::NiNode* SecondaryMeleeWeaponOffsetNode2;
        RE::NiNode* SecondaryUnarmedPowerArmorWeaponOffsetNode;
        RE::NiNode* SecondaryAimNode;
        RE::NiNode* PipboyParentNode;
        RE::NiNode* PipboyRoot_nif_only_node;
        RE::NiNode* ScreenNode;
        RE::NiNode* PipboyLightParentNode;
        RE::NiNode* unk7c8;
        RE::NiNode* ScopeParentNode;
        RE::NiNode* unk7d8;
        RE::NiNode* HmdNode;
        RE::NiNode* OffscreenHmdNode;
        RE::NiNode* UprightHmdNode;
        RE::NiNode* UprightHmdLagNode;
        RE::NiNode* BlackSphereNode;
        RE::NiNode* HeadLightParentNode;
        RE::NiNode* unk810;
        RE::NiNode* WeaponLeftNode;
        RE::NiNode* unk820;
        RE::NiNode* LockPickParentNode;
    };

    static_assert(sizeof(PlayerNodes) == 0x150);

    class BSFlattenedBoneTree : public RE::NiNode
    {
    public:
        struct BoneTransforms
        {
            RE::NiTransform local;
            RE::NiTransform world;
            std::int16_t parPos;
            std::int16_t childPos;
            std::uint32_t unk8c;
            RE::NiNode* refNode;
            RE::BSFixedString name;
            std::uint64_t unk98;
        };

        struct BoneNodePosition
        {
            RE::BSFixedString name;
            std::int32_t position;
            std::uint32_t pad;
            std::uintptr_t unk;
        };

        std::int32_t numTransforms;
        std::uint32_t pad0;
        BoneTransforms* transforms;
        std::uint64_t unk190;
        std::uint64_t unk198;
        std::uint64_t unk1a0;
        std::uint64_t unk1a8;
        std::uint64_t unk1b0;
        BoneNodePosition* bonePositions;
    };

    static_assert(sizeof(BSFlattenedBoneTree::BoneTransforms) == 0xA0);
    static_assert(sizeof(BSFlattenedBoneTree::BoneNodePosition) == 0x18);
    static_assert(sizeof(BSFlattenedBoneTree) == 0x1C0);

    class MuzzleFlash
    {
    public:
        std::uint64_t unk00;
        std::uint64_t unk08;
        RE::NiNode* fireNode;
        RE::NiNode* projectileNode;
    };

    static_assert(sizeof(MuzzleFlash) == 0x20);

    using LoadNif = int (*)(std::uint64_t path, std::uint64_t output, std::uint64_t flags);
    inline REL::Relocation<LoadNif> loadNif{ REL::Offset(0x1D0DEE0) };

    using IsActorUsingMelee = bool (*)(RE::Actor* actor);
    inline REL::Relocation<IsActorUsingMelee> CombatUtilities_IsActorUsingMelee{ REL::Offset(0x1133BB0) };

    inline REL::Relocation<std::uintptr_t> EquippedWeaponData_vtable{ REL::Offset(0x2D7FCF8) };

    [[nodiscard]] RE::PlayerCharacter* getPlayer() noexcept;
    [[nodiscard]] PlayerNodes* getPlayerNodes() noexcept;
    [[nodiscard]] RE::NiNode* getWorldRootNode() noexcept;
    [[nodiscard]] RE::NiNode* getRootNode() noexcept;
    [[nodiscard]] BSFlattenedBoneTree* getFlattenedBoneTree() noexcept;
    [[nodiscard]] RE::NiNode* getFirstPersonSkeleton() noexcept;
    [[nodiscard]] BSFlattenedBoneTree* getFirstPersonBoneTree() noexcept;
    [[nodiscard]] RE::EquippedItem* getEquippedWeaponItem(std::uint32_t index = 0) noexcept;
    [[nodiscard]] RE::EquippedWeaponData* getEquippedWeaponData() noexcept;
    [[nodiscard]] RE::NiNode* getWeaponNode() noexcept;
    void beginNodeLookupFrame() noexcept;
    [[nodiscard]] RE::PlayerCamera* getPlayerCamera() noexcept;
    [[nodiscard]] RE::NiPoint3 getCameraPosition() noexcept;
    [[nodiscard]] RE::NiNode* getLeftHandNode() noexcept;
    [[nodiscard]] RE::NiNode* getRightHandNode() noexcept;

    [[nodiscard]] std::uint32_t getNativeWeaponState(const RE::Actor* actor) noexcept;
    [[nodiscard]] std::uint32_t getNativeGunState(const RE::Actor* actor) noexcept;
    [[nodiscard]] bool IsWeaponDrawn() noexcept;
    [[nodiscard]] bool isInPowerArmor() noexcept;
    [[nodiscard]] bool isInPowerArmorFromBiped() noexcept;
    using PowerArmorStateProvider = bool (*)() noexcept;
    void setPowerArmorStateProvider(PowerArmorStateProvider provider) noexcept;
    [[nodiscard]] bool isExplodableCar(const RE::TESBoundObject* baseForm) noexcept;
    [[nodiscard]] RE::Setting* getIniSetting(const char* name) noexcept;
    [[nodiscard]] RE::Setting* leftHandedModeSetting() noexcept;
    [[nodiscard]] RE::Setting* vrScaleSetting() noexcept;

    void showNotification(const std::string& text);

    [[nodiscard]] RE::NiAVObject* getFirstChild(RE::NiAVObject* object) noexcept;
    [[nodiscard]] RE::NiNode* findNode(RE::NiAVObject* root, const char* name, int maxDepth = 999) noexcept;
    [[nodiscard]] RE::NiNode* find1StChildNode(RE::NiAVObject* root, const char* name) noexcept;
    [[nodiscard]] bool isNodeVisible(const RE::NiAVObject* node) noexcept;
    void updateDown(RE::NiAVObject* node, bool updateSelf, const char* ignoredNode = nullptr) noexcept;
    void updateTransforms(RE::NiAVObject* node) noexcept;
    void updateTransformsDown(RE::NiAVObject* node, bool updateSelf, const char* ignoredNode = nullptr) noexcept;

}

namespace f4vr = rock::fo4vr;
