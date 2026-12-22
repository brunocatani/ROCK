#pragma once

#include <array>
#include <cstdint>

namespace RE
{
    class Actor;
    class BGSEquipSlot;
    class TESObjectWEAP;
    class TBO_InstanceData;
    class NiAVObject;
}

namespace rock::native_hand_equipment
{
    struct EquippedView
    {
        RE::TESObjectWEAP* weapon = nullptr;
        RE::TBO_InstanceData* instance = nullptr;
        RE::NiAVObject* root = nullptr;
        RE::NiAVObject* bodyRoot = nullptr;
        std::uintptr_t data = 0;
        std::uint32_t slot = 0;
        bool firearm = false;
    };

    // Frame-borrowed views indexed by native equip index (0 = primary, 1 = secondary).
    [[nodiscard]] std::array<EquippedView, 2> equippedViews() noexcept;
    [[nodiscard]] bool hasSecondaryGun() noexcept;
    [[nodiscard]] bool secondaryHandIsLeft() noexcept;
    [[nodiscard]] const void* playerBiped(bool firstPerson) noexcept;
    [[nodiscard]] RE::NiAVObject* resolveAttachment(std::uint32_t index) noexcept;

    [[nodiscard]] bool install() noexcept;

    void observe() noexcept;

    struct DirectedEquip
    {
        std::uint32_t form = 0;
        std::uintptr_t instance = 0;
        bool left = false;
        std::uint64_t sequence = 0;
        bool pending = false;
    };

    [[nodiscard]] DirectedEquip lastDirectedPrimaryEquip() noexcept;
    using SecondaryEquipCall = bool (*)(const RE::BGSEquipSlot* slot, void* context);
    [[nodiscard]] bool equipIntoSecondary(RE::Actor* actor, RE::TESObjectWEAP* weapon, RE::TBO_InstanceData* instance,
        bool left, SecondaryEquipCall equip, void* context) noexcept;

    [[nodiscard]] bool secondaryEquipInProgress(const RE::Actor* actor) noexcept;

    enum class WornHand : std::uint8_t
    {
        None,
        Right,
        Left
    };
    [[nodiscard]] WornHand wornRowHand(std::uint32_t form, int slot, bool& outFiring, bool& outSupported) noexcept;

    struct SupportRequest
    {
        std::uint32_t form = 0;
        std::uintptr_t instance = 0;
        bool attach = false;
        std::uint64_t sequence = 0;
    };

    [[nodiscard]] SupportRequest pendingSupportRequest() noexcept;
    void noteSupportRequestApplied(std::uint64_t sequence, bool supported) noexcept;

    struct PrimaryHand
    {
        std::uint32_t form = 0;
        std::uintptr_t instance = 0;
        bool left = false;
        bool firing = true;
        bool supported = false;
    };

    void recordPrimaryHand(std::uint32_t form, std::uintptr_t instance, bool left, bool firing,
        bool supported) noexcept;

    void directPrimaryHand(std::uint32_t form, std::uintptr_t instance, bool left) noexcept;

    void noteDirectedPrimaryApplied(std::uint64_t sequence) noexcept;

    struct SavedHands
    {
        std::uint32_t primaryForm = 0;
        bool primaryLeft = false;
        bool primaryFiring = true;
        bool primarySupported = false;
        std::uint32_t secondaryForm = 0;
        bool secondaryLeft = true;
    };

    // Any thread.
    [[nodiscard]] SavedHands savedHands() noexcept;
    void restoreHands(const SavedHands& hands) noexcept;
    void applyRestoredHands() noexcept;
}
