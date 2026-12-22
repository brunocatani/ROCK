#pragma once

#include "RE/Bethesda/BGSInventoryItem.h"
#include "RE/Bethesda/TESForms.h"
#include "RE/Bethesda/TESObjectREFRs.h"
#include "RE/NetImmerse/NiAVObject.h"
#include "RE/NetImmerse/NiPoint.h"
#include "RE/NetImmerse/NiSmartPointer.h"

#include "physics-interaction/weapon/equip/WeaponInventoryStackSelectionPolicy.h"
#include "physics-interaction/weapon/native/HeldWeaponInstantTransition.h"

#include <array>
#include <cstdint>

namespace RE
{
    class TESObjectREFR;
    class TESObjectWEAP;
}

namespace rock::weapon_equip_transfer
{
    enum class EquipReason : std::uint8_t
    {
        NotAttempted = 0,
        MissingRef,
        MissingPlayer,
        MissingEquipManager,
        DeletedOrDisabled,
        PlayerRef,
        MissingBaseForm,
        UnsupportedBaseForm,
        MissingEquipSlot,
        ActivateRefFailed,
        MissingInventoryList,
        InventoryStackNotFound,
        EquipObjectFailed,
        InstantTransitionUnavailable,
        InvalidNativeActionTrace,
        EquippedIdentityMismatch,
        EquippedStackMismatch,
        ActivateRefThenInstantEquip,
        InventoryInstantEquip,
        OneHandRestoreActive,
    };

    enum class DropReason : std::uint8_t
    {
        NotAttempted = 0,
        MissingPlayer,
        MissingEquippedWeapon,
        UnsupportedEquippedForm,
        MissingInventoryList,
        InventoryStackNotFound,
        RemoveItemFailed,
        DroppedReferenceUnavailable,
        Dropped,
        OneHandRestoreActive,
        UnequipUnavailable,
    };

    struct EquipInput
    {
        RE::NiPointer<RE::TESObjectREFR> heldRef{};
        held_weapon_instant_transition::RequestReason transitionReason{
            held_weapon_instant_transition::RequestReason::SameHandTrigger
        };
        bool secondary{ false };
        bool secondaryLeft{ false };
    };

    struct EquipResult
    {
        bool attempted = false;
        bool transferredToInventory = false;
        bool success = false;
        bool committed = false;
        bool matchedInstanceData = false;
        bool matchedEquippedStack = false;
        bool usedImmediateEquip = false;
        EquipReason reason = EquipReason::NotAttempted;
        std::int32_t count = 1;
        std::uint32_t formID = 0;
        std::uint32_t previousEquippedFormID = 0;
        std::uint32_t observedEquippedFormID = 0;
        std::uintptr_t observedEquippedInstanceData = 0;
        std::uint32_t observedEquipIndex = 0;
        std::uint32_t stackID = 0;
        std::uint32_t preTransferStackCount = 0;
        std::uint32_t postTransferStackCount = 0;
        std::uint32_t stackMutationCandidateCount = 0;
        std::uintptr_t previousEquippedInstanceData = 0;
        std::uintptr_t requestedInstanceData = 0;
        weapon_inventory_stack_selection_policy::Evidence stackSelectionEvidence =
            weapon_inventory_stack_selection_policy::Evidence::None;
        held_weapon_instant_transition::ImmediateEquipResult instantTransition{};
        RE::TESObjectWEAP* weapon = nullptr;
        RE::NiPointer<RE::TESObjectREFR> untransferredRef{};
        RE::NiPointer<RE::NiAVObject> detachedWorldModel{};
    };

    struct EquippedDropInput
    {
        RE::NiPoint3 dropLoc{};
        // Native Euler radians: Rz(z)*Ry(y)*Rx(x).
        RE::NiPoint3 dropRot{};
        bool hasDropLoc{ false };
        bool hasDropRot{ false };
        std::uint32_t index{ 0 };
    };

    struct EquippedDropResult
    {
        bool attempted{ false };
        bool success{ false };
        bool equippedSlotReleased{ false };
        bool matchedInstanceData{ false };
        DropReason reason{ DropReason::NotAttempted };
        std::int32_t count{ 1 };
        std::uint32_t formID{ 0 };
        std::uint32_t stackID{ 0 };
        std::uint32_t droppedFormID{ 0 };
        RE::TESObjectWEAP* weapon{ nullptr };
        RE::ObjectRefHandle handle{};
        RE::NiPointer<RE::TESObjectREFR> droppedRef{};
    };

    [[nodiscard]] const char* equipReasonName(EquipReason reason) noexcept;
    [[nodiscard]] const char* dropReasonName(DropReason reason) noexcept;
    [[nodiscard]] EquipResult transferHeldWeaponToPlayerAndEquip(EquipInput input) noexcept;

    struct InventorySelection
    {
        std::uint32_t formID{};
        std::uint32_t stackIndex{};
        RE::BSTSmartPointer<RE::BGSInventoryItem::Stack> stack{};
        RE::BSTSmartPointer<RE::TBO_InstanceData> instance{};
    };

    [[nodiscard]] InventorySelection captureInventoryWeapon(std::uint32_t formID, std::uint32_t stackIndex) noexcept;
    [[nodiscard]] bool inventoryWeaponCurrent(const InventorySelection& selection) noexcept;
    [[nodiscard]] EquipResult equipInventoryWeapon(const InventorySelection& selection, bool slotOne = false,
        bool slotOneLeft = false) noexcept;
    [[nodiscard]] EquippedDropResult dropEquippedWeaponFromPlayer(const EquippedDropInput& input) noexcept;
    [[nodiscard]] bool unequipExactCurrentWeapon(std::uint32_t formID, std::uintptr_t instanceData) noexcept;
    [[nodiscard]] bool unequipEquippedIndex(std::uint32_t index, std::uint32_t formID,
        std::uintptr_t instanceData) noexcept;
    [[nodiscard]] EquipResult promoteSecondaryToPrimary(std::uint32_t formID, std::uintptr_t instanceData,
        bool secondaryLeft) noexcept;
    [[nodiscard]] bool canRecoverHeldEquip() noexcept;

    struct PipboyRowCopies
    {
        bool valid{ false };
        std::uint32_t copies{ 0 };
        std::array<std::int32_t, 2> wornStack{ -1, -1 };
    };

    [[nodiscard]] PipboyRowCopies pipboyRowCopies(RE::TESObjectWEAP* weapon, std::uint32_t stackIndex) noexcept;
    void separateSpareCopiesFromWornStacks() noexcept;
}
