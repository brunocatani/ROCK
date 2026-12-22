#pragma once

#include "physics-interaction/weapon/native/HeldWeaponInstantTransitionPolicy.h"

#include <cstdint>

namespace RE
{
    class ActorEquipManager;
    class BGSEquipSlot;
    class BGSObjectInstance;
    class PlayerCharacter;
}

namespace rock::held_weapon_instant_transition
{
    enum class RequestReason : std::uint8_t
    {
        SameHandTrigger,
        GripZoneSettle,
        InventoryEquip,
        KeptDrawnUnequip,
    };

    enum class ReadinessReason : std::uint8_t
    {
        Ready,
        NotInstalled,
        UnsupportedRuntime,
        TransactionOnOtherThread,
        MissingPlayer,
        PlayerVtableUnreadable,
        PlayerDrawSlotChanged,
        EntryHookChanged,
        DrawCallsiteChanged,
        SheatheCallsiteChanged,
    };

    struct Readiness
    {
        bool ready{ false };
        ReadinessReason reason{ ReadinessReason::NotInstalled };
    };

    enum class ImmediateEquipCode : std::uint8_t
    {
        NotAttempted,
        Accepted,
        MissingInput,
        CapabilityUnavailable,
        NestedScope,
        ManagerRejected,
        InvalidActionTrace,
    };

    struct ImmediateEquipInput
    {
        RE::ActorEquipManager* manager{ nullptr };
        RE::PlayerCharacter* player{ nullptr };
        const RE::BGSObjectInstance* object{ nullptr };
        std::uint32_t stackID{ 0 };
        const RE::BGSEquipSlot* equipSlot{ nullptr };
        RequestReason reason{ RequestReason::SameHandTrigger };
    };

    struct ImmediateEquipResult
    {
        ImmediateEquipCode code{ ImmediateEquipCode::NotAttempted };
        ReadinessReason readinessReason{ ReadinessReason::NotInstalled };
        RequestReason reason{ RequestReason::SameHandTrigger };
        held_weapon_instant_transition_policy::ActionTrace actionTrace{};
        bool attempted{ false };
        bool managerAccepted{ false };

        [[nodiscard]] bool success() const noexcept { return code == ImmediateEquipCode::Accepted; }
    };

    [[nodiscard]] bool install() noexcept;
    [[nodiscard]] Readiness readinessFor(RE::PlayerCharacter* player) noexcept;

    void prepareInstantDraw(RE::PlayerCharacter* player) noexcept;
    void removeAddedPresentationGates(RE::PlayerCharacter* player, float priorCooldown, const char* source) noexcept;

    // Synchronous per-thread transactions (main thread and Pip-Boy UI thread); one open at a time.
    [[nodiscard]] ImmediateEquipResult equipImmediatelyWithoutActions(const ImmediateEquipInput& input) noexcept;

    using KeptDrawnUnequipCall = void (*)(void* context) noexcept;

    struct KeptDrawnUnequipResult
    {
        ImmediateEquipCode code{ ImmediateEquipCode::NotAttempted };
        ReadinessReason readinessReason{ ReadinessReason::NotInstalled };
        held_weapon_instant_transition_policy::ActionTrace actionTrace{};
    };

    [[nodiscard]] KeptDrawnUnequipResult unequipKeepingDrawn(RE::PlayerCharacter* player, KeptDrawnUnequipCall call,
        void* context) noexcept;

    [[nodiscard]] const char* requestReasonName(RequestReason reason) noexcept;
    [[nodiscard]] const char* readinessReasonName(ReadinessReason reason) noexcept;
    [[nodiscard]] const char* immediateEquipCodeName(ImmediateEquipCode code) noexcept;
}
