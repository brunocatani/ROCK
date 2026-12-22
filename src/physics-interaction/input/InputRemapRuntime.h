#pragma once

#include <cstdint>
#include "physics-interaction/input/FunctionBindingPolicy.h"
#include "physics-interaction/input/WeaponTriggerRouting.h"

namespace RE
{
    class InputEvent;
}

namespace rock::input_remap_runtime
{
    enum class RawButtonAvailabilityReason : std::uint32_t
    {
        Available = 0,
        HookNotSampled = 1,
        BlockingMenu = 2,
        ReleaseToRearm = 3,
        InvalidButton = 4,
    };

    struct RawButtonState
    {
        bool available{ false };
        bool held{ false };
        bool pressed{ false };
        bool released{ false };
        std::uint64_t sampleSequence{ 0 };
        std::uint32_t sampleAgeMilliseconds{ 0 };
        RawButtonAvailabilityReason availabilityReason{ RawButtonAvailabilityReason::HookNotSampled };
    };

    struct LogicalJumpState
    {
        bool available{ false };
        bool held{ false };
        std::uint64_t sampleSequence{ 0 };
        std::uint64_t pressSequence{ 0 };
        std::uint32_t sampleAgeMilliseconds{ 0 };
        RawButtonAvailabilityReason availabilityReason{ RawButtonAvailabilityReason::HookNotSampled };
    };

    struct PhysicalTraceSnapshot
    {
        bool valid{ false };
        std::uint64_t sequence{ 0 }, ageMilliseconds{ 0 }, pressed{ 0 };
        std::uint64_t pendingPressed{ 0 }, pendingReleased{ 0 }, rearm{ 0 };
        float trigger{ 0.0f };
    };

    PhysicalTraceSnapshot readPhysicalTraceSnapshot(bool isLeft) noexcept;

    struct GameInputEdit
    {
        bool valid{ false };
        std::uint64_t ageMilliseconds{ 0 };
        std::uint64_t logicalPressed{ 0 };
        std::uint64_t gamePressed{ 0 };
        std::uint32_t reasons{ 0 };
        bool bypassed{ false };
    };

    [[nodiscard]] GameInputEdit readGameInputEdit(bool isLeft) noexcept;

    [[nodiscard]] function_binding_policy::Function functionTag(bool isLeft, button_layout_policy::Slot slot) noexcept;

    bool installInputRemapHooks();
    bool isInputRemapHookInstalled();
    std::uint32_t uiInputSuppressionFlags(bool isLeft) noexcept;

    void configurePipboyInput();
    void configureButtonLayout(bool resetGestures = false);

    void setGameplayInputAllowed(bool allowed);
    void setWeaponDrawn(bool weaponDrawn);
    void setRealMeleeWeaponEquipped(bool equipped);
    void setHandHeldWeapon(bool isLeft, bool heldWeapon);
    void setHandInteractionEngaged(bool isLeft, bool engaged);
    void setHeldObjectFormId(bool isLeft, std::uint32_t formId, bool looseWeapon = false);
    void setEquippedWeaponFiringGripInputActive(bool active);
    void setEquippedWeaponPrimaryDetached(bool detached);
    void setEquippedWeaponLeftHandFiringActive(bool active);
    void setPointerMenuInUse(bool inUse);
    void setSlotOneTrigger(bool equipped, bool drawn, bool left) noexcept;
    [[nodiscard]] weapon_trigger_routing::Snapshot publishedWeaponTriggerRouting() noexcept;
    void setBothHandsHoldWeapons(bool occupied) noexcept;
    void setStickClickReserved(bool leftReserved, bool rightReserved) noexcept;
    void setWeaponTransferPending(bool pending);
    void publishWeaponTriggerRouting();
    void blockWeaponTriggerUntilRelease(bool isLeft);
    void setProviderOpenVrGameInputSuppressed(bool isLeft, bool suppressed);
    bool isProviderOpenVrGameInputSuppressedForHand(bool isLeft);
    bool isTriggerGripChordHeld(bool isLeft);
    bool areRawButtonsHeld(bool isLeft, std::uint64_t mask);
    void updateFiringHandReloadInput(float deltaSeconds);
    bool isManualScopeActivationRequested();
    std::int32_t manualScopeSlot();
    bool isMenuInputActive();
    bool hasNativeActivationTarget(bool primaryHand);
    std::uint32_t wandPickRefFormId(bool primaryWand);
    bool shouldSuppressNativeTriggerAction(const RE::InputEvent* event);
    bool isNativePipboyInputSuppressionActive();
    bool isPipboyMenuOpen();
    LogicalJumpState readLogicalJumpState();
    LogicalJumpState readLogicalPalmWheelState();

    bool consumePendingSavedGrabOffsetRequest(bool isLeft);

    bool consumeGrenadeQuickDrawHoldRequest();
    bool consumeWorkshopEntryRequest();
    RawButtonState peekRawButtonState(bool isLeft, int buttonId);
    bool peekRawThumbstick(bool isLeft, float& x, float& y);
    RawButtonState consumeRawButtonState(bool isLeft, int buttonId);
    bool isRawButtonPhysicallyHeld(bool isLeft, int buttonId);
}
