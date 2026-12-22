#pragma once
#include "physics-interaction/input/ButtonLayoutPolicy.h"
#include "physics-interaction/input/WeaponTriggerRouting.h"

#include <cstdint>
#include <string_view>

namespace rock::input_remap_policy
{
    [[nodiscard]] constexpr bool isHeldLooseWeaponTarget(std::uint32_t target, std::uint32_t left,
        std::uint32_t right) noexcept
    {
        return target != 0 && (target == left || target == right);
    }

    inline constexpr int kGrabButtonId = button_layout_policy::kGripBit;

    [[nodiscard]] constexpr bool buttonChordHeld(bool available, std::uint64_t pressed, std::uint64_t rearm,
        std::uint64_t chord) noexcept
    {
        return available && chord != 0 && (rearm & chord) == 0 && (pressed & chord) == chord;
    }

    [[nodiscard]] constexpr bool triggerGripChordHeld(bool available, std::uint64_t pressed,
        std::uint64_t rearm) noexcept
    {
        constexpr auto chord =
            button_layout_policy::bit(kGrabButtonId) | button_layout_policy::bit(button_layout_policy::kTriggerBit);
        return buttonChordHeld(available, pressed, rearm, chord);
    }

    inline constexpr std::string_view kNativeTakeEquipFormTypes = "WEAP,ARMO,AMMO,MISC,INGR,ALCH,BOOK,KEYM,SLGM";

    enum class ActivateTarget : std::uint8_t
    {
        Unavailable,
        TakeEquip,
        NativeActivation,
        OtherWandTakeEquip,
        HeldLooseWeapon,
    };

    [[nodiscard]] constexpr bool isTakeEquipTarget(ActivateTarget target) noexcept
    {
        return target == ActivateTarget::TakeEquip || target == ActivateTarget::OtherWandTakeEquip;
    }

    [[nodiscard]] constexpr bool shouldPrioritizeNativeActivation(ActivateTarget target, bool handEngaged) noexcept
    {
        return target == ActivateTarget::NativeActivation || (target == ActivateTarget::TakeEquip && !handEngaged);
    }

    [[nodiscard]] constexpr bool providerSuppressionApplies(bool menuActive, bool requested) noexcept
    {
        return !menuActive && requested;
    }

    enum class Hand : std::uint8_t
    {
        Left,
        Right,
    };

    struct Decision
    {
        bool grabHeld{ false };
        bool grabPressed{ false };
        bool grabReleased{ false };
    };

    [[nodiscard]] constexpr Decision suppressGrabInput(Decision input, bool suppressPress, bool suppressRelease,
        bool holding) noexcept
    {
        if (suppressPress) {
            input.grabPressed = false;
            if (!holding)
                input.grabHeld = false;
        }
        if (suppressRelease) {
            input.grabReleased = false;
            if (holding)
                input.grabHeld = true;
        }
        return input;
    }

    struct NativeActionSuppressionInput
    {
        bool suppressionEnabled{ true };
        bool gameplayInputAllowed{ true };
        bool menuInputActive{ false };
        bool weaponDrawn{ false };
        bool eventHandHeldWeapon{ false };
        bool primaryHandEvent{ false };
        bool equippedWeaponFiringGripInputActive{ false };
        bool equippedWeaponPrimaryDetached{ false };
        bool realMeleeWeaponEquipped{ false };
        bool takeEquipHandEngaged{ false };
        bool takeEquipTargetEligible{ false };
        bool eventMatched{ false };
        bool triggerSourceIsLeft{ false };
        bool weaponTransferPending{ false };
        bool triggerAwaitingRelease{ false };
    };

    [[nodiscard]] constexpr NativeActionSuppressionInput routeWeaponInput(NativeActionSuppressionInput input,
        const weapon_trigger_routing::Snapshot& routing, bool nativePrimary, bool trigger) noexcept
    {
        input.primaryHandEvent = nativePrimary;
        input.triggerSourceIsLeft = routing.physicalSourceIsLeft(nativePrimary, trigger);
        input.eventHandHeldWeapon = routing.holdsLoose(input.triggerSourceIsLeft);
        input.equippedWeaponPrimaryDetached = routing.detached;
        input.weaponTransferPending = trigger && routing.transferPending;
        return input;
    }

    struct LegacyPipboyTriggerOpenInput
    {
        bool pipboyMenuOpen{ false };
        bool eventMatched{ false };
        bool secondaryWandEvent{ false };
    };

    struct NativeActivateReloadInput
    {
        bool gameplayInputAllowed{ true };
        bool menuInputActive{ false };
        bool weaponDrawn{ false };
        bool primaryHandEvent{ false };
        bool firingHandIsPrimaryHand{ false };
        bool buttonJustPressed{ false };
        bool eventMatched{ false };
    };

    struct ManualScopeActivateInput
    {
        bool rawInputCaptureAvailable{ false };
        bool gameplayInputAllowed{ true };
        bool menuInputActive{ false };
        bool weaponDrawn{ false };
        bool primaryHandEvent{ false };
        bool firingHandIsPrimaryHand{ false };
        bool eventMatched{ false };
    };

    struct EquippedWeaponFiringGripInputGate
    {
        bool featureAvailable{ false };
        bool canUseFiringGripInput{ false };
        bool menuInputActive{ false };
    };

    struct HeldWeaponEquipInput
    {
        bool gameplayInputAllowed{ true };
        bool menuInputActive{ false };
        bool heldWeaponAtFrameStart{ false };
        bool heldWeaponNow{ false };
        Hand heldWeaponHand{ Hand::Right };
        Hand triggerInputHand{ Hand::Right };
        bool triggerPressedEdge{ false };
        bool gripZoneEquipEnabled{ false };
        bool gripZoneEquipSettled{ false };
    };

    struct EdgeTransition
    {
        std::uint64_t previousPressedForEvaluation{ 0 };
        std::uint64_t pressedEdges{ 0 };
        std::uint64_t releasedEdges{ 0 };
    };

    [[nodiscard]] constexpr bool isValidButtonId(int buttonId) { return buttonId >= 0 && buttonId < 64; }

    inline constexpr int kOpenVrSteamVrTriggerButtonId = button_layout_policy::kTriggerBit;

    inline constexpr int kOpenVrAcceptButtonId = button_layout_policy::kLowerFaceBit;

    [[nodiscard]] constexpr bool isAllowedGrabButtonId(int buttonId)
    {
        return isValidButtonId(buttonId) && buttonId != kOpenVrSteamVrTriggerButtonId;
    }

    [[nodiscard]] constexpr std::uint64_t buttonMask(int buttonId)
    {
        return isValidButtonId(buttonId) ? (std::uint64_t{ 1 } << static_cast<unsigned>(buttonId)) : 0;
    }

    [[nodiscard]] constexpr bool shouldAllowNativeRealMeleeInput(const NativeActionSuppressionInput& input)
    {
        return input.realMeleeWeaponEquipped && input.weaponDrawn;
    }

    [[nodiscard]] constexpr bool shouldSuppressNativeGripReadyAction(const NativeActionSuppressionInput& input)
    {
        if (shouldAllowNativeRealMeleeInput(input)) {
            return false;
        }
        return input.suppressionEnabled && input.gameplayInputAllowed && !input.menuInputActive &&
            input.eventMatched && (!input.weaponDrawn || input.equippedWeaponFiringGripInputActive);
    }

    [[nodiscard]] constexpr bool shouldSuppressNativeTriggerAction(const NativeActionSuppressionInput& input)
    {
        if (input.eventMatched && input.gameplayInputAllowed && !input.menuInputActive &&
            (input.weaponTransferPending || input.triggerAwaitingRelease))
            return true;
        if (shouldAllowNativeRealMeleeInput(input)) {
            return false;
        }
        return input.suppressionEnabled && input.gameplayInputAllowed && !input.menuInputActive &&
            input.eventMatched &&
            (!input.weaponDrawn || input.eventHandHeldWeapon || input.equippedWeaponPrimaryDetached);
    }

    [[nodiscard]] constexpr bool shouldSuppressNativeGripReloadAction(const NativeActionSuppressionInput& input)
    {
        if (shouldAllowNativeRealMeleeInput(input)) {
            return false;
        }
        return input.suppressionEnabled && input.gameplayInputAllowed && !input.menuInputActive &&
            input.eventMatched && input.weaponDrawn && input.primaryHandEvent;
    }

    [[nodiscard]] constexpr bool shouldRouteFiringHandActivateReload(const NativeActivateReloadInput& input)
    {
        return input.gameplayInputAllowed && !input.menuInputActive && input.weaponDrawn &&
            input.primaryHandEvent && input.firingHandIsPrimaryHand && input.buttonJustPressed && input.eventMatched;
    }

    [[nodiscard]] constexpr bool shouldDeferFiringHandActivateForManualScope(const ManualScopeActivateInput& input)
    {
        return input.rawInputCaptureAvailable && input.gameplayInputAllowed && !input.menuInputActive &&
            input.weaponDrawn && input.primaryHandEvent && input.firingHandIsPrimaryHand && input.eventMatched;
    }

    [[nodiscard]] constexpr bool shouldConsumeEquippedWeaponFiringGripInput(
        const EquippedWeaponFiringGripInputGate& input)
    {
        return input.featureAvailable;
    }

    [[nodiscard]] constexpr bool shouldUseEquippedWeaponFiringGripInput(const EquippedWeaponFiringGripInputGate& input)
    {
        return input.featureAvailable && input.canUseFiringGripInput && !input.menuInputActive;
    }

    [[nodiscard]] constexpr bool shouldRequestHeldWeaponEquip(const HeldWeaponEquipInput& input)
    {
        return input.gameplayInputAllowed && !input.menuInputActive &&
            input.heldWeaponAtFrameStart && input.heldWeaponNow &&
            ((input.triggerPressedEdge && input.triggerInputHand == input.heldWeaponHand) ||
                (input.gripZoneEquipEnabled && input.gripZoneEquipSettled));
    }

    [[nodiscard]] constexpr bool vanillaFavoritesMenuAllowed(bool robcoPalmLoaded, bool rightStickClickReserved)
    {
        return !robcoPalmLoaded && !rightStickClickReserved;
    }

    [[nodiscard]] constexpr bool shouldSuppressNativeFavoritesAction(const NativeActionSuppressionInput& input)
    {
        return input.suppressionEnabled && input.eventMatched;
    }

    [[nodiscard]] constexpr bool shouldSuppressNativeMeleeThrowAction(const NativeActionSuppressionInput& input)
    {
        return input.suppressionEnabled && input.gameplayInputAllowed && !input.menuInputActive &&
            input.eventMatched;
    }

    [[nodiscard]] constexpr bool shouldSuppressLegacyPipboyTriggerOpen(const LegacyPipboyTriggerOpenInput& input)
    {
        return !input.pipboyMenuOpen && input.eventMatched && input.secondaryWandEvent;
    }

    [[nodiscard]] constexpr bool shouldSuppressNativeTakeEquipAction(const NativeActionSuppressionInput& input)
    {
        return input.gameplayInputAllowed && !input.menuInputActive && input.eventMatched &&
            input.takeEquipHandEngaged && input.takeEquipTargetEligible;
    }

    [[nodiscard]] constexpr EdgeTransition evaluateEdgeTransition(bool hadPrevious, std::uint64_t previousPressed,
        std::uint64_t currentPressed)
    {
        if (!hadPrevious) {
            return EdgeTransition{ .previousPressedForEvaluation = currentPressed };
        }

        return EdgeTransition{
            .previousPressedForEvaluation = previousPressed,
            .pressedEdges = currentPressed & ~previousPressed,
            .releasedEdges = previousPressed & ~currentPressed,
        };
    }

}
