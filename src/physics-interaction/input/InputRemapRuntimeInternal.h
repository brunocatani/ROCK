#pragma once

#include "physics-interaction/input/InputRemapRuntime.h"

#include "RockConfig.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/input/ButtonLayoutApply.h"
#include "physics-interaction/input/FunctionBindingPolicy.h"
#include "physics-interaction/input/InputRemapPolicy.h"
#include "physics-interaction/input/ManualScopeInputPolicy.h"
#include "physics-interaction/input/PipboyPauseGesturePolicy.h"
#include "physics-interaction/input/WeaponTriggerRouting.h"

#include <windows.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>

namespace rock::input_remap_runtime::detail
{
    constexpr DWORD kPageExecuteReadWrite = 0x00000040u;

    constexpr std::uint8_t kNoFunctionTag = static_cast<std::uint8_t>(function_binding_policy::Function::Count);
    constexpr std::array<int, button_layout_policy::kSlotCount> kSlotOpenVrBits = {
        button_layout_policy::kTriggerBit,
        button_layout_policy::kGripBit,
        button_layout_policy::kLowerFaceBit,
        button_layout_policy::kUpperFaceBit,
        button_layout_policy::kStickBit,
    };
    static_assert(button_layout_policy::kSlotCount == 5);

    struct ControllerTracker
    {
        std::atomic<std::uint64_t> rawPressed{ 0 };
        std::atomic<std::uint64_t> rawTouched{ 0 };
        std::atomic<std::uint64_t> pressedEdges{ 0 };
        std::atomic<std::uint64_t> releasedEdges{ 0 };
        std::atomic<std::uint64_t> rearmPressedMask{ 0 };
        // Function tag latched when a slot's press edge is recorded so a
        // press+release before the frame tick keeps its bound function.
        std::array<std::atomic<std::uint8_t>, button_layout_policy::kSlotCount> pressedFunctionTags{
            kNoFunctionTag, kNoFunctionTag, kNoFunctionTag, kNoFunctionTag, kNoFunctionTag
        };
        // Last raw analog trigger (Axis1) sample; feeds the left-hand
        // fire remap which presents it on the other wand's state.
        std::atomic<float> triggerAxisX{ 0.0f };
        std::atomic<float> triggerAxisY{ 0.0f };
        // Publish the pair atomically: UI readers may run between controller polls.
        std::atomic<std::uint64_t> thumbstickAxes{ 0 };
        std::atomic<std::uint64_t> sampleSequence{ 0 };
        std::atomic<std::uint64_t> sampleTickMilliseconds{ 0 };
        std::atomic<bool> valid{ false };
    };

    using PipboyRoute = pipboy_pause_gesture_policy::PipboyRoute;
    using ActivateTarget = input_remap_policy::ActivateTarget;

    // -----------------------------------------------------------------------
    // Cross-thread shared state (defined in InputRemapRuntime.cpp)
    // -----------------------------------------------------------------------
    extern std::array<ControllerTracker, 2> s_controllers;
    extern std::array<std::atomic<std::uint64_t>, 2> s_buttonLayouts;

    extern std::mutex s_functionBindingMutex;
    extern function_binding_policy::Composer s_functionBindings;
    extern std::array<function_binding_policy::HandSample, 2> s_functionSamples;
    extern std::array<button_layout_policy::PadLatch, 2> s_functionPadLatches;
    extern std::atomic<bool> s_functionBindingsIdentity;
    extern std::atomic<bool> s_useTargetAvailable;
    extern std::atomic<bool> s_immersiveScopesEnabled;
    extern std::array<std::array<std::atomic<std::uint8_t>, button_layout_policy::kSlotCount>, 2> s_functionTags;
    extern std::array<std::atomic<std::uint32_t>, 2> s_functionsPresented;
    extern std::array<float, function_binding_policy::kFunctionCount> s_configuredBindingSeconds;

    extern std::atomic<bool> s_stopPrimaryActivateUntilRelease;
    extern std::atomic<bool> s_gameplayInputAllowed;
    extern std::atomic<bool> s_pointerMenuInUse;
    extern std::atomic<bool> s_bothHandsHoldWeapons;
    extern std::atomic<std::uint32_t> s_stickClickReserved;
    extern std::atomic<bool> s_weaponDrawn;
    extern std::atomic<bool> s_realMeleeWeaponEquipped;
    extern std::atomic<std::uint32_t> s_weaponRouting;
    extern std::atomic<std::uint32_t> s_equipTriggerReleaseMask;

    extern std::array<std::atomic<bool>, 2> s_handInteractionEngaged;
    extern std::array<std::atomic<std::uint32_t>, 2> s_heldObjectFormId;
    extern std::array<std::atomic<std::uint32_t>, 2> s_heldLooseWeaponFormId;
    extern std::atomic<bool> s_equippedWeaponFiringGripInputActive;

    extern manual_scope_input_policy::RuntimeState s_manualScopeInputState;
    extern manual_scope_input_policy::RuntimeState s_slotOneScopeInputState;
    extern std::atomic<std::int32_t> s_manualScopeSlot;

    extern std::atomic<bool> s_pendingGrenadeQuickDrawHoldRequest;
    extern std::atomic<bool> s_grenadeQuickDrawReleaseToRearm;
    extern std::atomic<bool> s_pendingWorkshopEntryRequest;

    extern std::atomic<bool> s_logicalJumpHeld;
    extern std::atomic<bool> s_logicalJumpReleaseToRearm;

    extern std::atomic<bool> s_hooksInstalled;
    extern std::atomic<bool> s_pipboyMenuOpen;

    // -----------------------------------------------------------------------
    // Small shared helpers
    // -----------------------------------------------------------------------
    [[nodiscard]] constexpr std::size_t controllerIndex(input_remap_policy::Hand hand)
    {
        return hand == input_remap_policy::Hand::Left ? 0u : 1u;
    }

    [[nodiscard]] inline weapon_trigger_routing::Snapshot weaponRouting() noexcept
    {
        return weapon_trigger_routing::Snapshot::unpack(s_weaponRouting.load(std::memory_order_acquire));
    }

    [[nodiscard]] inline bool secondaryOwnsTrigger(input_remap_policy::Hand hand) noexcept
    {
        return weaponRouting().slotOneOwnsTrigger(hand == input_remap_policy::Hand::Left);
    }

    // A separate function: SEH cannot share a frame with objects that unwind.
    [[nodiscard]] inline bool tryExchangeSlot(void** slot, void* expected, void* hook) noexcept
    {
        __try {
            return InterlockedCompareExchangePointer(slot, hook, expected) == expected;
        } __except (
            GetExceptionCode() == EXCEPTION_ACCESS_VIOLATION ? EXCEPTION_EXECUTE_HANDLER : EXCEPTION_CONTINUE_SEARCH) {
            return false;
        }
    }

    /*
     * FRIK, RPS UI and other plugins patch the same OpenVR table with the same
     * protect, write, restore steps, and protection is per page: another
     * thread's restore can make the page read-only between our protect and
     * our write. Each attempt therefore tolerates a refused write and a slot
     * that changed underneath it. A failed install returns false instead of
     * crashing, because installInputRemapHooks is called again every frame.
     */
    template <typename Fn>
    bool patchPointerSlot(void** slot, Fn hook, std::atomic<Fn>& original, const char* label)
    {
        if (!slot) {
            ROCK_LOG_ERROR(Input, "{} hook install failed: slot is null", label);
            return false;
        }
        if (original.load(std::memory_order_acquire) != nullptr) {
            return true;
        }

        auto* const hookPtr = reinterpret_cast<void*>(hook);
        if (*slot == hookPtr) {
            return original.load(std::memory_order_acquire) != nullptr;
        }

        constexpr int kAttempts = 8;
        for (int attempt = 1; attempt <= kAttempts; ++attempt) {
            DWORD oldProtect = 0;
            if (!VirtualProtect(slot, sizeof(void*), kPageExecuteReadWrite, &oldProtect)) {
                ROCK_LOG_ERROR(Input, "{} hook install failed: VirtualProtect failed", label);
                return false;
            }

            void* const current = *slot;
            if (current == hookPtr) {
                VirtualProtect(slot, sizeof(void*), oldProtect, &oldProtect);
                return original.load(std::memory_order_acquire) != nullptr;
            }
            original.store(reinterpret_cast<Fn>(current), std::memory_order_release);
            const bool written = tryExchangeSlot(slot, current, hookPtr);
            FlushInstructionCache(GetCurrentProcess(), slot, sizeof(void*));
            VirtualProtect(slot, sizeof(void*), oldProtect, &oldProtect);

            if (written) {
                if (attempt > 1) {
                    ROCK_LOG_WARN(Input, "{} hook needed {} attempts: another thread was patching the same page", label,
                        attempt);
                }
                ROCK_LOG_INFO(Input, "Installed {} hook at slot=0x{:X}, original=0x{:X}, hook=0x{:X}", label,
                    reinterpret_cast<std::uintptr_t>(slot), reinterpret_cast<std::uintptr_t>(current),
                    reinterpret_cast<std::uintptr_t>(hookPtr));
                return current != nullptr;
            }
            original.store(nullptr, std::memory_order_release);
            SwitchToThread();
        }

        // Retried by the caller each frame, so this logs at a controlled rate.
        static std::atomic<std::uint32_t> s_refusedInstalls{};
        if ((s_refusedInstalls.fetch_add(1, std::memory_order_relaxed) & 0xFF) == 0) {
            ROCK_LOG_ERROR(Input, "{} hook not installed after {} attempts: slot=0x{:X} stayed unwritable; retrying",
                label, kAttempts, reinterpret_cast<std::uintptr_t>(slot));
        }
        return false;
    }

    template <typename Fn>
    bool patchVTableSlot(void** vtable, std::size_t index, Fn hook, std::atomic<Fn>& original, const char* label)
    {
        if (!vtable) {
            ROCK_LOG_ERROR(Input, "{} hook install failed: vtable is null", label);
            return false;
        }

        return patchPointerSlot(&vtable[index], hook, original, label);
    }

    // -----------------------------------------------------------------------
    // Cross-TU functions: Menu / Suppression / Coordinator (InputRemapRuntime.cpp)
    // -----------------------------------------------------------------------
    [[nodiscard]] bool isInputBlockingMenuActive();
    [[nodiscard]] bool isGameStoppingMenuInputActive();
    [[nodiscard]] std::uint64_t uiCapturedButtons(bool isLeft) noexcept;
    [[nodiscard]] bool isProviderOpenVrGameInputSuppressed(input_remap_policy::Hand hand);
    [[nodiscard]] std::uint32_t currentProviderHandInputSuppressionFlagsAtDispatch();
    [[nodiscard]] bool isAnyProviderOpenVrGameInputSuppressed();
    [[nodiscard]] bool shouldBypassProviderOpenVrGameInputSuppression();
    [[nodiscard]] PipboyRoute currentPipboyRoute();
    [[nodiscard]] float bindingHoldSeconds(function_binding_policy::Function function);

    // -----------------------------------------------------------------------
    // Cross-TU functions: OpenVR polling hooks (InputRemapOpenVrHooks.cpp)
    // -----------------------------------------------------------------------
    [[nodiscard]] bool installOpenVrHooks();

    // -----------------------------------------------------------------------
    // Cross-TU functions: Native FO4VR action hooks (InputRemapNativeHooks.cpp)
    // -----------------------------------------------------------------------
    void detectRobCoPalm();
    [[nodiscard]] bool updateNativeActionSuppressionHooks();
    [[nodiscard]] bool dispatchNativeReloadAction();
    [[nodiscard]] bool isTakeEquipHandEngaged(bool primaryHandEvent);
    [[nodiscard]] ActivateTarget classifyActivateTarget(bool primaryHandEvent);
}
