#include "physics-interaction/input/InputRemapRuntimeInternal.h"

#include "physics-interaction/input/ButtonLayoutApply.h"
#include "physics-interaction/input/PhysicalReloadInput.h"
#include "physics-interaction/input/SupportTriggerInput.h"
#include "rock_support/TestbenchTelemetry.h"
#include "rock_support/VRControllers.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <intrin.h>
#include <mutex>
#include <optional>

namespace rock::input_remap_runtime
{
    using namespace detail;

    namespace
    {
        constexpr std::size_t kGetControllerStateVTableIndex = 34;
        constexpr std::size_t kGetControllerStateWithPoseVTableIndex = 35;
        constexpr std::size_t kTriggerHapticPulseVTableIndex = 36;

        using GetControllerState_t = bool (*)(vr::IVRSystem*, vr::TrackedDeviceIndex_t, vr::VRControllerState_t*,
            std::uint32_t);
        using GetControllerStateWithPose_t = bool (*)(vr::IVRSystem*, vr::ETrackingUniverseOrigin,
            vr::TrackedDeviceIndex_t, vr::VRControllerState_t*, std::uint32_t, vr::TrackedDevicePose_t*);
        using TriggerHapticPulse_t = void (*)(vr::IVRSystem*, vr::TrackedDeviceIndex_t, std::uint32_t, unsigned short);

        std::atomic<std::uint64_t> s_nextControllerSampleSequence{ 1 };
        std::array<std::atomic<std::uint8_t>, 2> s_padLatches{};
        std::atomic<std::uint32_t> s_stickClickGameDown{ 0 };
        std::atomic<std::uint32_t> s_stickClickGameHidden{ 0 };
        std::atomic<bool> s_missingVRSystemLogged{ false };
        void** s_vrSystemVTable = nullptr;

        std::atomic<GetControllerState_t> s_originalGetControllerState{ nullptr };
        std::atomic<GetControllerStateWithPose_t> s_originalGetControllerStateWithPose{ nullptr };
        std::atomic<TriggerHapticPulse_t> s_originalTriggerHapticPulse{ nullptr };

        [[nodiscard]] testbench_telemetry::HapticCaller hapticCaller(const void* callerAddress)
        {
            HMODULE callerModule = nullptr;
            if (!callerAddress ||
                !GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                        GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                    reinterpret_cast<LPCWSTR>(callerAddress), &callerModule) ||
                !callerModule) {
                return testbench_telemetry::HapticCaller::Other;
            }
            static const HMODULE game = GetModuleHandleW(nullptr);
            static const HMODULE rock = GetModuleHandleW(L"ROCK.dll");
            static std::atomic<HMODULE> frikCache{ nullptr };
            if (callerModule == game)
                return testbench_telemetry::HapticCaller::Game;
            if (callerModule == rock)
                return testbench_telemetry::HapticCaller::Rock;
            auto frik = frikCache.load(std::memory_order_acquire);
            if (!frik) {
                frik = GetModuleHandleW(L"FRIK.dll");
                if (frik)
                    frikCache.store(frik, std::memory_order_release);
            }
            if (frik && callerModule == frik)
                return testbench_telemetry::HapticCaller::Frik;
            return testbench_telemetry::HapticCaller::Other;
        }

        void clearOpenVrControllerStateForGame(vr::VRControllerState_t* state, std::uint32_t stateSize)
        {
            if (!state || stateSize < sizeof(vr::VRControllerState_t)) {
                return;
            }

            state->ulButtonPressed = 0;
            state->ulButtonTouched = 0;
            for (auto& axis : state->rAxis) {
                axis.x = 0.0f;
                axis.y = 0.0f;
            }
        }

        [[nodiscard]] bool shouldRemapLeftHandFireTriggerForGame()
        {
            return weaponRouting().leftFiring && !secondaryOwnsTrigger(input_remap_policy::Hand::Left) &&
                s_gameplayInputAllowed.load(std::memory_order_acquire) && !isInputBlockingMenuActive() &&
                !s_pointerMenuInUse.load(std::memory_order_acquire);
        }

        // Applied uniformly except UI raw reads; skipping FRIK.dll polls broke firing in-game.
        void applyLeftHandFireTriggerRemapForGame(input_remap_policy::Hand hand, vr::VRControllerState_t* state,
            std::uint32_t stateSize)
        {
            if (!state || stateSize < sizeof(vr::VRControllerState_t)) {
                return;
            }

            constexpr std::uint64_t triggerButtonMask =
                button_layout_policy::bit(button_layout_policy::kTriggerBit);
            constexpr std::size_t triggerAxisIndex = button_layout_policy::kTriggerAxis;

            if (hand == input_remap_policy::Hand::Right) {
                const auto& leftTracker = s_controllers[controllerIndex(input_remap_policy::Hand::Left)];
                const bool leftValid = leftTracker.valid.load(std::memory_order_acquire) &&
                    !isProviderOpenVrGameInputSuppressed(input_remap_policy::Hand::Left) &&
                    (uiCapturedButtons(true) & triggerButtonMask) == 0 && !physical_reload_input::fireBlocked(true) &&
                    !support_trigger_input::blocked(true);
                const std::uint64_t leftPressed =
                    leftValid ? leftTracker.rawPressed.load(std::memory_order_acquire) : 0;
                const std::uint64_t leftTouched =
                    leftValid ? leftTracker.rawTouched.load(std::memory_order_acquire) : 0;
                state->ulButtonPressed =
                    (state->ulButtonPressed & ~triggerButtonMask) | (leftPressed & triggerButtonMask);
                state->ulButtonTouched =
                    (state->ulButtonTouched & ~triggerButtonMask) | (leftTouched & triggerButtonMask);
                state->rAxis[triggerAxisIndex].x =
                    leftValid ? leftTracker.triggerAxisX.load(std::memory_order_acquire) : 0.0f;
                state->rAxis[triggerAxisIndex].y =
                    leftValid ? leftTracker.triggerAxisY.load(std::memory_order_acquire) : 0.0f;
            } else {
                state->ulButtonPressed &= ~triggerButtonMask;
                state->ulButtonTouched &= ~triggerButtonMask;
                state->rAxis[triggerAxisIndex].x = 0.0f;
                state->rAxis[triggerAxisIndex].y = 0.0f;
            }
        }

        [[nodiscard]] bool resolveControllerHand(vr::TrackedDeviceIndex_t deviceIndex,
            input_remap_policy::Hand& outHand)
        {
            auto* system = vr::VRSystem();
            if (!system || deviceIndex == vr::k_unTrackedDeviceIndexInvalid) {
                return false;
            }

            const auto rightIndex = system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_RightHand);
            if (deviceIndex == rightIndex) {
                outHand = input_remap_policy::Hand::Right;
                return true;
            }

            const auto leftIndex = system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_LeftHand);
            if (deviceIndex == leftIndex) {
                outHand = input_remap_policy::Hand::Left;
                return true;
            }

            return false;
        }

        void applyButtonLayout(const input_remap_policy::Hand hand, vr::VRControllerState_t* state,
            std::uint32_t stateSize)
        {
            constexpr auto kIdentity = button_layout_policy::pack({});
            const auto index = controllerIndex(hand);
            const auto packed = s_buttonLayouts[index].load(std::memory_order_acquire);
            if (packed == kIdentity || !state || stateSize < sizeof(vr::VRControllerState_t)) {
                return;
            }
            const auto layout = button_layout_policy::unpack(packed);
            if (layout.identity()) {
                return;
            }

            using button_layout_policy::PadLatch;
            auto& latchSlot = s_padLatches[index];
            const auto pressLatch = button_layout_policy::resolvePressLatch(layout, *state);
            auto latch = static_cast<PadLatch>(latchSlot.load(std::memory_order_acquire));
            if (pressLatch == PadLatch::Released) {
                latchSlot.store(static_cast<std::uint8_t>(PadLatch::Released), std::memory_order_release);
                latch = PadLatch::Released;
            } else if (latch == PadLatch::Released) {
                auto expected = static_cast<std::uint8_t>(PadLatch::Released);
                if (latchSlot.compare_exchange_strong(expected, static_cast<std::uint8_t>(pressLatch),
                        std::memory_order_acq_rel)) {
                    latch = pressLatch;
                } else {
                    latch = static_cast<PadLatch>(expected);
                }
            }
            button_layout_policy::apply(layout, *state, latch);
        }

        [[nodiscard]] double steadySeconds() noexcept
        {
            return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        }

        void applyFunctionBindings(const input_remap_policy::Hand hand, const vr::VRControllerState_t& physical,
            vr::VRControllerState_t* state, std::uint32_t stateSize)
        {
            if (s_functionBindingsIdentity.load(std::memory_order_acquire) || !state ||
                stateSize < sizeof(vr::VRControllerState_t)) {
                return;
            }
            namespace fb = function_binding_policy;
            namespace layout = button_layout_policy;
            using layout::PadLatch;
            using layout::Slot;
            using layout::Source;
            const bool isLeft = hand == input_remap_policy::Hand::Left;
            const std::size_t side = isLeft ? 0 : 1;

            fb::Context context{};
            context.firingIsLeft = weaponRouting().leftFiring;
            context.primaryIsLeft = false;
            context.bypass = !s_gameplayInputAllowed.load(std::memory_order_acquire) || isInputBlockingMenuActive();
            if (!s_useTargetAvailable.load(std::memory_order_acquire)) {
                context.eligible &= ~fb::functionBit(fb::Function::Use);
            }
            if (!s_immersiveScopesEnabled.load(std::memory_order_acquire) ||
                !s_weaponDrawn.load(std::memory_order_acquire)) {
                context.eligible &= ~fb::functionBit(fb::Function::Scope);
            }
            context.seconds = steadySeconds();

            std::array<fb::HandOutput, 2> output{};
            {
                std::scoped_lock lock(s_functionBindingMutex);
                context.gestureSeconds = s_configuredBindingSeconds;
                auto& latch = s_functionPadLatches[side];
                if ((physical.ulButtonPressed & layout::bit(layout::kStickBit)) == 0) {
                    latch = PadLatch::Released;
                } else if (latch == PadLatch::Released) {
                    latch = layout::latchFor(layout::classifyPadRegion(physical.rAxis[layout::kStickAxis].x,
                        physical.rAxis[layout::kStickAxis].y));
                }
                auto& sample = s_functionSamples[side];
                for (std::size_t index = 0; index < fb::kSourceCount; ++index) {
                    const auto source = static_cast<Source>(index);
                    sample.pressed[index] = fb::slotOf(source) != Slot::Count
                        ? layout::sampleSource(source, *state, PadLatch::Stick).pressed
                        : layout::sampleSource(source, physical, latch).pressed;
                }
                sample.triggerAnalog = state->rAxis[layout::kTriggerAxis].x;
                sample.gripAnalog = state->rAxis[layout::kGripAxis].x;
                output = s_functionBindings.update(context, s_functionSamples);
            }
            for (std::size_t handIndex = 0; handIndex < 2; ++handIndex) {
                for (std::size_t slot = 0; slot < layout::kSlotCount; ++slot) {
                    const auto tag = output[handIndex].synthesized[slot] ? output[handIndex].tag[slot] : fb::Function::Count;
                    s_functionTags[handIndex][slot].store(static_cast<std::uint8_t>(tag), std::memory_order_release);
                }
                s_functionsPresented[handIndex].store(output[handIndex].functions, std::memory_order_release);
            }

            const auto& mine = output[side];
            constexpr int kSlotBits[layout::kSlotCount] = { layout::kTriggerBit, layout::kGripBit, layout::kLowerFaceBit,
                layout::kUpperFaceBit, layout::kStickBit };
            for (std::size_t slot = 0; slot < layout::kSlotCount; ++slot) {
                if (!mine.synthesized[slot]) {
                    continue;
                }
                const auto mask = layout::bit(kSlotBits[slot]);
                const bool pressed = mine.pressed[slot];
                state->ulButtonPressed = pressed ? (state->ulButtonPressed | mask) : (state->ulButtonPressed & ~mask);
                if (static_cast<Slot>(slot) != Slot::StickClick) {
                    state->ulButtonTouched = pressed ? (state->ulButtonTouched | mask) : (state->ulButtonTouched & ~mask);
                }
                if (static_cast<Slot>(slot) == Slot::Trigger) {
                    state->rAxis[layout::kTriggerAxis] = { pressed ? mine.triggerAnalog : 0.0f, 0.0f };
                } else if (static_cast<Slot>(slot) == Slot::Grab) {
                    state->rAxis[layout::kGripAxis] = { pressed ? mine.gripAnalog : 0.0f, 0.0f };
                    state->ulButtonPressed &= ~layout::bit(layout::kGripClickBit);
                    state->ulButtonTouched &= ~layout::bit(layout::kGripClickBit);
                }
            }
        }


        void clearButtonEdges(ControllerTracker& tracker, std::uint64_t mask)
        {
            tracker.pressedEdges.fetch_and(~mask, std::memory_order_acq_rel);
            tracker.releasedEdges.fetch_and(~mask, std::memory_order_acq_rel);
            for (std::size_t slot = 0; slot < button_layout_policy::kSlotCount; ++slot) {
                if ((mask & button_layout_policy::bit(kSlotOpenVrBits[slot])) != 0) {
                    tracker.pressedFunctionTags[slot].store(kNoFunctionTag, std::memory_order_release);
                }
            }
        }

        void captureControllerState(const input_remap_policy::Hand hand, vr::VRControllerState_t* state,
            std::uint32_t stateSize)
        {
            if (!state || stateSize < sizeof(vr::VRControllerState_t)) {
                return;
            }

            const std::size_t handIndex = controllerIndex(hand);
            auto& tracker = s_controllers[handIndex];
            const std::uint64_t rawPressed = state->ulButtonPressed;
            const std::uint64_t rawTouched = state->ulButtonTouched;
            std::uint64_t axes{};
            static_assert(sizeof(state->rAxis[0]) == sizeof(axes));
            std::memcpy(&axes, &state->rAxis[0], sizeof(axes));
            tracker.thumbstickAxes.store(axes, std::memory_order_release);
            constexpr std::size_t triggerAxisIndex = button_layout_policy::kTriggerAxis;
            tracker.triggerAxisX.store(state->rAxis[triggerAxisIndex].x, std::memory_order_release);
            tracker.triggerAxisY.store(state->rAxis[triggerAxisIndex].y, std::memory_order_release);
            tracker.sampleTickMilliseconds.store(GetTickCount64(), std::memory_order_release);
            tracker.sampleSequence.store(s_nextControllerSampleSequence.fetch_add(1, std::memory_order_acq_rel),
                std::memory_order_release);

            const bool hadPrevious = tracker.valid.exchange(true, std::memory_order_acq_rel);
            const std::uint64_t previousRawPressed = tracker.rawPressed.exchange(rawPressed, std::memory_order_acq_rel);
            tracker.rawTouched.store(rawTouched, std::memory_order_release);

            const auto rawTransition =
                input_remap_policy::evaluateEdgeTransition(hadPrevious, previousRawPressed, rawPressed);
            if (hadPrevious) {
                if (rawTransition.pressedEdges != 0) {
                    const bool identityBindings = s_functionBindingsIdentity.load(std::memory_order_acquire);
                    for (std::size_t slot = 0; slot < button_layout_policy::kSlotCount; ++slot) {
                        if ((rawTransition.pressedEdges & button_layout_policy::bit(kSlotOpenVrBits[slot])) != 0) {
                            const std::uint8_t tag = identityBindings
                                ? kNoFunctionTag
                                : s_functionTags[handIndex][slot].load(std::memory_order_acquire);
                            tracker.pressedFunctionTags[slot].store(tag, std::memory_order_release);
                        }
                    }
                }
                tracker.pressedEdges.fetch_or(rawTransition.pressedEdges, std::memory_order_acq_rel);
                tracker.releasedEdges.fetch_or(rawTransition.releasedEdges, std::memory_order_acq_rel);
            }

            const bool inputBlockingMenuActive = isInputBlockingMenuActive();
            if (inputBlockingMenuActive) {
                tracker.rearmPressedMask.fetch_or(rawPressed, std::memory_order_acq_rel);
                clearButtonEdges(tracker, ~0ull);
            } else {
                const auto rearmMask = tracker.rearmPressedMask.load(std::memory_order_acquire);
                const auto releasedFromRearm = rearmMask & ~rawPressed;
                if (releasedFromRearm != 0) {
                    clearButtonEdges(tracker, releasedFromRearm);
                    tracker.rearmPressedMask.fetch_and(~releasedFromRearm, std::memory_order_acq_rel);
                }
            }
        }

        [[nodiscard]] testbench_telemetry::RawControllerState telemetryRawState(const vr::VRControllerState_t* state,
            std::uint32_t stateSize) noexcept
        {
            testbench_telemetry::RawControllerState raw{};
            if (state && stateSize >= sizeof(vr::VRControllerState_t) && testbench_telemetry::enabled()) {
                raw.pressed = state->ulButtonPressed;
                raw.touched = state->ulButtonTouched;
                for (std::size_t axis = 0; axis < 5; ++axis) {
                    raw.axes[axis * 2] = state->rAxis[axis].x;
                    raw.axes[axis * 2 + 1] = state->rAxis[axis].y;
                }
            }
            return raw;
        }

        [[nodiscard]] std::uint64_t reservedStickClickGameMask(bool isLeft, std::uint64_t pressed) noexcept
        {
            constexpr auto stick = button_layout_policy::bit(button_layout_policy::kStickBit);
            const auto bit = isLeft ? 1u : 2u;
            if (!(pressed & stick)) {
                s_stickClickGameDown.fetch_and(~bit, std::memory_order_acq_rel);
                s_stickClickGameHidden.fetch_and(~bit, std::memory_order_acq_rel);
                return 0;
            }
            const bool wasDown = (s_stickClickGameDown.fetch_or(bit, std::memory_order_acq_rel) & bit) != 0;
            if (!wasDown && (s_stickClickReserved.load(std::memory_order_acquire) & bit))
                s_stickClickGameHidden.fetch_or(bit, std::memory_order_acq_rel);
            return (s_stickClickGameHidden.load(std::memory_order_acquire) & bit) ? stick : 0;
        }

        struct GameInputEditSlot
        {
            std::atomic<std::uint64_t> logicalPressed{ 0 };
            std::atomic<std::uint64_t> gamePressed{ 0 };
            std::atomic<std::uint32_t> reasons{ 0 };
            std::atomic<bool> bypassed{ false };
            std::atomic<std::uint64_t> tickMilliseconds{ 0 };
        };

        std::array<GameInputEditSlot, 2> s_gameInputEdits;

        void applyGameControllerStateRemap(const input_remap_policy::Hand hand, vr::VRControllerState_t* state,
            const std::uint32_t stateSize, const testbench_telemetry::RawControllerState& raw)
        {
            const bool stateValid = state && stateSize >= sizeof(vr::VRControllerState_t);
            const auto logicalPressed = stateValid ? state->ulButtonPressed : 0ull;
            std::optional<bool> bypassCache;
            const auto bypassed = [&] {
                if (!bypassCache) {
                    bypassCache = shouldBypassProviderOpenVrGameInputSuppression();
                }
                return *bypassCache;
            };
            const bool isLeft = hand == input_remap_policy::Hand::Left;
            const bool blockingMenu = isInputBlockingMenuActive();
            std::uint32_t reasons = blockingMenu ? testbench_telemetry::kInputBlockingMenu : 0u;

            const auto stickMask = stateValid ? reservedStickClickGameMask(isLeft, state->ulButtonPressed) : 0ull;
            if (stateValid && !blockingMenu && !bypassed()) {
                const auto reloadMask = physical_reload_input::gameMask(isLeft, state->ulButtonPressed);
                const auto supportMask = support_trigger_input::gameMask(isLeft, state->ulButtonPressed);
                constexpr auto triggerMask = button_layout_policy::bit(button_layout_policy::kTriggerBit);
                const auto secondaryMask = secondaryOwnsTrigger(hand) ? triggerMask : 0ull;
                const auto mask = reloadMask | supportMask | secondaryMask;
                state->ulButtonPressed &= ~mask;
                state->ulButtonTouched &= ~mask;
                if (mask & triggerMask) {
                    state->rAxis[button_layout_policy::kTriggerAxis] = {};
                }
                state->ulButtonPressed &= ~stickMask;
                reasons |= (reloadMask ? testbench_telemetry::kBlankPhysicalReload : 0u) |
                    (supportMask ? testbench_telemetry::kBlankSupportTrigger : 0u) |
                    (secondaryMask ? testbench_telemetry::kBlankSecondaryOwnsTrigger : 0u) |
                    (stickMask ? testbench_telemetry::kBlankStickClickReserved : 0u);
            }
            if (isProviderOpenVrGameInputSuppressed(hand) && !bypassed()) {
                clearOpenVrControllerStateForGame(state, stateSize);
                reasons |= testbench_telemetry::kBlankProviderSuppressed;
            } else if (shouldRemapLeftHandFireTriggerForGame() && !bypassed()) {
                applyLeftHandFireTriggerRemapForGame(hand, state, stateSize);
                reasons |= testbench_telemetry::kLeftFireRemapApplied;
            }
            if (stateValid) {
                testbench_telemetry::observeControllerState(isLeft, raw, state->ulButtonPressed, state->rAxis[1].x,
                    reasons, bypassCache.value_or(false));
                auto& edit = s_gameInputEdits[isLeft ? 0u : 1u];
                edit.logicalPressed.store(logicalPressed, std::memory_order_relaxed);
                edit.gamePressed.store(state->ulButtonPressed, std::memory_order_relaxed);
                edit.reasons.store(reasons, std::memory_order_relaxed);
                edit.bypassed.store(bypassCache.value_or(false), std::memory_order_relaxed);
                edit.tickMilliseconds.store(GetTickCount64(), std::memory_order_release);
            }
        }

        void applyLayoutAndBindings(const input_remap_policy::Hand hand, vr::VRControllerState_t* state,
            std::uint32_t stateSize)
        {
            if (s_functionBindingsIdentity.load(std::memory_order_acquire) || !state ||
                stateSize < sizeof(vr::VRControllerState_t)) {
                applyButtonLayout(hand, state, stateSize);
                return;
            }
            const vr::VRControllerState_t physical = *state;
            applyButtonLayout(hand, state, stateSize);
            applyFunctionBindings(hand, physical, state, stateSize);
        }

        void processControllerState(vr::TrackedDeviceIndex_t controllerDeviceIndex,
            vr::VRControllerState_t* controllerState, std::uint32_t controllerStateSize, bool readSucceeded)
        {
            if (!readSucceeded) {
                testbench_telemetry::observeUnobservedRead(testbench_telemetry::UnobservedRead::Failed);
                return;
            }
            input_remap_policy::Hand hand{};
            if (!resolveControllerHand(controllerDeviceIndex, hand)) {
                testbench_telemetry::observeUnobservedRead(testbench_telemetry::UnobservedRead::NoHandRole);
                return;
            }
            const auto physical = telemetryRawState(controllerState, controllerStateSize);
            applyLayoutAndBindings(hand, controllerState, controllerStateSize);
            captureControllerState(hand, controllerState, controllerStateSize);
            applyGameControllerStateRemap(hand, controllerState, controllerStateSize, physical);
        }

        bool hookedGetControllerState(vr::IVRSystem* system, vr::TrackedDeviceIndex_t controllerDeviceIndex,
            vr::VRControllerState_t* controllerState, std::uint32_t controllerStateSize)
        {
            const auto original = s_originalGetControllerState.load(std::memory_order_acquire);
            const bool result =
                original ? original(system, controllerDeviceIndex, controllerState, controllerStateSize) : false;
            processControllerState(controllerDeviceIndex, controllerState, controllerStateSize, result);
            return result;
        }

        bool hookedGetControllerStateWithPose(vr::IVRSystem* system, vr::ETrackingUniverseOrigin origin,
            vr::TrackedDeviceIndex_t controllerDeviceIndex, vr::VRControllerState_t* controllerState,
            std::uint32_t controllerStateSize, vr::TrackedDevicePose_t* trackedDevicePose)
        {
            const auto original = s_originalGetControllerStateWithPose.load(std::memory_order_acquire);
            const bool result = original ? original(system, origin, controllerDeviceIndex, controllerState,
                                               controllerStateSize, trackedDevicePose)
                                         : false;
            processControllerState(controllerDeviceIndex, controllerState, controllerStateSize, result);
            return result;
        }

        void hookedTriggerHapticPulse(vr::IVRSystem* system, vr::TrackedDeviceIndex_t controllerDeviceIndex,
            std::uint32_t axisId, unsigned short durationMicroSec)
        {
            const void* callerAddress = _ReturnAddress();
            vr::TrackedDeviceIndex_t targetDeviceIndex = controllerDeviceIndex;
            const auto caller = hapticCaller(callerAddress);
            if (shouldRemapLeftHandFireTriggerForGame() && !secondaryOwnsTrigger(input_remap_policy::Hand::Right) &&
                caller == testbench_telemetry::HapticCaller::Game) {
                input_remap_policy::Hand hand{};
                if (resolveControllerHand(controllerDeviceIndex, hand) && hand == input_remap_policy::Hand::Right) {
                    const auto leftIndex = system
                        ? system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_LeftHand)
                        : vr::k_unTrackedDeviceIndexInvalid;
                    if (leftIndex != vr::k_unTrackedDeviceIndexInvalid) {
                        targetDeviceIndex = leftIndex;
                    }
                }
            }
            if (testbench_telemetry::enabled()) {
                input_remap_policy::Hand pulseHand{};
                if (resolveControllerHand(targetDeviceIndex, pulseHand)) {
                    testbench_telemetry::recordHaptic(pulseHand == input_remap_policy::Hand::Left, durationMicroSec,
                        caller, targetDeviceIndex != controllerDeviceIndex);
                }
            }
            if (const auto original = s_originalTriggerHapticPulse.load(std::memory_order_acquire)) {
                original(system, targetDeviceIndex, axisId, durationMicroSec);
            }
        }


        RawButtonState readRawButtonState(bool isLeft, int buttonId, bool consumeEdges)
        {
            RawButtonState result{};
            const auto mask = input_remap_policy::buttonMask(buttonId);
            if (mask == 0) {
                result.availabilityReason = RawButtonAvailabilityReason::InvalidButton;
                return result;
            }

            auto& tracker = s_controllers[isLeft ? 0u : 1u];
            if (!tracker.valid.load(std::memory_order_acquire)) {
                return result;
            }

            result.sampleSequence = tracker.sampleSequence.load(std::memory_order_acquire);
            const auto sampleTick = tracker.sampleTickMilliseconds.load(std::memory_order_acquire);
            const auto now = GetTickCount64();
            result.sampleAgeMilliseconds = static_cast<std::uint32_t>(
                (std::min<std::uint64_t>)(now >= sampleTick ? now - sampleTick : 0, UINT32_MAX));
            result.available = true;
            result.availabilityReason = RawButtonAvailabilityReason::Available;
            const auto rawPressed = tracker.rawPressed.load(std::memory_order_acquire);
            const bool rawHeld = (rawPressed & mask) != 0;

            if ((uiCapturedButtons(isLeft) & mask) != 0) {
                if (rawHeld)
                    tracker.rearmPressedMask.fetch_or(mask, std::memory_order_acq_rel);
                clearButtonEdges(tracker, mask);
                result.available = false;
                result.availabilityReason = RawButtonAvailabilityReason::ReleaseToRearm;
                return result;
            }

            if (isInputBlockingMenuActive()) {
                if (rawHeld) {
                    tracker.rearmPressedMask.fetch_or(mask, std::memory_order_acq_rel);
                }
                clearButtonEdges(tracker, mask);
                result.available = false;
                result.availabilityReason = RawButtonAvailabilityReason::BlockingMenu;
                return result;
            }

            if ((tracker.rearmPressedMask.load(std::memory_order_acquire) & mask) != 0) {
                clearButtonEdges(tracker, mask);
                if (!rawHeld) {
                    tracker.rearmPressedMask.fetch_and(~mask, std::memory_order_acq_rel);
                }
                result.available = false;
                result.availabilityReason = RawButtonAvailabilityReason::ReleaseToRearm;
                return result;
            }

            result.held = rawHeld;

            if (consumeEdges) {
                result.pressed = (tracker.pressedEdges.fetch_and(~mask, std::memory_order_acq_rel) & mask) != 0;
                result.released = (tracker.releasedEdges.fetch_and(~mask, std::memory_order_acq_rel) & mask) != 0;
            } else {
                result.pressed = (tracker.pressedEdges.load(std::memory_order_acquire) & mask) != 0;
                result.released = (tracker.releasedEdges.load(std::memory_order_acquire) & mask) != 0;
            }

            return result;
        }

    }

    namespace detail
    {
        bool installOpenVrHooks()
        {
            if (s_hooksInstalled.load(std::memory_order_acquire)) {
                return true;
            }

            auto* system = vr::VRSystem();
            if (!system) {
                if (!s_missingVRSystemLogged.exchange(true, std::memory_order_acq_rel)) {
                    ROCK_LOG_WARN(Input, "OpenVR IVRSystem unavailable; input remap hook will retry");
                }
                return false;
            }

            auto*** objectVTable = reinterpret_cast<void***>(system);
            s_vrSystemVTable = objectVTable ? *objectVTable : nullptr;

            const bool stateHooked = patchVTableSlot(s_vrSystemVTable, kGetControllerStateVTableIndex,
                &hookedGetControllerState, s_originalGetControllerState, "IVRSystem::GetControllerState");
            const bool stateWithPoseHooked = patchVTableSlot(s_vrSystemVTable, kGetControllerStateWithPoseVTableIndex,
                &hookedGetControllerStateWithPose, s_originalGetControllerStateWithPose,
                "IVRSystem::GetControllerStateWithPose");
            if (!patchVTableSlot(s_vrSystemVTable, kTriggerHapticPulseVTableIndex, &hookedTriggerHapticPulse,
                    s_originalTriggerHapticPulse, "IVRSystem::TriggerHapticPulse")) {
                ROCK_LOG_WARN(Input, "TriggerHapticPulse hook unavailable; left-firing haptics stay on the right wand");
            }

            const bool installed = stateHooked && stateWithPoseHooked;
            s_hooksInstalled.store(installed, std::memory_order_release);
            return installed;
        }
    }

    PhysicalTraceSnapshot readPhysicalTraceSnapshot(bool isLeft) noexcept
    {
        const auto& tracker = s_controllers[isLeft ? 0u : 1u];
        const auto sampleTick = tracker.sampleTickMilliseconds.load(std::memory_order_acquire);
        const auto now = GetTickCount64();
        return {
            .valid = tracker.valid.load(std::memory_order_acquire),
            .sequence = tracker.sampleSequence.load(std::memory_order_acquire),
            .ageMilliseconds = now >= sampleTick ? now - sampleTick : 0,
            .pressed = tracker.rawPressed.load(std::memory_order_acquire),
            .pendingPressed = tracker.pressedEdges.load(std::memory_order_acquire),
            .pendingReleased = tracker.releasedEdges.load(std::memory_order_acquire),
            .rearm = tracker.rearmPressedMask.load(std::memory_order_acquire),
            .trigger = tracker.triggerAxisX.load(std::memory_order_acquire),
        };
    }

    GameInputEdit readGameInputEdit(bool isLeft) noexcept
    {
        const auto& edit = s_gameInputEdits[isLeft ? 0u : 1u];
        const auto tick = edit.tickMilliseconds.load(std::memory_order_acquire);
        if (tick == 0)
            return {};
        const auto now = GetTickCount64();
        return {
            .valid = true,
            .ageMilliseconds = now >= tick ? now - tick : 0,
            .logicalPressed = edit.logicalPressed.load(std::memory_order_relaxed),
            .gamePressed = edit.gamePressed.load(std::memory_order_relaxed),
            .reasons = edit.reasons.load(std::memory_order_relaxed),
            .bypassed = edit.bypassed.load(std::memory_order_relaxed),
        };
    }

    RawButtonState peekRawButtonState(bool isLeft, int buttonId) { return readRawButtonState(isLeft, buttonId, false); }

    bool peekRawThumbstick(bool isLeft, float& x, float& y)
    {
        x = y = 0.0f;
        const auto raw = peekRawButtonState(isLeft, 32);
        if (!raw.available || raw.availabilityReason != RawButtonAvailabilityReason::Available ||
            raw.sampleAgeMilliseconds > 100) {
            return false;
        }
        const auto bits = s_controllers[isLeft ? 0u : 1u].thumbstickAxes.load(std::memory_order_acquire);
        vr::VRControllerAxis_t axes{};
        std::memcpy(&axes, &bits, sizeof(axes));
        if (!std::isfinite(axes.x) || !std::isfinite(axes.y))
            return false;
        x = std::clamp(axes.x, -1.0f, 1.0f);
        y = std::clamp(axes.y, -1.0f, 1.0f);
        return true;
    }

    RawButtonState consumeRawButtonState(bool isLeft, int buttonId)
    {
        return readRawButtonState(isLeft, buttonId, true);
    }

    bool isRawButtonPhysicallyHeld(bool isLeft, int buttonId)
    {
        const auto mask = input_remap_policy::buttonMask(buttonId);
        if (mask == 0) {
            return false;
        }

        const auto& tracker = s_controllers[isLeft ? 0u : 1u];
        return tracker.valid.load(std::memory_order_acquire) &&
            (tracker.rawPressed.load(std::memory_order_acquire) & mask) != 0;
    }

    bool isTriggerGripChordHeld(bool isLeft)
    {
        const auto& tracker = s_controllers[isLeft ? 0u : 1u];
        return input_remap_policy::triggerGripChordHeld(tracker.valid.load(std::memory_order_acquire) &&
                s_gameplayInputAllowed.load(std::memory_order_acquire) && !isInputBlockingMenuActive(),
            tracker.rawPressed.load(std::memory_order_acquire),
            tracker.rearmPressedMask.load(std::memory_order_acquire));
    }

    bool areRawButtonsHeld(bool isLeft, std::uint64_t mask)
    {
        if (!mask)
            return true;
        const auto& tracker = s_controllers[isLeft ? 0u : 1u];
        return input_remap_policy::buttonChordHeld(tracker.valid.load(std::memory_order_acquire) &&
                s_gameplayInputAllowed.load(std::memory_order_acquire) && !isInputBlockingMenuActive(),
            tracker.rawPressed.load(std::memory_order_acquire),
            tracker.rearmPressedMask.load(std::memory_order_acquire), mask);
    }

}
