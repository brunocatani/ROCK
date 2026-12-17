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
        // TriggerHapticPulse has immediately followed GetControllerStateWithPose
        // in every IVRSystem revision that has the state getters; the two
        // adjacent indices above are proven live in-game.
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

        // Hook originals are published with release semantics before the live
        // vtable slot is exchanged so concurrent OpenVR threads never see nullptr.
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
            // The game and ROCK never unload. FRIK is looked up until found:
            // it is a hard requirement, loaded before any pulse matters.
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

        /*
         * Left-hand fire: while the LEFT hand occupies the equipped weapon's
         * firing grip, the game must fire from the LEFT physical trigger. The
         * game reads fire from the primary (right) wand's trigger button bit
         * and analog Axis1, so ROCK presents the left trigger there and blanks
         * the trigger on both physical identities: the right physical trigger
         * goes inert (support hand) and the left wand's own trigger reads
         * empty (no Pip-Boy/flashlight side effects). ROCK's internal reads
         * are captured pre-remap and stay physical.
         */
        [[nodiscard]] bool shouldRemapLeftHandFireTriggerForGame()
        {
            return weaponRouting().leftFiring && !secondaryOwnsTrigger(input_remap_policy::Hand::Left) &&
                s_gameplayInputAllowed.load(std::memory_order_acquire) && !isInputBlockingMenuActive() &&
                !s_pointerMenuInUse.load(std::memory_order_acquire);
        }

        /*
         * Applied uniformly to every caller but the UI's raw read: a caller-module
         * split (skip the cross-map for FRIK.dll polls) broke firing in-game
         * - the game's effective fire input is fed through polls the
         * return-address heuristic attributed to FRIK, so input flow must
         * never fork by caller. The free right hand's phantom trigger curl is
         * instead fixed at its consumer: hFRIK's dynamic hand pose ignores
         * the trigger-tracked finger bones on the free right hand while the
         * weapon-node ownership block (left-firing) is active.
         */
        void applyLeftHandFireTriggerRemapForGame(input_remap_policy::Hand hand, vr::VRControllerState_t* state,
            std::uint32_t stateSize)
        {
            if (!state || stateSize < sizeof(vr::VRControllerState_t)) {
                return;
            }

            constexpr std::uint64_t triggerButtonMask = 1ull << input_remap_policy::kOpenVrSteamVrTriggerButtonId;
            constexpr std::size_t triggerAxisIndex = static_cast<std::size_t>(
                input_remap_policy::kOpenVrSteamVrTriggerButtonId - input_remap_policy::kOpenVrAxisButtonBase);

            if (hand == input_remap_policy::Hand::Right) {
                const auto& leftTracker = s_controllers[controllerIndex(input_remap_policy::Hand::Left)];
                // A UI-owned physical trigger must not reappear on the other
                // wand through ROCK's left-hand firing remap.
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

        /*
         * First edit of every successful controller-state read, before ROCK's
         * capture: the configured layout turns physical buttons into the
         * logical Quest-layout buttons that ROCK, its consumers and the game
         * read. Identity layouts (the default) return without touching state.
         */
        void applyButtonLayout(vr::TrackedDeviceIndex_t deviceIndex, vr::VRControllerState_t* state,
            std::uint32_t stateSize)
        {
            constexpr auto kIdentity = button_layout_policy::pack({});
            if (s_buttonLayouts[0].load(std::memory_order_acquire) == kIdentity &&
                s_buttonLayouts[1].load(std::memory_order_acquire) == kIdentity) {
                return;
            }
            if (!state || stateSize < sizeof(vr::VRControllerState_t)) {
                return;
            }
            input_remap_policy::Hand hand{};
            if (!resolveControllerHand(deviceIndex, hand)) {
                return;
            }
            const auto index = controllerIndex(hand);
            const auto layout = button_layout_policy::unpack(s_buttonLayouts[index].load(std::memory_order_acquire));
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

        /*
         * After the controller layout, before ROCK's capture: presents the
         * player's function bindings on each function's home button (see
         * FunctionBindingPolicy.h). The five layout slots are read as the layout
         * presents them; every other control as it physically is. Default
         * bindings return before touching anything.
         */
        void applyFunctionBindings(vr::TrackedDeviceIndex_t deviceIndex, const vr::VRControllerState_t& physical,
            vr::VRControllerState_t* state, std::uint32_t stateSize)
        {
            if (s_functionBindingsIdentity.load(std::memory_order_acquire) || !state ||
                stateSize < sizeof(vr::VRControllerState_t)) {
                return;
            }
            input_remap_policy::Hand hand{};
            if (!resolveControllerHand(deviceIndex, hand)) {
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
            context.primaryIsLeft = false; // ROCK's primary wand is the right one.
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
                // Trackpad regions latch at the press, as the layout's do.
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
                // The stick's touch stays physical with the stick axes it describes.
                if (static_cast<Slot>(slot) != Slot::StickClick) {
                    state->ulButtonTouched = pressed ? (state->ulButtonTouched | mask) : (state->ulButtonTouched & ~mask);
                }
                if (static_cast<Slot>(slot) == Slot::Trigger) {
                    state->rAxis[layout::kTriggerAxis] = { pressed ? mine.triggerAnalog : 0.0f, 0.0f };
                } else if (static_cast<Slot>(slot) == Slot::Grab) {
                    state->rAxis[layout::kGripAxis] = { pressed ? mine.gripAnalog : 0.0f, 0.0f };
                    // The Touch grip's companion click belongs to the physical grip only.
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

        void captureControllerState(vr::TrackedDeviceIndex_t deviceIndex, vr::VRControllerState_t* state,
            std::uint32_t stateSize)
        {
            if (!state || stateSize < sizeof(vr::VRControllerState_t)) {
                return;
            }

            input_remap_policy::Hand hand{};
            if (!resolveControllerHand(deviceIndex, hand)) {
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
            constexpr std::size_t triggerAxisIndex = static_cast<std::size_t>(
                input_remap_policy::kOpenVrSteamVrTriggerButtonId - input_remap_policy::kOpenVrAxisButtonBase);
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
                /*
                 * Gameplay edges must not originate inside a blocking menu.
                 * The accumulator kept latching press edges during menus; a
                 * grab squeezed at the workbench and still held on exit kept
                 * its latched press (the rearm clear only fires on release),
                 * so the first post-menu frame read held+pressed and started
                 * a phantom primary-only grip mid weapon reassembly - the
                 * "weapon invisible until swap" report. Rearm semantics stay:
                 * a button held through the menu needs a full release and a
                 * fresh gameplay press to act again.
                 */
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

        /*
         * Game-facing edits to one controller-state read, shared by both
         * OpenVR state hooks: per-hand trigger/button blanking (physical
         * reload, support trigger, slot-one trigger ownership), then either
         * provider suppression (whole state cleared) or the left-hand firing
         * cross-map. The caller-bypass check walks the stack, so it runs at
         * most once per read and only when an edit could apply. The bench
         * telemetry sees the raw and game-facing state and why they differ.
         */
        // Physical state for the bench before the button layout rewrites it.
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

        // A stick press that begins while its hand's click is reserved is the
        // bipod's or the placement's whole press: the game never sees it, so it
        // cannot also run the game's own stick-click action. A press already
        // down when the reservation starts stays the game's.
        [[nodiscard]] std::uint64_t reservedStickClickGameMask(bool isLeft, std::uint64_t pressed) noexcept
        {
            constexpr auto stick = 1ull << 32;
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

        // The last game-facing edit per hand ([0] left), for the devbench input action. Stored field by field.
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

            // Tracked on every read so a press is judged from its start.
            const auto stickMask = stateValid ? reservedStickClickGameMask(isLeft, state->ulButtonPressed) : 0ull;
            if (stateValid && !blockingMenu && !bypassed()) {
                const auto reloadMask = physical_reload_input::gameMask(isLeft, state->ulButtonPressed);
                const auto supportMask = support_trigger_input::gameMask(isLeft, state->ulButtonPressed);
                const auto secondaryMask = secondaryOwnsTrigger(hand) ? (1ull << 33) : 0ull;
                const auto mask = reloadMask | supportMask | secondaryMask;
                state->ulButtonPressed &= ~mask;
                state->ulButtonTouched &= ~mask;
                if (mask & (1ull << 33)) {
                    state->rAxis[1] = {};
                }
                // The click only: the stick's touch and axes stay the game's.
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

        // The controller layout, then the function bindings on what it presents.
        void applyLayoutAndBindings(vr::TrackedDeviceIndex_t deviceIndex, vr::VRControllerState_t* state,
            std::uint32_t stateSize)
        {
            if (s_functionBindingsIdentity.load(std::memory_order_acquire) || !state ||
                stateSize < sizeof(vr::VRControllerState_t)) {
                applyButtonLayout(deviceIndex, state, stateSize);
                return;
            }
            const vr::VRControllerState_t physical = *state;
            applyButtonLayout(deviceIndex, state, stateSize);
            applyFunctionBindings(deviceIndex, physical, state, stateSize);
        }

        bool hookedGetControllerState(vr::IVRSystem* system, vr::TrackedDeviceIndex_t controllerDeviceIndex,
            vr::VRControllerState_t* controllerState, std::uint32_t controllerStateSize)
        {
            const auto original = s_originalGetControllerState.load(std::memory_order_acquire);
            const bool result =
                original ? original(system, controllerDeviceIndex, controllerState, controllerStateSize) : false;
            if (!result) {
                testbench_telemetry::observeUnobservedRead(testbench_telemetry::UnobservedRead::Failed);
            }
            if (result) {
                const auto physical = telemetryRawState(controllerState, controllerStateSize);
                applyLayoutAndBindings(controllerDeviceIndex, controllerState, controllerStateSize);
                captureControllerState(controllerDeviceIndex, controllerState, controllerStateSize);
                input_remap_policy::Hand hand{};
                if (resolveControllerHand(controllerDeviceIndex, hand)) {
                    applyGameControllerStateRemap(hand, controllerState, controllerStateSize, physical);
                } else {
                    testbench_telemetry::observeUnobservedRead(testbench_telemetry::UnobservedRead::NoHandRole);
                }
            }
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
            if (!result) {
                testbench_telemetry::observeUnobservedRead(testbench_telemetry::UnobservedRead::Failed);
            }
            if (result) {
                const auto physical = telemetryRawState(controllerState, controllerStateSize);
                applyLayoutAndBindings(controllerDeviceIndex, controllerState, controllerStateSize);
                captureControllerState(controllerDeviceIndex, controllerState, controllerStateSize);
                input_remap_policy::Hand hand{};
                if (resolveControllerHand(controllerDeviceIndex, hand)) {
                    applyGameControllerStateRemap(hand, controllerState, controllerStateSize, physical);
                } else {
                    testbench_telemetry::observeUnobservedRead(testbench_telemetry::UnobservedRead::NoHandRole);
                }
            }
            return result;
        }

        /*
         * While the LEFT hand fires, the game believes the RIGHT wand fired
         * and sends its haptic pulses (weapon fire rumble) there. Retarget
         * game-originated pulses aimed at the RIGHT wand to the LEFT wand so
         * the rumble lands in the hand actually holding the weapon. Only
         * pulses called from the game executable are retargeted: every
         * plugin (ROCK, FRIK, VirtualHolsters' zone pulses, the configurator)
         * addresses a PHYSICAL hand and passes through untouched. A list of
         * exempt plugins sent every other mod's right-hand pulses to the
         * left wand while the left hand fired.
         */
        void hookedTriggerHapticPulse(vr::IVRSystem* system, vr::TrackedDeviceIndex_t controllerDeviceIndex,
            std::uint32_t axisId, unsigned short durationMicroSec)
        {
            const void* callerAddress = _ReturnAddress();
            vr::TrackedDeviceIndex_t targetDeviceIndex = controllerDeviceIndex;
            // With the second weapon in the right hand, the game's queued
            // pulses are already sent to their physical hands when queued
            // (native_secondary_actions); a right-to-left retarget here would
            // move the second weapon's own rumble.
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
            // Haptic reroute degrades gracefully: a failed install only means
            // fire rumble stays on the right wand during left-firing.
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

    /**
     * The last game-facing edit of a hand's controller state, with its age. Fields are read one by one, so a read
     * racing a controller read may mix two of them; it is diagnostic only.
     */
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
