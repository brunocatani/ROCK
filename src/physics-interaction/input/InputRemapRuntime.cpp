#include "physics-interaction/input/InputRemapRuntime.h"
#include <RPS_UI_Framework/Input.h>
#include <RobCoPALM/Discovery.h>
#include "physics-interaction/visual/RpsUiQuery.h"
#include "physics-interaction/input/PhysicalReloadInput.h"
#include "physics-interaction/input/SupportTriggerInput.h"
#include "physics-interaction/input/WeaponTriggerRouting.h"
#include "physics-interaction/weapon/native/NativeHandEquipment.h"
#include "physics-interaction/weapon/secondary/NativeSecondaryActions.h"

#include "RockConfig.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/input/ButtonLayoutApply.h"
#include "physics-interaction/input/FunctionBindingText.h"
#include "physics-interaction/input/InputRemapPolicy.h"
#include "physics-interaction/input/ManualScopeInputPolicy.h"
#include "physics-interaction/input/NativeGrenadeThrowRuntime.h"
#include "physics-interaction/input/NativeVatsInputSuppressionPolicy.h"
#include "physics-interaction/input/PipboyPauseGesturePolicy.h"
#include "physics-interaction/input/VatsGrenadeGesturePolicy.h"
#include "physics-interaction/native/NativeCodeBytes.h"
#include "physics-interaction/native/NativeMemory.h"
#include "physics-interaction/native/player/NativeQuickLootPanel.h"
#include "physics-interaction/native/player/NativeWorkshop.h"
#include "physics-interaction/object/FarSelectionBlacklistPolicy.h"

#include "api/ProviderRuntime.h"
#include "physics-interaction/visual/FrikVisualAuthorityBridge.h"

#include "RE/Bethesda/BSLock.h"
#include "RE/Bethesda/BSPointerHandle.h"
#include "RE/Bethesda/ControlMap.h"
#include "RE/Bethesda/InputEvent.h"
#include "RE/Bethesda/PlayerCharacter.h"
#include "RE/Bethesda/TESObjectREFRs.h"
#include "RE/Bethesda/UI.h"
#include "rock_support/Fo4VrRuntime.h"

#include <F4SE/F4SE.h>
#include <REL/Relocation.h>
#include <windows.h>
#include "rock_support/TestbenchTelemetry.h"
#include "rock_support/VRControllers.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <format>
#include <intrin.h>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <RPS/Runtime/HookChain.h>

namespace rock::input_remap_runtime
{
    namespace
    {
        constexpr std::size_t kGetControllerStateVTableIndex = 34;
        constexpr std::size_t kGetControllerStateWithPoseVTableIndex = 35;
        // TriggerHapticPulse has immediately followed GetControllerStateWithPose
        // in every IVRSystem revision that has the state getters; the two
        // adjacent indices above are proven live in-game.
        constexpr std::size_t kTriggerHapticPulseVTableIndex = 36;
        constexpr DWORD kPageExecuteReadWrite = 0x00000040u;
        constexpr std::uintptr_t kReadyWeaponHandlerHandleEventFunctionOffset = 0x0FC9220;
        constexpr std::uintptr_t kReadyWeaponHandlerHandleEventVTableSlotOffset = 0x2D8A4D0;
        constexpr std::uintptr_t kActivateHandlerHandleEventFunctionOffset = 0x0FC7F00;
        constexpr std::uintptr_t kActivateHandlerHandleEventVTableSlotOffset = 0x2D8A640;
        /*
         * FO4VR 1.2.72, raw disassembly. The quick container's input user
         * (vtable 0x2D4DA88, ButtonEvent slot 0x2D4DAE0 -> 0xA93690) handles
         * "WandAccept" from both wands with the Oculus controller kind
         * ([0x59429C0]+0x260 == 1, 0xA93A79). It tells the wands apart by the
         * event's device, an OpenVR tracked device index that 0x1BA6ED0 turns
         * into the controller id the player keeps at +0x8CC (primary) and
         * +0x8D0 (secondary). A secondary press (0xA93AB9..0xA93BBA) acts on the
         * quick container's target with the transfer branch: it opens the
         * container instead of taking the selected item. A primary press
         * (0xA93BEE..0xA93CC9) latches on press and takes the selected item on
         * release (0xA94BD0), dead and living actors keeping their own paths.
         * The other controller kinds never act on a secondary "WandAccept" here.
         */
        constexpr std::uintptr_t kQuickContainerHandleEventFunctionOffset = 0x0A93690;
        constexpr std::uintptr_t kQuickContainerHandleEventVTableSlotOffset = 0x2D4DAE0;
        constexpr std::uintptr_t kFavoritesManagerHandleEventFunctionOffset = 0x12F19D0;
        constexpr std::uintptr_t kFavoritesManagerHandleEventVTableSlotOffset = 0x2DC8520;
        /*
         * FavoritesManager's second opener (vtable slot 5, the slot-12 handler's vtable at
         * 0x2DC84C0): the wand touchpad event. With FO4VR's controller kind 0 (lighthouse:
         * Index, Vive, any non-Oculus/WMR tracking system) it opens Favorites on a centre
         * pad/stick click (direction 8), which on Index blocked PALM on the right stick
         * click. Raw disassembly: 0x12F1A70 tests the primary wand
         * (player+0x8CC), reads [0x59429C0]+0x260 and posts FavoritesMenu through the same
         * 0x20D3C00/0x20D93F0 calls as slot 12; the slot 0x2DC84E8 references it.
         */
        constexpr std::uintptr_t kFavoritesManagerWandPadFunctionOffset = 0x12F1A70;
        constexpr std::uintptr_t kFavoritesManagerWandPadVTableSlotOffset = 0x2DC84E8;
        constexpr std::uintptr_t kMeleeThrowHandlerHandleEventFunctionOffset = 0x0FC8AE0;
        constexpr std::uintptr_t kMeleeThrowHandlerHandleEventVTableSlotOffset = 0x2D8A9F0;
        // JumpHandler::ShouldHandleEvent receives the semantic Jump ButtonEvent
        // produced by FO4VR's configured locomotion input, including the VR
        // analog-up gesture. The hook observes it and always chains unchanged.
        // FO4VR 1.2.72 raw vtable/function verification.
        constexpr std::uintptr_t kJumpHandlerShouldHandleEventFunctionOffset = 0x0FCDC70;
        constexpr std::uintptr_t kJumpHandlerShouldHandleEventVTableSlotOffset = 0x2D8A7F0;
        /*
         * MenuOpenHandler is the MenuControls handler that owns the semantic
         * "Pause" event. FO4VR maps OpenVR button 1 (Quest 2 Y on the
         * secondary wand) to Pause. Its slot-11 processor opens Pause from a
         * released ButtonEvent after verifying the secondary-wand device and
         * all native menu/player gates. Verified from the
         * MenuControls constructor (RVA 0x1323210), handler construction/list
         * order (RVA 0x1323870), and processor (RVA 0x1326760).
         */
        constexpr std::uintptr_t kMenuOpenHandlerHandleEventFunctionOffset = 0x1326760;
        constexpr std::uintptr_t kMenuOpenHandlerHandleEventVTableSlotOffset = 0x2DCC850;
        /*
         * MenuOpenHandler calls this helper only after its semantic Pause,
         * player/menu, and primary-wand VATS eligibility gates. The helper's
         * button-down path starts V.A.N.S. at Bethesda's hold threshold; its
         * release path opens ordinary VATS. There is one executable caller.
         * Verified in FO4VR 1.2.72 at callsite RVA 0x1326990 and
         * helper RVA 0xBEB280. Reverified from raw disassembly:
         * the held comparison reads fVANSButtonHeldThreshold at RVA 0x3756388
         * (0.25 seconds in the authoritative executable), while the release
         * path has no upper-duration check.
         */
        constexpr std::uintptr_t kNativeVatsVansDecisionFunctionOffset = 0x0BEB280;
        constexpr std::uintptr_t kNativeVatsVansDecisionCallSiteOffset = 0x1326990;
        constexpr std::uintptr_t kMenuControlsSingletonOffset = 0x5A3B888;
        constexpr std::ptrdiff_t kMenuControlsPipboyHandlerOffset = 0x68;
        constexpr std::uintptr_t kPipboyHandlerVTableOffset = 0x2DCC778;
        /*
         * PipboyHandler (BSInputEventUser in the MenuControls chain, vtable
         * 0x2DCC778) processes the pipboy-hand trigger in vtable slot 11
         * (0x2DCC7D0): press starts hold tracking, holding past the game
         * threshold toggles the pipboy light, release opens the Pip-Boy.
         * Verified from raw disassembly of the constructor
         * (0x1325090 region) and the slot-11 processor (0x1326D90); the same
         * function independently re-uses the already-verified player global
         * (0x5B043F0), device-to-controller-id converter (0x1BA6ED0), and
         * action dispatcher data (0x5A3B8A0). The VR wand trigger reaches the
         * handler as user event "WandTrigger" from BOTH wands (observed live
         * via the hook trace; the handler filters to the secondary
         * wand at player+0x8D0 internally), while "Pipboy" is the flat/
         * gamepad direct binding. ShouldHandleEvent (slot 1) additionally
         * accepts "Pause" and the Quick* tab events, which the hook must
         * never swallow.
         */
        constexpr std::uintptr_t kPipboyHandlerHandleEventFunctionOffset = 0x1326D90;
        constexpr std::uintptr_t kPipboyHandlerHandleEventVTableSlotOffset = 0x2DCC7D0;
        /*
         * PipboyLightHandler (PlayerControls family, vtable 0x2D8A248) owns
         * the VR flashlight: its HandleEvent at slot offset +0x58 fires the
         * light toggle (0xDAF090 on the global at 0x5B279E0) once per hold
         * when heldDownSecs passes the same threshold global (0x3844EA0) the
         * flat path uses, latched by this+0x28 until the next fresh press
         * (release does not clear it). Verified
         * from raw disassembly after live traces showed the
         * PipboyHandler hook suppressing opens while the light still fired -
         * the light-on-hold path inside PipboyHandler is flat-game only.
         * The hook now only enforces provider input leases. Holding an
         * object or supporting a weapon leaves the native flashlight alone.
         */
        constexpr std::uintptr_t kPipboyLightHandlerHandleEventFunctionOffset = 0x0FC9170;
        constexpr std::uintptr_t kPipboyLightHandlerHandleEventVTableSlotOffset = 0x2D8A2A0;
        /*
         * FO4VR 1.2.72, raw disassembly reverified:
         * PlayerControls construction (0xFC2F69..0xFC2F80) stores the light
         * handler at +0x318. Query 0xFC1C40 reads its +0x28 hold latch;
         * 0xFC918F clears it on press and 0xFC920A sets it after a hold.
         * PipboyHandler's sole call to that query at 0x132707D vetoes opening.
         * Y is an independent button: waive this veto only in its synchronous
         * native release call, without resetting the real trigger's latch.
         */
        constexpr std::uintptr_t kPipboyLightHoldQueryFunctionOffset = 0x0FC1C40;
        constexpr std::uintptr_t kPipboyLightHoldQueryCallSiteOffset = 0x132707D;
        /*
         * FO4VR 1.2.72, raw disassembly: the VR device manager (singleton
         * 0x59429C0) holds the controller kind at +0x260, written at 0x1BA8AF0
         * from the device's tracking-system name when a controller activates
         * ("oculus" 1, "holographic" 2, lighthouse and anything else 0).
         * PipboyHandler's release path loads it once (0x1326FAE..0x1326FC3,
         * before every other open gate) and refuses to open unless it is 1
         * or 2 (0x132706A): vanilla lighthouse wands open the Pip-Boy from
         * the touchpad instead. ROCK's Y tap is the Pip-Boy input on every
         * controller, so only ROCK's own synthesized release sees kind 1.
         */
        constexpr std::uintptr_t kVrDeviceManagerSingletonOffset = 0x59429C0;
        constexpr std::ptrdiff_t kVrDeviceManagerControllerKindOffset = 0x260;
        constexpr std::uintptr_t kPipboyHandlerControllerKindLoadOffset = 0x1326FAE;
        constexpr std::uintptr_t kPipboyHandlerControllerKindGateOffset = 0x132706A;
        constexpr std::int32_t kVrControllerKindOculus = 1;
        constexpr std::int32_t kVrControllerKindHolographic = 2;
        /*
         * FO4VR's ActivateHandler resolves the wand's current "pick ref" (what it is pointing
         * at/reaching for) from one of these two per-wand handle globals before dispatching
         * Activate/WandAccept - there is no separate "Take" input action; Take vs Talk/Open/
         * Search/Read is decided later, per-FormType, on whichever ref this handle names.
         * Verified from raw disassembly of two independent functions
         * (FUN_140FCF360/FUN_140FCB5B0 RVA, both reached from the already-hooked
         * ActivateHandler::HandleEvent at 0xFC7F00) that each independently perform the same
         * primary/secondary wand selection over these globals, plus an independently-named
         * Ghidra xref symbol ("ViewCasterPrimaryWand") on the primary global's writer that
         * corroborates it as the wand raycast/pick target rather than a decompiler artifact.
         * Values below are RVA (Ghidra VA 0x145AC72B0/0x145AC7F10 minus the 0x140000000 image
         * base, matching every other offset in this file). Each global holds an 8-byte pointer
         * to the wand's caster/view object, NOT a bare handle - the real ObjectRefHandle is
         * behind a locked virtual call on that caster (see readWandPickRefHandle()). An earlier
         * build treated the global's raw memory as the handle directly and silently never
         * resolved anything.
         */
        constexpr std::uintptr_t kActivatePrimaryWandPickRefGlobalOffset = 0x5AC72B0;
        constexpr std::uintptr_t kActivateSecondaryWandPickRefGlobalOffset = 0x5AC7F10;
        /*
         * The wand caster object's handle accessor, verified via raw disassembly of
         * FUN_1409D0CE0 (RVA 0x9D0CE0): lock a spinlock at caster+0x70, call the vtable
         * function at byte offset 0x10 (slot index 2, 8-byte slots) with the caster as `this`,
         * read the first 4 bytes of the CALL'S RETURN VALUE (not the caster) as the handle,
         * unlock. Cross-checked against a second, already-verified caller in the native action
         * dispatcher at 0xFC07E0.
         */
        using WandPickRefCasterAccessor_t = void* (*)(void*);
        constexpr std::ptrdiff_t kWandPickRefCasterSpinLockOffset = 0x70;
        constexpr std::size_t kWandPickRefCasterVTableSlot = 2;
        constexpr std::uintptr_t kNativeActionDispatcherFunctionOffset = 0x0FC07E0;
        constexpr std::uintptr_t kNativeInputDeviceToControllerIdFunctionOffset = 0x1BA6ED0;
        constexpr std::uintptr_t kNativePlayerActionDispatcherDataOffset = 0x5A3B8A0;
        constexpr std::uintptr_t kNativePlayerDataOffset = 0x5B043F0;
        constexpr std::ptrdiff_t kNativePrimaryWandDeviceIdOffset = 0x8CC;
        constexpr std::ptrdiff_t kNativeSecondaryWandDeviceIdOffset = 0x8D0;
        constexpr int kNativeReloadActionId = 0x6C;
        constexpr std::uint32_t kNativeActionPriorityQueue = 2;
        constexpr std::string_view kNativeEventActivate{ "Activate" };
        constexpr std::string_view kNativeEventWandAccept{ "WandAccept" };
        constexpr std::string_view kNativeEventWandGrip{ "WandGrip" };
        constexpr std::string_view kNativeEventWandTrigger{ "WandTrigger" };
        constexpr std::string_view kNativeEventWandThumbClick{ "WandThumbClick" };
        constexpr std::string_view kNativeEventPause{ "Pause" };
        constexpr std::string_view kNativeEventJump{ "Jump" };

        using GetControllerState_t = bool (*)(vr::IVRSystem*, vr::TrackedDeviceIndex_t, vr::VRControllerState_t*,
            std::uint32_t);
        using GetControllerStateWithPose_t = bool (*)(vr::IVRSystem*, vr::ETrackingUniverseOrigin,
            vr::TrackedDeviceIndex_t, vr::VRControllerState_t*, std::uint32_t, vr::TrackedDevicePose_t*);
        using TriggerHapticPulse_t = void (*)(vr::IVRSystem*, vr::TrackedDeviceIndex_t, std::uint32_t, unsigned short);
        using NativeInputEventHandler_t = void (*)(void*, RE::InputEvent*, void*, void*);
        using NativeActionDispatcher_t = bool (*)(void*, int, std::uint32_t);
        using NativeInputDeviceToControllerId_t = std::int32_t (*)(std::int32_t);
        using FavoritesInputEventHandler_t = void (*)(void*, RE::InputEvent*);
        // Verified PipboyHandler slot-11 signature: (this, event) only; no cursor/unk tail like the PlayerControls handlers.
        using PipboyInputEventHandler_t = void (*)(void*, RE::InputEvent*);
        using PipboyLightHoldQuery_t = bool (*)(void*);
        using MenuOpenInputEventHandler_t = void (*)(void*, RE::InputEvent*);
        using NativeVatsVansDecision_t = void (*)(RE::ButtonEvent*);
        using NativeJumpShouldHandleEvent_t = bool (*)(void*, const RE::InputEvent*);
        using QuickContainerInputEventHandler_t = void (*)(void*, RE::InputEvent*);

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

        std::atomic<std::uint64_t> s_nextControllerSampleSequence{ 1 };
        std::atomic<std::uint64_t> s_nextLogicalJumpSequence{ 1 };

        std::array<ControllerTracker, 2> s_controllers;
        /*
         * Configured button layout per physical hand (left, right), published
         * by configureButtonLayout() at load/config-change boundaries and read
         * by the controller-state hooks on any OpenVR caller thread. The pad
         * latch belongs to the current physical Axis0 press; every reader
         * derives it from the same physical state and the first press read
         * claims it (compare-exchange), so concurrent readers agree.
         */
        std::array<std::atomic<std::uint64_t>, 2> s_buttonLayouts{ button_layout_policy::pack({}),
            button_layout_policy::pack({}) };
        std::array<std::atomic<std::uint8_t>, 2> s_padLatches{};
        /*
         * Function bindings ([Bindings]). One composer for both hands: any OpenVR
         * reader thread submits its hand's sample and takes the result under this
         * lock (a short, allocation-free update). What the composer needs but a
         * reader thread cannot read safely is published by the frame thread.
         * Tags name the function behind each synthesized logical button,
         * Function::Count for one that passes through; they are read only while
         * the bindings differ from the defaults.
         */
        std::mutex s_functionBindingMutex;
        function_binding_policy::Composer s_functionBindings;                  // Guarded.
        std::array<function_binding_policy::HandSample, 2> s_functionSamples{}; // Guarded.
        std::array<button_layout_policy::PadLatch, 2> s_functionPadLatches{};   // Guarded.
        std::atomic<bool> s_functionBindingsIdentity{ true };
        std::atomic<bool> s_useTargetAvailable{ false };      // Frame thread -> readers.
        std::atomic<bool> s_immersiveScopesEnabled{ false };  // Frame thread -> readers.
        std::array<std::array<std::atomic<std::uint8_t>, button_layout_policy::kSlotCount>, 2> s_functionTags{};
        std::array<std::atomic<std::uint32_t>, 2> s_functionsPresented{};
        function_binding_policy::Bindings s_configuredBindings{}; // Guarded: the composer's.
        std::array<float, function_binding_policy::kFunctionCount> s_configuredBindingSeconds{}; // Guarded.
        std::array<float, function_binding_policy::kFunctionCount> s_publishedBindingSeconds{};  // Frame thread only.
        bool s_bindingSecondsPublished = false;                                                  // Frame thread only.
        // A primary Activate press stopped for a bound Reload or Scope: its release is stopped too.
        std::atomic<bool> s_stopPrimaryActivateUntilRelease{ false };
        std::atomic<bool> s_gameplayInputAllowed{ false };
        // A mod's pointer menu that reads the primary wand's trigger is open. Frame thread -> controller hooks.
        std::atomic<bool> s_pointerMenuInUse{ false };
        std::atomic<bool> s_bothHandsHoldWeapons{ false }; // Frame thread -> input dispatch.
        // Stick clicks the bipod or a held placement owns this frame (bit 1 left,
        // bit 2 right). Frame thread -> input dispatch and game-facing reads.
        std::atomic<std::uint32_t> s_stickClickReserved{ 0 };
        // Game-facing latch over every controller-state read, whichever thread
        // polls: the stick was down at the last read, and a press that began
        // while reserved stays hidden from the game until it comes up.
        std::atomic<std::uint32_t> s_stickClickGameDown{ 0 };
        std::atomic<std::uint32_t> s_stickClickGameHidden{ 0 };
        std::atomic<bool> s_weaponDrawn{ false };
        std::atomic<bool> s_realMeleeWeaponEquipped{ false };
        weapon_trigger_routing::Snapshot s_pendingWeaponRouting{}; // Interaction thread only.
        std::atomic<std::uint32_t> s_weaponRouting{ 0 };
        std::atomic<std::uint32_t> s_equipTriggerReleaseMask{ 0 };

        [[nodiscard]] weapon_trigger_routing::Snapshot weaponRouting() noexcept
        {
            return weapon_trigger_routing::Snapshot::unpack(s_weaponRouting.load(std::memory_order_acquire));
        }

        [[nodiscard]] bool secondaryOwnsTrigger(input_remap_policy::Hand hand) noexcept
        {
            return weaponRouting().slotOneOwnsTrigger(hand == input_remap_policy::Hand::Left);
        }

        std::array<std::atomic<bool>, 2> s_handInteractionEngaged{};
        std::array<std::atomic<std::uint32_t>, 2> s_heldObjectFormId{};
        std::array<std::atomic<std::uint32_t>, 2> s_heldLooseWeaponFormId{};
        using WandPickUpdate = void (*)(void*, const void*, const void*);
        std::array<std::atomic<WandPickUpdate>, 2> s_originalWandPickUpdate{};
        std::array<std::atomic<bool>, 2> s_wandPickHookInstalled{};
        std::array<std::atomic<bool>, 2> s_pendingSavedGrabOffsetRequest{};
        std::atomic<bool> s_equippedWeaponFiringGripInputActive{ false };
        // MenuControls dispatches ButtonEvents serially on the frame/input
        // thread; these gesture states are never read from worker callbacks.
        manual_scope_input_policy::RuntimeState s_manualScopeInputState{};
        // The second weapon's hand runs the same hold/tap gesture: hold scopes
        // it, a tap reloads it. One scope at a time (s_manualScopeSlot).
        manual_scope_input_policy::RuntimeState s_slotOneScopeInputState{};
        pipboy_pause_gesture_policy::RuntimeState s_pipboyPauseGestureState{};
        // Call-scoped on the dispatching input thread, never published to
        // controller polling threads. Scope exit restores nested dispatches.
        thread_local bool t_explicitNativePipboyTap = false;
        // Set once at hook installation when the live kind load and gate match.
        bool s_pipboyControllerKindSiteVerified = false;
        vats_grenade_gesture_policy::RuntimeState s_vatsGrenadeGestureState{};
        // Native input publishes one edge; the interaction frame owns inventory.
        std::atomic<bool> s_pendingGrenadeQuickDrawHoldRequest{ false };
        std::atomic<bool> s_grenadeQuickDrawReleaseToRearm{ true };
        /*
         * Workshop mode on the B hold. ROCK keeps the off-hand menu button's
         * hold for Pause, so the game's own Workshop hold on it never runs.
         * Inside a workshop's buildable area, B held this long puts the
         * grenade it drew back and enters Workshop mode instead; elsewhere the
         * hold stays a grenade hold.
         */
        constexpr float kWorkshopHoldSeconds = 3.0f;
        bool s_workshopHoldDecided = false; // Input thread: this B press reached the hold.
        // Input thread -> interaction frame, which owns the drawn grenade.
        std::atomic<bool> s_pendingWorkshopEntryRequest{ false };
        using PipboyRoute = pipboy_pause_gesture_policy::PipboyRoute;
        PipboyRoute s_pipboyGestureRoute{ PipboyRoute::Unavailable };
        // Frame/config thread only. Engine settings are registered for the
        // process lifetime; keep their identity and read their live values.
        RE::Setting* s_projectedPipboySetting = nullptr;
        RE::Setting* s_hmdPipboySetting = nullptr;
        bool s_frikPipboyBindingReady = false;
        float s_frikPipboyHoldSeconds = 0.0f;
        native_vats_input_suppression_policy::RuntimeState s_nativeVatsInputSuppressionState{};
        // Equipment index whose scope is held: -1 none, 0 or 1.
        std::atomic<std::int32_t> s_manualScopeSlot{ -1 };
        std::atomic<bool> s_logicalJumpValid{ false };
        std::atomic<bool> s_logicalJumpHeld{ false };
        std::atomic<bool> s_logicalJumpReleaseToRearm{ false };
        std::atomic<std::uint64_t> s_logicalJumpSampleSequence{ 0 };
        std::atomic<std::uint64_t> s_logicalJumpPressSequence{ 0 };
        std::atomic<std::uint64_t> s_logicalJumpSampleTickMilliseconds{ 0 };
        std::atomic<bool> s_hooksInstalled{ false };
        std::atomic<bool> s_readyWeaponEventHookInstalled{ false };
        std::atomic<bool> s_activateEventHookInstalled{ false };
        std::atomic<bool> s_quickContainerEventHookInstalled{ false };
        /*
         * Left X quick loot take (hookedQuickContainerEventHandler). Input
         * thread only. Decided on each fresh left accept press and kept for
         * its repeats and release: the device the quick container sees for
         * this press, the primary wand's when the press takes, else none.
         */
        std::optional<std::int32_t> s_leftTakeDevice;
        std::atomic<bool> s_favoritesEventHookInstalled{ false };
        std::atomic<bool> s_favoritesWandPadHookInstalled{ false };
        // Written once by detectRobCoPalm at kGameLoaded, after every F4SE
        // plugin has loaded; read by the Favorites hooks on the input thread.
        std::atomic<bool> s_robcoPalmLoaded{ false };
        std::atomic<bool> s_robcoPalmDetected{ false };
        std::atomic<bool> s_meleeThrowEventHookInstalled{ false };
        std::atomic<bool> s_pipboyEventHookInstalled{ false };
        std::atomic<bool> s_pipboyLightEventHookInstalled{ false };
        std::atomic<bool> s_menuOpenEventHookInstalled{ false };
        std::atomic<bool> s_nativeVatsVansDecisionHookInstalled{ false };
        std::atomic<bool> s_logicalJumpHookInstalled{ false };
        std::atomic<bool> s_nativeVatsVansDecisionHookInstallFailed{ false };
        std::atomic<bool> s_menuInputGateRegistered{ false };
        std::atomic<bool> s_menuInputActive{ false };
        std::atomic<bool> s_pipboyMenuOpen{ false };
        std::atomic<bool> s_missingVRSystemLogged{ false };
        std::atomic<bool> s_missingUILogged{ false };
        std::array<std::atomic<bool>, 2> s_providerOpenVrGameInputSuppressed{};
        void** s_vrSystemVTable = nullptr;
        // Published once at game-loaded hook installation; the DLL/API table
        // lives for the process. Polling threads read only this atomic pointer.
        std::atomic<const rpsui::api::input::Api*> s_uiInputApi{ nullptr };

        // Hook originals are published with release semantics before the live
        // vtable slot is exchanged so concurrent OpenVR/input threads never see nullptr.
        std::atomic<GetControllerState_t> s_originalGetControllerState{ nullptr };
        std::atomic<GetControllerStateWithPose_t> s_originalGetControllerStateWithPose{ nullptr };
        std::atomic<TriggerHapticPulse_t> s_originalTriggerHapticPulse{ nullptr };
        std::atomic<NativeInputEventHandler_t> s_originalReadyWeaponEventHandler{ nullptr };
        std::atomic<NativeInputEventHandler_t> s_originalActivateEventHandler{ nullptr };
        std::atomic<QuickContainerInputEventHandler_t> s_originalQuickContainerEventHandler{ nullptr };
        std::atomic<NativeInputEventHandler_t> s_originalMeleeThrowEventHandler{ nullptr };
        std::atomic<FavoritesInputEventHandler_t> s_originalFavoritesEventHandler{ nullptr };
        std::atomic<FavoritesInputEventHandler_t> s_originalFavoritesWandPadHandler{ nullptr };
        std::atomic<PipboyInputEventHandler_t> s_originalPipboyEventHandler{ nullptr };
        std::atomic<PipboyLightHoldQuery_t> s_originalPipboyLightHoldQuery{ nullptr };
        std::atomic<NativeInputEventHandler_t> s_originalPipboyLightEventHandler{ nullptr };
        std::atomic<MenuOpenInputEventHandler_t> s_originalMenuOpenEventHandler{ nullptr };
        std::atomic<NativeVatsVansDecision_t> s_originalNativeVatsVansDecision{ nullptr };
        std::atomic<NativeJumpShouldHandleEvent_t> s_originalJumpShouldHandleEvent{ nullptr };

        void blockManualScopeInputUntilRelease()
        {
            manual_scope_input_policy::blockUntilRelease(s_manualScopeInputState);
            manual_scope_input_policy::blockUntilRelease(s_slotOneScopeInputState);
            s_manualScopeSlot.store(-1, std::memory_order_release);
        }

        /**
         * A function's hold time from its binding: the binding's duration on a timed hold, otherwise the function's
         * default. The home gestures that split one button between two functions (A: Reload / Scope, B: VATS /
         * Grenade, left Y: Pip-Boy / Pause) time it with this, bound or not.
         */
        [[nodiscard]] float bindingHoldSeconds(function_binding_policy::Function function)
        {
            const auto index = static_cast<std::size_t>(function);
            return function_binding_text::holdSeconds(function,
                { g_rockConfig.rockFunctionBindings[index], g_rockConfig.rockBindingSeconds[index] });
        }

        /*
         * ROCK remaps right-hand grab/trigger/thumbstick only while gameplay owns controller input.
         * Character creation is a menu-mode/input-context surface in FO4VR, and not every step reliably
         * behaves like a normal menu-stack open in the FRIK menu gate. ROCK stops grab remapping while
         * game-stopping menus are active and also watches FO4VR menu-mode/context state so chargen controls
         * receive raw OpenVR buttons.
         */
        constexpr std::array<std::string_view, 52> kGameStoppingMenuNames{
            "BarterMenu",
            "Book Menu",
            "Console",
            "Native UI Menu",
            "ContainerMenu",
            "Crafting Menu",
            "Credits Menu",
            "Cursor Menu",
            "CursorMenu",
            "Debug Text Menu",
            "Dialogue Menu",
            "DialogueMenu",
            "ExamineConfirmMenu",
            "ExamineMenu",
            "FavoritesMenu",
            "GiftMenu",
            "InventoryMenu",
            "Journal Menu",
            "Kinect Menu",
            "LevelUpMenu",
            "Loading Menu",
            "LoadingMenu",
            "Lockpicking Menu",
            "LockpickingMenu",
            "Looks Menu",
            "LooksMenu",
            "MagicMenu",
            "Main Menu",
            "MainMenu",
            "MapMarkerText3D",
            "MapMenu",
            "MessageBoxMenu",
            "Mist Menu",
            "PauseMenu",
            "PipboyHolotapeMenu",
            "PipboyMenu",
            "PowerArmorModMenu",
            "Quantity Menu",
            "RaceSex Menu",
            "SitWaitMenu",
            "Sleep/Wait Menu",
            "SPECIAL Menu",
            "SPECIALMenu",
            "StatsMenuPerks",
            "StatsMenuSkillRing",
            "TerminalHolotapeMenu",
            "TerminalMenu",
            "TerminalMenuButtons",
            "Training Menu",
            "Tutorial Menu",
            "TweenMenu",
            "WorkshopMenu",
        };

        constexpr std::array<RE::UserEvents::INPUT_CONTEXT_ID, 5> kRemapBlockingInputContexts{
            RE::UserEvents::INPUT_CONTEXT_ID::kLooksMenu,
            RE::UserEvents::INPUT_CONTEXT_ID::kLevelUpMenu,
            RE::UserEvents::INPUT_CONTEXT_ID::kLevelUpMenuPrevNext,
            RE::UserEvents::INPUT_CONTEXT_ID::kPauseMenu,
            RE::UserEvents::INPUT_CONTEXT_ID::kMainMenu,
        };

        std::array<std::atomic<bool>, kGameStoppingMenuNames.size()> s_gameStoppingMenuOpen{};
        std::array<std::atomic<bool>, kGameStoppingMenuNames.size()> s_gameStoppingMenuModeOpen{};
        std::array<std::atomic<std::uint32_t>, kGameStoppingMenuNames.size()> s_gameStoppingMenuModeDepth{};
        // Published on the game/UI thread from RE::ControlMap::contextPriorityStack
        // so OpenVR polling threads never traverse the unlocked BSTArray.
        std::atomic<bool> s_blockingInputContextActive{ false };

        void refreshBlockingInputContextFromControlMap()
        {
            bool blocked = false;
            if (auto* controlMap = RE::ControlMap::GetSingleton()) {
                for (const auto& activeContext : controlMap->contextPriorityStack) {
                    for (const auto blockedContext : kRemapBlockingInputContexts) {
                        if (activeContext == blockedContext) {
                            blocked = true;
                            break;
                        }
                    }
                    if (blocked) {
                        break;
                    }
                }
            }
            s_blockingInputContextActive.store(blocked, std::memory_order_release);
        }

        void publishPipboyMenuOpen(const bool open) { s_pipboyMenuOpen.store(open, std::memory_order_release); }

        [[nodiscard]] std::optional<std::size_t> findGameStoppingMenuIndex(const RE::BSFixedString& menuName)
        {
            for (std::size_t i = 0; i < kGameStoppingMenuNames.size(); ++i) {
                if (menuName == kGameStoppingMenuNames[i]) {
                    return i;
                }
            }

            return std::nullopt;
        }

        void publishMenuInputActiveFromTrackedMenus()
        {
            refreshBlockingInputContextFromControlMap();
            for (std::size_t i = 0; i < kGameStoppingMenuNames.size(); ++i) {
                if (s_gameStoppingMenuOpen[i].load(std::memory_order_acquire) ||
                    s_gameStoppingMenuModeOpen[i].load(std::memory_order_acquire) ||
                    s_gameStoppingMenuModeDepth[i].load(std::memory_order_acquire) > 0) {
                    s_menuInputActive.store(true, std::memory_order_release);
                    return;
                }
            }

            s_menuInputActive.store(false, std::memory_order_release);
        }

        [[nodiscard]] bool isCompatibilityConfigInputActive()
        {
            return frik_visual_authority::isCompatibilityConfigBlocking();
        }

        [[nodiscard]] PipboyRoute currentPipboyRoute()
        {
            return pipboy_pause_gesture_policy::selectPipboyRoute(s_projectedPipboySetting && s_hmdPipboySetting,
                s_projectedPipboySetting && s_projectedPipboySetting->GetBinary(),
                s_hmdPipboySetting && s_hmdPipboySetting->GetBinary(), f4vr::isInPowerArmor(),
                s_frikPipboyBindingReady);
        }

        void refreshTrackedMenuState(const RE::UI& ui)
        {
            for (std::size_t i = 0; i < kGameStoppingMenuNames.size(); ++i) {
                const RE::BSFixedString menuName{ kGameStoppingMenuNames[i] };
                s_gameStoppingMenuOpen[i].store(ui.GetMenuOpen(menuName), std::memory_order_release);
            }

            publishPipboyMenuOpen(ui.GetMenuOpen(RE::BSFixedString{ "PipboyMenu" }));

            publishMenuInputActiveFromTrackedMenus();
        }

        class MenuInputGate final :
            public RE::BSTEventSink<RE::MenuOpenCloseEvent>,
            public RE::BSTEventSink<RE::MenuModeChangeEvent>,
            public RE::BSTEventSink<RE::MenuModeCounterChangedEvent>
        {
        public:
            RE::BSEventNotifyControl ProcessEvent(const RE::MenuOpenCloseEvent& event,
                RE::BSTEventSource<RE::MenuOpenCloseEvent>*) override
            {
                const auto menuIndex = findGameStoppingMenuIndex(event.menuName);
                if (!menuIndex) {
                    return RE::BSEventNotifyControl::kContinue;
                }

                s_gameStoppingMenuOpen[*menuIndex].store(event.opening, std::memory_order_release);
                if (event.menuName == "PipboyMenu") {
                    publishPipboyMenuOpen(event.opening);
                }
                if (!event.opening) {
                    s_gameStoppingMenuModeOpen[*menuIndex].store(false, std::memory_order_release);
                    s_gameStoppingMenuModeDepth[*menuIndex].store(0, std::memory_order_release);
                }
                publishMenuInputActiveFromTrackedMenus();
                ROCK_LOG_DEBUG(Input, "Input remap menu gate: {} {}", event.menuName.c_str(),
                    event.opening ? "opened" : "closed");
                return RE::BSEventNotifyControl::kContinue;
            }

            RE::BSEventNotifyControl ProcessEvent(const RE::MenuModeChangeEvent& event,
                RE::BSTEventSource<RE::MenuModeChangeEvent>*) override
            {
                const auto menuIndex = findGameStoppingMenuIndex(event.menuName);
                if (!menuIndex) {
                    return RE::BSEventNotifyControl::kContinue;
                }

                s_gameStoppingMenuModeOpen[*menuIndex].store(event.enteringMenuMode, std::memory_order_release);
                if (!event.enteringMenuMode) {
                    s_gameStoppingMenuModeDepth[*menuIndex].store(0, std::memory_order_release);
                }
                publishMenuInputActiveFromTrackedMenus();
                ROCK_LOG_DEBUG(Input, "Input remap menu mode gate: {} {}", event.menuName.c_str(),
                    event.enteringMenuMode ? "entered" : "left");
                return RE::BSEventNotifyControl::kContinue;
            }

            RE::BSEventNotifyControl ProcessEvent(const RE::MenuModeCounterChangedEvent& event,
                RE::BSTEventSource<RE::MenuModeCounterChangedEvent>*) override
            {
                const auto menuIndex = findGameStoppingMenuIndex(event.menuName);
                if (!menuIndex) {
                    return RE::BSEventNotifyControl::kContinue;
                }

                auto& depth = s_gameStoppingMenuModeDepth[*menuIndex];
                if (event.incrementing) {
                    depth.fetch_add(1, std::memory_order_acq_rel);
                } else {
                    std::uint32_t current = depth.load(std::memory_order_acquire);
                    while (
                        current > 0 && !depth.compare_exchange_weak(current, current - 1, std::memory_order_acq_rel)) {}
                }

                publishMenuInputActiveFromTrackedMenus();
                ROCK_LOG_DEBUG(Input, "Input remap menu mode counter gate: {} {}", event.menuName.c_str(),
                    event.incrementing ? "incremented" : "decremented");
                return RE::BSEventNotifyControl::kContinue;
            }
        };

        MenuInputGate s_menuInputGate;

        [[nodiscard]] constexpr std::size_t controllerIndex(input_remap_policy::Hand hand)
        {
            return hand == input_remap_policy::Hand::Left ? 0u : 1u;
        }

        [[nodiscard]] bool isInputBlockingMenuActive();

        [[nodiscard]] std::uint64_t uiCapturedButtons(bool isLeft) noexcept
        {
            const auto* api = s_uiInputApi.load(std::memory_order_acquire);
            if (!api || isInputBlockingMenuActive())
                return 0;
            return api->capturedButtons(isLeft ? 0u : 1u, s_controllers[0].rawPressed.load(std::memory_order_acquire),
                s_controllers[1].rawPressed.load(std::memory_order_acquire));
        }

        [[nodiscard]] bool isProviderOpenVrGameInputSuppressed(input_remap_policy::Hand hand)
        {
            if (isInputBlockingMenuActive())
                return false;
            const auto physicalHand = hand == input_remap_policy::Hand::Left ? api::Hand::Left : api::Hand::Right;
            return s_providerOpenVrGameInputSuppressed[controllerIndex(hand)].load(std::memory_order_acquire) ||
                provider::hasHandInputSuppressionFlag(provider::currentHandInputSuppressionFlags(physicalHand),
                    ::rock::api::input::HandInputSuppressionFlag::SuppressOpenVrGameInput);
        }

        [[nodiscard]] std::uint32_t currentProviderHandInputSuppressionFlagsAtDispatch()
        {
            return provider::currentHandInputSuppressionFlags(api::Hand::Right) |
                provider::currentHandInputSuppressionFlags(api::Hand::Left);
        }

        [[nodiscard]] bool isAnyProviderOpenVrGameInputSuppressed()
        {
            // Native menus own input immediately, including before the next
            // provider frame has revoked UI consumers' outstanding leases.
            if (!input_remap_policy::providerSuppressionApplies(isInputBlockingMenuActive(), true)) {
                return false;
            }
            if (s_providerOpenVrGameInputSuppressed[0].load(std::memory_order_acquire) ||
                s_providerOpenVrGameInputSuppressed[1].load(std::memory_order_acquire)) {
                return true;
            }

            return provider::hasHandInputSuppressionFlag(currentProviderHandInputSuppressionFlagsAtDispatch(),
                ::rock::api::input::HandInputSuppressionFlag::SuppressOpenVrGameInput);
        }

        /*
         * Only the UI's explicit physical sample bypasses remapping. A game
         * poll chained through the same DLL still receives ROCK input, and
         * FRIK keeps the left-wand trigger blanking: its Pip-Boy and gesture
         * logic acts on that trigger, which fires the weapon while left-firing.
         */
        [[nodiscard]] bool shouldBypassProviderOpenVrGameInputSuppression()
        {
            const auto* ui = s_uiInputApi.load(std::memory_order_acquire);
            return ui && ui->rawInputReadActive();
        }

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

        bool ensureMenuInputGateRegistered()
        {
            auto* ui = RE::UI::GetSingleton();
            if (!ui) {
                if (!s_missingUILogged.exchange(true, std::memory_order_acq_rel)) {
                    ROCK_LOG_WARN(Input, "UI singleton unavailable; input remap menu gate will retry");
                }
                return false;
            }

            if (s_menuInputGateRegistered.load(std::memory_order_acquire)) {
                return true;
            }

            refreshTrackedMenuState(*ui);
            ui->RegisterSink<RE::MenuOpenCloseEvent>(&s_menuInputGate);
            ui->RegisterSink<RE::MenuModeChangeEvent>(&s_menuInputGate);
            ui->RegisterSink<RE::MenuModeCounterChangedEvent>(&s_menuInputGate);
            s_menuInputGateRegistered.store(true, std::memory_order_release);
            s_missingUILogged.store(false, std::memory_order_release);
            refreshTrackedMenuState(*ui);
            ROCK_LOG_INFO(Input, "Registered input remap menu gate for {} game-stopping menus",
                kGameStoppingMenuNames.size());
            return true;
        }

        [[nodiscard]] bool isGameStoppingMenuInputActive()
        {
            return s_menuInputActive.load(std::memory_order_acquire) ||
                s_blockingInputContextActive.load(std::memory_order_acquire);
        }

        [[nodiscard]] bool isInputBlockingMenuActive()
        {
            return isGameStoppingMenuInputActive() || isCompatibilityConfigInputActive();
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

        // A separate function: SEH cannot share a frame with objects that unwind.
        [[nodiscard]] bool tryExchangeSlot(void** slot, void* expected, void* hook) noexcept
        {
            __try {
                return InterlockedCompareExchangePointer(slot, hook, expected) == expected;
            } __except (GetExceptionCode() == EXCEPTION_ACCESS_VIOLATION ? EXCEPTION_EXECUTE_HANDLER : EXCEPTION_CONTINUE_SEARCH) {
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
                        ROCK_LOG_WARN(Input, "{} hook needed {} attempts: another thread was patching the same page", label, attempt);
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
                ROCK_LOG_ERROR(Input, "{} hook not installed after {} attempts: slot=0x{:X} stayed unwritable; retrying", label, kAttempts,
                    reinterpret_cast<std::uintptr_t>(slot));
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

        /*
         * ROCK samples OpenVR controller state for its own intent detection, but
         * suppresses FO4VR's native auto-actions at their verified action handlers.
         * That keeps trigger/grip/thumbstick state readable for other OpenVR users
         * while preventing duplicate vanilla ready/favorites/attack behavior.
         */
        [[nodiscard]] bool eventNameMatches(const RE::InputEvent* event, std::string_view expected)
        {
            if (!event) {
                return false;
            }

            /*
             * BSFixedString pools intern case-insensitively and the native
             * handlers compare interned pointers, so the case stored in the
             * event depends on which spelling entered the pool first (the
             * binary carries both "Pipboy" and "PipBoy" literals). Match with
             * the same case-insensitive semantics the engine uses.
             */
            const auto& userEvent = event->QUserEvent();
            const auto* userEventText = userEvent.c_str();
            const std::string_view name{ userEventText ? userEventText : "", userEvent.length() };
            return name.length() == expected.length() &&
                _strnicmp(name.data(), expected.data(), expected.length()) == 0;
        }

        void observeLogicalJumpEvent(const RE::InputEvent* event)
        {
            if (!eventNameMatches(event, kNativeEventJump)) {
                return;
            }
            const auto* button = event->As<RE::ButtonEvent>();
            if (!button) {
                return;
            }

            const auto sequence = s_nextLogicalJumpSequence.fetch_add(1, std::memory_order_acq_rel);
            const bool held = button->QPressed();
            s_logicalJumpHeld.store(held, std::memory_order_release);
            s_logicalJumpSampleTickMilliseconds.store(GetTickCount64(), std::memory_order_release);
            s_logicalJumpSampleSequence.store(sequence, std::memory_order_release);
            if (button->QJustPressed()) {
                s_logicalJumpPressSequence.store(sequence, std::memory_order_release);
            }
            if (!held) {
                s_logicalJumpReleaseToRearm.store(false, std::memory_order_release);
            }
            s_logicalJumpValid.store(true, std::memory_order_release);
        }

        bool hookedJumpShouldHandleEvent(void* handler, const RE::InputEvent* event)
        {
            observeLogicalJumpEvent(event);
            const auto original = s_originalJumpShouldHandleEvent.load(std::memory_order_acquire);
            return original ? original(handler, event) : false;
        }

        enum class NativeWandIdentity : std::uint8_t
        {
            Unknown,
            Primary,
            Secondary,
        };

        [[nodiscard]] NativeWandIdentity resolveNativeWandIdentity(const RE::InputEvent* event)
        {
            if (!event) {
                return NativeWandIdentity::Unknown;
            }

            static REL::Relocation<NativeInputDeviceToControllerId_t> nativeDeviceToControllerId{ REL::Offset(
                kNativeInputDeviceToControllerIdFunctionOffset) };
            static REL::Relocation<void**> nativePlayer{ REL::Offset(kNativePlayerDataOffset) };

            auto* player = *nativePlayer;
            if (!player) {
                return NativeWandIdentity::Unknown;
            }

            const auto controllerId = nativeDeviceToControllerId(event->deviceID);
            const auto primaryWandDeviceId = *reinterpret_cast<const std::int32_t*>(
                reinterpret_cast<std::uintptr_t>(player) + kNativePrimaryWandDeviceIdOffset);
            if (controllerId == primaryWandDeviceId) {
                return NativeWandIdentity::Primary;
            }

            const auto secondaryWandDeviceId = *reinterpret_cast<const std::int32_t*>(
                reinterpret_cast<std::uintptr_t>(player) + kNativeSecondaryWandDeviceIdOffset);
            return controllerId == secondaryWandDeviceId ? NativeWandIdentity::Secondary : NativeWandIdentity::Unknown;
        }

        [[nodiscard]] bool isPrimaryWandInputEvent(const RE::InputEvent* event)
        {
            return resolveNativeWandIdentity(event) == NativeWandIdentity::Primary;
        }

        [[nodiscard]] bool isSecondaryWandInputEvent(const RE::InputEvent* event)
        {
            return resolveNativeWandIdentity(event) == NativeWandIdentity::Secondary;
        }

        [[nodiscard]] bool isActivateReloadEvent(const RE::InputEvent* event)
        {
            return eventNameMatches(event, kNativeEventActivate) || eventNameMatches(event, kNativeEventWandAccept);
        }

        [[nodiscard]] input_remap_policy::NativeActionSuppressionInput makeNativeActionSuppressionInput(
            bool suppressionEnabled, bool eventMatched)
        {
            return input_remap_policy::NativeActionSuppressionInput{
                .remapEnabled = true,
                .suppressionEnabled = suppressionEnabled,
                .gameplayInputAllowed = s_gameplayInputAllowed.load(std::memory_order_acquire),
                .menuInputActive = isInputBlockingMenuActive(),
                .weaponDrawn = s_weaponDrawn.load(std::memory_order_acquire),
                .eventHandHeldWeapon = false,
                .primaryHandEvent = false,
                .equippedWeaponFiringGripInputActive =
                    s_equippedWeaponFiringGripInputActive.load(std::memory_order_acquire),
                .equippedWeaponPrimaryDetached = weaponRouting().detached,
                .realMeleeWeaponEquipped = s_realMeleeWeaponEquipped.load(std::memory_order_acquire),
                .eventMatched = eventMatched,
            };
        }

        [[nodiscard]] input_remap_policy::NativeActionSuppressionInput makeNativeActionSuppressionInput(
            bool suppressionEnabled, const RE::InputEvent* event, bool eventMatched)
        {
            auto input = makeNativeActionSuppressionInput(suppressionEnabled, eventMatched);
            input.primaryHandEvent = isPrimaryWandInputEvent(event);
            const auto routing = weaponRouting();
            const bool trigger = eventNameMatches(event, kNativeEventWandTrigger);
            input = input_remap_policy::routeWeaponInput(input, routing, input.primaryHandEvent, trigger);
            if (trigger) {
                const auto mask = input.triggerSourceIsLeft ? 2u : 1u;
                // The raw tracker precedes the remap. Never interpret the
                // synthetic primary trigger as a new physical firing gesture.
                if (!isRawButtonPhysicallyHeld(input.triggerSourceIsLeft,
                        input_remap_policy::kOpenVrSteamVrTriggerButtonId)) {
                    s_equipTriggerReleaseMask.fetch_and(~mask, std::memory_order_acq_rel);
                }
                input.triggerAwaitingRelease = (s_equipTriggerReleaseMask.load(std::memory_order_acquire) & mask) != 0;
            }
            return input;
        }

        void markInputEventStopped(RE::InputEvent* event)
        {
            if (event) {
                event->handled = RE::InputEvent::HANDLED_RESULT::kStop;
            }
        }

        void traceNativeWeaponInputGate(const char* gate, const RE::InputEvent* event,
            const input_remap_policy::NativeActionSuppressionInput& input, bool suppressed,
            bool providerSuppressed = false)
        {
            if (!input.eventMatched)
                return;
            const auto* button = event ? event->As<RE::ButtonEvent>() : nullptr;
            if (!button || (!button->QJustPressed() && (button->QPressed() || button->QHeldDownSecs() < 0.0f)))
                return;
            testbench_telemetry::recordInputGate(gate, input.triggerSourceIsLeft, button->QJustPressed(), suppressed,
                providerSuppressed);
            if (button->QJustPressed() && std::string_view(gate) == "attack-trigger") {
                ROCK_LOG_SAMPLE_INFO(Input, 250,
                    "Weapon trigger admission primary={} physicalSource={} suppressed={} provider={} drawn={} "
                    "sourceLoose={} detached={} transfer={} awaitingRelease={}",
                    input.primaryHandEvent, input.triggerSourceIsLeft ? "left" : "right", suppressed,
                    providerSuppressed, input.weaponDrawn, input.eventHandHeldWeapon,
                    input.equippedWeaponPrimaryDetached, input.weaponTransferPending, input.triggerAwaitingRelease);
            }
            if (!logger::isDebugEnabled())
                return;
            ROCK_LOG_DEBUG(Input,
                "NATIVE-WEAPON-INPUT gate={} suppressed={} provider={} primary={} sourceLeft={} transfer={} "
                "awaitRelease={} pressed={} drawn={} heldWeapon={} firingGrip={} detached={} realMelee={} "
                "gameplay={} menu={}",
                gate, suppressed, providerSuppressed, input.primaryHandEvent, input.triggerSourceIsLeft,
                input.weaponTransferPending, input.triggerAwaitingRelease, button->QJustPressed(), input.weaponDrawn,
                input.eventHandHeldWeapon, input.equippedWeaponFiringGripInputActive,
                input.equippedWeaponPrimaryDetached, input.realMeleeWeaponEquipped,
                input.gameplayInputAllowed, input.menuInputActive);
        }

        [[nodiscard]] bool shouldSuppressNativeGripReadyAction(const RE::InputEvent* event)
        {
            const auto input =
                makeNativeActionSuppressionInput(true, event, eventNameMatches(event, kNativeEventWandGrip));
            const bool suppressed = input_remap_policy::shouldSuppressNativeGripReadyAction(input);
            traceNativeWeaponInputGate("ready-grip", event, input, suppressed);
            return suppressed;
        }

        [[nodiscard]] bool shouldSuppressNativeGripReloadAction(const RE::InputEvent* event)
        {
            const auto input =
                makeNativeActionSuppressionInput(true, event, eventNameMatches(event, kNativeEventWandGrip));
            const bool suppressed = input_remap_policy::shouldSuppressNativeGripReloadAction(input);
            traceNativeWeaponInputGate("reload-grip", event, input, suppressed);
            return suppressed;
        }

        [[nodiscard]] bool vanillaFavoritesMenuAllowed()
        {
            return input_remap_policy::vanillaFavoritesMenuAllowed(s_robcoPalmLoaded.load(std::memory_order_acquire),
                (s_stickClickReserved.load(std::memory_order_acquire) & 2u) != 0);
        }

        [[nodiscard]] bool shouldSuppressNativeFavoritesAction(const RE::InputEvent* event)
        {
            return input_remap_policy::shouldSuppressNativeFavoritesAction(makeNativeActionSuppressionInput(
                !vanillaFavoritesMenuAllowed(), eventNameMatches(event, kNativeEventWandThumbClick)));
        }

        [[nodiscard]] bool shouldSuppressNativeTriggerActionEvent(const RE::InputEvent* event, const char* gate)
        {
            // Conditional chord leases are evaluated against the raw sample
            // before the consumer's next frame callback can publish ownership.
            const auto input =
                makeNativeActionSuppressionInput(true, event, eventNameMatches(event, kNativeEventWandTrigger));
            const bool providerSuppressed = input.eventMatched &&
                isProviderOpenVrGameInputSuppressed(
                    input.triggerSourceIsLeft ? input_remap_policy::Hand::Left : input_remap_policy::Hand::Right);
            // A consumed equip press must still deliver its release to native
            // attack bookkeeping. No new attack can originate from button-up.
            const auto* button = event ? event->As<RE::ButtonEvent>() : nullptr;
            if (input.eventMatched && button && !button->QPressed())
                return false;
            const bool suppressed = providerSuppressed ||
                (input.eventMatched &&
                    (physical_reload_input::fireBlocked(input.triggerSourceIsLeft) ||
                        (input.gameplayInputAllowed && !input.menuInputActive &&
                            support_trigger_input::blocked(input.triggerSourceIsLeft)))) ||
                input_remap_policy::shouldSuppressNativeTriggerAction(input);
            traceNativeWeaponInputGate(gate, event, input, suppressed, providerSuppressed);
            return suppressed;
        }

        [[nodiscard]] bool shouldSuppressLegacyPipboyTriggerOpenEvent(const RE::InputEvent* event)
        {
            return input_remap_policy::shouldSuppressLegacyPipboyTriggerOpen(
                input_remap_policy::LegacyPipboyTriggerOpenInput{
                    .remapEnabled = true,
                    .pipboyMenuOpen = s_pipboyMenuOpen.load(std::memory_order_acquire),
                    .eventMatched = eventNameMatches(event, kNativeEventWandTrigger),
                    .secondaryWandEvent = isSecondaryWandInputEvent(event),
                });
        }

        [[nodiscard]] bool shouldSuppressNativeMeleeThrowAction(const RE::InputEvent* event)
        {
            // FO4VR's verified MeleeThrow handler accepts its grenade/throw action from WandGrip.
            return input_remap_policy::shouldSuppressNativeMeleeThrowAction(
                makeNativeActionSuppressionInput(true, eventNameMatches(event, kNativeEventWandGrip)));
        }

        [[nodiscard]] bool shouldRouteFiringHandActivateReload(const RE::InputEvent* event)
        {
            const auto* button = event ? event->As<RE::ButtonEvent>() : nullptr;
            const bool eventMatched = isActivateReloadEvent(event);
            /*
             * This handler only ever receives PRIMARY-wand Activate/WandAccept
             * (live-verified; the secondary wand's accept button
             * never produces an event here), so the event's physical hand is
             * the primary-wand hand by identity.
             */
            const bool primaryHandEvent = eventMatched && isPrimaryWandInputEvent(event);
            constexpr bool primaryHandIsLeft = false;
            const auto routing = weaponRouting();
            const bool firingHandIsLeft = routing.leftFiring;
            const bool firingHandIsPrimaryHand = routing.slotZeroReloadsWith(primaryHandIsLeft);
            const bool route =
                input_remap_policy::shouldRouteFiringHandActivateReload(input_remap_policy::NativeActivateReloadInput{
                    .remapEnabled = true,
                    .gameplayInputAllowed = s_gameplayInputAllowed.load(std::memory_order_acquire),
                    .menuInputActive = isInputBlockingMenuActive(),
                    .weaponDrawn = s_weaponDrawn.load(std::memory_order_acquire),
                    .primaryHandEvent = primaryHandEvent,
                    .firingHandIsPrimaryHand = firingHandIsPrimaryHand,
                    .buttonJustPressed = button && button->QJustPressed(),
                    .eventMatched = eventMatched,
                });

            if (eventMatched && button && button->QJustPressed()) {
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Reload hand gate: primaryHandEvent={} primaryHandIsLeft={} firing={} -> {}",
                    primaryHandEvent ? "yes" : "no", primaryHandIsLeft ? "yes" : "no",
                    firingHandIsLeft ? "left" : "right", route ? "route" : "reject");
            }
            return route;
        }

        [[nodiscard]] bool shouldDeferFiringHandActivateForManualScope(const RE::InputEvent* event)
        {
            const auto routing = weaponRouting();
            const bool slotOneOwnsPrimary = routing.slotOneEquipped && !routing.slotOneLeft;
            if (!slotOneOwnsPrimary && !g_rockConfig.rockEnableImmersiveScopes &&
                !physical_reload_input::nativeActivationPriority(routing.leftFiring))
                return false;
            const bool eventMatched = isActivateReloadEvent(event);
            const bool primaryHandEvent = eventMatched && isPrimaryWandInputEvent(event);
            constexpr bool primaryHandIsLeft = false;
            return input_remap_policy::shouldDeferFiringHandActivateForManualScope(
                input_remap_policy::ManualScopeActivateInput{
                    .rawInputCaptureAvailable = s_hooksInstalled.load(std::memory_order_acquire),
                    .gameplayInputAllowed = s_gameplayInputAllowed.load(std::memory_order_acquire),
                    .menuInputActive = isInputBlockingMenuActive(),
                    .weaponDrawn = s_weaponDrawn.load(std::memory_order_acquire),
                    .primaryHandEvent = primaryHandEvent,
                    .firingHandIsPrimaryHand = routing.slotZeroReloadsWith(primaryHandIsLeft) || slotOneOwnsPrimary,
                    .eventMatched = eventMatched,
                });
        }

        [[nodiscard]] bool dispatchNativeReloadAction()
        {
            const bool gameplayAllowed = s_gameplayInputAllowed.load(std::memory_order_acquire);
            const bool menuActive = isInputBlockingMenuActive();
            // The cached snapshot is refreshed later in PhysicsInteraction's
            // hand pass. Query the provider lease here as well so a UI lease
            // acquired during this frame closes the reload path immediately.
            const bool providerSuppressed = isAnyProviderOpenVrGameInputSuppressed();
            const bool weaponDrawn = s_weaponDrawn.load(std::memory_order_acquire);
            if (!gameplayAllowed || menuActive || providerSuppressed || !weaponDrawn) {
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Rejected native reload dispatch at final gate gameplay={} menu={} providerLease={} weaponDrawn={}",
                    gameplayAllowed ? "yes" : "no", menuActive ? "yes" : "no", providerSuppressed ? "yes" : "no",
                    weaponDrawn ? "yes" : "no");
                return false;
            }

            static REL::Relocation<void**> nativeActionDispatcherObject{ REL::Offset(
                kNativePlayerActionDispatcherDataOffset) };
            static REL::Relocation<NativeActionDispatcher_t> nativeActionDispatcher{ REL::Offset(
                kNativeActionDispatcherFunctionOffset) };

            auto* dispatcherObject = *nativeActionDispatcherObject;
            if (!dispatcherObject) {
                ROCK_LOG_SAMPLE_WARN(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Cannot route firing-hand activate to reload: native action dispatcher unavailable");
                return false;
            }

            return nativeActionDispatcher(dispatcherObject, kNativeReloadActionId, kNativeActionPriorityQueue);
        }

        /*
         * Take/Equip suppression must gate on the SAME hand whose wand fired the Activate
         * press, unlike Pipboy (which always rides the off-hand trigger). Both A (Activate)
         * and B (VATS) buttons live on the primary wand in FO4VR's default VR bindings, so in
         * practice this resolves to "is the primary hand holding a ROCK object", but the
         * primary/secondary selection is kept generic to match the native handler's own
         * primary/secondary wand dispatch (see kActivate*WandPickRefGlobalOffset comment).
         */
        [[nodiscard]] std::size_t takeEquipHandIndex(bool primaryHandEvent)
        {
            const bool eventHandIsLeft = !primaryHandEvent;
            return eventHandIsLeft ? 0u : 1u;
        }

        [[nodiscard]] bool isTakeEquipHandEngaged(bool primaryHandEvent)
        {
            return s_handInteractionEngaged[takeEquipHandIndex(primaryHandEvent)].load(std::memory_order_acquire);
        }

        [[nodiscard]] std::uint32_t readWandPickRefHandle(std::uintptr_t globalOffset)
        {
            /*
             * The globals at kActivate*WandPickRefGlobalOffset do NOT store a bare
             * ObjectRefHandle - each stores an 8-byte pointer to the wand's caster/view
             * object (the primary one is FO4VR's ViewCasterPrimaryWand). The real handle is
             * behind a locked virtual call, verified via raw disassembly of
             * FUN_1409D0CE0 (two agreeing sources: decompile + byte-for-byte disassembly,
             * cross-checked against a second caller in the already-verified native action
             * dispatcher at 0xFC07E0): lock casterObj+0x70, call the vtable slot at byte
             * offset 0x10 (index 2) with the caster as `this`, read the first 4 bytes of the
             * RETURNED pointer (not the caster itself) as the ObjectRefHandle, unlock. An
             * earlier build read the global's raw memory directly as the handle, which
             * silently produced a plausible-looking-but-wrong value (0xFE3A360 observed live)
             * and made suppression permanently a no-op.
             */
            REL::Relocation<void**> casterObjectGlobal{ REL::Offset(globalOffset) };
            void* casterObject = *casterObjectGlobal;
            if (!casterObject) {
                return 0;
            }

            auto* lock = reinterpret_cast<RE::BSSpinLock*>(
                reinterpret_cast<std::uintptr_t>(casterObject) + kWandPickRefCasterSpinLockOffset);
            lock->lock("ROCK-take-equip-pick-ref");

            std::uint32_t handleValue = 0;
            const auto vtable = *reinterpret_cast<void***>(casterObject);
            if (vtable) {
                const auto accessor =
                    reinterpret_cast<WandPickRefCasterAccessor_t>(vtable[kWandPickRefCasterVTableSlot]);
                if (void* handleStorage = accessor(casterObject)) {
                    handleValue = *reinterpret_cast<std::uint32_t*>(handleStorage);
                }
            }

            lock->unlock();
            return handleValue;
        }

        using ActivateTarget = input_remap_policy::ActivateTarget;

        [[nodiscard]] bool isHeldLooseWeaponTarget(std::uint32_t formId)
        {
            return input_remap_policy::isHeldLooseWeaponTarget(formId,
                s_heldLooseWeaponFormId[0].load(std::memory_order_acquire),
                s_heldLooseWeaponFormId[1].load(std::memory_order_acquire));
        }

        // Both native wand setters copy their pick event synchronously, then
        // publish it to the rollover model and native activation consumers.
        // Filter the exact held reference in a stack copy; never mutate the
        // caster, input packet, world reference, or global HUD visibility.
        template <std::size_t HandIndex>
        void hookedWandPickUpdate(void* caster, const void* pick, const void* point)
        {
            const auto original = s_originalWandPickUpdate[HandIndex].load(std::memory_order_acquire);
            if (!original)
                return;
            std::uint32_t handleValue{};
            if (pick && native_memory::tryReadField(pick, 0, handleValue) && handleValue &&
                (s_heldLooseWeaponFormId[0].load(std::memory_order_acquire) ||
                    s_heldLooseWeaponFormId[1].load(std::memory_order_acquire))) {
                RE::ObjectRefHandle handle{};
                static_assert(sizeof(handle) == sizeof(handleValue));
                std::memcpy(&handle, &handleValue, sizeof(handle));
                const auto ref = handle.get();
                if (ref && isHeldLooseWeaponTarget(ref->GetFormID())) {
                    // 9D0B00 reads bytes [0, 0x28] from the input, builds its
                    // own larger event, and resolves the leading uint32 handle.
                    alignas(8) std::array<std::byte, 0x29> filtered{};
                    if (native_memory::guardedCopyFromMemory(pick, filtered.data(), filtered.size())) {
                        std::memset(filtered.data(), 0, sizeof(handleValue));
                        original(caster, filtered.data(), point);
                        return;
                    }
                    ROCK_LOG_SAMPLE_WARN(Input, 1000, "Held weapon rollover filter could not copy wand pick event");
                }
            }
            original(caster, pick, point);
        }

        /*
         * Companion command mode: PlayerCharacter::actorDoingPlayerCommand (VR
         * 0xF8C) holds the companion taking orders. The player's activation
         * (0x140EF8B00) gives the command on the primary wand's Activate: at
         * its pick, or with no pick at the location the wand aims at, which
         * 0x140F24B20 turns into the command wait marker (0xB3C). Both read
         * 0xF8C as the commanded actor's handle.
         */
        [[nodiscard]] bool isCompanionCommandModeActive()
        {
            const auto* player = RE::PlayerCharacter::GetSingleton();
            return player && player->actorDoingPlayerCommand.get();
        }

        [[nodiscard]] ActivateTarget classifyActivateTarget(bool primaryHandEvent)
        {
            const auto globalOffset =
                primaryHandEvent ? kActivatePrimaryWandPickRefGlobalOffset : kActivateSecondaryWandPickRefGlobalOffset;
            // While commanding, every primary press is the game's order to the
            // companion; only what ROCK itself holds stays protected below.
            const bool commanding = primaryHandEvent && isCompanionCommandModeActive();
            std::uint32_t handleValue = readWandPickRefHandle(globalOffset);
            if (handleValue == 0 && commanding)
                return ActivateTarget::NativeActivation;
            const bool usedOtherWand = handleValue == 0;
            if (handleValue == 0) {
                /*
                 * The native dispatcher at 0xFC07E0 falls back to the other wand's caster when
                 * the primary one resolves empty (observed for an adjacent action-id dispatch
                 * that shares this same accessor). Mirrored defensively here - it can only
                 * help, never misclassify, since a resolved secondary-hand target still goes
                 * through the identical identity/FormType checks below.
                 */
                const auto fallbackOffset = primaryHandEvent ? kActivateSecondaryWandPickRefGlobalOffset
                                                             : kActivatePrimaryWandPickRefGlobalOffset;
                handleValue = readWandPickRefHandle(fallbackOffset);
            }
            if (handleValue == 0) {
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Take/Equip classification stopped at stage=no-handle (offset=0x{:X} value=0)", globalOffset);
                return ActivateTarget::Unavailable;
            }

            RE::ObjectRefHandle handle{};
            static_assert(sizeof(handle) == sizeof(handleValue));
            std::memcpy(&handle, &handleValue, sizeof(handle));

            const auto ref = handle.get();
            if (!ref) {
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Take/Equip classification stopped at stage=handle-resolve (offset=0x{:X} handleValue=0x{:X})",
                    globalOffset, handleValue);
                return ActivateTarget::Unavailable;
            }

            /*
             * Priority case: the wand's pick-ref is very often the very object ROCK is already
             * holding in this hand (it is right in front of/touching the hand). Native
             * Activate must never take/equip an object ROCK already owns, regardless of its
             * FormType, so an exact identity match against the hand's own held-object formID
             * (pushed in each frame from PhysicsInteraction via setHeldObjectFormId, sourced
             * from Hand::getHeldRef()) always suppresses - this does not depend on the
             * FormType allowlist below at all.
             */
            const auto refFormId = ref->GetFormID();
            if (isHeldLooseWeaponTarget(refFormId))
                return ActivateTarget::HeldLooseWeapon;
            const auto heldFormId =
                s_heldObjectFormId[takeEquipHandIndex(primaryHandEvent)].load(std::memory_order_acquire);
            if (heldFormId != 0 && heldFormId == refFormId) {
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Take/Equip suppression classification: pick-ref formID=0x{:X} matches ROCK's own held object in "
                    "this hand",
                    refFormId);
                return usedOtherWand ? ActivateTarget::OtherWandTakeEquip : ActivateTarget::TakeEquip;
            }

            const auto* baseForm = ref->GetObjectReference();
            const char* formTypeChars = baseForm ? baseForm->GetFormTypeString() : nullptr;
            if (!formTypeChars) {
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Take/Equip classification stopped at stage=form-type (handleValue=0x{:X} refFormID=0x{:X} "
                    "heldFormID=0x{:X})",
                    handleValue, refFormId, heldFormId);
                return ActivateTarget::Unavailable;
            }

            const bool eligible = far_selection_blacklist_policy::listContainsText(
                input_remap_policy::kNativeTakeEquipFormTypes, formTypeChars);
            ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                "Take/Equip suppression classification: handleValue=0x{:X} refFormID=0x{:X} heldFormID=0x{:X} "
                "formType='{}' eligible={}",
                handleValue, refFormId, heldFormId, formTypeChars, eligible ? "yes" : "no");
            // A commanded item is the companion's to fetch, not the player's to take.
            if (commanding)
                return ActivateTarget::NativeActivation;
            // The existing opposite-wand fallback protects against taking an
            // owned object. It cannot grant use priority for this wand.
            return eligible ? (usedOtherWand ? ActivateTarget::OtherWandTakeEquip : ActivateTarget::TakeEquip)
                            : (usedOtherWand ? ActivateTarget::Unavailable : ActivateTarget::NativeActivation);
        }

        [[nodiscard]] bool shouldSuppressNativeTakeEquipActionEvent(const RE::InputEvent* event, ActivateTarget target)
        {
            const bool eventMatched = isActivateReloadEvent(event);
            if (!eventMatched) {
                return false;
            }

            if (target == ActivateTarget::HeldLooseWeapon) {
                return s_gameplayInputAllowed.load(std::memory_order_acquire) && !isInputBlockingMenuActive();
            }
            const bool primaryHandEvent = isPrimaryWandInputEvent(event);
            const bool handEngaged = isTakeEquipHandEngaged(primaryHandEvent);
            const bool targetEligible = input_remap_policy::isTakeEquipTarget(target);

            auto input = makeNativeActionSuppressionInput(true, event, eventMatched);
            input.takeEquipHandEngaged = handEngaged;
            input.takeEquipTargetEligible = targetEligible;
            const bool suppress = input_remap_policy::shouldSuppressNativeTakeEquipAction(input);

            return suppress;
        }

        /*
         * Developer-mode saved-grab-offset recorder: a plain A-button
         * (Activate/WandAccept) press records/overwrites the saved grab
         * offset for whichever hand(s) currently hold a ROCK object.
         *
         * Activate/WandAccept is a single physical button that only ever
         * fires from one wand (the primary, per isPrimaryWandInputEvent),
         * so this deliberately does NOT map the event to a single target
         * hand the way take/equip suppression does. It checks both hands'
         * actual engaged state directly: that is what lets a left-hand-held
         * object be saved even though the button itself lives on the
         * (default) right/primary controller, and lets a single press save
         * both hands as distinct offsets when each hand holds something.
         * Never gates on target FormType and never stops the event - it is
         * a pure side-effect tap.
         */
        [[nodiscard]] bool handleSavedGrabOffsetRequestEvent(const RE::InputEvent* event)
        {
            if (!g_rockConfig.rockDeveloperModeEnabled || !isActivateReloadEvent(event)) {
                return false;
            }

            const auto* button = event->As<RE::ButtonEvent>();
            if (!button || !button->QJustPressed()) {
                return false;
            }

            bool requested = false;
            for (const bool isLeft : { true, false }) {
                const std::size_t handIndex = isLeft ? 0u : 1u;
                if (s_handInteractionEngaged[handIndex].load(std::memory_order_acquire)) {
                    s_pendingSavedGrabOffsetRequest[handIndex].store(true, std::memory_order_release);
                    requested = true;
                }
            }
            return requested;
        }

        void hookedReadyWeaponEventHandler(void* handler, RE::InputEvent* inputEvent, void* cursor, void* unk)
        {
            if (isAnyProviderOpenVrGameInputSuppressed()) {
                markInputEventStopped(inputEvent);
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Suppressed native ReadyWeapon input while provider OpenVR game-input suppression is active");
                return;
            }

            if (shouldSuppressNativeGripReadyAction(inputEvent)) {
                markInputEventStopped(inputEvent);
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Suppressed native WandGrip ReadyWeapon event while ROCK owns holstered right-grab input");
                return;
            }

            if (shouldSuppressNativeGripReloadAction(inputEvent)) {
                markInputEventStopped(inputEvent);
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Suppressed native primary WandGrip ReadyWeapon reload while ROCK routes reload to activate/use");
                return;
            }

            if (shouldSuppressNativeTriggerActionEvent(inputEvent, "ready-trigger")) {
                markInputEventStopped(inputEvent);
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Suppressed native WandTrigger ReadyWeapon event while ROCK owns holstered or held-weapon trigger "
                    "input");
                return;
            }

            if (const auto original = s_originalReadyWeaponEventHandler.load(std::memory_order_acquire)) {
                original(handler, inputEvent, cursor, unk);
            }
        }

        void traceAcceptEvent(const char* where, const RE::InputEvent* event);

        void hookedActivateEventHandler(void* handler, RE::InputEvent* inputEvent, void* cursor, void* unk)
        {
            traceAcceptEvent("activate handler in", inputEvent);
            if (isAnyProviderOpenVrGameInputSuppressed()) {
                markInputEventStopped(inputEvent);
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Suppressed native Activate input while provider OpenVR game-input suppression is active");
                return;
            }

            const bool primaryHandEvent = isPrimaryWandInputEvent(inputEvent);
            // A primary A press a binding made for Reload or Scope is ROCK's, press to
            // release; one made for Use is the game's activation, past manual scope.
            const auto boundTag = isActivateReloadEvent(inputEvent) && primaryHandEvent
                ? functionTag(false, button_layout_policy::Slot::LowerFace)
                : function_binding_policy::Function::Count;
            if (s_stopPrimaryActivateUntilRelease.load(std::memory_order_acquire) && isActivateReloadEvent(inputEvent) &&
                primaryHandEvent) {
                const auto* button = inputEvent->As<RE::ButtonEvent>();
                if (button && button->QJustPressed()) {
                    s_stopPrimaryActivateUntilRelease.store(false, std::memory_order_release);
                } else {
                    if (button && !button->QPressed()) {
                        s_stopPrimaryActivateUntilRelease.store(false, std::memory_order_release);
                    }
                    markInputEventStopped(inputEvent);
                    return;
                }
            }
            if (boundTag == function_binding_policy::Function::Reload || boundTag == function_binding_policy::Function::Scope) {
                const auto* button = inputEvent->As<RE::ButtonEvent>();
                s_stopPrimaryActivateUntilRelease.store(button && button->QPressed(), std::memory_order_release);
                markInputEventStopped(inputEvent);
                return;
            }
            const bool boundUse = boundTag == function_binding_policy::Function::Use;

            const bool gameplayActivation = isActivateReloadEvent(inputEvent) &&
                s_gameplayInputAllowed.load(std::memory_order_acquire) && !isInputBlockingMenuActive();
            const bool weaponDrawn = s_weaponDrawn.load(std::memory_order_acquire);
            const auto target = gameplayActivation &&
                    (weaponDrawn || s_heldLooseWeaponFormId[0].load(std::memory_order_acquire) ||
                        s_heldLooseWeaponFormId[1].load(std::memory_order_acquire) ||
                        isTakeEquipHandEngaged(primaryHandEvent))
                ? classifyActivateTarget(primaryHandEvent)
                : ActivateTarget::Unavailable;
            bool nativeActivation = boundUse ||
                input_remap_policy::shouldPrioritizeNativeActivation(target, isTakeEquipHandEngaged(primaryHandEvent));
            const auto routing = weaponRouting();
            const bool slotOneOwnsPrimary = routing.slotOneEquipped && !routing.slotOneLeft;
            if (!boundUse && gameplayActivation && primaryHandEvent && weaponDrawn &&
                s_hooksInstalled.load(std::memory_order_acquire)) {
                manual_scope_input_policy::RuntimeState* primaryScopeState = nullptr;
                if (!routing.leftFiring &&
                    (g_rockConfig.rockEnableImmersiveScopes || physical_reload_input::nativeActivationPriority(false))) {
                    primaryScopeState = &s_manualScopeInputState;
                } else if (slotOneOwnsPrimary && g_rockConfig.rockEnableImmersiveScopes) {
                    primaryScopeState = &s_slotOneScopeInputState;
                }
                if (primaryScopeState) {
                    const auto* button = inputEvent->As<RE::ButtonEvent>();
                    if (button && button->QJustPressed()) {
                        manual_scope_input_policy::beginPrimaryActivateGesture(*primaryScopeState, nativeActivation);
                    }
                    // Keep the first consumer's decision even if the wand target
                    // changes between native dispatch and the raw frame update.
                    nativeActivation = primaryScopeState->primaryPressUsesNative &&
                        primaryScopeState->state != manual_scope_input_policy::State::BlockedUntilRelease;
                }
            }

            if (!nativeActivation && shouldDeferFiringHandActivateForManualScope(inputEvent)) {
                markInputEventStopped(inputEvent);
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Deferred native firing-hand activate/use event to manual scope/reload hold arbitration hand={}",
                    weaponRouting().leftFiring ? "left-X" : "right-A");
                return;
            }

            if (handleSavedGrabOffsetRequestEvent(inputEvent)) {
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Recorded a pending saved-grab-offset request from an Activate/WandAccept press");
            }

            if (!nativeActivation && shouldRouteFiringHandActivateReload(inputEvent)) {
                markInputEventStopped(inputEvent);
                if (dispatchNativeReloadAction()) {
                    ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                        "Routed native firing-hand activate/use input to equipped weapon reload hand={}",
                        weaponRouting().leftFiring ? "left-X" : "right-A");
                }
                return;
            }

            if (shouldSuppressNativeTakeEquipActionEvent(inputEvent, target)) {
                markInputEventStopped(inputEvent);
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Suppressed native Activate/WandAccept take/equip outcome while ROCK holds an object in the same "
                    "hand");
                return;
            }

            if (const auto original = s_originalActivateEventHandler.load(std::memory_order_acquire)) {
                original(handler, inputEvent, cursor, unk);
                traceAcceptEvent("activate handler out", inputEvent);
            }
        }

        /*
         * Left X takes from the quick loot panel as A does. While the left
         * wand points at the container the quick container acts on (the panel
         * on the left hand, or both hands on one container), a left X press is
         * shown to the quick container handler as the primary wand's, so the
         * native primary branch takes the selected item instead of opening the
         * transfer menu. Pointing anywhere else, the press stays the native
         * secondary one. The event's device is restored as soon as the handler
         * returns; every other handler sees the left wand's press.
         */
        [[nodiscard]] bool isSecondaryWandAcceptPress(const RE::InputEvent* event)
        {
            static REL::Relocation<std::uintptr_t*> deviceManagerSingleton{ REL::Offset(
                kVrDeviceManagerSingletonOffset) };
            const auto deviceManager = *deviceManagerSingleton;
            if (!deviceManager || !event || !event->As<RE::ButtonEvent>()) {
                return false;
            }
            const auto kind =
                *reinterpret_cast<const std::int32_t*>(deviceManager + kVrDeviceManagerControllerKindOffset);
            return kind == kVrControllerKindOculus && eventNameMatches(event, kNativeEventWandAccept) &&
                isSecondaryWandInputEvent(event);
        }

        // Left X belongs to ROCK's reload, scope or physical gesture, or to a
        // binding, before it can take.
        [[nodiscard]] const char* leftAcceptClaim()
        {
            const auto routing = weaponRouting();
            if (s_weaponDrawn.load(std::memory_order_acquire) && routing.leftFiring && !routing.detached) {
                return "left firing hand reloads and scopes on X";
            }
            if (routing.slotOneEquipped && routing.slotOneLeft) {
                return "the left hand's second weapon reloads on X";
            }
            if (physical_reload_input::gestureActive(true)) {
                return "a physical reload gesture holds the left X";
            }
            const auto tag = functionTag(true, button_layout_policy::Slot::LowerFace);
            if (tag != function_binding_policy::Function::Count) {
                return "a binding presents another function on the left X";
            }
            return nullptr;
        }

        // The OpenVR device index 0x1BA6ED0 maps to the primary wand's
        // controller id: the device a primary wand press carries.
        [[nodiscard]] std::optional<std::int32_t> primaryWandDevice()
        {
            static REL::Relocation<NativeInputDeviceToControllerId_t> nativeDeviceToControllerId{ REL::Offset(
                kNativeInputDeviceToControllerIdFunctionOffset) };
            static REL::Relocation<void**> nativePlayer{ REL::Offset(kNativePlayerDataOffset) };
            auto* player = *nativePlayer;
            if (!player) {
                return std::nullopt;
            }
            const auto primary = *reinterpret_cast<const std::int32_t*>(
                reinterpret_cast<std::uintptr_t>(player) + kNativePrimaryWandDeviceIdOffset);
            // 0x1BA6ED0 returns 0 or 1 for the hands and 3 for anything else.
            if (primary != 0 && primary != 1) {
                return std::nullopt;
            }
            for (std::int32_t device = 0; device < static_cast<std::int32_t>(vr::k_unMaxTrackedDeviceCount); ++device) {
                if (nativeDeviceToControllerId(device) == primary) {
                    return device;
                }
            }
            return std::nullopt;
        }

        void decideLeftTake()
        {
            s_leftTakeDevice.reset();
            if (isAnyProviderOpenVrGameInputSuppressed() || !s_gameplayInputAllowed.load(std::memory_order_acquire) ||
                isInputBlockingMenuActive()) {
                return;
            }
            const char* refused = leftAcceptClaim();
            const auto pick = readWandPickRefHandle(kActivateSecondaryWandPickRefGlobalOffset);
            const auto quickContainer = native_quick_loot_panel::inputTarget();
            if (!refused && (pick == 0 || !quickContainer || *quickContainer != pick)) {
                // Not the left hand's quick loot: the native secondary press.
                ROCK_LOG_DEBUG(Input, "LEFT_X_TAKE decide: native secondary leftPick=0x{:X} target={}", pick,
                    quickContainer ? std::format("0x{:X}", *quickContainer) : std::string("unknown"));
                return;
            }
            const auto device = refused ? std::nullopt : primaryWandDevice();
            if (!refused && !device) {
                refused = "no OpenVR device maps to the primary wand";
            }
            if (refused) {
                ROCK_LOG_DEBUG(Input, "Left X on the quick loot panel stays native: {}", refused);
                return;
            }
            s_leftTakeDevice = device;
            ROCK_LOG_DEBUG(Input, "Left X takes from the quick loot panel container=0x{:X} as primary device {}", pick,
                *device);
        }

        /*
         * Diagnostic trace for left X on the quick loot panel (LEFT_X_TAKE):
         * every accept press and release each handler sees, with the wand, the
         * event's handled state and both picks. It tells apart a press that
         * never reaches the quick container handler (another handler stopped
         * it), a left pick that is not the target, and a redirected press the
         * native primary branch did not take. Removed once the take works.
         */
        void traceAcceptEvent(const char* where, const RE::InputEvent* event)
        {
            const auto* button = event ? event->As<RE::ButtonEvent>() : nullptr;
            if (!button || !(button->QJustPressed() || !button->QPressed()) ||
                !(eventNameMatches(event, kNativeEventWandAccept) || eventNameMatches(event, kNativeEventActivate))) {
                return;
            }
            const auto wand = resolveNativeWandIdentity(event);
            const auto target = native_quick_loot_panel::inputTarget();
            ROCK_LOG_DEBUG(Input,
                "LEFT_X_TAKE {}: wand={} {} name={} device={} handled={} leftPick=0x{:X} rightPick=0x{:X} target={} "
                "takeDevice={}",
                where,
                wand == NativeWandIdentity::Primary ? "primary" : wand == NativeWandIdentity::Secondary ? "secondary" : "unknown",
                button->QJustPressed() ? "press" : "release", event->QUserEvent().c_str(), event->deviceID,
                static_cast<std::int32_t>(event->handled.underlying()),
                readWandPickRefHandle(kActivateSecondaryWandPickRefGlobalOffset),
                readWandPickRefHandle(kActivatePrimaryWandPickRefGlobalOffset),
                target ? std::format("0x{:X}", *target) : std::string("unknown"),
                s_leftTakeDevice ? std::format("{}", *s_leftTakeDevice) : std::string("none"));
        }

        void hookedQuickContainerEventHandler(void* handler, RE::InputEvent* inputEvent)
        {
            const auto original = s_originalQuickContainerEventHandler.load(std::memory_order_acquire);
            if (!original) {
                return;
            }
            traceAcceptEvent("quick container in", inputEvent);
            if (!isSecondaryWandAcceptPress(inputEvent)) {
                original(handler, inputEvent);
                traceAcceptEvent("quick container out", inputEvent);
                return;
            }
            if (inputEvent->As<RE::ButtonEvent>()->QJustPressed()) {
                decideLeftTake();
            }
            if (!s_leftTakeDevice) {
                original(handler, inputEvent);
                traceAcceptEvent("quick container out", inputEvent);
                return;
            }
            const auto device = inputEvent->deviceID;
            inputEvent->deviceID = *s_leftTakeDevice;
            original(handler, inputEvent);
            inputEvent->deviceID = device;
            traceAcceptEvent("quick container out (as primary)", inputEvent);
        }

        void hookedFavoritesEventHandler(void* handler, RE::InputEvent* inputEvent)
        {
            if (isAnyProviderOpenVrGameInputSuppressed()) {
                markInputEventStopped(inputEvent);
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Suppressed native Favorites input while provider OpenVR game-input suppression is active");
                return;
            }

            if (shouldSuppressNativeFavoritesAction(inputEvent) ||
                functionTag(false, button_layout_policy::Slot::StickClick) == function_binding_policy::Function::Palm) {
                markInputEventStopped(inputEvent);
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Suppressed native WandThumbClick Favorites event");
                return;
            }

            if (const auto original = s_originalFavoritesEventHandler.load(std::memory_order_acquire)) {
                original(handler, inputEvent);
            }
        }

        void hookedFavoritesWandPadHandler(void* handler, RE::InputEvent* inputEvent)
        {
            // The native handler's only effect is opening Favorites from the
            // pad/stick click, which runs only while the vanilla Favorites menu
            // is allowed. The event is never stopped: later pad consumers
            // (movement, menus) still receive it either way.
            if (vanillaFavoritesMenuAllowed() && !isAnyProviderOpenVrGameInputSuppressed() &&
                functionTag(false, button_layout_policy::Slot::StickClick) != function_binding_policy::Function::Palm) {
                if (const auto original = s_originalFavoritesWandPadHandler.load(std::memory_order_acquire)) {
                    original(handler, inputEvent);
                }
                return;
            }
            ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                "Suppressed native wand-pad Favorites opener");
        }

        void hookedMeleeThrowEventHandler(void* handler, RE::InputEvent* inputEvent, void* cursor, void* unk)
        {
            if (isAnyProviderOpenVrGameInputSuppressed()) {
                markInputEventStopped(inputEvent);
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Suppressed native MeleeThrow input while provider OpenVR game-input suppression is active");
                return;
            }

            if (shouldSuppressNativeMeleeThrowAction(inputEvent)) {
                markInputEventStopped(inputEvent);
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Suppressed native WandGrip MeleeThrow event while ROCK owns gameplay grab input");
                return;
            }

            if (const auto original = s_originalMeleeThrowEventHandler.load(std::memory_order_acquire)) {
                original(handler, inputEvent, cursor, unk);
            }
        }

        [[nodiscard]] bool decideAndTracePipboyOpenSuppression(const RE::InputEvent* inputEvent)
        {
            const bool providerSuppressed = isAnyProviderOpenVrGameInputSuppressed();
            const bool legacyTriggerSuppressed = shouldSuppressLegacyPipboyTriggerOpenEvent(inputEvent);
            const bool suppressed = providerSuppressed || legacyTriggerSuppressed;

            if (inputEvent) {
                const auto& userEvent = inputEvent->QUserEvent();
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Pipboy handler event '{}': movedTrigger={} gameplay={} menuInput={} providerLease={} -> {}",
                    userEvent.c_str() ? userEvent.c_str() : "", legacyTriggerSuppressed ? "yes" : "no",
                    s_gameplayInputAllowed.load(std::memory_order_acquire) ? "yes" : "no",
                    isInputBlockingMenuActive() ? "yes" : "no", providerSuppressed ? "yes" : "no",
                    suppressed ? "suppressed" : "native");
            }

            return suppressed;
        }

        [[nodiscard]] void* resolvePipboyHandlerFromMenuControls()
        {
            static REL::Relocation<void**> menuControlsSingleton{ REL::Offset(kMenuControlsSingletonOffset) };
            auto* menuControls = *menuControlsSingleton;
            if (!menuControls) {
                return nullptr;
            }

            auto* pipboyHandler = *reinterpret_cast<void**>(
                reinterpret_cast<std::uintptr_t>(menuControls) + kMenuControlsPipboyHandlerOffset);
            if (!pipboyHandler) {
                return nullptr;
            }

            const auto actualVTable = *reinterpret_cast<const std::uintptr_t*>(pipboyHandler);
            const auto expectedVTable = REL::Offset(kPipboyHandlerVTableOffset).address();
            if (actualVTable != expectedVTable) {
                ROCK_LOG_SAMPLE_WARN(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Cannot route Pause tap to Pip-Boy: handler vtable 0x{:X}, expected 0x{:X}", actualVTable,
                    expectedVTable);
                return nullptr;
            }

            return pipboyHandler;
        }

        /*
         * Lets ROCK's synthesized release pass PipboyHandler's controller-kind
         * gate on lighthouse controllers. Call-scoped on the input thread that
         * dispatches the release; that loop also polls the device events that
         * write the kind. An Oculus or WMR kind is left untouched, and the
         * real value is restored when the release returns. Every other native
         * open gate still applies.
         */
        class ScopedPipboyControllerKindOverride
        {
        public:
            ScopedPipboyControllerKindOverride()
            {
                if (!s_pipboyControllerKindSiteVerified) {
                    return;
                }
                static REL::Relocation<std::uintptr_t*> deviceManagerSingleton{ REL::Offset(
                    kVrDeviceManagerSingletonOffset) };
                const auto deviceManager = *deviceManagerSingleton;
                if (!deviceManager) {
                    ROCK_LOG_SAMPLE_WARN(Input, g_rockConfig.rockLogSampleMilliseconds,
                        "Pip-Boy Y tap: VR device manager unavailable; native controller-kind gate left in place");
                    return;
                }
                auto* kind = reinterpret_cast<std::int32_t*>(deviceManager + kVrDeviceManagerControllerKindOffset);
                _original = *kind;
                if (_original == kVrControllerKindOculus || _original == kVrControllerKindHolographic) {
                    return;
                }
                _kind = kind;
                *_kind = kVrControllerKindOculus;
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Pip-Boy Y tap: controller kind {} passed the native trigger-open gate for this release",
                    _original);
            }

            ~ScopedPipboyControllerKindOverride()
            {
                if (_kind) {
                    *_kind = _original;
                }
            }

            ScopedPipboyControllerKindOverride(const ScopedPipboyControllerKindOverride&) = delete;
            ScopedPipboyControllerKindOverride& operator=(const ScopedPipboyControllerKindOverride&) = delete;

        private:
            std::int32_t* _kind = nullptr;
            std::int32_t _original = 0;
        };

        [[nodiscard]] bool dispatchNativePipboyTap(RE::ButtonEvent& event)
        {
            auto* pipboyHandler = resolvePipboyHandlerFromMenuControls();
            const auto originalPipboy = s_originalPipboyEventHandler.load(std::memory_order_acquire);
            if (!pipboyHandler || !originalPipboy || !s_originalPipboyLightHoldQuery.load(std::memory_order_acquire)) {
                ROCK_LOG_SAMPLE_WARN(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Cannot route Pause tap to Pip-Boy: native handler or flashlight-veto hook unavailable");
                return false;
            }

            const RE::BSFixedString originalUserEvent = event.strUserEvent;
            const float originalValue = event.value;
            const float originalHeldDownSecs = event.heldDownSecs;
            const auto originalHandled = event.handled;

            // The verified VR path requires the native WandTrigger lifecycle,
            // including its secondary-device check. The physical Pause event
            // already carries that same secondary wand device ID; only the
            // semantic name and button phase are temporarily substituted.
            event.strUserEvent = kNativeEventWandTrigger.data();
            event.value = 1.0f;
            event.heldDownSecs = 0.0f;
            event.handled = RE::InputEvent::HANDLED_RESULT::kUnhandled;
            originalPipboy(pipboyHandler, &event);

            event.value = 0.0f;
            event.heldDownSecs = (std::max)(originalHeldDownSecs, 0.001f);
            event.handled = RE::InputEvent::HANDLED_RESULT::kUnhandled;
            {
                const bool previousExplicitTap = std::exchange(t_explicitNativePipboyTap, true);
                const auto restoreExplicitTap =
                    F4SE::stl::scope_exit([previousExplicitTap] { t_explicitNativePipboyTap = previousExplicitTap; });
                const ScopedPipboyControllerKindOverride controllerKindOverride;
                originalPipboy(pipboyHandler, &event);
            }

            event.strUserEvent = originalUserEvent;
            event.value = originalValue;
            event.heldDownSecs = originalHeldDownSecs;
            event.handled = originalHandled;
            return true;
        }

        [[nodiscard]] bool dispatchNativePauseHold(void* handler, RE::ButtonEvent& event)
        {
            const auto originalMenuOpen = s_originalMenuOpenEventHandler.load(std::memory_order_acquire);
            if (!handler || !originalMenuOpen) {
                ROCK_LOG_SAMPLE_WARN(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Cannot route held Pause button: native MenuOpenHandler unavailable");
                return false;
            }

            const float originalValue = event.value;
            const float originalHeldDownSecs = event.heldDownSecs;
            const auto originalHandled = event.handled;

            // MenuOpenHandler performs its complete native eligibility and
            // secondary-device checks on a release phase. Feed that verified
            // phase once when ROCK's hold threshold is crossed; the physical
            // release is consumed later by the gesture state machine.
            event.value = 0.0f;
            event.heldDownSecs = (std::max)(originalHeldDownSecs,
                pipboy_pause_gesture_policy::sanitizedHoldSeconds(bindingHoldSeconds(function_binding_policy::Function::Pause)));
            event.handled = RE::InputEvent::HANDLED_RESULT::kUnhandled;
            originalMenuOpen(handler, &event);

            event.value = originalValue;
            event.heldDownSecs = originalHeldDownSecs;
            event.handled = originalHandled;
            return true;
        }

        void hookedNativeVatsVansDecision(RE::ButtonEvent* button)
        {
            const auto originalDecision = s_originalNativeVatsVansDecision.load(std::memory_order_acquire);
            if (!button) {
                if (originalDecision) {
                    originalDecision(button);
                }
                return;
            }

            const std::uint32_t flags = currentProviderHandInputSuppressionFlagsAtDispatch();
            const bool suppressAll = isAnyProviderOpenVrGameInputSuppressed() ||
                provider::hasHandInputSuppressionFlag(flags,
                    ::rock::api::input::HandInputSuppressionFlag::SuppressOpenVrGameInput);
            const float holdSeconds = bindingHoldSeconds(function_binding_policy::Function::Grenade);
            const auto decision = native_vats_input_suppression_policy::update(s_nativeVatsInputSuppressionState,
                native_vats_input_suppression_policy::Input{
                    .buttonDown = button->QPressed(),
                    .justPressed = button->QJustPressed(),
                    .released = !button->QPressed() && button->QHeldDownSecs() >= 0.0f,
                    .heldSeconds = button->QHeldDownSecs(),
                    .holdSeconds = holdSeconds,
                    .suppressVats = g_rockConfig.rockSuppressNativeVats ||
                        provider::hasHandInputSuppressionFlag(flags,
                            ::rock::api::input::HandInputSuppressionFlag::SuppressNativeVats) ||
                        functionTag(false, button_layout_policy::Slot::UpperFace) ==
                            function_binding_policy::Function::Grenade,
                    .suppressVans = true,
                    .reserveHoldGesture = true,
                    .suppressAll = suppressAll,
                });

            if (!button->QPressed()) {
                const auto raw = peekRawButtonState(false, 1);
                ROCK_LOG_SAMPLE_DEBUG(Input, 100,
                    "B/VATS release: nativeSeconds={:.3f} threshold={:.3f} rawAvailable={} rawHeld={} flags={:#x} "
                    "immersive={} nativeThrow={} forward={} reason={}",
                    button->QHeldDownSecs(), holdSeconds, raw.available, raw.held, flags,
                    g_rockConfig.rockImmersiveGrenades, native_grenade_throw_runtime::active(), decision.forwardNative,
                    decision.reason);
            }

            if (decision.forwardNative) {
                if (originalDecision) {
                    originalDecision(button);
                }
                return;
            }

            ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                "Suppressed native VATS input phase: reason={} heldSeconds={:.3f}", decision.reason,
                button->QHeldDownSecs());
        }

        [[nodiscard]] bool grenadeQuickDrawAllowed()
        {
            const auto flags = currentProviderHandInputSuppressionFlagsAtDispatch();
            return s_gameplayInputAllowed.load(std::memory_order_acquire) && !isInputBlockingMenuActive() &&
                !provider::hasHandInputSuppressionFlag(flags,
                    ::rock::api::input::HandInputSuppressionFlag::SuppressGrenadeQuickDraw) &&
                !isAnyProviderOpenVrGameInputSuppressed();
        }

        // After the grenade gesture has seen this B event: the Workshop hold.
        void observeWorkshopHold(const RE::ButtonEvent& button)
        {
            if (!button.QPressed() || button.QJustPressed()) {
                s_workshopHoldDecided = false;
                return;
            }
            if (s_workshopHoldDecided || button.QHeldDownSecs() < kWorkshopHoldSeconds) {
                return;
            }
            s_workshopHoldDecided = true;
            if (!s_gameplayInputAllowed.load(std::memory_order_acquire) || isInputBlockingMenuActive() ||
                isAnyProviderOpenVrGameInputSuppressed()) {
                return;
            }
            const auto status = native_workshop::query();
            if (status != native_workshop::Status::Available) {
                ROCK_LOG_DEBUG(Input, "B held {:.2f}s: no Workshop ({})", button.QHeldDownSecs(),
                    native_workshop::statusName(status));
                return;
            }
            // The B release must neither throw nor draw: the grenade goes back.
            native_grenade_throw_runtime::cancel();
            vats_grenade_gesture_policy::blockUntilRelease(s_vatsGrenadeGestureState);
            s_pendingWorkshopEntryRequest.store(true, std::memory_order_release);
            ROCK_LOG_INFO(Input, "B held {:.2f}s in a workshop's buildable area: entering Workshop mode",
                button.QHeldDownSecs());
        }

        void observePrimaryVatsGrenadeGesture(RE::ButtonEvent& button)
        {
            const auto raw = peekRawButtonState(false, 1);
            const auto previous = s_vatsGrenadeGestureState.state;
            const float grenadeHoldSeconds = g_rockConfig.rockImmersiveGrenades
                ? bindingHoldSeconds(function_binding_policy::Function::Grenade)
                : (std::max)(bindingHoldSeconds(function_binding_policy::Function::Grenade),
                      native_grenade_throw_runtime::holdSeconds());
            // A B press a binding made for Grenade is a grenade from its first frame.
            const bool boundGrenade =
                functionTag(false, button_layout_policy::Slot::UpperFace) == function_binding_policy::Function::Grenade;
            const auto decision = vats_grenade_gesture_policy::update(s_vatsGrenadeGestureState,
                vats_grenade_gesture_policy::Input{
                    .eligible = grenadeQuickDrawAllowed() && raw.available &&
                        !s_grenadeQuickDrawReleaseToRearm.load(std::memory_order_acquire) &&
                        (button.QPressed() || !raw.held),
                    .pressed = button.QJustPressed(),
                    .held = button.QPressed(),
                    .released = !button.QPressed() && button.QHeldDownSecs() >= 0.0f,
                    .heldSeconds = boundGrenade && button.QPressed() ? (std::max)(button.QHeldDownSecs(), grenadeHoldSeconds)
                                                                     : button.QHeldDownSecs(),
                    .holdSeconds = grenadeHoldSeconds,
                    .immersiveGrenades = g_rockConfig.rockImmersiveGrenades,
                });
            if (decision.cancelNativeThrow)
                native_grenade_throw_runtime::cancel();
            if (decision.requestNativeThrow) {
                // Grenade use needs a free hand. With a weapon in each hand the
                // throw is refused here; release() ignores an unarmed throw.
                if (s_bothHandsHoldWeapons.load(std::memory_order_acquire)) {
                    f4vr::showNotification("ROCK: Cannot throw - both hands hold weapons.");
                } else {
                    static_cast<void>(native_grenade_throw_runtime::begin(button));
                }
            }
            if (decision.releaseNativeThrow)
                native_grenade_throw_runtime::release(button);
            if (decision.requestGrenade) {
                s_pendingGrenadeQuickDrawHoldRequest.store(true, std::memory_order_release);
            }
            if (previous != decision.state || decision.requestGrenade || decision.requestNativeThrow) {
                ROCK_LOG_SAMPLE_DEBUG(Input, 100,
                    "B grenade gesture: reason={} seconds={:.3f} immersive={} draw={} nativeBegin={} nativeRelease={} "
                    "rawAvailable={} rawHeld={} rearm={}",
                    decision.reason, button.QHeldDownSecs(), g_rockConfig.rockImmersiveGrenades,
                    decision.requestGrenade, decision.requestNativeThrow, decision.releaseNativeThrow, raw.available,
                    raw.held, s_grenadeQuickDrawReleaseToRearm.load(std::memory_order_acquire));
            }
            observeWorkshopHold(button);
        }

        void hookedMenuOpenEventHandler(void* handler, RE::InputEvent* inputEvent)
        {
            auto* button = inputEvent ? inputEvent->As<RE::ButtonEvent>() : nullptr;
            if (!button || !eventNameMatches(inputEvent, kNativeEventPause)) {
                if (const auto original = s_originalMenuOpenEventHandler.load(std::memory_order_acquire)) {
                    original(handler, inputEvent);
                }
                return;
            }

            const auto wandIdentity = resolveNativeWandIdentity(inputEvent);
            if (wandIdentity == NativeWandIdentity::Primary) {
                observePrimaryVatsGrenadeGesture(*button);
                if (const auto original = s_originalMenuOpenEventHandler.load(std::memory_order_acquire)) {
                    original(handler, inputEvent);
                }
                return;
            }
            if (wandIdentity != NativeWandIdentity::Secondary) {
                if (const auto original = s_originalMenuOpenEventHandler.load(std::memory_order_acquire)) {
                    original(handler, inputEvent);
                }
                return;
            }

            const bool gameplayInputAllowed = s_gameplayInputAllowed.load(std::memory_order_acquire);
            const bool menuInputActive = isInputBlockingMenuActive();
            const bool providerSuppressed = isAnyProviderOpenVrGameInputSuppressed();
            const auto route = currentPipboyRoute();
            if (button->QJustPressed()) {
                s_pipboyGestureRoute = route;
            }
            const auto previousState = s_pipboyPauseGestureState.state;
            const float pauseHoldSeconds =
                pipboy_pause_gesture_policy::sanitizedHoldSeconds(bindingHoldSeconds(function_binding_policy::Function::Pause));
            const bool boundPause =
                functionTag(true, button_layout_policy::Slot::UpperFace) == function_binding_policy::Function::Pause;
            const auto decision = pipboy_pause_gesture_policy::update(s_pipboyPauseGestureState,
                pipboy_pause_gesture_policy::Input{
                    .enabled = true,
                    .eligible = gameplayInputAllowed && !menuInputActive && route == s_pipboyGestureRoute,
                    .pressed = button->QJustPressed(),
                    .held = button->QPressed(),
                    .released = !button->QPressed(),
                    .pipboyDispatchAllowed = !providerSuppressed,
                    // A Y press a binding made for Pause is a Pause from its first held frame.
                    .heldSeconds = boundPause && button->QPressed()
                        ? (std::max)(button->QHeldDownSecs(), pauseHoldSeconds)
                        : button->QHeldDownSecs(),
                    .holdSeconds = pauseHoldSeconds,
                });

            if (button->QJustPressed() && previousState != pipboy_pause_gesture_policy::State::Idle) {
                ROCK_LOG_SAMPLE_DEBUG(Input, 100,
                    "Pip-Boy Y fresh press after missing release: previousState={} reason={}",
                    static_cast<unsigned>(previousState), decision.reason);
            }

            if (!decision.consume) {
                if (const auto original = s_originalMenuOpenEventHandler.load(std::memory_order_acquire)) {
                    original(handler, inputEvent);
                }
                return;
            }

            if (decision.dispatchPipboy) {
                if (route == PipboyRoute::Native) {
                    (void)dispatchNativePipboyTap(*button);
                } else if (route == PipboyRoute::FrikWrist) {
                    // FRIK polls physical Y itself through its session binding.
                    // It owns screen visibility, gaze checks, and its open state.
                    // A second native trigger submission would bypass that owner.
                    ROCK_LOG_SAMPLE_DEBUG(Input, 100,
                        "Pip-Boy Y wrist tap: FRIK binding owns opening; heldSeconds={:.3f}", button->QHeldDownSecs());
                } else {
                    ROCK_LOG_SAMPLE_WARN(Input, 1000,
                        "Pip-Boy Y tap rejected: presentation settings or FRIK binding unavailable");
                }
            } else if (decision.dispatchPause) {
                const bool routed = dispatchNativePauseHold(handler, *button);
                ROCK_LOG_DEBUG(Input, "Pause-button hold routed to native Pause result={} heldSeconds={:.3f}",
                    routed ? "dispatched" : "unavailable", button->QHeldDownSecs());
            } else if (std::string_view{ decision.reason } == "short-release-blocked") {
                ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                    "Suppressed Pause-button Pip-Boy tap while provider OpenVR game-input suppression is active");
            }

            markInputEventStopped(inputEvent);
        }

        void hookedPipboyEventHandler(void* handler, RE::InputEvent* inputEvent)
        {
            if (decideAndTracePipboyOpenSuppression(inputEvent)) {
                markInputEventStopped(inputEvent);
                return;
            }

            if (const auto original = s_originalPipboyEventHandler.load(std::memory_order_acquire)) {
                original(handler, inputEvent);
            }
        }

        void hookedPipboyLightEventHandler(void* handler, RE::InputEvent* inputEvent, void* cursor, void* unk)
        {
            if (isAnyProviderOpenVrGameInputSuppressed()) {
                markInputEventStopped(inputEvent);
                return;
            }

            if (const auto original = s_originalPipboyLightEventHandler.load(std::memory_order_acquire)) {
                original(handler, inputEvent, cursor, unk);
            }
        }

        bool hookedPipboyLightHoldQuery(void* playerControls)
        {
            const auto originalQuery = s_originalPipboyLightHoldQuery.load(std::memory_order_acquire);
            if (!playerControls || !originalQuery) {
                ROCK_LOG_SAMPLE_WARN(Input, 1000,
                    "Pip-Boy opening blocked: flashlight-hold query or native controls unavailable");
                return true;
            }
            const bool flashlightHoldUsed = originalQuery(playerControls);
            if (flashlightHoldUsed && t_explicitNativePipboyTap) {
                ROCK_LOG_SAMPLE_INFO(Input, 1000,
                    "Pip-Boy Y ignored native flashlight-hold veto; trigger hold state preserved");
                return false;
            }
            return flashlightHoldUsed;
        }

        template <class HandlerT>
        bool installNativeActionVTableHook(std::uintptr_t slotOffset, std::uintptr_t expectedFunctionOffset,
            HandlerT hook, std::atomic<HandlerT>& original, std::atomic<bool>& installedFlag, const char* label)
        {
            if (installedFlag.load(std::memory_order_acquire)) {
                return true;
            }

            // Retried by the caller each frame, so a failure that persists logs at a controlled rate.
            static std::atomic<std::uint32_t> s_failedInstalls{};
            const auto shouldLogFailure = [] {
                return (s_failedInstalls.fetch_add(1, std::memory_order_relaxed) & 0xFF) == 0;
            };

            REL::Relocation<std::uintptr_t> slotEntry{ REL::Offset(slotOffset) };
            auto* slot = reinterpret_cast<void**>(slotEntry.address());
            const auto expectedTarget = REL::Offset(expectedFunctionOffset).address();
            const auto hookTarget = reinterpret_cast<std::uintptr_t>(hook);
            const auto currentTarget = slot ? reinterpret_cast<std::uintptr_t>(*slot) : 0;
            if (!slot || currentTarget == 0) {
                if (shouldLogFailure()) {
                    ROCK_LOG_ERROR(Input, "Failed to install {} hook: vtable slot 0x{:X} is invalid", label,
                        slotEntry.address());
                }
                return false;
            }

            if (currentTarget == hookTarget) {
                const bool installed = original.load(std::memory_order_acquire) != nullptr;
                installedFlag.store(installed, std::memory_order_release);
                return installed;
            }

            if (currentTarget != expectedTarget) {
                if (native_code::isInGameText(currentTarget)) {
                    if (shouldLogFailure()) {
                        ROCK_LOG_ERROR(Input,
                            "{} hook validation failed: slot 0x{:X} points to game text 0x{:X}, expected 0x{:X}", label,
                            slotEntry.address(), currentTarget, expectedTarget);
                    }
                    return false;
                }

                ROCK_LOG_WARN(Input,
                    "{} vtable slot 0x{:X} is already patched to external target 0x{:X}; ROCK will chain it", label,
                    slotEntry.address(), currentTarget);
            }

            const bool installed = patchPointerSlot(slot, hook, original, label);
            installedFlag.store(installed, std::memory_order_release);
            if (!installed && shouldLogFailure()) {
                ROCK_LOG_ERROR(Input, "Failed to install {} hook at vtable slot 0x{:X}", label, slotEntry.address());
            }
            return installed;
        }

        bool installReadyWeaponEventSuppressionHook()
        {
            return installNativeActionVTableHook(kReadyWeaponHandlerHandleEventVTableSlotOffset,
                kReadyWeaponHandlerHandleEventFunctionOffset, &hookedReadyWeaponEventHandler,
                s_originalReadyWeaponEventHandler, s_readyWeaponEventHookInstalled,
                "ReadyWeaponHandler::HandleEvent suppression");
        }

        bool installLogicalJumpObservationHook()
        {
            return installNativeActionVTableHook(kJumpHandlerShouldHandleEventVTableSlotOffset,
                kJumpHandlerShouldHandleEventFunctionOffset, &hookedJumpShouldHandleEvent,
                s_originalJumpShouldHandleEvent, s_logicalJumpHookInstalled,
                "JumpHandler::ShouldHandleEvent observation");
        }

        bool installActivateEventReloadHook()
        {
            return installNativeActionVTableHook(kActivateHandlerHandleEventVTableSlotOffset,
                kActivateHandlerHandleEventFunctionOffset, &hookedActivateEventHandler, s_originalActivateEventHandler,
                s_activateEventHookInstalled, "ActivateHandler::HandleEvent reload remap");
        }

        bool installQuickContainerLeftTakeHook()
        {
            return installNativeActionVTableHook(kQuickContainerHandleEventVTableSlotOffset,
                kQuickContainerHandleEventFunctionOffset, &hookedQuickContainerEventHandler,
                s_originalQuickContainerEventHandler, s_quickContainerEventHookInstalled,
                "quick container HandleEvent left X take");
        }

        bool installFavoritesEventSuppressionHook()
        {
            return installNativeActionVTableHook(kFavoritesManagerHandleEventVTableSlotOffset,
                kFavoritesManagerHandleEventFunctionOffset, &hookedFavoritesEventHandler,
                s_originalFavoritesEventHandler, s_favoritesEventHookInstalled,
                "FavoritesManager::HandleEvent suppression");
        }

        bool installFavoritesWandPadSuppressionHook()
        {
            return installNativeActionVTableHook(kFavoritesManagerWandPadVTableSlotOffset,
                kFavoritesManagerWandPadFunctionOffset, &hookedFavoritesWandPadHandler,
                s_originalFavoritesWandPadHandler, s_favoritesWandPadHookInstalled,
                "FavoritesManager wand-pad suppression");
        }

        bool installMeleeThrowEventSuppressionHook()
        {
            return installNativeActionVTableHook(kMeleeThrowHandlerHandleEventVTableSlotOffset,
                kMeleeThrowHandlerHandleEventFunctionOffset, &hookedMeleeThrowEventHandler,
                s_originalMeleeThrowEventHandler, s_meleeThrowEventHookInstalled,
                "MeleeThrowHandler::HandleEvent suppression");
        }

        bool installPipboyLightHoldQueryHook()
        {
            // Installation runs on the frame thread before input dispatch.
            // A signature mismatch is permanent for this process, not a
            // transient dependency to retry and log every frame.
            static bool attempted = false;
            if (attempted) {
                return s_originalPipboyLightHoldQuery.load(std::memory_order_acquire) != nullptr;
            }
            attempted = true;

            // TEST AL,AL and the conditional branch after the call, from the verified
            // unpacked VR image. Also verify the read-only query body before
            // allowing ROCK to reinterpret its result.
            constexpr std::array<std::uint8_t, 8> expectedAfterCall{
                0x84,
                0xC0,
                0x0F,
                0x85,
                0x98,
                0x00,
                0x00,
                0x00,
            };
            constexpr std::array<std::uint8_t, 17> expectedQuery{
                0x48,
                0x8B,
                0x81,
                0x18,
                0x03,
                0x00,
                0x00,
                0x48,
                0x85,
                0xC0,
                0x74,
                0x05,
                0x0F,
                0xB6,
                0x40,
                0x28,
                0xC3,
            };
            const auto callSite = REL::Offset(kPipboyLightHoldQueryCallSiteOffset).address();
            const auto query = REL::Offset(kPipboyLightHoldQueryFunctionOffset).address();
            // The call reaches the query or another plugin's detour (write_call
            // returns whichever, and the hook calls through it); the query entry
            // may carry another plugin's jump.
            const auto resolvedCall = RPS::Runtime::HookChain::resolveCall(callSite, query);
            if (resolvedCall.foreign()) {
                ROCK_LOG_INFO(Input, "Pip-Boy flashlight query call already hooked by {}; ROCK calls through it",
                    resolvedCall.owner);
            }
            std::array<std::uint8_t, expectedAfterCall.size()> actualAfterCall{};
            if (!resolvedCall || !RPS::Runtime::HookChain::resolveEntry(query, expectedQuery) ||
                !native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(callSite + 5), actualAfterCall.data(),
                    actualAfterCall.size()) ||
                actualAfterCall != expectedAfterCall) {
                ROCK_LOG_ERROR(Input,
                    "Pip-Boy flashlight-veto hook validation failed: callsite=0x{:X} query=0x{:X}; Y native dispatch "
                    "disabled",
                    callSite, query);
                return false;
            }

            auto& trampoline = F4SE::GetTrampoline();
            const auto original = trampoline.write_call<5>(callSite, &hookedPipboyLightHoldQuery);
            s_originalPipboyLightHoldQuery.store(reinterpret_cast<PipboyLightHoldQuery_t>(original),
                std::memory_order_release);
            if (!original) {
                ROCK_LOG_ERROR(Input, "Pip-Boy flashlight-veto hook returned a null original target");
                return false;
            }
            ROCK_LOG_INFO(Input, "Installed explicit-Y Pip-Boy flashlight-veto hook at 0x{:X}; original=0x{:X}",
                callSite, original);
            return true;
        }

        /*
         * The kind load and gate in PipboyHandler's release path must match
         * before ROCK writes the kind; the RIP-relative load must name the
         * device manager singleton. A mismatch leaves lighthouse Y taps to the
         * native gate (refused) and changes nothing on Oculus or WMR.
         */
        void verifyPipboyControllerKindSite()
        {
            // Runs on the frame thread with the hook installation; a mismatch is permanent.
            static bool attempted = false;
            if (std::exchange(attempted, true)) {
                return;
            }
            constexpr std::array<std::uint8_t, 21> expectedLoad{
                0x48, 0x8B, 0x05, 0x0B, 0xBA, 0x61, 0x04, // mov rax,[device manager]
                0x8B, 0x4F, 0x0C, // mov ecx,[rdi+0xC]
                0x4C, 0x89, 0x74, 0x24, 0x50, // mov [rsp+0x50],r14
                0x8B, 0xA8, 0x60, 0x02, 0x00, 0x00, // mov ebp,[rax+0x260]
            };
            constexpr std::array<std::uint8_t, 12> expectedGate{
                0x8D, 0x45, 0xFF, // lea eax,[rbp-1]
                0x83, 0xF8, 0x01, // cmp eax,1
                0x0F, 0x87, 0xAC, 0x00, 0x00, 0x00, // ja no-open
            };
            const auto load = REL::Offset(kPipboyHandlerControllerKindLoadOffset).address();
            const auto gate = REL::Offset(kPipboyHandlerControllerKindGateOffset).address();
            std::array<std::uint8_t, expectedLoad.size()> actualLoad{};
            std::array<std::uint8_t, expectedGate.size()> actualGate{};
            std::int32_t displacement = 0;
            std::memcpy(&displacement, expectedLoad.data() + 3, sizeof(displacement));
            const auto loadTarget = load + 7 + static_cast<std::intptr_t>(displacement);
            if (!native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(load), actualLoad.data(),
                    actualLoad.size()) ||
                actualLoad != expectedLoad ||
                !native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(gate), actualGate.data(),
                    actualGate.size()) ||
                actualGate != expectedGate || loadTarget != REL::Offset(kVrDeviceManagerSingletonOffset).address()) {
                ROCK_LOG_ERROR(Input,
                    "Pip-Boy controller-kind site validation failed: load=0x{:X} gate=0x{:X}; Y taps on lighthouse "
                    "controllers stay refused",
                    load, gate);
                return;
            }
            s_pipboyControllerKindSiteVerified = true;
            ROCK_LOG_INFO(Input,
                "Verified Pip-Boy controller-kind gate at 0x{:X}; Y taps open the Pip-Boy on every controller kind",
                gate);
        }

        bool installPipboyPauseArbitrationHooks()
        {
            verifyPipboyControllerKindSite();
            const bool lightVetoHookReady = installPipboyLightHoldQueryHook();
            const bool openHookReady = installNativeActionVTableHook(kPipboyHandlerHandleEventVTableSlotOffset,
                kPipboyHandlerHandleEventFunctionOffset, &hookedPipboyEventHandler, s_originalPipboyEventHandler,
                s_pipboyEventHookInstalled, "PipboyHandler::HandleButtonEvent suppression");
            const bool lightHookReady = installNativeActionVTableHook(kPipboyLightHandlerHandleEventVTableSlotOffset,
                kPipboyLightHandlerHandleEventFunctionOffset, &hookedPipboyLightEventHandler,
                s_originalPipboyLightEventHandler, s_pipboyLightEventHookInstalled,
                "PipboyLightHandler::HandleEvent provider input lease");
            const bool menuOpenHookReady = installNativeActionVTableHook(kMenuOpenHandlerHandleEventVTableSlotOffset,
                kMenuOpenHandlerHandleEventFunctionOffset, &hookedMenuOpenEventHandler, s_originalMenuOpenEventHandler,
                s_menuOpenEventHookInstalled, "MenuOpenHandler::HandleButtonEvent Pip-Boy/Pause arbitration");
            return lightVetoHookReady && openHookReady && lightHookReady && menuOpenHookReady;
        }

        bool installNativeVatsVansInputSuppressionHook()
        {
            if (s_nativeVatsVansDecisionHookInstalled.load(std::memory_order_acquire)) {
                return true;
            }
            if (s_nativeVatsVansDecisionHookInstallFailed.load(std::memory_order_acquire)) {
                return false;
            }

            REL::Relocation<std::uintptr_t> callSite{ REL::Offset(kNativeVatsVansDecisionCallSiteOffset) };
            const auto callSiteAddress = callSite.address();
            const auto* callBytes = reinterpret_cast<const std::uint8_t*>(callSiteAddress);
            if (!callBytes || callBytes[0] != 0xE8) {
                ROCK_LOG_ERROR(Input,
                    "Native VATS/V.A.N.S. suppression hook validation failed at 0x{:X}: expected CALL rel32",
                    callSiteAddress);
                s_nativeVatsVansDecisionHookInstallFailed.store(true, std::memory_order_release);
                return false;
            }

            // The decision function, or another plugin's detour the hook calls through.
            const auto relativeTarget = *reinterpret_cast<const std::int32_t*>(callBytes + 1);
            const auto decodedTarget = callSiteAddress + 5u + relativeTarget;
            const auto expectedTarget = REL::Offset(kNativeVatsVansDecisionFunctionOffset).address();
            const auto resolvedDecision = RPS::Runtime::HookChain::resolveCall(callSiteAddress, expectedTarget);
            if (resolvedDecision.foreign()) {
                ROCK_LOG_INFO(Input, "Native VATS/V.A.N.S. decision call already hooked by {}; ROCK calls through it",
                    resolvedDecision.owner);
            }
            if (!resolvedDecision) {
                ROCK_LOG_ERROR(Input,
                    "Native VATS/V.A.N.S. suppression hook validation failed at 0x{:X}: target 0x{:X}, expected 0x{:X}",
                    callSiteAddress, decodedTarget, expectedTarget);
                s_nativeVatsVansDecisionHookInstallFailed.store(true, std::memory_order_release);
                return false;
            }

            auto& trampoline = F4SE::GetTrampoline();
            const auto original = trampoline.write_call<5>(callSiteAddress, &hookedNativeVatsVansDecision);
            s_originalNativeVatsVansDecision.store(reinterpret_cast<NativeVatsVansDecision_t>(original),
                std::memory_order_release);
            const bool installed = original != 0;
            s_nativeVatsVansDecisionHookInstalled.store(installed, std::memory_order_release);
            if (!installed) {
                ROCK_LOG_ERROR(Input, "Native VATS/V.A.N.S. suppression hook install returned a null original target");
                s_nativeVatsVansDecisionHookInstallFailed.store(true, std::memory_order_release);
                return false;
            }

            ROCK_LOG_INFO(Input, "Installed native VATS/V.A.N.S. suppression hook at 0x{:X}; original=0x{:X}",
                callSiteAddress, original);
            return true;
        }

        bool installWandPickFilter(std::size_t index, std::uintptr_t slot, std::uintptr_t function, WandPickUpdate hook)
        {
            if (!s_wandPickHookInstalled[index].load(std::memory_order_acquire)) {
                constexpr std::array<std::uint8_t, 21> expected{ 0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x74, 0x24,
                    0x10, 0x48, 0x89, 0x7C, 0x24, 0x18, 0x41, 0x56, 0x48, 0x83, 0xEC, 0x60 };
                std::array<std::uint8_t, expected.size()> actual{};
                if (!native_memory::guardedCopyFromMemory(
                        reinterpret_cast<const void*>(REL::Offset(function).address()), actual.data(), actual.size()) ||
                    actual != expected) {
                    ROCK_LOG_SAMPLE_WARN(Input, 1000, "Wand pick filter verification failed hand={} function=0x{:X}",
                        index, function);
                    return false;
                }
            }
            return installNativeActionVTableHook(slot, function, hook, s_originalWandPickUpdate[index],
                s_wandPickHookInstalled[index],
                index == 0 ? "secondary wand held weapon filter" : "primary wand held weapon filter");
        }

        void detectRobCoPalm()
        {
            // installInputRemapHooks runs every frame; only its first call, at
            // kGameLoaded, looks for the module.
            if (s_robcoPalmDetected.load(std::memory_order_acquire)) {
                return;
            }
            s_robcoPalmDetected.store(true, std::memory_order_release);
            const bool loaded = GetModuleHandleW(palm::api::kModuleName) != nullptr;
            s_robcoPalmLoaded.store(loaded, std::memory_order_release);
            if (loaded) {
                ROCK_LOG_INFO(Input,
                    "RobCo PALM is loaded: the native Favorites menu stays blocked and the right stick click opens PALM");
            } else {
                ROCK_LOG_INFO(Input, "RobCo PALM is not loaded: the right stick click opens the native Favorites menu");
            }
        }

        bool updateNativeActionSuppressionHooks()
        {
            bool ready = installNativeVatsVansInputSuppressionHook();
            ready = installLogicalJumpObservationHook() && ready;
            ready = installReadyWeaponEventSuppressionHook() && ready;
            ready = installActivateEventReloadHook() && ready;
            ready = installQuickContainerLeftTakeHook() && ready;
            ready = installFavoritesEventSuppressionHook() && ready;
            ready = installFavoritesWandPadSuppressionHook() && ready;
            ready = installMeleeThrowEventSuppressionHook() && ready;
            ready = installPipboyPauseArbitrationHooks() && ready;
            ready = installWandPickFilter(0, 0x2D81EC0, 0x9D54D0, &hookedWandPickUpdate<0>) && ready;
            ready = installWandPickFilter(1, 0x2D81F18, 0x9D56F0, &hookedWandPickUpdate<1>) && ready;
            return ready;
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

    std::uint32_t uiInputSuppressionFlags(bool isLeft) noexcept
    {
        if (uiCapturedButtons(isLeft) == 0)
            return 0;
        using Flag = ::rock::api::input::HandInputSuppressionFlag;
        return static_cast<std::uint32_t>(Flag::SuppressConfigModeChord) |
            static_cast<std::uint32_t>(Flag::SuppressOpenVrGameInput) |
            static_cast<std::uint32_t>(Flag::SuppressNativeVats) | static_cast<std::uint32_t>(Flag::SuppressNativeVans);
    }

    bool installInputRemapHooks()
    {
        const rpsui::api::input::Api* ui{};
        if (rpsui::api::acquire(rock::rps_ui::query(), ui) == rpsui::api::Result::Ok &&
            s_uiInputApi.exchange(ui, std::memory_order_acq_rel) != ui) {
            ROCK_LOG_INFO(Input, "Independent UI input cooperation connected; UI owns tracking and capture");
        }
        ensureMenuInputGateRegistered();
        detectRobCoPalm();

        const bool nativeActionSuppressionReady = updateNativeActionSuppressionHooks();

        if (s_hooksInstalled.load(std::memory_order_acquire)) {
            return nativeActionSuppressionReady;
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
        return installed && nativeActionSuppressionReady;
    }

    bool isInputRemapHookInstalled() { return s_hooksInstalled.load(std::memory_order_acquire); }

    void configurePipboyInput()
    {
        // Initialization and explicit config reload only. FRIK owns this
        // session override until process exit and reapplies it on its reloads.
        // Never edit FRIK.ini or publish native trigger input for wrist mode.
        auto* frikApi = frik_visual_authority::api();
        const float holdSeconds =
            pipboy_pause_gesture_policy::sanitizedHoldSeconds(bindingHoldSeconds(function_binding_policy::Function::Pause));
        if (s_frikPipboyBindingReady && s_frikPipboyHoldSeconds == holdSeconds) {
            return;
        }
        s_frikPipboyBindingReady = false;
        auto* projected = f4vr::getIniSetting("bAlwaysUseProjectedPipboy:VR");
        auto* hmd = f4vr::getIniSetting("bAttachPipboyToHMD:VR");
        if (!projected || !hmd || projected->GetType() != RE::Setting::SETTING_TYPE::kBinary ||
            hmd->GetType() != RE::Setting::SETTING_TYPE::kBinary || !frikApi || !frikApi->setConfigValueOverride) {
            ROCK_LOG_ERROR(Input, "Cannot configure Pip-Boy Y opening: native settings or FRIK config API unavailable");
            return;
        }
        s_projectedPipboySetting = projected;
        s_hmdPipboySetting = hmd;
        try {
            // FRIK's Tap is fixed at 0.3s; Release accepts an explicit maximum
            // duration. Match ROCK's threshold so Y-hold cannot also open it.
            const auto binding = std::format("left release menu {:.9g}", holdSeconds);
            if (!frikApi->setConfigValueOverride("ROCK", "Fallout4VRBody", "sPipboyOpenButton", binding.c_str())) {
                ROCK_LOG_ERROR(Input, "FRIK rejected the Pip-Boy Y opening binding");
                return;
            }
            s_frikPipboyHoldSeconds = holdSeconds;
            s_frikPipboyBindingReady = true;
            ROCK_LOG_INFO(Input,
                "Pip-Boy Y opening configured: FRIK wrist binding='{}'; projected/HMD/power-armor use native handler",
                binding);
        } catch (const std::exception& error) {
            ROCK_LOG_ERROR(Input, "Cannot configure FRIK Pip-Boy Y opening: {}", error.what());
        }
    }

    void configureButtonLayout(bool resetGestures)
    {
        static std::atomic<bool> s_logged{ false };
        const bool firstPublication = !s_logged.exchange(true, std::memory_order_acq_rel);
        for (std::size_t index = 0; index < s_buttonLayouts.size(); ++index) {
            const bool isLeft = index == 0;
            const auto& layout = g_rockConfig.rockButtonLayouts[index];
            const auto packed = button_layout_policy::pack(layout);
            if (s_buttonLayouts[index].exchange(packed, std::memory_order_acq_rel) == packed && !firstPublication) {
                continue;
            }
            using button_layout_policy::Slot;
            using button_layout_policy::sourceName;
            ROCK_LOG_INFO(Input, "{} button layout: trigger={} grab={} {}={} {}={} stickClick={}{}",
                isLeft ? "Left" : "Right", sourceName(layout.source(Slot::Trigger), isLeft),
                sourceName(layout.source(Slot::Grab), isLeft), isLeft ? "x" : "a",
                sourceName(layout.source(Slot::LowerFace), isLeft), isLeft ? "y" : "b",
                sourceName(layout.source(Slot::UpperFace), isLeft), sourceName(layout.source(Slot::StickClick), isLeft),
                layout.identity() ? " (default)" : "");
        }

        s_immersiveScopesEnabled.store(g_rockConfig.rockEnableImmersiveScopes, std::memory_order_release);

        namespace fb = function_binding_policy;
        {
            std::scoped_lock lock(s_functionBindingMutex);
            s_configuredBindingSeconds = g_rockConfig.rockBindingSeconds;
            s_publishedBindingSeconds = g_rockConfig.rockBindingSeconds;
            s_bindingSecondsPublished = true;
            // Reconfiguring drops the gestures in progress, so a reload of any other option keeps them.
            if (firstPublication || resetGestures || s_configuredBindings != g_rockConfig.rockFunctionBindings) {
                s_configuredBindings = g_rockConfig.rockFunctionBindings;
                s_functionBindings.configure(g_rockConfig.rockFunctionBindings);
                s_functionSamples = {};
                s_functionPadLatches = {};
                for (auto& hand : s_functionTags) {
                    for (auto& tag : hand) {
                        tag.store(kNoFunctionTag, std::memory_order_release);
                    }
                }
                for (auto& tracker : s_controllers) {
                    for (auto& tag : tracker.pressedFunctionTags) {
                        tag.store(kNoFunctionTag, std::memory_order_release);
                    }
                }
                for (auto& presented : s_functionsPresented) {
                    presented.store(0, std::memory_order_release);
                }
                s_stopPrimaryActivateUntilRelease.store(false, std::memory_order_release);
                s_functionBindingsIdentity.store(s_functionBindings.identity(), std::memory_order_release);
            }
        }
        // Each binding is logged when it leaves its default or changes, its time included.
        static std::mutex s_loggedBindingMutex;
        static std::array<std::string, fb::kFunctionCount> s_loggedBindingText;
        std::scoped_lock logLock(s_loggedBindingMutex);
        bool moved = false;
        for (std::size_t index = 0; index < fb::kFunctionCount; ++index) {
            const auto function = static_cast<fb::Function>(index);
            const auto text = function_binding_text::formatBindingTable(function,
                { g_rockConfig.rockFunctionBindings[index], g_rockConfig.rockBindingSeconds[index] });
            const auto defaultText =
                function_binding_text::formatBindingTable(function, function_binding_text::defaultBinding(function));
            const bool changed = std::exchange(s_loggedBindingText[index], text) != text;
            if (text == defaultText) {
                continue;
            }
            moved = true;
            if (firstPublication || changed) {
                ROCK_LOG_INFO(Input, "Binding {}: {} (default {})", fb::functionKey(function), text, defaultText);
            }
        }
        if (!moved && firstPublication) {
            ROCK_LOG_INFO(Input, "Bindings: every function on its default control");
        }
    }

    function_binding_policy::Function functionTag(bool isLeft, button_layout_policy::Slot slot) noexcept
    {
        const auto index = static_cast<std::size_t>(slot);
        if (s_functionBindingsIdentity.load(std::memory_order_acquire) || index >= button_layout_policy::kSlotCount) {
            return function_binding_policy::Function::Count;
        }
        const auto value = s_functionTags[isLeft ? 0 : 1][index].load(std::memory_order_acquire);
        return value < function_binding_policy::kFunctionCount ? static_cast<function_binding_policy::Function>(value)
                                                                : function_binding_policy::Function::Count;
    }

    /**
     * A pointer menu of another mod (Mods Config's) is open and takes the primary wand's trigger: the left-hand
     * firing remap stops, so the menu reads the right trigger, and the game sees both triggers as they are.
     */
    void setPointerMenuInUse(bool inUse) { s_pointerMenuInUse.store(inUse, std::memory_order_release); }

    void setGameplayInputAllowed(bool allowed)
    {
        refreshBlockingInputContextFromControlMap();
        s_immersiveScopesEnabled.store(g_rockConfig.rockEnableImmersiveScopes, std::memory_order_release);
        if (!s_bindingSecondsPublished || s_publishedBindingSeconds != g_rockConfig.rockBindingSeconds) {
            std::scoped_lock lock(s_functionBindingMutex);
            s_configuredBindingSeconds = g_rockConfig.rockBindingSeconds;
            s_publishedBindingSeconds = g_rockConfig.rockBindingSeconds;
            s_bindingSecondsPublished = true;
        }
        const bool wasAllowed = s_gameplayInputAllowed.exchange(allowed, std::memory_order_acq_rel);
        if (!allowed) {
            native_grenade_throw_runtime::cancel();
            if (s_logicalJumpHeld.load(std::memory_order_acquire)) {
                s_logicalJumpReleaseToRearm.store(true, std::memory_order_release);
            }
            // Cancel an in-progress tap/hold once on entry; while blocked the
            // scope policy itself holds a pressed button until release.
            if (wasAllowed)
                blockManualScopeInputUntilRelease();
            s_stopPrimaryActivateUntilRelease.store(false, std::memory_order_release);
            s_pendingGrenadeQuickDrawHoldRequest.store(false, std::memory_order_release);
            s_pendingWorkshopEntryRequest.store(false, std::memory_order_release);
            s_grenadeQuickDrawReleaseToRearm.store(true, std::memory_order_release);
        }
    }

    void setWeaponDrawn(bool weaponDrawn)
    {
        // Block once when the weapon is put away; while undrawn the scope
        // policy itself holds a pressed button until release.
        const bool wasDrawn = s_weaponDrawn.exchange(weaponDrawn, std::memory_order_acq_rel);
        if (!weaponDrawn && wasDrawn) {
            blockManualScopeInputUntilRelease();
        }
    }

    void setRealMeleeWeaponEquipped(bool equipped)
    {
        // Selects the native input bypass for real melee weapons.
        s_realMeleeWeaponEquipped.store(equipped, std::memory_order_release);
    }

    void setHandHeldWeapon(const bool isLeft, const bool heldWeapon)
    {
        (isLeft ? s_pendingWeaponRouting.leftLoose : s_pendingWeaponRouting.rightLoose) = heldWeapon;
    }

    void setHandInteractionEngaged(bool isLeft, bool engaged)
    {
        s_handInteractionEngaged[isLeft ? 0u : 1u].store(engaged, std::memory_order_release);
    }

    void setHeldObjectFormId(bool isLeft, std::uint32_t formId, bool looseWeapon)
    {
        s_heldObjectFormId[isLeft ? 0u : 1u].store(formId, std::memory_order_release);
        s_heldLooseWeaponFormId[isLeft ? 0u : 1u].store(looseWeapon ? formId : 0, std::memory_order_release);
    }

    void setEquippedWeaponFiringGripInputActive(bool active)
    {
        s_equippedWeaponFiringGripInputActive.store(active, std::memory_order_release);
    }

    void setEquippedWeaponPrimaryDetached(bool detached) { s_pendingWeaponRouting.detached = detached; }

    void setEquippedWeaponLeftHandFiringActive(bool active)
    {
        const bool previous = s_pendingWeaponRouting.leftFiring;
        s_pendingWeaponRouting.leftFiring = active;
        if (previous != active) {
            blockManualScopeInputUntilRelease();
            ROCK_LOG_INFO(Input, "Left-hand fire trigger remap {}", active ? "ENGAGED" : "released");
        }
    }

    void setSlotOneTrigger(bool equipped, bool drawn, bool left) noexcept
    {
        s_pendingWeaponRouting.slotOneEquipped = equipped;
        s_pendingWeaponRouting.slotOneDrawn = drawn;
        s_pendingWeaponRouting.slotOneLeft = left;
    }

    weapon_trigger_routing::Snapshot publishedWeaponTriggerRouting() noexcept { return weaponRouting(); }

    void setBothHandsHoldWeapons(bool occupied) noexcept
    {
        s_bothHandsHoldWeapons.store(occupied, std::memory_order_release);
    }

    void setStickClickReserved(bool leftReserved, bool rightReserved) noexcept
    {
        s_stickClickReserved.store((leftReserved ? 1u : 0u) | (rightReserved ? 2u : 0u), std::memory_order_release);
    }

    bool isProviderOpenVrGameInputSuppressedForHand(bool isLeft)
    {
        return isProviderOpenVrGameInputSuppressed(
            isLeft ? input_remap_policy::Hand::Left : input_remap_policy::Hand::Right);
    }

    void setWeaponTransferPending(const bool pending)
    {
        s_pendingWeaponRouting.transferPending = pending;
        // Admission closes attack immediately; reopening happens only when
        // the complete physical ownership snapshot is published.
        if (pending)
            s_weaponRouting.fetch_or(16u, std::memory_order_release);
    }

    void blockWeaponTriggerUntilRelease(const bool isLeft)
    {
        s_equipTriggerReleaseMask.fetch_or(isLeft ? 2u : 1u, std::memory_order_acq_rel);
    }

    void publishWeaponTriggerRouting()
    {
        s_weaponRouting.store(s_pendingWeaponRouting.pack(), std::memory_order_release);
        for (const bool left : { false, true }) {
            if (!isRawButtonPhysicallyHeld(left, input_remap_policy::kOpenVrSteamVrTriggerButtonId)) {
                s_equipTriggerReleaseMask.fetch_and(~(left ? 2u : 1u), std::memory_order_acq_rel);
            }
        }
    }

    void setProviderOpenVrGameInputSuppressed(bool isLeft, bool suppressed)
    {
        const bool wasSuppressed =
            s_providerOpenVrGameInputSuppressed[isLeft ? 0u : 1u].exchange(suppressed, std::memory_order_acq_rel);
        if (suppressed && !wasSuppressed) {
            // This setter is driven from PhysicsInteraction's frame thread.
            // A provider UI lease must also cancel an in-progress A/X
            // tap/hold transaction so its eventual release cannot reload.
            blockManualScopeInputUntilRelease();
        }
    }

    void updateFiringHandReloadInput(const float deltaSeconds)
    {
        /*
         * Consume both physical accept buttons every frame. Native use owns
         * a primary-wand press that starts on a usable target, including loose
         * items when the activating hand is free of ROCK interactions. Otherwise
         * manual scope owns either physical firing-hand gesture end to end:
         * release before the threshold dispatches reload, while crossing it
         * holds native scope activation until release. Disabled immersive
         * scopes leave primary reload with native events and
         * dispatches left-firing reload on press. Draining edges in every
         * mode prevents a config or firing-hand change from replaying a
         * stale press.
         *
         * The accumulator's menu rearm guarantees a menu-accept press (A/X
         * confirms UI selections) cannot replay as a reload on menu exit.
         * Provider API consumers are unaffected: getRawWandButtonState
         * exposes level state only, by design. Frame-thread only.
         */
        if (!s_functionBindingsIdentity.load(std::memory_order_acquire)) {
            // Frame thread: what the bindings' readers cannot evaluate on their own threads.
            s_useTargetAvailable.store(s_gameplayInputAllowed.load(std::memory_order_acquire) &&
                    !isInputBlockingMenuActive() &&
                    input_remap_policy::shouldPrioritizeNativeActivation(classifyActivateTarget(true),
                        isTakeEquipHandEngaged(true)),
                std::memory_order_release);
        }
        auto leftAcceptState = consumeRawButtonState(true, input_remap_policy::kOpenVrAcceptButtonId);
        auto rightAcceptState = consumeRawButtonState(false, input_remap_policy::kOpenVrAcceptButtonId);
        if (physical_reload_input::takeGestureChange())
            blockManualScopeInputUntilRelease();
        if (isAnyProviderOpenVrGameInputSuppressed()) {
            // The reads above intentionally drain both physical A/X edges.
            // SuppressOpenVrGameInput is a game-facing lease, so ROCK must not
            // turn the Configurator's raw UI press into a native reload.
            physical_reload_input::observe(true, {});
            physical_reload_input::observe(false, {});
            blockManualScopeInputUntilRelease();
            return;
        }
        const auto routing = weaponRouting();
        RawButtonState slotOneAccept{};
        if (routing.slotOneEquipped) {
            // This hand holds slot 1's firing grip. Its X/A gesture belongs to
            // slot 1 and must not become a slot-0 reload or physical gesture.
            auto& handAccept = routing.slotOneLeft ? leftAcceptState : rightAcceptState;
            slotOneAccept = handAccept;
            handAccept = {};
        } else {
            manual_scope_input_policy::reset(s_slotOneScopeInputState);
        }
        if (physical_reload_input::observe(true, leftAcceptState))
            leftAcceptState = {};
        if (physical_reload_input::observe(false, rightAcceptState))
            rightAcceptState = {};
        const bool firingHandIsLeft = routing.leftFiring;
        if (routing.detached) {
            // Support-held slot 0 has no firing hand and does not reload.
            (firingHandIsLeft ? leftAcceptState : rightAcceptState) = {};
        }
        const bool physicalGesture = physical_reload_input::gestureActive(firingHandIsLeft);
        const bool gameplayAllowed = s_gameplayInputAllowed.load(std::memory_order_acquire);
        const bool menuActive = isInputBlockingMenuActive();
        const bool weaponDrawn = s_weaponDrawn.load(std::memory_order_acquire);
        const auto consumePressedOrLiveFunctionTag = [](bool isLeft, button_layout_policy::Slot slot, bool pressed) {
            const auto index = static_cast<std::size_t>(slot);
            if (s_functionBindingsIdentity.load(std::memory_order_acquire) ||
                index >= button_layout_policy::kSlotCount) {
                return function_binding_policy::Function::Count;
            }
            if (pressed) {
                const auto latched = s_controllers[isLeft ? 0 : 1].pressedFunctionTags[index].exchange(
                    kNoFunctionTag, std::memory_order_acq_rel);
                if (latched < function_binding_policy::kFunctionCount) {
                    return static_cast<function_binding_policy::Function>(latched);
                }
            }
            return functionTag(isLeft, slot);
        };
        const bool leftLowerPressed =
            leftAcceptState.pressed || (routing.slotOneEquipped && routing.slotOneLeft && slotOneAccept.pressed);
        const bool rightLowerPressed =
            rightAcceptState.pressed || (routing.slotOneEquipped && !routing.slotOneLeft && slotOneAccept.pressed);
        const auto leftLowerTag =
            consumePressedOrLiveFunctionTag(true, button_layout_policy::Slot::LowerFace, leftLowerPressed);
        const auto rightLowerTag =
            consumePressedOrLiveFunctionTag(false, button_layout_policy::Slot::LowerFace, rightLowerPressed);
        const bool primaryRightAcceptPressed = (!firingHandIsLeft && rightAcceptState.pressed) ||
            (routing.slotOneEquipped && !routing.slotOneLeft && slotOneAccept.pressed);
        const bool primaryUseTarget = gameplayAllowed && !menuActive && weaponDrawn && primaryRightAcceptPressed &&
            input_remap_policy::shouldPrioritizeNativeActivation(classifyActivateTarget(true),
                isTakeEquipHandEngaged(true));
        const bool nativeActivationTarget =
            (!physicalGesture || physical_reload_input::nativeActivationPriority(firingHandIsLeft)) &&
            primaryUseTarget && !firingHandIsLeft && rightAcceptState.pressed &&
            s_manualScopeInputState.state == manual_scope_input_policy::State::Idle;
        const bool slotOneNativeActivationTarget = primaryUseTarget && routing.slotOneEquipped &&
            !routing.slotOneLeft && slotOneAccept.pressed &&
            s_slotOneScopeInputState.state == manual_scope_input_policy::State::Idle;

        const auto toManualButtonState = [](const RawButtonState& state) {
            return manual_scope_input_policy::ButtonState{
                .available = state.available,
                .held = state.held,
                .pressed = state.pressed,
                .released = state.released,
            };
        };
        const auto previousState = s_manualScopeInputState.state;
        auto decision = manual_scope_input_policy::update(s_manualScopeInputState,
            manual_scope_input_policy::Input{
                .gameplayInputAllowed = gameplayAllowed,
                .menuInputActive = menuActive,
                .weaponDrawn = weaponDrawn,
                .firingHandIsLeft = firingHandIsLeft,
                .nativeActivationTarget = nativeActivationTarget,
                .immersiveScopesEnabled = g_rockConfig.rockEnableImmersiveScopes || physicalGesture,
                .leftButton = toManualButtonState(leftAcceptState),
                .rightButton = toManualButtonState(rightAcceptState),
                .leftTag = leftLowerTag,
                .rightTag = rightLowerTag,
                .deltaSeconds = deltaSeconds,
                .holdSeconds = bindingHoldSeconds(function_binding_policy::Function::Scope),
            });
        manual_scope_input_policy::Decision slotOne{};
        if (routing.slotOneEquipped && !g_rockConfig.rockEnableImmersiveScopes) {
            // Vanilla scopes: slot 1 keeps its reload on press, yielding right A
            // to native activation targets and respecting explicit function tags.
            const auto slotOneTag = routing.slotOneLeft ? leftLowerTag : rightLowerTag;
            const bool allowSlotOneReload = slotOneTag == function_binding_policy::Function::Count
                ? !slotOneNativeActivationTarget
                : slotOneTag == function_binding_policy::Function::Reload;
            if (slotOneAccept.available && slotOneAccept.pressed && gameplayAllowed && weaponDrawn && !menuActive &&
                allowSlotOneReload)
                (void)native_secondary_actions::requestReload();
        } else if (routing.slotOneEquipped) {
            const auto slotOneButton = toManualButtonState(slotOneAccept);
            const auto slotOnePrevious = s_slotOneScopeInputState.state;
            slotOne = manual_scope_input_policy::update(s_slotOneScopeInputState,
                manual_scope_input_policy::Input{
                    .gameplayInputAllowed = gameplayAllowed,
                    .menuInputActive = menuActive,
                    .weaponDrawn = weaponDrawn,
                    .firingHandIsLeft = routing.slotOneLeft,
                    .nativeActivationTarget = slotOneNativeActivationTarget,
                    .leftButton = routing.slotOneLeft ? slotOneButton : manual_scope_input_policy::ButtonState{},
                    .rightButton = routing.slotOneLeft ? manual_scope_input_policy::ButtonState{} : slotOneButton,
                    .leftTag = leftLowerTag,
                    .rightTag = rightLowerTag,
                    .deltaSeconds = deltaSeconds,
                    .holdSeconds = bindingHoldSeconds(function_binding_policy::Function::Scope),
                });
            if (slotOne.dispatchReload)
                (void)native_secondary_actions::requestReload();
            if ((slotOne.state != slotOnePrevious && std::string_view(slotOne.reason) != "gameplay-blocked") ||
                slotOne.dispatchReload) {
                ROCK_LOG_DEBUG(Input, "Manual scope input: slot=1 hand={} state={}->{} scope={} reload={} reason={}",
                    routing.slotOneLeft ? "left-X" : "right-A", static_cast<std::uint32_t>(slotOnePrevious),
                    static_cast<std::uint32_t>(slotOne.state), slotOne.scopeRequested ? "held" : "off",
                    slotOne.dispatchReload ? "dispatch" : "no", slotOne.reason);
            }
        }
        // One scope at a time: the slot already scoped keeps it, and a hold
        // the other hand reaches meanwhile waits for its own release.
        const auto owner = s_manualScopeSlot.load(std::memory_order_acquire);
        const bool slotZeroKeeps = owner == 0 && decision.scopeRequested;
        const bool slotOneKeeps = owner == 1 && slotOne.scopeRequested;
        if ((slotZeroKeeps || (!slotOneKeeps && decision.scopeRequested)) && slotOne.scopeRequested) {
            manual_scope_input_policy::blockUntilRelease(s_slotOneScopeInputState);
            slotOne.scopeRequested = false;
            ROCK_LOG_DEBUG(Input, "Manual scope input: slot=1 hold refused; slot 0 holds the scope");
        } else if (slotOneKeeps && decision.scopeRequested) {
            manual_scope_input_policy::blockUntilRelease(s_manualScopeInputState);
            decision.scopeRequested = false;
            ROCK_LOG_DEBUG(Input, "Manual scope input: slot=0 hold refused; slot 1 holds the scope");
        }
        s_manualScopeSlot.store(decision.scopeRequested ? 0
                : slotOne.scopeRequested                ? 1
                                                        : -1,
            std::memory_order_release);

        if (decision.state != previousState || decision.dispatchReload) {
            ROCK_LOG_DEBUG(Input, "Manual scope input: hand={} state={}->{} scope={} reload={} reason={}",
                firingHandIsLeft ? "left-X" : "right-A", static_cast<std::uint32_t>(previousState),
                static_cast<std::uint32_t>(decision.state), decision.scopeRequested ? "held" : "off",
                decision.dispatchReload ? "dispatch" : "no", decision.reason);
        }

        const bool physicalRouted = physical_reload_input::routeGesture(firingHandIsLeft, decision.dispatchReload,
            decision.scopeRequested && g_rockConfig.rockEnableImmersiveScopes);
        if (decision.dispatchReload && !physicalRouted && dispatchNativeReloadAction()) {
            ROCK_LOG_SAMPLE_DEBUG(Input, g_rockConfig.rockLogSampleMilliseconds,
                "Dispatched manual-scope short release to equipped weapon reload hand={}",
                firingHandIsLeft ? "left-X" : "right-A");
        }
    }

    bool isManualScopeActivationRequested() { return manualScopeSlot() >= 0; }

    std::int32_t manualScopeSlot()
    {
        return g_rockConfig.rockEnableImmersiveScopes ? s_manualScopeSlot.load(std::memory_order_acquire) : -1;
    }

    bool isMenuInputActive() { return isInputBlockingMenuActive(); }

    bool hasNativeActivationTarget(bool primaryHand)
    {
        // Published Input V1 context keeps its existing non-pickup meaning.
        // Reload/scope arbitration uses shouldPrioritizeNativeActivation instead.
        return classifyActivateTarget(primaryHand) == ActivateTarget::NativeActivation;
    }

    std::uint32_t wandPickRefFormId(bool primaryWand)
    {
        const std::uint32_t handleValue = readWandPickRefHandle(
            primaryWand ? kActivatePrimaryWandPickRefGlobalOffset : kActivateSecondaryWandPickRefGlobalOffset);
        if (handleValue == 0) {
            return 0;
        }
        RE::ObjectRefHandle handle{};
        static_assert(sizeof(handle) == sizeof(handleValue));
        std::memcpy(&handle, &handleValue, sizeof(handle));
        const auto ref = handle.get();
        return ref ? ref->GetFormID() : 0;
    }

    bool shouldSuppressNativeTriggerAction(const RE::InputEvent* event)
    {
        return shouldSuppressNativeTriggerActionEvent(event, "attack-trigger");
    }

    bool isNativePipboyInputSuppressionActive() { return isAnyProviderOpenVrGameInputSuppressed(); }

    bool isPipboyMenuOpen() { return s_pipboyMenuOpen.load(std::memory_order_acquire); }

    LogicalJumpState readLogicalJumpState()
    {
        LogicalJumpState state{};
        if (!s_logicalJumpHookInstalled.load(std::memory_order_acquire) ||
            !s_logicalJumpValid.load(std::memory_order_acquire)) {
            return state;
        }

        state.sampleSequence = s_logicalJumpSampleSequence.load(std::memory_order_acquire);
        state.pressSequence = s_logicalJumpPressSequence.load(std::memory_order_acquire);
        const auto sampleTick = s_logicalJumpSampleTickMilliseconds.load(std::memory_order_acquire);
        const auto now = GetTickCount64();
        state.sampleAgeMilliseconds =
            static_cast<std::uint32_t>((std::min<std::uint64_t>)(now >= sampleTick ? now - sampleTick : 0, UINT32_MAX));
        const bool held = s_logicalJumpHeld.load(std::memory_order_acquire);

        if (!s_gameplayInputAllowed.load(std::memory_order_acquire) || isInputBlockingMenuActive()) {
            if (held) {
                s_logicalJumpReleaseToRearm.store(true, std::memory_order_release);
            }
            state.availabilityReason = RawButtonAvailabilityReason::BlockingMenu;
            return state;
        }

        if (s_logicalJumpReleaseToRearm.load(std::memory_order_acquire)) {
            if (!held) {
                s_logicalJumpReleaseToRearm.store(false, std::memory_order_release);
            } else {
                state.availabilityReason = RawButtonAvailabilityReason::ReleaseToRearm;
                return state;
            }
        }

        state.available = true;
        state.held = held;
        state.availabilityReason = RawButtonAvailabilityReason::Available;
        return state;
    }

    LogicalJumpState readLogicalPalmWheelState()
    {
        namespace fb = function_binding_policy;
        const auto raw = peekRawButtonState(false, button_layout_policy::kStickBit);
        LogicalJumpState state{};
        state.available = raw.available;
        state.sampleSequence = raw.sampleSequence;
        state.sampleAgeMilliseconds = raw.sampleAgeMilliseconds;
        state.availabilityReason = raw.availabilityReason;
        if (!raw.available || !raw.held) {
            return state;
        }
        // A click that passes through as pressed (default bindings, or no moved binding
        // touches the stick) is PALM's as it always was; a presented one is PALM's only
        // while the Palm function is among those presenting it.
        state.held = functionTag(false, button_layout_policy::Slot::StickClick) == fb::Function::Count ||
            (s_functionsPresented[1].load(std::memory_order_acquire) & fb::functionBit(fb::Function::Palm)) != 0;
        return state;
    }

    bool consumePendingSavedGrabOffsetRequest(bool isLeft)
    {
        return s_pendingSavedGrabOffsetRequest[isLeft ? 0u : 1u].exchange(false, std::memory_order_acq_rel);
    }

    bool consumeWorkshopEntryRequest()
    {
        return s_pendingWorkshopEntryRequest.exchange(false, std::memory_order_acq_rel);
    }

    bool consumeGrenadeQuickDrawHoldRequest()
    {
        const bool requested = s_pendingGrenadeQuickDrawHoldRequest.exchange(false, std::memory_order_acq_rel);
        // Sample pre-remap physical input even while the wheel blanks native B.
        // Losing its claim during a held gesture must never synthesize a draw.
        const auto button = consumeRawButtonState(false, 1);
        const bool allowed = grenadeQuickDrawAllowed();
        if (native_grenade_throw_runtime::active() &&
            (!allowed || !button.available || !button.held || g_rockConfig.rockImmersiveGrenades)) {
            native_grenade_throw_runtime::cancel();
        }
        if (!allowed || !button.available) {
            s_grenadeQuickDrawReleaseToRearm.store(true, std::memory_order_release);
        } else if (!button.held) {
            s_grenadeQuickDrawReleaseToRearm.store(false, std::memory_order_release);
        }
        return requested && allowed && g_rockConfig.rockImmersiveGrenades &&
            !s_grenadeQuickDrawReleaseToRearm.load(std::memory_order_acquire);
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
