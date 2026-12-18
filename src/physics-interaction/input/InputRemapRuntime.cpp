#include "physics-interaction/input/InputRemapRuntimeInternal.h"

#include <RPS_UI_Framework/Input.h>

#include "api/ProviderRuntime.h"
#include "physics-interaction/input/FunctionBindingText.h"
#include "physics-interaction/input/NativeGrenadeThrowRuntime.h"
#include "physics-interaction/input/PhysicalReloadInput.h"
#include "physics-interaction/visual/FrikVisualAuthorityBridge.h"
#include "physics-interaction/visual/RpsUiQuery.h"
#include "physics-interaction/weapon/secondary/NativeSecondaryActions.h"

#include "RE/Bethesda/ControlMap.h"
#include "RE/Bethesda/UI.h"
#include "rock_support/Fo4VrRuntime.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <format>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace rock::input_remap_runtime
{
    namespace detail
    {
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
        std::atomic<bool> s_useTargetAvailable{ false };     // Frame thread -> readers.
        std::atomic<bool> s_immersiveScopesEnabled{ false }; // Frame thread -> readers.
        std::array<std::array<std::atomic<std::uint8_t>, button_layout_policy::kSlotCount>, 2> s_functionTags{};
        std::array<std::atomic<std::uint32_t>, 2> s_functionsPresented{};
        std::array<float, function_binding_policy::kFunctionCount> s_configuredBindingSeconds{}; // Guarded.

        std::atomic<bool> s_stopPrimaryActivateUntilRelease{ false };
        std::atomic<bool> s_gameplayInputAllowed{ false };
        std::atomic<bool> s_pointerMenuInUse{ false };
        std::atomic<bool> s_bothHandsHoldWeapons{ false }; // Frame thread -> input dispatch.
        std::atomic<std::uint32_t> s_stickClickReserved{ 0 };
        std::atomic<bool> s_weaponDrawn{ false };
        std::atomic<bool> s_realMeleeWeaponEquipped{ false };
        std::atomic<std::uint32_t> s_weaponRouting{ 0 };
        std::atomic<std::uint32_t> s_equipTriggerReleaseMask{ 0 };

        std::array<std::atomic<bool>, 2> s_handInteractionEngaged{};
        std::array<std::atomic<std::uint32_t>, 2> s_heldObjectFormId{};
        std::array<std::atomic<std::uint32_t>, 2> s_heldLooseWeaponFormId{};
        std::atomic<bool> s_equippedWeaponFiringGripInputActive{ false };

        // MenuControls dispatches ButtonEvents serially on the frame/input
        // thread; these gesture states are never read from worker callbacks.
        manual_scope_input_policy::RuntimeState s_manualScopeInputState{};
        // The second weapon's hand runs the same hold/tap gesture: hold scopes
        // it, a tap reloads it. One scope at a time (s_manualScopeSlot).
        manual_scope_input_policy::RuntimeState s_slotOneScopeInputState{};
        std::atomic<std::int32_t> s_manualScopeSlot{ -1 };

        std::atomic<bool> s_pendingGrenadeQuickDrawHoldRequest{ false };
        std::atomic<bool> s_grenadeQuickDrawReleaseToRearm{ true };
        std::atomic<bool> s_pendingWorkshopEntryRequest{ false };

        std::atomic<bool> s_logicalJumpHeld{ false };
        std::atomic<bool> s_logicalJumpReleaseToRearm{ false };

        std::atomic<bool> s_hooksInstalled{ false };
        std::atomic<bool> s_pipboyMenuOpen{ false };
    }

    using namespace detail;

    namespace
    {
        function_binding_policy::Bindings s_configuredBindings{};                               // Guarded: the composer's.
        std::array<float, function_binding_policy::kFunctionCount> s_publishedBindingSeconds{}; // Frame thread only.
        bool s_bindingSecondsPublished = false;                                                 // Frame thread only.
        weapon_trigger_routing::Snapshot s_pendingWeaponRouting{};                              // Interaction thread only.

        // Looked up once from the live INI setting collection during Pip-Boy setup.
        RE::Setting* s_projectedPipboySetting = nullptr;
        RE::Setting* s_hmdPipboySetting = nullptr;
        bool s_frikPipboyBindingReady = false;
        float s_frikPipboyHoldSeconds = 0.0f;

        std::atomic<bool> s_menuInputGateRegistered{ false };
        std::atomic<bool> s_menuInputActive{ false };
        std::atomic<bool> s_missingUILogged{ false };
        std::array<std::atomic<bool>, 2> s_providerOpenVrGameInputSuppressed{};
        // Published once at game-loaded hook installation; the DLL/API table
        // lives for the process. Polling threads read only this atomic pointer.
        std::atomic<const rpsui::api::input::Api*> s_uiInputApi{ nullptr };

        void blockManualScopeInputUntilRelease()
        {
            manual_scope_input_policy::blockUntilRelease(s_manualScopeInputState);
            manual_scope_input_policy::blockUntilRelease(s_slotOneScopeInputState);
            s_manualScopeSlot.store(-1, std::memory_order_release);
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
    }

    namespace detail
    {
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

        [[nodiscard]] PipboyRoute currentPipboyRoute()
        {
            return pipboy_pause_gesture_policy::selectPipboyRoute(s_projectedPipboySetting && s_hmdPipboySetting,
                s_projectedPipboySetting && s_projectedPipboySetting->GetBinary(),
                s_hmdPipboySetting && s_hmdPipboySetting->GetBinary(), f4vr::isInPowerArmor(),
                s_frikPipboyBindingReady);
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
        if (rpsui::api::acquire(rock::rps_ui::query(), ui) == rpsui::api::Result::Ok && ui && ui->capturedButtons &&
            ui->rawInputReadActive && s_uiInputApi.exchange(ui, std::memory_order_acq_rel) != ui) {
            ROCK_LOG_INFO(Input, "Independent UI input cooperation connected; UI owns tracking and capture");
        }
        ensureMenuInputGateRegistered();
        detectRobCoPalm();

        const bool nativeActionSuppressionReady = updateNativeActionSuppressionHooks();
        const bool openVrReady = installOpenVrHooks();
        return openVrReady && nativeActionSuppressionReady;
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

    bool isNativePipboyInputSuppressionActive() { return isAnyProviderOpenVrGameInputSuppressed(); }

    bool isPipboyMenuOpen() { return s_pipboyMenuOpen.load(std::memory_order_acquire); }
}
