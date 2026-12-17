// ROCK plugin entry point and frame scheduler.
//
// F4SE loads ROCK through F4SEPlugin_Query and F4SEPlugin_Load (end of this
// file). Load installs the native safety and presentation hooks. GameLoaded
// binds FRIK's API v2, loads the configuration and registers ROCK's FRIK frame
// callbacks. From then on ROCK runs inside FRIK's frame, one handler per phase:
//
//   FrameBegin           housekeeping, config reload, PhysicsInteraction creation
//   NativeGraphOutput    authored weapon grip capture
//   AfterArmSolve        ROCK's tick: provider callbacks around PhysicsInteraction::update
//   AfterWeaponPosition  weapon presentation after FRIK's weapon pass
//   AfterWorldFinal      rendered-pose capture and publication
//   FrameEnd             a tick without physics when the skeleton phases did not run
//
// One PhysicsInteraction exists per FRIK skeleton. It is created after FRIK's
// kSkeletonReady and destroyed on kSkeletonDestroying or a new game session.
// Those messages can arrive off the frame thread; their teardown then waits
// for the next FrameBegin so the game thread never loses it mid-frame.

#include <array>
#include <atomic>
#include <mutex>
#include <vector>
#include <cstdint>
#include <string>

#include <windows.h>

#include "RockConfig.h"
#include "api/FRIKApiV2.h"
#include "api/LooseWeaponStateService.h"
#include "api/ProviderRuntime.h"
#include "devbench/RockDevBench.h"
#include "physics-interaction/animation/AuthoredWeaponGripCapture.h"
#include "physics-interaction/core/PhysicsHooks.h"
#include "physics-interaction/core/PhysicsInteraction.h"
#include "physics-interaction/core/interaction/PhysicsInteractionObservers.h"
#include "physics-interaction/core/RockRuntimeState.h"
#include "physics-interaction/debug/DebugBodyOverlay.h"
#include "physics-interaction/grab/SavedGrabOffsetStore.h"
#include "physics-interaction/hand/NativeWandVisualSuppression.h"
#include "physics-interaction/input/InputRemapRuntime.h"
#include "mods-config/ModsConfigClient.h"
#include "setup-wizard/SetupWizard.h"
#include "physics-interaction/native/NativeMemory.h"
#include "physics-interaction/native/havok/HavokOffsets.h"
#include "physics-interaction/native/havok/HavokRuntime.h"
#include "physics-interaction/native/havok/NativeImpactAudio.h"
#include "physics-interaction/native/player/NativeActivatePrompts.h"
#include "physics-interaction/native/player/NativeQuickLootPanel.h"
#include "physics-interaction/native/player/NativeWorkshop.h"
#include "physics-interaction/native/player/NativeHolotapePlayback.h"
#include "physics-interaction/input/NativeWristPipboyLook.h"
#include "physics-interaction/native/safety/NativeCharacterProxySafety.h"
#include "physics-interaction/native/safety/NativeCollisionFilterSafety.h"
#include "physics-interaction/native/safety/NativeRagdollSafety.h"
#include "physics-interaction/native/safety/NativeShapeCastSafety.h"
#include "physics-interaction/grab/HeldScenePresentation.h"
#include "physics-interaction/performance/PerformanceProfiler.h"
#include "physics-interaction/timing/RockGameTiming.h"
#include "physics-interaction/visual/AmmoCounters.h"
#include "physics-interaction/visual/FrikHandWorldAuthority.h"
#include "physics-interaction/visual/FrikVisualAuthorityBridge.h"
#include "physics-interaction/visual/GripZoneIndicators.h"
#include "physics-interaction/weapon/authored/HoldingGripRecords.h"
#include "physics-interaction/weapon/equip/WeaponHandSave.h"
#include "physics-interaction/weapon/equip/WeaponTransitionAnimationAcceleration.h"
#include "physics-interaction/weapon/native/BipodFrozenRetirement.h"
#include "physics-interaction/weapon/native/HeldWeaponInstantTransition.h"
#include "physics-interaction/weapon/native/NativeHandEquipment.h"
#include "physics-interaction/weapon/native/NativeOneHandRestore.h"
#include "physics-interaction/weapon/native/NativePipboyHandMarkers.h"
#include "physics-interaction/weapon/native/NativeWeaponEquipAudio.h"
#include "physics-interaction/weapon/native/NativeWeaponFadeSuppression.h"
#include "physics-interaction/weapon/native/TriggerEquipReadinessTrace.h"
#include "physics-interaction/weapon/scope/NativeScopeData.h"
#include "physics-interaction/weapon/scope/ScopeRigParentRepair.h"
#include "physics-interaction/weapon/secondary/NativeSecondaryPresentation.h"
#include "rock_support/Fo4VrRuntime.h"
#include "rock_support/GameIniOverrides.h"
#include "rock_support/TestbenchTelemetry.h"

#include "RE/Bethesda/PlayerCharacter.h"
#include "RE/Bethesda/TESForms.h"
#include "RE/Bethesda/TESObjectREFRs.h"

#include <RPS/Runtime/HookChain.h>

namespace
{
    using namespace rock;

    // -----------------------------------------------------------------------
    // Plugin state (game thread unless noted)
    // -----------------------------------------------------------------------

    const F4SE::MessagingInterface* s_messaging = nullptr;

    PhysicsInteraction* s_physicsInteraction = nullptr;
    // Main-thread, same-session grip values survive PhysicsInteraction's
    // skeleton lifetime. No scene node, body or reference handle crosses it.
    EquippedWeaponTransitionCoordinator::PendingGrip s_equippedWeaponContinuity{};
    bool s_physicsPublished = false;

    bool s_frikAvailable = false;
    /*
     * ROCK handled kSkeletonReady for FRIK's current skeleton. FRIK broadcasts
     * it after that skeleton's first world final, so on that first frame
     * AfterArmSolve is skipped and FrameEnd ticks without physics.
     */
    bool s_frikSkeletonAnnounced = false;

    bool s_pluginLoaded = false;
    std::atomic<std::uint32_t> s_providerGeneration{ 1 };
    std::atomic<std::uint32_t> s_skeletonGeneration{ 1 };
    // Set by FRIK's kSkeletonReady; consumed by the next frame whose skeleton,
    // world and menu state allow creating PhysicsInteraction.
    bool s_physicsCreationRequested = false;

    // -----------------------------------------------------------------------
    // PhysicsInteraction lifecycle
    // -----------------------------------------------------------------------

    struct PlayerPhysicsWorlds
    {
        RE::bhkWorld* bhk = nullptr;
        RE::hknpWorld* hknp = nullptr;
    };

    PlayerPhysicsWorlds samplePlayerPhysicsWorlds()
    {
        auto* player = RE::PlayerCharacter::GetSingleton();
        if (!player) {
            return {};
        }

        auto* cell = player->GetParentCell();
        if (!cell) {
            return {};
        }

        auto* bhk = cell->GetbhkWorld();
        if (!bhk) {
            return {};
        }

        return {
            .bhk = bhk,
            .hknp = havok_runtime::getHknpWorldFromBhk(bhk),
        };
    }

    // Advances a provider or skeleton generation, skipping 0 (0 means "none").
    std::uint32_t bumpGeneration(std::atomic<std::uint32_t>& generation)
    {
        const auto next = generation.fetch_add(1, std::memory_order_acq_rel) + 1;
        return next == 0 ? generation.fetch_add(1, std::memory_order_acq_rel) + 1 : next;
    }

    // Enables the physics hooks and hands the instance to the provider API once
    // its (possibly lazy) initialization has succeeded. Runs every frame until then.
    void publishPhysicsInteractionIfReady()
    {
        if (!s_physicsInteraction || !s_physicsInteraction->isInitialized() || s_physicsPublished) {
            return;
        }

        setProcessConstraintsPhysicsInteraction(s_physicsInteraction);
        PhysicsInteraction::s_hooksEnabled.store(true, std::memory_order_release);
        rock::provider::setPhysicsInteractionInstance(s_physicsInteraction);
        s_physicsPublished = true;
        logger::info("ROCK: PhysicsInteraction initialized and published.");
    }

    void createPhysicsInteraction()
    {
        logger::info("ROCK: Creating PhysicsInteraction (skeleton became ready)...");

        s_physicsInteraction = new PhysicsInteraction(s_skeletonGeneration.load(std::memory_order_acquire),
            s_providerGeneration.load(std::memory_order_acquire));
        s_physicsInteraction->init();
        s_physicsInteraction->restoreEquippedWeaponContinuity(s_equippedWeaponContinuity);
        s_equippedWeaponContinuity = {};

        publishPhysicsInteractionIfReady();
        if (!s_physicsPublished) {
            logger::warn("ROCK: PhysicsInteraction init deferred; hooks/API remain disabled until lazy init succeeds.");
        }
    }

    void destroyPhysicsInteraction(api::core::LifecycleReason reason);
    void reconcileNativeScopeGeometryOwnership();

    void ensurePhysicsInteractionForReadySkeleton(const runtime_state::RuntimeFrameSnapshot& runtime)
    {
        // Creation is event-driven by FRIK's kSkeletonReady. A creation dropped
        // for a skeleton FRIK still announces is re-requested here.
        if (!s_physicsInteraction && s_frikSkeletonAnnounced) {
            s_physicsCreationRequested = true;
        }
        if (!s_physicsCreationRequested || !runtime.visualAuthorityAvailable || !runtime.localSkeletonReady ||
            runtime.localMenuBlocking || runtime.compatibilityConfigBlocking) {
            return;
        }
        const auto worlds = samplePlayerPhysicsWorlds();
        if (!worlds.bhk || !worlds.hknp) {
            return;
        }

        if (s_physicsInteraction) {
            logger::info("ROCK: Recreating PhysicsInteraction for the new FRIK skeleton.");
            destroyPhysicsInteraction(api::core::LifecycleReason::SkeletonReady);
        }

        createPhysicsInteraction();
        s_physicsCreationRequested = false;
    }

    void destroyPhysicsInteraction(api::core::LifecycleReason reason = api::core::LifecycleReason::ProviderLost)
    {
        if (!s_physicsInteraction) {
            return;
        }

        logger::info("ROCK: Destroying PhysicsInteraction (skeleton released)...");

        s_equippedWeaponContinuity = reason == api::core::LifecycleReason::SkeletonDestroying ||
                reason == api::core::LifecycleReason::SkeletonReady
            ? s_physicsInteraction->equippedWeaponContinuity()
            : EquippedWeaponTransitionCoordinator::PendingGrip{};

        PhysicsInteraction::s_hooksEnabled.store(false, std::memory_order_release);
        setProcessConstraintsPhysicsInteraction(nullptr);
        s_physicsInteraction->noteProviderLifecycle(s_providerGeneration.load(std::memory_order_acquire), reason);
        s_physicsInteraction->shutdown(reason, false);
        rock::provider::dispatchFrameCallbacks(*s_physicsInteraction);

        rock::provider::setPhysicsInteractionInstance(nullptr);
        rock::provider::clearProviderStateForProviderLoss();
        s_physicsPublished = false;

        delete s_physicsInteraction;
        s_physicsInteraction = nullptr;

        native_secondary_presentation::reset();

        // Every hand world claim belongs to an owner inside PhysicsInteraction;
        // none may outlive it in FRIK.
        frik_hand_world_authority::clearAllClaims();

        logger::info("ROCK: PhysicsInteraction destroyed.");
    }

    // Returns every input gate ROCK drives to "no ROCK": used whenever the
    // plugin, FRIK or the skeleton is unavailable for this frame.
    void clearUnavailableRuntimeInputState()
    {
        weapon_transition_animation_acceleration::cancel("rock-runtime-unavailable");
        authored_weapon_grip_capture::setEnabled(false);
        input_remap_runtime::setGameplayInputAllowed(false);
        input_remap_runtime::setWeaponDrawn(false);
        input_remap_runtime::setRealMeleeWeaponEquipped(false);
        input_remap_runtime::setHandHeldWeapon(false, false);
        input_remap_runtime::setHandHeldWeapon(true, false);
        input_remap_runtime::setHandInteractionEngaged(false, false);
        input_remap_runtime::setHandInteractionEngaged(true, false);
        input_remap_runtime::setHeldObjectFormId(false, 0, false);
        input_remap_runtime::setHeldObjectFormId(true, 0, false);
        input_remap_runtime::setEquippedWeaponFiringGripInputActive(false);
        input_remap_runtime::setEquippedWeaponPrimaryDetached(false);
        input_remap_runtime::setEquippedWeaponLeftHandFiringActive(false);
        input_remap_runtime::setSlotOneTrigger(false, false, false);
        input_remap_runtime::setWeaponTransferPending(false);
        input_remap_runtime::setBothHandsHoldWeapons(false);
        input_remap_runtime::setStickClickReserved(false, false);
        input_remap_runtime::publishWeaponTriggerRouting();
    }

    // -----------------------------------------------------------------------
    // Teardown messages that arrive off the frame thread
    // -----------------------------------------------------------------------

    /*
     * Session and skeleton teardown arrive as F4SE messages, not always on the
     * game thread. A session load (kPostLoadGame / kNewGame) is delivered on
     * the thread that finished the load while the game thread keeps running
     * frames, and FRIK's session handler broadcasts kSkeletonDestroying from
     * that same thread (found in FRIK's Tracy captures, FRIK engineering
     * backlog). Both tear down PhysicsInteraction, which the game thread uses
     * mid-frame. So they run only on ROCK's frame thread, the one FRIK's
     * FrameBegin runs on: at once when the message arrives there, otherwise at
     * the next FrameBegin. A message handled on the frame thread first runs
     * whatever is pending, so the teardowns keep the order they arrived in.
     */
    enum class PendingLifecycleEvent : std::uint8_t
    {
        SessionReset,
        SkeletonDestroying,
        SkeletonReady,
    };

    // Bounded FIFO queue of off-thread lifecycle events replayed in exact arrival
    // order on the frame thread, preserving sequences like Destroying -> Ready -> Destroying.
    std::mutex s_pendingLifecycleMutex;
    std::vector<PendingLifecycleEvent> s_pendingLifecycleEvents;

    struct MessageThread
    {
        std::uint32_t caller = 0;
        std::uint32_t frame = 0;

        [[nodiscard]] bool onFrameThread() const noexcept { return frame != 0 && caller == frame; }
    };

    MessageThread messageThread() noexcept
    {
        return { static_cast<std::uint32_t>(GetCurrentThreadId()), rock::provider::frameThread() };
    }

    void deferLifecycle(PendingLifecycleEvent event)
    {
        std::scoped_lock lock(s_pendingLifecycleMutex);
        if (!s_pendingLifecycleEvents.empty() && s_pendingLifecycleEvents.back() == event) {
            return;
        }
        constexpr std::size_t kMaxPendingLifecycleEvents = 64;
        if (s_pendingLifecycleEvents.size() >= kMaxPendingLifecycleEvents) {
            s_pendingLifecycleEvents.erase(s_pendingLifecycleEvents.begin());
        }
        s_pendingLifecycleEvents.push_back(event);
    }

    void handleFrikSkeletonReady()
    {
        const auto skeletonGeneration = bumpGeneration(s_skeletonGeneration);
        devbench::emit("skeleton.ready",
            [&] { return nlohmann::json{ { "skeletonGeneration", skeletonGeneration } }; });
        if (!authored_weapon_grip_capture::installHook()) {
            logger::error("ROCK: Authored equipped-weapon grip capture hook is unavailable for this runtime build.");
        }
        authored_weapon_grip_capture::setEnabled(true);
        s_physicsCreationRequested = true;
        s_frikSkeletonAnnounced = true;
    }

    void handleFrikSkeletonDestroying()
    {
        s_frikSkeletonAnnounced = false;
        frik_hand_world_authority::resetForSkeletonRelease();
        bumpGeneration(s_skeletonGeneration);
        authored_weapon_grip_capture::resetTransientState();
        s_physicsCreationRequested = false;
        if (s_physicsInteraction) {
            s_physicsInteraction->noteSkeletonLifecycle(s_skeletonGeneration.load(std::memory_order_acquire),
                api::core::LifecycleReason::SkeletonDestroying);
        }
        destroyPhysicsInteraction(api::core::LifecycleReason::SkeletonDestroying);
        // FRIK runs no skeleton phase without a skeleton: drop the input state now.
        clearUnavailableRuntimeInputState();
    }

    void resetForNewGameSession()
    {
        setup_wizard::onSessionLoaded();
        s_equippedWeaponContinuity = {};
        const auto providerGeneration = bumpGeneration(s_providerGeneration);
        s_physicsCreationRequested = false;
        runtime_state::resetTransientState();
        authored_weapon_grip_capture::resetTransientState();
        if (s_physicsInteraction) {
            s_physicsInteraction->noteProviderLifecycle(providerGeneration, api::core::LifecycleReason::ProviderLost);
        }

        destroyPhysicsInteraction();

        if (s_frikAvailable) {
            rock::LooseMolotovVisual::prepareResources();
            g_rockConfig.reload();
            input_remap_runtime::configurePipboyInput();
            input_remap_runtime::configureButtonLayout(true);
            game_ini_overrides::update();
            logger::info("ROCK: Config reloaded for new session.");
        }
    }

    // Frame thread only. Runs deferred lifecycle events in the exact order they arrived.
    void runPendingLifecycle()
    {
        std::vector<PendingLifecycleEvent> pending;
        {
            std::scoped_lock lock(s_pendingLifecycleMutex);
            if (s_pendingLifecycleEvents.empty()) {
                return;
            }
            pending.swap(s_pendingLifecycleEvents);
        }

        for (const auto event : pending) {
            switch (event) {
            case PendingLifecycleEvent::SessionReset:
                logger::info("ROCK: Running the deferred new-session reset on the frame thread.");
                resetForNewGameSession();
                break;
            case PendingLifecycleEvent::SkeletonDestroying:
                logger::info("ROCK: Running FRIK's deferred kSkeletonDestroying on the frame thread.");
                handleFrikSkeletonDestroying();
                break;
            case PendingLifecycleEvent::SkeletonReady:
                logger::info("ROCK: Running FRIK's deferred kSkeletonReady on the frame thread.");
                handleFrikSkeletonReady();
                break;
            }
        }
    }

    // -----------------------------------------------------------------------
    // Per-frame work
    // -----------------------------------------------------------------------

    /*
     * Per-frame housekeeping that runs with or without a FRIK skeleton
     * (FRIK's FrameBegin phase): config reload, INI enforcement, runtime
     * state, input gating and the physics creation gate.
     */
    void prepareRuntimeFrame()
    {
        performance_profiler::ScopedTimer runtimeTimer(performance_profiler::Scope::RuntimePreparation);

        if (!s_pluginLoaded) {
            clearUnavailableRuntimeInputState();
            return;
        }

        performance_profiler::ScopedTimer settingsTimer(performance_profiler::Scope::PrepSettings);
        const bool immersiveScopesWereEnabled = g_rockConfig.rockEnableImmersiveScopes;
        g_rockConfig.processPendingConfigReload();
        setup_wizard::update();
        mods_config_client::update();
        reconcileNativeScopeGeometryOwnership();
        if (immersiveScopesWereEnabled != g_rockConfig.rockEnableImmersiveScopes) {
            if (!g_rockConfig.rockEnableImmersiveScopes && s_physicsInteraction) {
                s_physicsInteraction->synchronizeNativeScopePresentationAfterFrikUpdate();
            }
            ROCK_LOG_INFO(Input, "Immersive scopes {}: activation={}",
                g_rockConfig.rockEnableImmersiveScopes ? "enabled" : "disabled",
                g_rockConfig.rockEnableImmersiveScopes ? "button-hold" : "vanilla-cone");
        }
        game_ini_overrides::update();
        advanceNativeRuntimeSettingFrameClock();
        enforceNativeMeleeVelocityGate();
        settingsTimer.stop();

        if (!s_frikAvailable) {
            clearUnavailableRuntimeInputState();
            return;
        }

        performance_profiler::ScopedTimer stateTimer(performance_profiler::Scope::PrepRuntimeState);
        input_remap_runtime::installInputRemapHooks();

        const bool wristPipboyOpen = frik_visual_authority::isWristPipboyOpen();
        runtime_state::updateFrame(runtime_state::RuntimeFrameInput{
            .visualAuthorityAvailable = frik_visual_authority::isAvailable(),
            .visualSkeletonReadyHint = frik_visual_authority::isSkeletonReadyHint(),
            .compatibilityConfigBlocking = wristPipboyOpen || frik_visual_authority::isConfigOpen(),
            .wristPipboyOpen = wristPipboyOpen,
            .frikWeaponAdjustmentOpen = frik_visual_authority::isWeaponRepositionModeOpen(),
        });
        stateTimer.stop();
        performance_profiler::ScopedTimer gatesTimer(performance_profiler::Scope::PrepGates);
        const auto& runtime = runtime_state::currentFrame();
        if (runtime.localSkeletonReady && !runtime.compatibilityConfigBlocking) {
            native_wand_visual_suppression::enforce();
        }
        const bool authoredGripCaptureRuntimeEnabled =
            runtime.localSkeletonReady && !runtime.compatibilityConfigBlocking;
        authored_weapon_grip_capture::setEnabled(authoredGripCaptureRuntimeEnabled);
        const bool gameplayInputAllowed =
            runtime.localSkeletonReady && !runtime.localMenuBlocking && !runtime.compatibilityConfigBlocking;
        input_remap_runtime::setWeaponDrawn(runtime.weaponDrawn);
        input_remap_runtime::setGameplayInputAllowed(gameplayInputAllowed);

        ensurePhysicsInteractionForReadySkeleton(runtime);
    }

    // ROCK's interaction update proper; only meaningful with a skeleton.
    void updatePhysicsInteractionFrame()
    {
        if (!s_pluginLoaded || !s_frikAvailable || !s_physicsInteraction) {
            return;
        }
        /*
         * Native menu/equip animation work completed earlier in this game
         * frame. Reconcile the exact equipped instance first so authored
         * grip and collision never consume a stale hidden Weapon graph.
         */
        {
            performance_profiler::ScopedTimer timer(performance_profiler::Scope::WeaponEquipTransition);
            s_physicsInteraction->updateEquippedWeaponTransition();
            // In menus, publish the held hand where FRIK still solves it this frame.
            s_physicsInteraction->holdEquippedWeaponInMenu();
        }
        /*
         * Reconstruct the Bethesda-authored primary grip before ROCK's
         * collision/probe/grip pass so every weapon-relative subsystem sees
         * the same corrected frame that will be rendered.
         */
        {
            performance_profiler::ScopedTimer timer(performance_profiler::Scope::AuthoredPrimaryGrip);
            s_physicsInteraction->updateAuthoredPrimaryFiringGrip();
        }
        {
            performance_profiler::ScopedTimer timer(performance_profiler::Scope::InteractionUpdate);
            s_physicsInteraction->update();
            native_secondary_presentation::update();
            input_remap_runtime::publishWeaponTriggerRouting();
        }
        {
            performance_profiler::ScopedTimer timer(performance_profiler::Scope::ProviderPublication);
            publishPhysicsInteractionIfReady();
        }
    }

    // Never-zero ROCK frame sequence; zero is reserved for "no frame yet".
    std::uint64_t s_schedulerSequence = 0;

    [[nodiscard]] std::uint64_t nextFrameSequence(const std::uint64_t current) noexcept
    {
        const std::uint64_t next = current + 1;
        return next == 0 ? 1 : next;
    }

    // -----------------------------------------------------------------------
    // Immersive (button-held) scopes: native scope hooks
    //
    // With immersive scopes on, the scope opens while the firing hand holds the
    // scope button instead of when the head enters the game's scope cone. ROCK
    // wraps the native scope state transition at its geometry decision call
    // site, feeds it the button level, and drives the transition itself when
    // no native callback will come (a scope on the second weapon).
    // -----------------------------------------------------------------------

    using NativeScopeStateTransitionFunc = void (*)(RE::PlayerCharacter*, bool);
    NativeScopeStateTransitionFunc s_originalNativeScopeStateTransition = nullptr;
    /*
     * The native scope geometry decision site is shared ground: a scope mod
     * can gate activation there too. ROCK claims it only while immersive
     * scopes are on, since with them off the wrapper would only pass the
     * native verdict through. The claim waits for the config, is retried
     * when the setting turns on, and is never handed back.
     */
    enum class NativeScopeGeometryHook : std::uint8_t
    {
        Unclaimed,
        Claimed,
        Unavailable,
    };
    NativeScopeGeometryHook s_nativeScopeGeometryHook = NativeScopeGeometryHook::Unclaimed;
    bool s_immersiveScopesForcedOffLogged = false;
    bool s_nativeScopeHookLeftUninstalledLogged = false;
    bool s_manualScopeDirectTransitionActive = false;
    std::uint64_t s_manualScopeConfiguredWeaponGeneration = 0;
    std::uint32_t s_manualScopeConfiguredOverlayIndex = 0;
    std::uintptr_t s_manualScopeConfiguredWorldScope = 0;
    std::uint64_t s_manualScopeConfigureFailureLoggedGeneration = 0;

    // Points the native world-scope singleton (WSScope) at the held weapon's
    // scope overlay. Verifies the configure function's entry bytes once and the
    // singleton's vtable on every call; skips the call when nothing changed.
    bool configureNativeWorldScopeForManualTarget(const std::uint64_t weaponGenerationKey,
        const std::uint32_t overlayIndex)
    {
        if (weaponGenerationKey == 0) {
            return false;
        }
        static const bool configureEntryValidated = []() {
            if (!REL::Module::IsVR() || REL::Module::get().version() != F4SE::RUNTIME_VR_1_2_72) {
                logger::critical("ROCK: Native world-scope configuration requires Fallout4VR.exe 1.2.72.");
                return false;
            }

            constexpr std::array<std::uint8_t, 10> kExpectedConfigurePrefix{ 0x48, 0x89, 0x5C, 0x24, 0x08, 0x57, 0x48,
                0x83, 0xEC, 0x20 };
            const auto configureAddress = REL::Offset(rock::offsets::kFunc_NativeWorldScopeConfigure).address();
            std::array<std::uint8_t, kExpectedConfigurePrefix.size()> actualPrefix{};
            if (!rock::native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(configureAddress),
                    actualPrefix.data(), actualPrefix.size()) ||
                actualPrefix != kExpectedConfigurePrefix) {
                logger::critical("ROCK: Native world-scope configure validation failed at 0x{:X}.", configureAddress);
                return false;
            }
            return true;
        }();
        if (!configureEntryValidated) {
            return false;
        }

        std::uintptr_t worldScope = 0;
        const auto singletonAddress = REL::Offset(rock::offsets::kData_NativeWorldScopeSingleton).address();
        if (!rock::native_memory::tryReadValue(reinterpret_cast<const std::uintptr_t*>(singletonAddress), worldScope) ||
            worldScope == 0) {
            if (s_manualScopeConfigureFailureLoggedGeneration != weaponGenerationKey) {
                ROCK_LOG_WARN(Input, "Manual scope target generation={:016X} has no native WSScope singleton",
                    weaponGenerationKey);
                s_manualScopeConfigureFailureLoggedGeneration = weaponGenerationKey;
            }
            return false;
        }

        std::uintptr_t primaryVtable = 0;
        const auto expectedPrimaryVtable = REL::Offset(rock::offsets::kData_NativeWorldScopePrimaryVtable).address();
        if (!rock::native_memory::tryReadValue(reinterpret_cast<const std::uintptr_t*>(worldScope), primaryVtable) ||
            primaryVtable != expectedPrimaryVtable) {
            if (s_manualScopeConfigureFailureLoggedGeneration != weaponGenerationKey) {
                ROCK_LOG_WARN(Input,
                    "Manual scope target generation={:016X} rejected WSScope identity vtable=0x{:X} expected=0x{:X}",
                    weaponGenerationKey, primaryVtable, expectedPrimaryVtable);
                s_manualScopeConfigureFailureLoggedGeneration = weaponGenerationKey;
            }
            return false;
        }

        // The housing depends only on the singleton and the overlay. The weapon
        // key changes mid-hold when the colliders arrive after a scope opened at
        // equip; reconfiguring the active WSScope then would rebuild its housing
        // under the renderer. Any hold end clears this cache (see
        // driveManualScopeTransitionFallback), so a new weapon still configures.
        if (s_manualScopeConfiguredWeaponGeneration != 0 && s_manualScopeConfiguredOverlayIndex == overlayIndex &&
            s_manualScopeConfiguredWorldScope == worldScope) {
            s_manualScopeConfiguredWeaponGeneration = weaponGenerationKey;
            return true;
        }

        if (!native_scope_data::configureManual(reinterpret_cast<void*>(worldScope), overlayIndex)) {
            return false;
        }
        s_manualScopeConfiguredWeaponGeneration = weaponGenerationKey;
        s_manualScopeConfiguredOverlayIndex = overlayIndex;
        s_manualScopeConfiguredWorldScope = worldScope;
        s_manualScopeConfigureFailureLoggedGeneration = 0;
        ROCK_LOG_DEBUG(Input, "Configured native WSScope for manual target generation={:016X} overlay={}",
            weaponGenerationKey, overlayIndex);
        return true;
    }

    // Replaces the native scope-cone verdict with the scope button level while
    // immersive scopes are on (and no reload or menu forces the native state).
    bool onNativeScopeGeometryDecision(RE::PlayerCharacter* player, const bool nativeGeometryDecision)
    {
        bool finalGeometryDecision = nativeGeometryDecision;
        bool buttonDecisionApplied = false;
        std::uint8_t nativeScopeFlags = 0;
        const bool nativeForceDecision = rock::native_memory::tryReadField(player,
                                             rock::offsets::kPlayerCharacter_NativeScopeFlags, nativeScopeFlags) &&
            (nativeScopeFlags & rock::offsets::kPlayerCharacter_NativeScopeForceDecisionMask) != 0;
        if (g_rockConfig.rockEnableImmersiveScopes && !nativeForceDecision && s_pluginLoaded && s_frikAvailable) {
            // The native geometry callback remains installed only as the
            // verified transition boundary. ROCK deliberately discards its
            // cone result and feeds the held firing-hand button level instead.
            // Native admission also holds for a scope on index 1 alone; a
            // held slot then opens only if it offers one itself.
            const auto slot = input_remap_runtime::manualScopeSlot();
            const bool secondaryScope = s_physicsInteraction && s_physicsInteraction->isScopeEligible(1);
            finalGeometryDecision =
                slot == 1 ? secondaryScope : slot == 0 && (!secondaryScope || s_physicsInteraction->isScopeEligible(0));
            buttonDecisionApplied = true;
        }

        if (s_originalNativeScopeStateTransition) {
            s_originalNativeScopeStateTransition(player, finalGeometryDecision);
        }
        /*
         * AL feeds only ROCK's patched post-call TEST below; the original
         * transition is void and already received finalGeometryDecision.
         * Button-only activation must skip Bethesda's cone-derived approach
         * fade both while held and while idle, otherwise the cone would still
         * darken the view despite no longer owning scope activation.
         */
        return buttonDecisionApplied ? true : finalGeometryDecision;
    }

    // Calls the native scope transition directly and, on each hold edge, logs
    // whether the aiming setter it depends on is still the native one.
    void applyManualScopeTransition(RE::PlayerCharacter* player, bool requested)
    {
        if (!s_originalNativeScopeStateTransition) {
            return;
        }
        // One observation per hold edge. The renderer can open even if the
        // aiming setter returns early or another plugin replaces its vtable
        // entry; distinguish these before changing native UI ownership.
        const bool trace = requested != s_manualScopeDirectTransitionActive;
        std::uint32_t gunBefore = 0;
        std::uintptr_t aimingVtable = 0;
        std::uintptr_t aimingTarget = 0;
        std::uint32_t readStage = 0;
        bool nativeEntryReadable = false;
        bool nativeEntryIntact = false;
        if (trace) {
            gunBefore = f4vr::getNativeGunState(player);
            // Player constructor 0x140EED807 writes ActorState +0x128;
            // scope transition 0x140EFAA8F calls its vtable slot +0x130.
            if (native_memory::tryReadField(player, 0x128, aimingVtable) && aimingVtable != 0) {
                readStage = 1;
                if (native_memory::tryReadField(reinterpret_cast<const void*>(aimingVtable), 0x130, aimingTarget)) {
                    readStage = 2;
                }
            }
            // An unchanged vtable target does not exclude an inline detour.
            constexpr std::array<std::uint8_t, 15> nativePrefix{ 0x48, 0x89, 0x6C, 0x24, 0x10, 0x48, 0x89, 0x74, 0x24,
                0x18, 0x57, 0x48, 0x83, 0xEC, 0x30 };
            std::array<std::uint8_t, nativePrefix.size()> actualPrefix{};
            nativeEntryReadable =
                native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(REL::Offset(0xF30020).address()),
                    actualPrefix.data(), actualPrefix.size());
            nativeEntryIntact = nativeEntryReadable && actualPrefix == nativePrefix;
        }
        s_originalNativeScopeStateTransition(player, requested);
        if (trace) {
            ROCK_LOG_DEBUG(Input,
                "Manual scope aiming transition requested={} gunBefore={} gunAfter={} aimingVtable=0x{:X} "
                "aimingTarget=0x{:X} nativeAimingTarget={} readStage={} nativeEntryReadable={} nativeEntryIntact={}",
                requested, gunBefore, f4vr::getNativeGunState(player), aimingVtable, aimingTarget,
                aimingTarget == REL::Offset(0xF30020).address(), readStage, nativeEntryReadable, nativeEntryIntact);
        }
    }

    // Runs after ROCK's input classification each tick. Opens or closes the
    // scope for the held slot when the native path will not: always for slot 1,
    // and for slot 0 when its scope target asks for a direct transition.
    void driveManualScopeTransitionFallback()
    {
        if (!s_originalNativeScopeStateTransition) {
            return;
        }

        auto* player = RE::PlayerCharacter::GetSingleton();
        std::uint8_t nativeScopeFlags = 0;
        const bool nativeForceDecision = player &&
            rock::native_memory::tryReadField(player, rock::offsets::kPlayerCharacter_NativeScopeFlags,
                nativeScopeFlags) &&
            (nativeScopeFlags & rock::offsets::kPlayerCharacter_NativeScopeForceDecisionMask) != 0;
        if (nativeForceDecision) {
            // Reload/menu transitions temporarily own the native scope state.
            return;
        }

        std::uint64_t targetWeaponGenerationKey = 0;
        std::uint32_t targetOverlayIndex = 0;
        bool directTransitionRequired = false;
        const auto slot = input_remap_runtime::manualScopeSlot();
        float secondaryMagnification = 0.0f;
        const bool ready = s_pluginLoaded && s_frikAvailable && s_physicsInteraction;
        // Index 1 has no native scope state of its own: ROCK always drives
        // its transition, and the native overlay/zoom readers take its ZOOM.
        const bool targetAvailable = ready &&
            (slot == 1 ? s_physicsInteraction->tryGetSecondaryScopeTarget(targetWeaponGenerationKey, targetOverlayIndex,
                             secondaryMagnification)
                       : s_physicsInteraction->tryGetManualScopePresentationTarget(targetWeaponGenerationKey,
                             targetOverlayIndex, directTransitionRequired));
        if (slot == 1)
            directTransitionRequired = true;
        const bool requested = targetAvailable && slot >= 0 && player &&
            configureNativeWorldScopeForManualTarget(targetWeaponGenerationKey, targetOverlayIndex);
        native_scope_data::setSecondaryTarget(requested && slot == 1, targetOverlayIndex, secondaryMagnification);

        if (requested && directTransitionRequired) {
            /*
             * The native scope update precedes ROCK's input classification
             * and current sight-anchor publication. Drive its same transition
             * after those are ready so a new hold can begin in this frame.
             * The native admission hooks then preserve geometry and open
             * ScopeMenu for this verified target on the normal native path.
             */
            applyManualScopeTransition(player, true);
            if (!s_manualScopeDirectTransitionActive) {
                ROCK_LOG_DEBUG(Input, "Manual scope direct transition engaged for explicit scope target");
            }
            s_manualScopeDirectTransitionActive = true;
            return;
        }

        if (s_manualScopeDirectTransitionActive && player) {
            applyManualScopeTransition(player, false);
            ROCK_LOG_DEBUG(Input, "Manual scope direct transition released");
        }
        s_manualScopeDirectTransitionActive = false;
        if (!requested) {
            // Native equip/menu work can reconfigure the same singleton even
            // when the next hold uses the same generated weapon identity.
            s_manualScopeConfiguredWeaponGeneration = 0;
            s_manualScopeConfiguredOverlayIndex = 0;
            s_manualScopeConfiguredWorldScope = 0;
        }
    }

    bool isManualScopeEligibleForNative(const void* weaponIdentity, const void* instanceIdentity) noexcept
    {
        // HasScope describes the equipped optic even before activation. If
        // this follows the button, Bethesda's ordinary aiming path can set
        // gun state 6 first; the later held transition then returns early
        // without opening ScopeMenu. The geometry decision owns the button.
        if (!g_rockConfig.rockEnableImmersiveScopes || !weaponIdentity || !s_pluginLoaded || !s_frikAvailable ||
            !s_physicsInteraction) {
            return false;
        }
        std::uint64_t generation = 0;
        std::uint32_t overlay = 0;
        bool direct = false;
        // Stable like index 0's: a scope on index 1 admits the native scope
        // path whatever index 0 carries (the button decision picks the slot).
        return (s_physicsInteraction->tryGetManualScopePresentationTarget(generation, overlay, direct, weaponIdentity,
                    instanceIdentity) &&
                   direct) ||
            s_physicsInteraction->isScopeEligible(1);
    }

    // Name of the loaded module containing an address, for the log; empty when none.
    std::string moduleNameAtAddress(const std::uintptr_t address)
    {
        HMODULE module = nullptr;
        if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                reinterpret_cast<LPCWSTR>(address), &module) ||
            !module) {
            return {};
        }
        char path[MAX_PATH]{};
        const auto length = GetModuleFileNameA(module, path, MAX_PATH);
        if (length == 0) {
            return {};
        }
        const std::string full(path, length);
        const auto slash = full.find_last_of("\\/");
        return slash == std::string::npos ? full : full.substr(slash + 1);
    }

    // Installed at Load; inert until reconcileNativeScopeGeometryOwnership enables it.
    bool installNativeScopeDataHooks()
    {
        // Off until the geometry decision site is claimed: these hooks pass
        // the native behaviour through while disabled.
        native_scope_data::setEnabled(false);
        return native_scope_data::install(&isManualScopeEligibleForNative);
    }

    // Hooks the geometry decision call and repoints the fade test after it.
    // Verifies both sites first; refuses when another mod already holds the call.
    bool claimNativeScopeGeometryDecision()
    {
        REL::Relocation<std::uintptr_t> callSite{ REL::Offset(rock::offsets::kHookSite_NativeScopeGeometryDecision) };
        const auto callSiteAddress = callSite.address();
        const auto* callBytes = reinterpret_cast<const std::uint8_t*>(callSiteAddress);
        if (!callBytes || callBytes[0] != 0xE8) {
            logger::critical(
                "ROCK: Native scope geometry hook validation failed at 0x{:X}: expected CALL rel32, found 0x{:02X}.",
                callSiteAddress, callBytes ? callBytes[0] : 0u);
            return false;
        }

        // The native transition, or another plugin's detour, which the hook calls through.
        const auto relativeTarget = *reinterpret_cast<const std::int32_t*>(callBytes + 1);
        const auto decodedTarget = callSiteAddress + 5u + relativeTarget;
        const auto expectedTarget = REL::Offset(rock::offsets::kFunc_NativeScopeStateTransition).address();
        const auto resolved = RPS::Runtime::HookChain::resolveCall(callSiteAddress, expectedTarget);
        if (resolved.foreign()) {
            logger::info("ROCK: Native scope geometry call already hooked by {}; ROCK calls through it", resolved.owner);
        }
        if (!resolved) {
            const auto holder = moduleNameAtAddress(decodedTarget);
            logger::critical(
                "ROCK: Native scope geometry hook validation failed at 0x{:X}: target 0x{:X}, expected 0x{:X}{}{}.",
                callSiteAddress, decodedTarget, expectedTarget, holder.empty() ? "" : "; the site is held by ", holder);
            return false;
        }

        REL::Relocation<std::uintptr_t> postDecisionTest{ REL::Offset(
            rock::offsets::kPatchSite_NativeScopePostDecisionTest) };
        const auto postDecisionTestAddress = postDecisionTest.address();
        const auto* postDecisionTestBytes = reinterpret_cast<const std::uint8_t*>(postDecisionTestAddress);
        constexpr std::array<std::uint8_t, 2> kExpectedNativeDecisionTest{ 0x84, 0xDB }; // TEST BL,BL
        if (!postDecisionTestBytes || postDecisionTestBytes[0] != kExpectedNativeDecisionTest[0] ||
            postDecisionTestBytes[1] != kExpectedNativeDecisionTest[1]) {
            logger::critical("ROCK: Native scope fade-decision validation failed at 0x{:X}: expected TEST BL,BL.",
                postDecisionTestAddress);
            return false;
        }

        auto& trampoline = F4SE::GetTrampoline();
        const auto original = trampoline.write_call<5>(callSiteAddress, &onNativeScopeGeometryDecision);
        s_originalNativeScopeStateTransition = reinterpret_cast<NativeScopeStateTransitionFunc>(original);
        if (!s_originalNativeScopeStateTransition) {
            logger::critical("ROCK: Native scope geometry hook original target is null.");
            return false;
        }

        /*
         * The caller uses its pre-hook BL value for the adjacent approach-fade
         * branch. Our wrapper returns true in AL while ROCK owns the decision
         * so native cone-derived approach fade cannot survive as a second path.
         * Point the existing two-byte TEST at that explicit result.
         */
        constexpr std::array<std::uint8_t, 2> kRockDecisionTest{ 0x84, 0xC0 }; // TEST AL,AL
        REL::safe_write(postDecisionTestAddress, kRockDecisionTest.data(), kRockDecisionTest.size());

        logger::info("ROCK: Native scope geometry/fade hook installed at 0x{:X}, original 0x{:X}.", callSiteAddress,
            original);
        return true;
    }

    /*
     * Runs once the config is loaded and after every reload. Claims the
     * geometry decision site the first time immersive scopes are on; when the
     * claim fails, the setting is forced off for the session so every reader
     * of it agrees with the hooks that are actually in place.
     */
    void reconcileNativeScopeGeometryOwnership()
    {
        if (g_rockConfig.rockEnableImmersiveScopes && s_nativeScopeGeometryHook == NativeScopeGeometryHook::Unclaimed) {
            s_nativeScopeGeometryHook = claimNativeScopeGeometryDecision() ? NativeScopeGeometryHook::Claimed
                                                                           : NativeScopeGeometryHook::Unavailable;
        }
        if (g_rockConfig.rockEnableImmersiveScopes && s_nativeScopeGeometryHook != NativeScopeGeometryHook::Claimed) {
            g_rockConfig.rockEnableImmersiveScopes = false;
            if (!s_immersiveScopesForcedOffLogged) {
                s_immersiveScopesForcedOffLogged = true;
                logger::warn(
                    "ROCK: Immersive scopes forced off for this session: the native scope geometry decision site is "
                    "not available.");
            }
        }
        if (!g_rockConfig.rockEnableImmersiveScopes &&
            s_nativeScopeGeometryHook == NativeScopeGeometryHook::Unclaimed &&
            !s_nativeScopeHookLeftUninstalledLogged) {
            s_nativeScopeHookLeftUninstalledLogged = true;
            logger::info(
                "ROCK: Native scope geometry hook left uninstalled: immersive scopes are off, the site stays free for "
                "other mods until the setting turns on.");
        }
        native_scope_data::setEnabled(g_rockConfig.rockEnableImmersiveScopes);
    }

    // -----------------------------------------------------------------------
    // FRIK frame phases
    // -----------------------------------------------------------------------

    // The provider tick ran or began this frame (AfterArmSolve, or FrameEnd without a skeleton).
    bool s_providerTickedThisFrame = false;
    // AfterArmSolve ran this frame: the later skeleton phases may read ROCK's frame state.
    bool s_skeletonTickedThisFrame = false;

    /*
     * One ROCK tick: the provider V1 phases around ROCK's own update. With a
     * skeleton it runs from AfterArmSolve, after ROCK's hand readers were
     * refreshed; when the skeleton phases did not run it runs from FrameEnd
     * so provider consumers keep receiving frames and leases keep expiring
     * across loading screens and skeleton rebuilds. BeforeRock, ROCK update,
     * AfterRock, Complete and this frame's provider publication share the one
     * game-frame timing snapshot taken at FrameBegin. FrameUpdate measures
     * this control tick; preparation and final presentation have separate
     * timers, and FrameEnd closes the combined reporting interval.
     */
    void runFrameTick(const bool withSkeletonPhysics)
    {
        s_providerTickedThisFrame = true;
        const auto& frameTiming = game_timing::currentFrameTiming();

        performance_profiler::ScopedTimer profilerTick(performance_profiler::Scope::FrameUpdate);

        rock::provider::refreshNativeAnimationAuthorityLeases();
        rock::provider::dispatchAnimationPhaseCallbacks(::rock::api::animation::AnimationPhase::BeforeRock,
            frameTiming);

        if (withSkeletonPhysics) {
            updatePhysicsInteractionFrame();
            // Input classification runs inside the update. Apply the button
            // scope level after it so an unflagged scope does not wait for a
            // native cone callback that Bethesda will never issue.
            driveManualScopeTransitionFallback();
        }
        native_scope_data::restoreNativeHousing();
        native_scope_data::reportDiagnostics();

        rock::provider::dispatchAnimationPhaseCallbacks(::rock::api::animation::AnimationPhase::AfterRock, frameTiming);
        rock::provider::dispatchAnimationPhaseCallbacks(::rock::api::animation::AnimationPhase::Complete, frameTiming);
        // Every claim of this frame is published; FRIK re-solves the claimed
        // hands when the phase returns, before the read-only render snapshot.
        // The weapon-node write block is settled here, before FRIK's weapon pass.
        if (withSkeletonPhysics && s_pluginLoaded && s_frikAvailable && s_physicsInteraction) {
            s_physicsInteraction->finalizeFrikWeaponOwnershipForFrame();
        }
        if (!withSkeletonPhysics) {
            return;
        }
    }

    /*
     * FrameBegin: the top of FRIK's frame, every frame, skeleton or not, after
     * the scope enter/exit broadcast. Housekeeping runs here, with the
     * telemetry captures that precede FRIK's body work.
     */
    void onFrikFrameBegin()
    {
        // Teardown a message delivered off the frame thread, before this frame uses any of it.
        runPendingLifecycle();
        // devbench's queued actions, before this frame's settings apply, so a set applies from this frame.
        devbench::onFrameBegin();
        // FrameBegin precedes FRIK's scope-rig carry (WeaponPositionAdjuster::onFrameStart).
        scope_rig_parent_repair::reattachOrphanedScopeRig();
        native_quick_loot_panel::update(
            static_cast<native_quick_loot_panel::Placement>(g_rockConfig.rockQuickLootPanelPlacement));
        native_activate_prompts::update(
            static_cast<native_activate_prompts::Placement>(g_rockConfig.rockActivatePromptPlacement));
        native_secondary_presentation::beginFrame();
        frik_hand_world_authority::noteNativeRecoilControlled(false);
        performance_profiler::refreshSettings(g_rockConfig.rockPerformanceProfilerEnabled,
            g_rockConfig.rockPerformanceProfilerLogIntervalFrames, g_rockConfig.rockPerformanceProfilerWarmupFrames);
        performance_profiler::beginFrame();
        f4vr::beginNodeLookupFrame();
        performance_profiler::ScopedTimer frameBeginTimer(performance_profiler::Scope::FrameBeginPreparation);
        if (s_physicsInteraction)
            s_physicsInteraction->discardUnfinishedFramePose();
        s_schedulerSequence = nextFrameSequence(s_schedulerSequence);
        s_providerTickedThisFrame = false;
        s_skeletonTickedThisFrame = false;
        // Initialization/shutdown in prepareRuntimeFrame can publish events
        // before AfterArmSolve dispatches BeforeRock. Stamp this measured frame.
        const auto& frameTiming = runtime_state::beginFrameTiming(input_remap_runtime::isMenuInputActive());
        rock::provider::beginGameFrame(frameTiming.sequence);
        native_scope_data::beginGameFrame();
        prepareRuntimeFrame();
    }

    /*
     * FrameEnd: the end of FRIK's frame, every frame, after AfterWorldFinal
     * when the skeleton phases ran and right after FRIK's early return when
     * they did not (no player, loading, a skeleton released mid-frame). A frame
     * that AfterArmSolve did not tick is ticked here, without physics. FRIK's
     * frame runs under one catch, so a C++ exception escaping FRIK or another
     * client's callback drops this phase for that frame; FrameBegin resets the
     * tick flags and nothing here is held open across frames, so the tick is
     * skipped once and resumes on the next frame.
     */
    /*
     * FrameEnd, while the devbench tool is armed: this frame's state for its
     * state action and change events.
     */
    void publishDevBenchState()
    {
        devbench::RockState state;
        state.frikBound = s_frikAvailable;
        state.frikApiVersion =
            s_frikAvailable && frik::api::FRIKApiV2::inst ? frik::api::FRIKApiV2::inst->getVersion() : 0;
        state.providerGeneration = s_providerGeneration.load(std::memory_order_acquire);
        state.skeletonGeneration = s_skeletonGeneration.load(std::memory_order_acquire);
        state.configRevision = g_rockConfig.configRevision();
        state.configFileRevision = g_rockConfig.configFileRevision();
        if (s_physicsInteraction)
            interaction_observers::captureDevBenchState(*s_physicsInteraction, state);
        devbench::publishState(std::move(state));
    }

    void onFrikFrameEnd()
    {
        native_secondary_presentation::endFrame(s_skeletonTickedThisFrame);
        if (s_physicsInteraction) {
            // The weapon is never left hidden, whatever cut FRIK's frame short.
            s_physicsInteraction->endFrikWeaponAdjustmentHandoff();
            s_physicsInteraction->discardUnfinishedFramePose();
        }
        if (!s_providerTickedThisFrame) {
            runFrameTick(false);
        }
        if (s_physicsInteraction)
            interaction_observers::publishTestbenchFrame(*s_physicsInteraction);
        if (devbench::isArmed())
            publishDevBenchState();
        devbench::onFrameEnd(s_physicsInteraction);
        grip_zone_indicators::EndFrame(game_timing::currentFrameTiming().sequence);
        performance_profiler::endFrame();
    }

    /*
     * ROCK's frame runs inside FRIK's frame at the AfterArmSolve phase (FRIK
     * API v2.3): both arms are solved, so every hand claim ROCK publishes
     * here is re-solved by FRIK before finger poses, weapon position and the
     * world final run, and the solved arm is readable through the API.
     */
    void onFrikAfterArmSolve()
    {
        if (!s_frikSkeletonAnnounced) {
            return;
        }
        // Claimed before anything below can throw, so FrameEnd never ticks this frame again.
        s_providerTickedThisFrame = true;
        s_skeletonTickedThisFrame = true;
        performance_profiler::ScopedTimer preludeTimer(performance_profiler::Scope::FramePrelude);
        frik_hand_world_authority::beginRockFrame(s_schedulerSequence);

        // Close hand authority on every exit, including a caught exception.
        struct RockFrameEnd
        {
            ~RockFrameEnd() { frik_hand_world_authority::endRockFrame(); }
        };

        const RockFrameEnd rockFrameEnd{};
        if (s_pluginLoaded && s_frikAvailable && s_physicsInteraction) {
            s_physicsInteraction->resolveFrameHands();
        }
        preludeTimer.stop();
        runFrameTick(true);
        // Last, so nothing of ROCK's frame reads the weapon hidden.
        if (s_pluginLoaded && s_frikAvailable && s_physicsInteraction)
            s_physicsInteraction->beginFrikWeaponAdjustmentHandoff();
    }

    /*
     * AfterWeaponPosition: FRIK's weapon offsets, two-handed grip and scope
     * camera are applied (FRIK skips the weapon node while ROCK blocks it).
     * ROCK reports its two-handed grip after FRIK's own grip invalidation,
     * re-applies presentation scale after FRIK's pass, and its immersive scope
     * overlay captures FRIK's camera calibration and publishes the rigid
     * weapon-local scope frame from the final weapon.
     */
    void onFrikAfterWeaponPosition()
    {
        performance_profiler::ScopedTimer timer(performance_profiler::Scope::WeaponPresentation);
        if (s_physicsInteraction)
            s_physicsInteraction->endFrikWeaponAdjustmentHandoff();
        if (s_skeletonTickedThisFrame && s_pluginLoaded && s_frikAvailable && s_physicsInteraction) {
            s_physicsInteraction->syncFrikOffHandGripReport();
            s_physicsInteraction->normalizeWeaponPresentationScaleAfterFrikWeaponPass();
            s_physicsInteraction->synchronizeEquipVisualBridgeAfterFrikWeaponPass();
            native_secondary_presentation::afterWeaponPosition();
            s_physicsInteraction->synchronizeNativeScopePresentationAfterFrikUpdate();
        }
        if (s_pluginLoaded && s_frikAvailable && s_physicsInteraction)
            s_physicsInteraction->holdEquippedWeaponInMenu();
    }

    // AfterWorldFinal: every bone world transform is final. Latch what was rendered.
    void onFrikAfterWorldFinal()
    {
        native_secondary_presentation::afterWorldFinal();
        if (s_pluginLoaded && s_frikAvailable && s_physicsInteraction)
            s_physicsInteraction->holdEquippedWeaponInMenu();
        performance_profiler::ScopedTimer timer(performance_profiler::Scope::FinalPresentation);
        if (s_skeletonTickedThisFrame && s_pluginLoaded && s_frikAvailable && s_physicsInteraction) {
            using performance_profiler::Scope;
            // The second model is placed only now, after index 0's scope sync.
            s_physicsInteraction->synchronizeSecondaryScopePresentation();
            s_physicsInteraction->captureRenderedHands();
            {
                performance_profiler::ScopedTimer stage(Scope::PresentedHandPoseCapture);
                s_physicsInteraction->captureProviderPresentedHandPoses();
                interaction_observers::publishTestbenchSkeleton(*s_physicsInteraction);
            }
            {
                performance_profiler::ScopedTimer stage(Scope::FinalPoseCommit);
                s_physicsInteraction->finalizeFramePose();
            }
            rock::provider::dispatchAnimationPhaseCallbacks(::rock::api::animation::AnimationPhase::Presented,
                game_timing::currentFrameTiming());
            if (!s_physicsInteraction)
                return;
            performance_profiler::ScopedTimer publishStage(Scope::PresentationPublish);
            s_physicsInteraction->finalizeEquipVisualBridgePresentation();
            s_physicsInteraction->refreshEquippedWeaponWorldBounds();
            interaction_observers::sampleTransitionSeam(*s_physicsInteraction);
            interaction_observers::sampleWeaponVisibility(*s_physicsInteraction);
            s_physicsInteraction->publishGripZoneIndicatorRenderFrame(runtime_state::currentFrame().frameIndex);
            s_physicsInteraction->publishAmmoCounters();
            s_physicsInteraction->publishDebugRenderFrame();
        } else {
            ammo_counters::hide();
        }
    }

    // Power armor state for f4vr helpers: FRIK's debounced value once its
    // skeleton reports it, the biped otherwise.
    bool frikPowerArmorState() noexcept
    {
        return frik_visual_authority::isSkeletonReadyHint() && frik_visual_authority::canReportPowerArmor()
            ? frik_visual_authority::isInPowerArmor()
            : f4vr::isInPowerArmorFromBiped();
    }

    void reportFramePhaseFault(const std::uint32_t phase) noexcept
    {
        static std::uint32_t s_reported = 0;
        if (s_reported++ < 16) {
            try {
                logger::error("ROCK: exception escaped FRIK frame phase {}; the rest of ROCK's frame was abandoned.",
                    phase);
            } catch (...) {}
        }
    }

    /*
     * FRIK's registry does not guard its callbacks and the callback is
     * noexcept, so a C++ exception escaping a phase handler would terminate
     * the process inside FRIK's frame. Catch those, unwinding ROCK's scoped
     * timers and locks, log, and continue with the next frame. Hardware
     * faults are left alone so a ROCK crash stays reportable.
     */
    void invokeFramePhaseGuarded(void (*handler)(), const std::uint32_t phase) noexcept
    {
        try {
            handler();
        } catch (...) {
            reportFramePhaseFault(phase);
        }
    }

    void FRIK_CALL onFrikFramePhase(const std::uint32_t phase, void*) noexcept
    {
        using FramePhase = frik::api::FRIKApiV2::FramePhase;
        switch (static_cast<FramePhase>(phase)) {
        case FramePhase::FrameBegin:
            invokeFramePhaseGuarded(&onFrikFrameBegin, phase);
            break;
        case FramePhase::NativeGraphOutput:
            invokeFramePhaseGuarded(&authored_weapon_grip_capture::onNativeGraphOutput, phase);
            break;
        case FramePhase::AfterArmSolve:
            invokeFramePhaseGuarded(&onFrikAfterArmSolve, phase);
            break;
        case FramePhase::AfterWeaponPosition:
            invokeFramePhaseGuarded(&onFrikAfterWeaponPosition, phase);
            break;
        case FramePhase::AfterWorldFinal:
            invokeFramePhaseGuarded(&onFrikAfterWorldFinal, phase);
            break;
        case FramePhase::FrameEnd:
            invokeFramePhaseGuarded(&onFrikFrameEnd, phase);
            break;
        default:
            break;
        }
    }

    /*
     * Registered once after FRIK loaded; registrations survive skeleton
     * rebuilds. ROCK fans NativeGraphOutput out to its own provider
     * consumers (PAPER), so it is the only registrant for that phase.
     */
    bool registerFrikFrameCallbacks()
    {
        using FramePhase = frik::api::FRIKApiV2::FramePhase;
        constexpr int kPriority = 100;
        for (const FramePhase phase :
            { FramePhase::FrameBegin, FramePhase::NativeGraphOutput, FramePhase::AfterArmSolve,
                FramePhase::AfterWeaponPosition, FramePhase::AfterWorldFinal, FramePhase::FrameEnd }) {
            if (!frik_visual_authority::registerFrameCallback("ROCK", phase, &onFrikFramePhase, nullptr, kPriority)) {
                logger::critical("ROCK: FRIK frame callback registration failed for phase {}.",
                    static_cast<unsigned>(phase));
                (void)frik_visual_authority::unregisterFrameCallback("ROCK");
                return false;
            }
        }
        logger::info(
            "ROCK: FRIK frame callbacks registered (FrameBegin, NativeGraphOutput, AfterArmSolve, AfterWeaponPosition, "
            "AfterWorldFinal, FrameEnd).");
        return true;
    }

    // -----------------------------------------------------------------------
    // F4SE and FRIK messages
    // -----------------------------------------------------------------------

    // FRIK lifecycle broadcasts: skeleton ready/destroying and scope edges.
    void onFRIKMessage(F4SE::MessagingInterface::Message* msg)
    {
        if (!msg || !s_frikAvailable) {
            return;
        }

        using LE = frik::api::FRIKApiV2::LifecycleEvent;

        switch (static_cast<LE>(msg->type)) {
        case LE::kSkeletonReady: {
            const auto thread = messageThread();
            if (msg->data && msg->dataLen == sizeof(frik::api::FRIKApiV2::SkeletonLifecycleData)) {
                const auto* lifecycle = static_cast<const frik::api::FRIKApiV2::SkeletonLifecycleData*>(msg->data);
                logger::info("ROCK: FRIK skeleton generation {} powerArmor={}.", lifecycle->generation,
                    lifecycle->inPowerArmor ? "yes" : "no");
            }
            if (thread.onFrameThread()) {
                logger::info("ROCK: Received kSkeletonReady from FRIK (thread {}).", thread.caller);
                // A teardown deferred from another thread happened before this skeleton existed.
                runPendingLifecycle();
                handleFrikSkeletonReady();
            } else {
                logger::info(
                    "ROCK: Received kSkeletonReady from FRIK on thread {}, not the frame thread {}; setup deferred "
                    "to the next FrameBegin.",
                    thread.caller, thread.frame);
                deferLifecycle(PendingLifecycleEvent::SkeletonReady);
            }
            break;
        }

        case LE::kSkeletonDestroying: {
            devbench::emit("skeleton.destroying");
            const auto thread = messageThread();
            if (thread.onFrameThread()) {
                logger::info("ROCK: Received kSkeletonDestroying from FRIK (thread {}).", thread.caller);
                runPendingLifecycle();
                handleFrikSkeletonDestroying();
            } else {
                logger::info(
                    "ROCK: Received kSkeletonDestroying from FRIK on thread {}, not the frame thread {}; teardown "
                    "deferred to the next FrameBegin.",
                    thread.caller, thread.frame);
                deferLifecycle(PendingLifecycleEvent::SkeletonDestroying);
            }
            break;
        }

        case LE::kScopeEnter:
        case LE::kScopeExit:
            // Broadcast at the start of FRIK's frame, before any phase. The
            // native first-person arm update rebuilds its tree on the scope
            // edge; hold the controller-hand relation for those frames.
            frik_hand_world_authority::noteScopeEdge();
            break;

        default:
            break;
        }
    }

    void onExternalWeaponVisualChanged(F4SE::MessagingInterface::Message* msg)
    {
        // VRVanillaFixes v1 event: 0x56564601, no payload, game thread.
        // ROCK owns only collider invalidation; material detection/culling live
        // entirely in the optional sender. Existing culled-node filtering applies.
        if (msg && msg->type == 0x56564601 && msg->dataLen == 0 && s_physicsInteraction) {
            s_physicsInteraction->requestWeaponCollisionRefresh();
        }
    }

    // F4SE messages. GameLoaded performs ROCK's real initialization (FRIK API,
    // config, hooks that need game data); PostLoadGame/NewGame reset the session.
    void onF4SEMessage(F4SE::MessagingInterface::Message* msg)
    {
        if (!msg) {
            return;
        }

        if (msg->type == F4SE::MessagingInterface::kGameLoaded) {
            s_messaging->RegisterListener(onExternalWeaponVisualChanged, "VRVanillaFixes");
            // Before FRIK's API, so health still answers when ROCK disables itself below.
            devbench::registerTool();
            // The game's material forms exist from here on.
            rock::native_impact_audio::resolveMaterials();
            logger::info("ROCK: GameLoaded -- initializing FRIKApi and loading config...");
            const auto providerGeneration = bumpGeneration(s_providerGeneration);
            if (s_physicsInteraction) {
                s_physicsInteraction->noteProviderLifecycle(providerGeneration, api::core::LifecycleReason::GameLoaded);
            }

            /*
             * FRIK API v2 is append-only since v2.2: initialize() checks the
             * loaded version and table size against ROCK's required version,
             * so success proves every entry of that version exists; newer
             * capabilities are gated on frik_visual_authority::supportsApiVersion.
             * The error codes are the header's own contract.
             */
            const int frikErr = frik::api::FRIKApiV2::initialize(frik_visual_authority::kRequiredApiVersion);
            if (frikErr != 0) {
                switch (frikErr) {
                case 1:
                    logger::critical(
                        "ROCK: FRIK API v2 initialization FAILED (error 1). FRIK.dll is not loaded. ROCK is now "
                        "DISABLED.");
                    break;
                case 2:
                    logger::critical(
                        "ROCK: FRIK API v2 initialization FAILED (error 2). "
                        "FRIKAPI_V2_GetApi export was not found; the loaded FRIK.dll predates API v2. Deploy a "
                        "FRIK.dll built from hFRIK main. ROCK is now DISABLED.");
                    break;
                case 3:
                    logger::critical(
                        "ROCK: FRIK API v2 initialization FAILED (error 3). FRIKAPI_V2_GetApi returned null. ROCK is "
                        "now DISABLED.");
                    break;
                case 4:
                    logger::critical(
                        "ROCK: FRIK API v2 initialization FAILED (error 4). "
                        "Loaded FRIK API v2 is older than required v{}. Deploy the matching rebuilt FRIK.dll. ROCK is "
                        "now DISABLED.",
                        frik_visual_authority::kRequiredApiVersion);
                    break;
                case 5:
                    logger::critical(
                        "ROCK: FRIK API v2 initialization FAILED (error 5). "
                        "Loaded FRIK API v2 table is smaller than API v{} requires. Deploy the matching rebuilt "
                        "FRIK.dll. ROCK is now DISABLED.",
                        frik_visual_authority::kRequiredApiVersion);
                    break;
                default:
                    logger::critical("ROCK: FRIK API v2 initialization FAILED (error {}). ROCK is now DISABLED.",
                        frikErr);
                    break;
                }
                s_frikAvailable = false;
                return;
            }

            logger::info("ROCK: FRIK v{} API v2 (v{}) initialized successfully.",
                frik::api::FRIKApiV2::inst->getModVersion(), frik::api::FRIKApiV2::inst->getVersion());
            frik_hand_world_authority::loadScopeDampingConfig();
            if (frik::api::FRIKApiV2::inst->getConfigValue) {
                // FRIK smooths the first-person hands the weapon and ROCK's hand
                // seats follow; the session log must say so when seats are read.
                const auto* frikApi = frik::api::FRIKApiV2::inst;
                std::array<char, 16> dampen{};
                std::array<char, 16> translation{};
                std::array<char, 16> rotation{};
                (void)frikApi->getConfigValue("Fallout4VRBody", "DampenHands", dampen.data(),
                    static_cast<int>(dampen.size()), "?");
                (void)frikApi->getConfigValue("Fallout4VRBody", "DampenHandsTranslation", translation.data(),
                    static_cast<int>(translation.size()), "?");
                (void)frikApi->getConfigValue("Fallout4VRBody", "DampenHandsRotation", rotation.data(),
                    static_cast<int>(rotation.size()), "?");
                logger::info("ROCK: FRIK hand dampening DampenHands={} translation={} rotation={}.", dampen.data(),
                    translation.data(), rotation.data());
            }

            g_rockConfig.load();
            holding_grips::load("Data/F4SE/Plugins/ROCK/HoldingGrips");
            input_remap_runtime::configurePipboyInput();
            input_remap_runtime::configureButtonLayout();
            native_workshop::install();
            g_rockConfig.subscribeForConfigChanged("ROCKPipboyInput", [](const std::string&) {
                input_remap_runtime::configurePipboyInput();
                input_remap_runtime::configureButtonLayout();
            });
            if (!game_ini_overrides::install()) {
                logger::critical("ROCK: Required VR INI enforcement is unavailable; initialization stopped.");
                return;
            }
            rock::saved_grab_offset::preload();
            rock::LooseMolotovVisual::prepareResources();
            rock::installHavokTimingFixHook();
            if (!rock::held_scene_presentation::install()) {
                logger::warn(
                    "ROCK: Held-body scene presentation hook is unavailable; native presentation remains unchanged.");
            }
            runtime_state::initialize();
            reconcileNativeScopeGeometryOwnership();
            logger::info("ROCK: Config loaded.");
            rock::input_remap_runtime::installInputRemapHooks();
            rock::debug::Install();

            s_frikAvailable = true;

            s_messaging->RegisterListener(onFRIKMessage, frik::api::FRIKApiV2::FRIK_F4SE_MOD_NAME);
            logger::info("ROCK: Registered FRIK lifecycle event listener on '{}'.",
                frik::api::FRIKApiV2::FRIK_F4SE_MOD_NAME);

            if (!registerFrikFrameCallbacks()) {
                logger::critical("ROCK: FRIK frame callbacks are unavailable. ROCK is now DISABLED.");
                s_frikAvailable = false;
                return;
            }
            // FRIK debounces the game's transient power-armor state and flips
            // it together with the skeleton generation (API v2.2).
            f4vr::setPowerArmorStateProvider(&frikPowerArmorState);
            mods_config_client::connect();

            logger::info("ROCK: Initialization complete. Waiting for skeleton...");
        }

        if (msg->type == F4SE::MessagingInterface::kPostLoadGame || msg->type == F4SE::MessagingInterface::kNewGame) {
            setup_wizard::noteSessionStart(msg->type == F4SE::MessagingInterface::kNewGame);
            devbench::emit("sessionLoaded", [&] {
                return nlohmann::json{ { "newGame", msg->type == F4SE::MessagingInterface::kNewGame } };
            });
            const auto thread = messageThread();
            // Without FRIK no frame runs ROCK, so there is no frame thread to wait for.
            if (!s_frikAvailable || thread.onFrameThread()) {
                logger::info("ROCK: New game session (thread {}) -- resetting PhysicsInteraction...", thread.caller);
                runPendingLifecycle();
                resetForNewGameSession();
            } else {
                logger::info(
                    "ROCK: New game session on thread {}, not the frame thread {}; reset deferred to the next "
                    "FrameBegin.",
                    thread.caller, thread.frame);
                deferLifecycle(PendingLifecycleEvent::SessionReset);
            }
        }
    }
}

namespace rock
{
    const F4SE::MessagingInterface* getROCKMessaging() { return s_messaging; }
}

// ---------------------------------------------------------------------------
// F4SE entry points
// ---------------------------------------------------------------------------

// Accepts only Fallout4VR.exe 1.2.72 outside the editor.
extern "C" DLLEXPORT bool F4SEAPI F4SEPlugin_Query(const F4SE::QueryInterface* a_f4se, F4SE::PluginInfo* a_info)
{
    logger::init("ROCK");

    logger::info("=== ROCK v{} === F4SE Plugin Query ===", Version::NAME);
    logger::info("ROCK: Realistic Overengineered Character Kinetics");

    a_info->infoVersion = F4SE::PluginInfo::kVersion;
    a_info->name = "ROCK";

    {
        std::string tmp(Version::NAME);
        std::erase(tmp, '.');
        a_info->version = std::stoi(tmp);
    }

    if (a_f4se->IsEditor()) {
        logger::critical("ROCK: Loaded in editor, marking as incompatible.");
        return false;
    }

    if (!REL::Module::IsVR()) {
        logger::critical("ROCK: Fallout 4 VR runtime required; refusing to load in non-VR runtime.");
        return false;
    }

    const REL::Version requiredRuntime{ 1, 2, 72, 0 };

    if (REL::Module::get().version() != requiredRuntime) {
        logger::critical("ROCK: Unsupported executable version {} (need {}).", REL::Module::get().version().string(),
            requiredRuntime.string());
        return false;
    }

    logger::info("ROCK: F4SE v{} query passed. Plugin compatible.", a_f4se->F4SEVersion().string());
    return true;
}

// Installs every hook that does not need game data. Each one verifies its own
// call sites and fails closed, leaving that native behaviour unchanged; only a
// missing messaging interface or scope data hook stops the load.
extern "C" DLLEXPORT bool F4SEAPI F4SEPlugin_Load(const F4SE::LoadInterface* a_f4se)
{
    logger::info("ROCK: F4SEPlugin_Load -- initializing...");

    logger::info("ROCK: Init CommonLibF4 F4SE...");
    F4SE::Init(a_f4se, false);

    logger::info("ROCK: Register F4SE messaging listener...");
    s_messaging = F4SE::GetMessagingInterface();
    if (!s_messaging) {
        logger::critical("ROCK: Failed to get F4SE MessagingInterface. Cannot continue.");
        return false;
    }
    s_messaging->RegisterListener(onF4SEMessage);

    if (!rock::weapon_hand_save::install()) {
        logger::warn("ROCK: Save-game weapon hands unavailable; a load returns weapons to their default hands.");
    }

    // 4624 for ROCK's own call patches, plus a 14-byte stub for each of its 33
    // entry hooks that may chain behind another plugin's detour.
    logger::info("ROCK: Allocate trampoline (5086 bytes)...");
    F4SE::AllocTrampoline(5086);
    if (!rock::loose_weapon_state::install()) {
        spdlog::error("Loose weapon state model installation unavailable");
    }
    (void)rock::bipod_frozen_retirement::install();

    if (!rock::native_impact_audio::install()) {
        logger::error("ROCK: Impact audio filtering is unavailable; native audio remains unchanged.");
    }
    (void)rock::native_quick_loot_panel::install();
    (void)rock::native_activate_prompts::install();

    logger::info("ROCK: Install native shape-cast safety...");
    if (!rock::native_shape_cast_safety::install()) {
        logger::warn("ROCK: Native shape-cast safety is unavailable; native collision queries remain unchanged.");
    }

    logger::info("ROCK: Install native ragdoll teardown safety...");
    if (!rock::native_ragdoll_safety::install()) {
        logger::warn("ROCK: Native ragdoll teardown safety is unavailable; native ragdoll updates remain unchanged.");
    }

    logger::info("ROCK: Install native character-proxy teardown safety...");
    if (!rock::native_character_proxy_safety::install()) {
        logger::warn(
            "ROCK: Native character-proxy teardown safety is unavailable; native character-proxy world lookups remain "
            "unchanged.");
    }

    logger::info("ROCK: Install native collision-filter teardown safety...");
    if (!rock::native_collision_filter_safety::install()) {
        logger::warn(
            "ROCK: Native collision-filter teardown safety is unavailable; native collision-filter lookups remain "
            "unchanged.");
    }

    if (!rock::native_weapon_fade_suppression::install()) {
        logger::error("ROCK: Native player weapon fade suppression unavailable; see the instruction validation error.");
    }
    if (!rock::native_weapon_equip_audio::install()) {
        logger::error("ROCK: Player weapon equip/unequip audio suppression unavailable.");
    }
    if (!rock::native_one_hand_restore::install()) {
        logger::error(
            "ROCK: Native one-hand item restore could not be disabled; ROCK weapon equips, unequips and drops refuse.");
    }
    if (!rock::native_wrist_pipboy_look::install()) {
        logger::warn("ROCK: A closed FRIK wrist Pip-Boy still reacts to gaze (native hum and look-open).");
    }
    (void)rock::native_holotape_playback::install();
    logger::info("ROCK: Install held weapon instant-transition capability...");
    if (!rock::held_weapon_instant_transition::install()) {
        logger::warn(
            "ROCK: Held trigger/grip-zone equip disabled because the exact native transition contract is unavailable.");
    }

    logger::info("ROCK: Install scoped weapon transition animation acceleration...");
    rock::trigger_equip_readiness_trace::install();
    if (!rock::weapon_transition_animation_acceleration::install()) {
        logger::warn("ROCK: Weapon draw/sheath animation acceleration unavailable; native timing remains unchanged.");
    }

    if (!rock::native_hand_equipment::install()) {
        logger::error("ROCK: Hand-directed native Pip-Boy equipment unavailable.");
    } else if (!rock::native_pipboy_hand_markers::install()) {
        logger::warn("ROCK: Pip-Boy R/L hand markers unavailable; native equipped squares remain.");
    }

    logger::info("ROCK: Install native scope data hooks...");
    if (!installNativeScopeDataHooks()) {
        return false;
    }

    s_pluginLoaded = true;
    logger::info("ROCK: F4SEPlugin_Load complete. Waiting for GameLoaded event...");
    return true;
}
