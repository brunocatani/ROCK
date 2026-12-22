// ROCK plugin entry point and FRIK frame scheduler.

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

    const F4SE::MessagingInterface* s_messaging = nullptr;

    PhysicsInteraction* s_physicsInteraction = nullptr;
    EquippedWeaponTransitionCoordinator::PendingGrip s_equippedWeaponContinuity{};
    bool s_physicsPublished = false;

    bool s_frikAvailable = false;
    bool s_frikSkeletonAnnounced = false;

    bool s_pluginLoaded = false;
    std::atomic<std::uint32_t> s_providerGeneration{ 1 };
    std::atomic<std::uint32_t> s_skeletonGeneration{ 1 };
    bool s_physicsCreationRequested = false;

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

    std::uint32_t bumpGeneration(std::atomic<std::uint32_t>& generation)
    {
        const auto next = generation.fetch_add(1, std::memory_order_acq_rel) + 1;
        return next == 0 ? generation.fetch_add(1, std::memory_order_acq_rel) + 1 : next;
    }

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

        frik_hand_world_authority::clearAllClaims();

        logger::info("ROCK: PhysicsInteraction destroyed.");
    }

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

    // F4SE/FRIK session and skeleton messages can arrive off the frame thread; defer to FrameBegin.
    enum class PendingLifecycleEvent : std::uint8_t
    {
        SessionReset,
        SkeletonDestroying,
        SkeletonReady,
    };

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

    void updatePhysicsInteractionFrame()
    {
        if (!s_pluginLoaded || !s_frikAvailable || !s_physicsInteraction) {
            return;
        }
        {
            performance_profiler::ScopedTimer timer(performance_profiler::Scope::WeaponEquipTransition);
            s_physicsInteraction->updateEquippedWeaponTransition();
            s_physicsInteraction->holdEquippedWeaponInMenu();
        }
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

    std::uint64_t s_schedulerSequence = 0;

    [[nodiscard]] std::uint64_t nextFrameSequence(const std::uint64_t current) noexcept
    {
        const std::uint64_t next = current + 1;
        return next == 0 ? 1 : next;
    }

    using NativeScopeStateTransitionFunc = void (*)(RE::PlayerCharacter*, bool);
    NativeScopeStateTransitionFunc s_originalNativeScopeStateTransition = nullptr;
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

        // Skip reconfiguring an active WSScope when only the weapon key updates (colliders arriving mid-hold).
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

    bool onNativeScopeGeometryDecision(RE::PlayerCharacter* player, const bool nativeGeometryDecision)
    {
        bool finalGeometryDecision = nativeGeometryDecision;
        bool buttonDecisionApplied = false;
        std::uint8_t nativeScopeFlags = 0;
        const bool nativeForceDecision = rock::native_memory::tryReadField(player,
                                             rock::offsets::kPlayerCharacter_NativeScopeFlags, nativeScopeFlags) &&
            (nativeScopeFlags & rock::offsets::kPlayerCharacter_NativeScopeForceDecisionMask) != 0;
        if (g_rockConfig.rockEnableImmersiveScopes && !nativeForceDecision && s_pluginLoaded && s_frikAvailable) {
            const auto slot = input_remap_runtime::manualScopeSlot();
            const bool secondaryScope = s_physicsInteraction && s_physicsInteraction->isScopeEligible(1);
            finalGeometryDecision =
                slot == 1 ? secondaryScope : slot == 0 && (!secondaryScope || s_physicsInteraction->isScopeEligible(0));
            buttonDecisionApplied = true;
        }

        if (s_originalNativeScopeStateTransition) {
            s_originalNativeScopeStateTransition(player, finalGeometryDecision);
        }
        // Patched post-call TEST AL,AL skips Bethesda's cone approach-fade when button-driven.
        return buttonDecisionApplied ? true : finalGeometryDecision;
    }

    void applyManualScopeTransition(RE::PlayerCharacter* player, bool requested)
    {
        if (!s_originalNativeScopeStateTransition) {
            return;
        }
        const bool trace = requested != s_manualScopeDirectTransitionActive;
        std::uint32_t gunBefore = 0;
        std::uintptr_t aimingVtable = 0;
        std::uintptr_t aimingTarget = 0;
        std::uint32_t readStage = 0;
        bool nativeEntryReadable = false;
        bool nativeEntryIntact = false;
        if (trace) {
            gunBefore = f4vr::getNativeGunState(player);
            // Player ctor 0x140EED807 writes ActorState +0x128; scope transition 0x140EFAA8F calls vtable +0x130.
            if (native_memory::tryReadField(player, 0x128, aimingVtable) && aimingVtable != 0) {
                readStage = 1;
                if (native_memory::tryReadField(reinterpret_cast<const void*>(aimingVtable), 0x130, aimingTarget)) {
                    readStage = 2;
                }
            }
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
            return;
        }

        std::uint64_t targetWeaponGenerationKey = 0;
        std::uint32_t targetOverlayIndex = 0;
        bool directTransitionRequired = false;
        const auto slot = input_remap_runtime::manualScopeSlot();
        float secondaryMagnification = 0.0f;
        const bool ready = s_pluginLoaded && s_frikAvailable && s_physicsInteraction;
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
            s_manualScopeConfiguredWeaponGeneration = 0;
            s_manualScopeConfiguredOverlayIndex = 0;
            s_manualScopeConfiguredWorldScope = 0;
        }
    }

    bool isManualScopeEligibleForNative(const void* weaponIdentity, const void* instanceIdentity) noexcept
    {
        // Must reflect optic presence, not button state; otherwise native aim sets gun state 6 and skips ScopeMenu.
        if (!g_rockConfig.rockEnableImmersiveScopes || !weaponIdentity || !s_pluginLoaded || !s_frikAvailable ||
            !s_physicsInteraction) {
            return false;
        }
        std::uint64_t generation = 0;
        std::uint32_t overlay = 0;
        bool direct = false;
        return (s_physicsInteraction->tryGetManualScopePresentationTarget(generation, overlay, direct, weaponIdentity,
                    instanceIdentity) &&
                   direct) ||
            s_physicsInteraction->isScopeEligible(1);
    }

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

    bool installNativeScopeDataHooks()
    {
        native_scope_data::setEnabled(false);
        return native_scope_data::install(&isManualScopeEligibleForNative);
    }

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

        constexpr std::array<std::uint8_t, 2> kRockDecisionTest{ 0x84, 0xC0 }; // TEST AL,AL
        REL::safe_write(postDecisionTestAddress, kRockDecisionTest.data(), kRockDecisionTest.size());

        logger::info("ROCK: Native scope geometry/fade hook installed at 0x{:X}, original 0x{:X}.", callSiteAddress,
            original);
        return true;
    }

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

    bool s_providerTickedThisFrame = false;
    bool s_skeletonTickedThisFrame = false;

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
            driveManualScopeTransitionFallback();
        }
        native_scope_data::restoreNativeHousing();
        native_scope_data::reportDiagnostics();

        rock::provider::dispatchAnimationPhaseCallbacks(::rock::api::animation::AnimationPhase::AfterRock, frameTiming);
        rock::provider::dispatchAnimationPhaseCallbacks(::rock::api::animation::AnimationPhase::Complete, frameTiming);
        if (withSkeletonPhysics && s_pluginLoaded && s_frikAvailable && s_physicsInteraction) {
            s_physicsInteraction->finalizeFrikWeaponOwnershipForFrame();
        }
        if (!withSkeletonPhysics) {
            return;
        }
    }

    void onFrikFrameBegin()
    {
        runPendingLifecycle();
        devbench::onFrameBegin();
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
        const auto& frameTiming = runtime_state::beginFrameTiming(input_remap_runtime::isMenuInputActive());
        rock::provider::beginGameFrame(frameTiming.sequence);
        native_scope_data::beginGameFrame();
        prepareRuntimeFrame();
    }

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

    void onFrikAfterArmSolve()
    {
        if (!s_frikSkeletonAnnounced) {
            return;
        }
        s_providerTickedThisFrame = true;
        s_skeletonTickedThisFrame = true;
        performance_profiler::ScopedTimer preludeTimer(performance_profiler::Scope::FramePrelude);
        frik_hand_world_authority::beginRockFrame(s_schedulerSequence);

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
        if (s_pluginLoaded && s_frikAvailable && s_physicsInteraction)
            s_physicsInteraction->beginFrikWeaponAdjustmentHandoff();
    }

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

    void onFrikAfterWorldFinal()
    {
        native_secondary_presentation::afterWorldFinal();
        if (s_pluginLoaded && s_frikAvailable && s_physicsInteraction)
            s_physicsInteraction->holdEquippedWeaponInMenu();
        performance_profiler::ScopedTimer timer(performance_profiler::Scope::FinalPresentation);
        if (s_skeletonTickedThisFrame && s_pluginLoaded && s_frikAvailable && s_physicsInteraction) {
            using performance_profiler::Scope;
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

    // FRIK's callback is noexcept; catch C++ exceptions here so they do not terminate the process.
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
            frik_hand_world_authority::noteScopeEdge();
            break;

        default:
            break;
        }
    }

    void onExternalWeaponVisualChanged(F4SE::MessagingInterface::Message* msg)
    {
        // VRVanillaFixes v1 event (0x56564601).
        if (msg && msg->type == 0x56564601 && msg->dataLen == 0 && s_physicsInteraction) {
            s_physicsInteraction->requestWeaponCollisionRefresh();
        }
    }

    void onF4SEMessage(F4SE::MessagingInterface::Message* msg)
    {
        if (!msg) {
            return;
        }

        if (msg->type == F4SE::MessagingInterface::kGameLoaded) {
            s_messaging->RegisterListener(onExternalWeaponVisualChanged, "VRVanillaFixes");
            devbench::registerTool();
            rock::native_impact_audio::resolveMaterials();
            logger::info("ROCK: GameLoaded -- initializing FRIKApi and loading config...");
            const auto providerGeneration = bumpGeneration(s_providerGeneration);
            if (s_physicsInteraction) {
                s_physicsInteraction->noteProviderLifecycle(providerGeneration, api::core::LifecycleReason::GameLoaded);
            }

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

    // 4624 bytes for call patches + 33 * 14-byte stubs for chaining entry hooks.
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
