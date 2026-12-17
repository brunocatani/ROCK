// EquippedWeaponTransitionCoordinator: held-to-equipped weapon transitions
// (see EquippedWeaponTransitionCoordinator.cpp).
#pragma once

#include "physics-interaction/weapon/equip/EquipVisualBridge.h"
#include "physics-interaction/weapon/equip/EquippedWeaponTransitionPolicy.h"

#include "physics-interaction/weapon/equip/EquippedWeaponToggleGrabPolicy.h"
#include "physics-interaction/weapon/equip/HeldWeaponTransferPolicy.h"
#include "physics-interaction/weapon/grip/WeaponSupport.h"

#include <chrono>
#include <cstdint>
#include <utility>

namespace rock
{
    class EquippedWeaponTransitionCoordinator
    {
    public:
        // Transition seam diagnostic only.
        [[nodiscard]] const EquipVisualBridge& bridgeForTrace() const noexcept { return _bridge; }

        // The equip copy shown in the hand this frame, or null. Borrowed for the frame.
        [[nodiscard]] RE::NiAVObject* presentedBridgeModel() const noexcept { return _bridge.presentedModel(); }

        [[nodiscard]] const RE::NiAVObject* pendingNativeCullForTrace() const noexcept
        {
            return _pendingNativeCull.get();
        }

        [[nodiscard]] std::uint8_t heldTransferPhaseForTrace() const noexcept
        {
            return static_cast<std::uint8_t>(_heldTransfer.phase);
        }

        struct PendingGrip
        {
            weapon_grip_transfer::Pair pairedGrips{};
            weapon_grip_transfer::Support supportGrip{};
            weapon_grip_transfer::Support secondSupportGrip{};
            // The carry with the other hand on its support grip: what a Pip-Boy
            // support attach resumes, or the pair a detach set aside.
            weapon_grip_transfer::Pair supportAttach{};
            // The firing hand's grip, for the menu weapon hold.
            weapon_grip_transfer::HandGrip firingGrip{};
            bool menuResume{ false };
            std::array<equipped_weapon_toggle_grab_policy::TransferReleaseState, 2> pairedRelease{};
            bool pending{ false };
            // Originating carrier; a support-only transfer leaves the opposite firing station vacant.
            bool isLeft{ false };
            // Zero means "the current weapon" (menu reconciliation). Held
            // equip requests bind these fields to the accepted target and its
            // pre-request baseline so a cloned instance may be recognized
            // without ever starting manual ownership on an old same-base gun.
            std::uint32_t targetWeaponFormID{ 0 };
            std::uintptr_t targetWeaponInstanceData{ 0 };
            std::uint32_t previousWeaponFormID{ 0 };
            std::uintptr_t previousWeaponInstanceData{ 0 };
            float remainingSeconds{ 0.0f };
            equipped_weapon_manual_ownership_policy::PrimaryOnlyStartSource source{
                equipped_weapon_manual_ownership_policy::PrimaryOnlyStartSource::GripInput
            };
            // A toggle acquisition is a committed logical grab even after the
            // physical button opens before the grip starts.
            bool toggleAcquisitionCommitted{ false };
            const char* lastStartFailureReason{ nullptr }; // Static diagnostic reason; never an engine pointer.
            bool hasFiringHandWeaponLocal{ false };
            RE::NiTransform firingHandWeaponLocal{};
            bool hasFiringGripWeaponLocal{ false };
            RE::NiPoint3 firingGripWeaponLocal{};
        };

        enum class Source : std::uint8_t
        {
            ObservedEquip,
            HeldTriggerEquip,
            HeldGripZoneEquip,
            MenuExit,
            WorkbenchExit,
            InventoryEquip,
        };

        enum class TerminalResult : std::uint8_t
        {
            None,
            Completed,
            WeaponUnequipped,
            IdentityLost,
            ExpectedIdentityTimeout,
            NativeAnimationHandoff,
            WeaponNoLongerDrawn,
            RecoveryExhausted,
            ProviderLost,
            Shutdown,
        };

        struct PublicSnapshot
        {
            std::uint64_t transitionSequence{ 0 };
            std::uint64_t terminalSequence{ 0 };
            std::uint32_t weaponFormID{ 0 };
            Source source{ Source::ObservedEquip };
            TerminalResult terminalResult{ TerminalResult::None };
            bool active{ false };
            bool identityPending{ false };
            bool drawPending{ false };
            bool bridgePresented{ false };
            bool nativeRenderable{ false };
            bool handPoseHandoffComplete{ false };
            bool recoveryExhausted{ false };
            std::uint32_t terminalWeaponFormID{ 0 };
            Source terminalSource{ Source::ObservedEquip };
            std::uint32_t presentationWeaponFormID{ 0 };
            bool presentationKnown{ false };
        };

        struct FrameInput
        {
            float deltaSeconds{ 0.0f };
            bool visualAuthorityAvailable{ false };
            bool localSkeletonReady{ false };
            bool menuBlocking{ false };
            bool compatibilityBlocking{ false };
            bool gripSuspended{ false };
            std::uint32_t nativeWeaponState{ 0 };
            // Native reload/bolt animation owns the weapon presentation while
            // this is set. Equip recovery must neither unhide nor reattach the
            // same graph during that authority window.
            bool nativeWeaponAnimationActive{ false };
            // Solved LEFT-carry weapon world from the latest grip update. The
            // left-hand bridge uses it as its rotation carrier; a live weapon
            // root read at this frame phase would return the right-hand glue
            // or draw-animation orientation instead of the rendered carry.
            bool leftCarrySolvedWeaponWorldValid{ false };
            RE::NiTransform leftCarrySolvedWeaponWorld{};
        };

        struct ExpectedIdentity
        {
            std::uint32_t formID{ 0 };
            std::uintptr_t instanceData{ 0 };
            std::uint32_t previousFormID{ 0 };
            std::uintptr_t previousInstanceData{ 0 };
            // Address-only scene witness sampled before the native request.
            // Never dereferenced; it distinguishes an old same-base visual
            // from the replacement instance Bethesda has not built yet.
            std::uintptr_t previousNativeInstanceNode{ 0 };
        };

        [[nodiscard]] PendingGrip& pendingGrip() noexcept { return _pendingGrip; }

        [[nodiscard]] const PendingGrip& pendingGrip() const noexcept { return _pendingGrip; }

        [[nodiscard]] bool pendingGripMatchesWeapon(std::uint32_t currentFormID, std::uintptr_t currentInstanceData,
            bool allowWildcardTargetForm = true) const noexcept
        {
            if (!_pendingGrip.pending) {
                return false;
            }
            if (allowWildcardTargetForm && _pendingGrip.targetWeaponFormID == 0) {
                return true;
            }
            return equipped_weapon_transition_policy::matchesExpectedIdentity(currentFormID, currentInstanceData,
                _pendingGrip.targetWeaponFormID, _pendingGrip.targetWeaponInstanceData,
                _pendingGrip.previousWeaponFormID, _pendingGrip.previousWeaponInstanceData);
        }

        [[nodiscard]] std::pair<bool, bool> resolvePendingFiringHand(bool currentFiringHandIsLeft,
            std::uint32_t currentFormID, std::uintptr_t currentInstanceData,
            bool allowWildcardTargetForm = true) const noexcept
        {
            const bool matches = pendingGripMatchesWeapon(currentFormID, currentInstanceData, allowWildcardTargetForm);
            const bool firingLeft = matches
                ? (_pendingGrip.supportGrip.validCarry() ? !_pendingGrip.isLeft : _pendingGrip.isLeft)
                : currentFiringHandIsLeft;
            return { matches, firingLeft };
        }

        [[nodiscard]] const PendingGrip& continuityGrip() const noexcept { return _continuityGrip; }

        [[nodiscard]] PendingGrip& continuityGrip() noexcept { return _continuityGrip; }

        [[nodiscard]] const PendingGrip& nativeCarryCapture() const noexcept { return _nativeCarryCapture; }

        [[nodiscard]] bool isGripResumePending() const noexcept { return _gripResumePending; }

        void setGripResumePending(bool pending) noexcept { _gripResumePending = pending; }

        void suspendGripContinuity(const PendingGrip& grip) noexcept
        {
            _continuityGrip = grip;
            _gripResumePending = grip.pending;
        }

        void armGripResumeFromContinuity() noexcept { _gripResumePending = _continuityGrip.pending; }

        void recordManualContinuityCapture(const PendingGrip& snapshot) noexcept
        {
            _continuityGrip = snapshot;
            _nativeCarryCapture = {};
        }

        void recordNativeCarryCapture(const PendingGrip& snapshot) noexcept
        {
            _continuityGrip = {};
            _nativeCarryCapture = snapshot.pending ? snapshot : PendingGrip{};
        }

        void clearContinuityCaptures() noexcept
        {
            _continuityGrip = {};
            _nativeCarryCapture = {};
        }

        [[nodiscard]] const PendingGrip& activeCarryCapture() const noexcept
        {
            return _continuityGrip.pending ? _continuityGrip : _nativeCarryCapture;
        }

        [[nodiscard]] PendingGrip selectPipboyAttachCarry(bool menu, bool manual) const noexcept
        {
            return menu   ? activeCarryCapture()
                : manual  ? _continuityGrip
                          : _nativeCarryCapture;
        }

        [[nodiscard]] const held_weapon_transfer::State& heldTransfer() const noexcept { return _heldTransfer; }

        [[nodiscard]] const held_weapon_transfer::State* inventoryTransferResult(std::uint64_t sequence) const noexcept
        {
            return held_weapon_transfer::inventoryResult(_heldTransfer, _completedInventoryTransfer, sequence);
        }

        bool beginHeldRequest(const held_weapon_transfer::Request& request);
        void cancelHeldRequest(const char* reason,
            held_weapon_transfer::Outcome outcome = held_weapon_transfer::Outcome::Failed);
        void recordInventoryCommit(std::uint32_t form, std::uintptr_t instance, bool accepted,
            std::uintptr_t observedInstance);
        void recordGripAcquired(std::uint32_t form, std::uintptr_t instance, bool left,
            held_weapon_transfer::Role role);
        void recordGripPresentation();
        void validateHeldSource(bool held, std::uint32_t reference, std::uint64_t grab, std::uint32_t world,
            std::uint32_t skeleton);
        void resumeMenuGrip(const PendingGrip& grip, std::uint32_t world, std::uint32_t skeleton);

        [[nodiscard]] bool observedItemMatches(std::uint32_t form, std::uintptr_t instance) const noexcept
        {
            return _observationInitialized &&
                held_weapon_transfer::sameMenuItem(_observedIdentity.formID, _observedIdentity.instanceData, form,
                    instance);
        }

        bool beginHeldTransition(const ExpectedIdentity& expected, Source source,
            const EquipVisualBridge::BeginInput& bridgeInput);
        void requestCurrentWeaponReconcile(Source source) noexcept;
        void update(const FrameInput& input);
        void finalizeVisualPresentation();
        void shutdown();
        void abandonSceneGraph();
        [[nodiscard]] PublicSnapshot getPublicSnapshot() const noexcept;

        [[nodiscard]] bool isHandPoseHandoffActive() const noexcept { return _bridge.isHandPoseHandoffActive(); }

        [[nodiscard]] bool hasPairedHandPoseHandoff() const noexcept { return _bridge.hasPairedHandPoseHandoff(); }

        [[nodiscard]] bool hasSupportOnlyHandPoseHandoff() const noexcept
        {
            return _bridge.hasSupportOnlyHandPoseHandoff();
        }

        [[nodiscard]] bool hasCapturedHandPoseHandoff() const noexcept { return _bridge.hasCapturedHandPoseHandoff(); }

        [[nodiscard]] bool handPoseHandoffIsLeft() const noexcept { return _bridge.handPoseHandoffIsLeft(); }

        [[nodiscard]] std::uint32_t bridgeWeaponBaseFormID() const noexcept { return _bridge.weaponBaseFormID(); }

        void completeHandPoseHandoff(const char* reason) { _bridge.completeHandPoseHandoff(reason); }

        void tryCompleteHandPoseHandoff() { _bridge.tryCompleteHandPoseHandoff(); }

        void synchronizeEquippedPresentation(RE::NiNode* weaponNode, std::uint32_t formID)
        {
            if (formID == _bridge.weaponBaseFormID())
                _bridge.synchronizeEquippedPresentation(weaponNode);
        }

    private:
        struct Identity
        {
            std::uint32_t formID{ 0 };
            std::uintptr_t instanceData{ 0 };
            std::uint32_t equipIndex{ 0 };

            [[nodiscard]] bool valid() const noexcept { return formID != 0; }

            [[nodiscard]] bool operator==(const Identity&) const noexcept = default;
        };

        [[nodiscard]] static Identity readCurrentIdentity() noexcept;
        [[nodiscard]] bool expectedMatches(const Identity& identity) const noexcept;
        void bindCurrentIdentity(const Identity& identity, Source source, const char* reason,
            Identity previousIdentity = {}, std::uintptr_t previousNativeInstanceNode = 0);
        void resetDrawRecoveryClock(bool armed) noexcept;
        [[nodiscard]] float sampleDrawRecoveryWallDelta() noexcept;
        void finish(TerminalResult result, const char* reason, bool releaseSceneGraph);

        void traceHeldTransfer(const char* event) const;
        void updateHeldRecovery();
        void releasePendingNativeCull(bool restore);
        held_weapon_transfer::State _heldTransfer{};
        held_weapon_transfer::State _completedInventoryTransfer{};
        PendingGrip _pendingGrip{};
        PendingGrip _continuityGrip{};
        // Native carry resumes natively after a menu; this capture is only
        // the base a Pip-Boy support attach turns into a two-handed resume.
        PendingGrip _nativeCarryCapture{};
        bool _gripResumePending{ false };
        RE::NiPointer<RE::NiAVObject> _pendingNativeCull{};
        // An inventory equip has no loose model to bridge: its native model
        // stays culled (_pendingNativeCull) until the same native handoff a
        // bridged equip waits for, so its parts never assemble on screen.
        bool _holdNativeUntilHandoff{ false };
        float _heldWaitSeconds{ 0.0f };
        bool _heldBridgeStarted{ false };
        std::uint8_t _heldRecoveryAttempts{ 0 };
        bool _heldRecoveryHolsterRequested{ false };
        const char* _heldFailureReason{ nullptr };
        EquipVisualBridge _bridge;
        equipped_weapon_visual_state::ObservationCache _visualCache;
        equipped_weapon_transition_policy::State _policyState{};
        Identity _observedIdentity{};
        Identity _boundIdentity{};
        Identity _menuEntryIdentity{};
        ExpectedIdentity _expectedIdentity{};
        std::uintptr_t _menuEntryNativeInstanceNode{ 0 };
        std::uintptr_t _supersededNativeInstanceNode{ 0 };
        Source _source{ Source::ObservedEquip };
        Source _requestedCurrentSource{ Source::MenuExit };
        float _activeSeconds{ 0.0f };
        /*
         * Wall-clock recovery clock by contract: draw and presentation
         * deadlines must expire even when the game clock stalls because the
         * native work they supervise can continue independently. This is
         * deliberately NOT gameplay time.
         */
        float _drawRecoveryElapsedSeconds{ 0.0f };
        std::chrono::steady_clock::time_point _drawRecoveryLastUpdateAt{};
        bool _observationInitialized{ false };
        bool _active{ false };
        bool _drawRecoveryClockArmed{ false };
        bool _waitingForExpectedIdentity{ false };
        bool _requestCurrentPending{ false };
        bool _wasMenuBlocking{ false };
        bool _menuEntryCaptured{ false };
        bool _lateRecoveryWindowGranted{ false };
        bool _drawExhaustionLogged{ false };
        bool _repairExhaustionLogged{ false };
        std::uint64_t _transitionSequence{ 0 };
        std::uint64_t _terminalSequence{ 0 };
        std::uint32_t _lastTerminalWeaponFormID{ 0 };
        Source _lastTerminalSource{ Source::ObservedEquip };
        TerminalResult _lastTerminalResult{ TerminalResult::None };
        std::uint32_t _presentationWeaponFormID{ 0 };
        bool _presentationKnown{ false };
        bool _nativeRenderable{ false };
    };
}
