#pragma once

#include "RE/NetImmerse/NiNode.h"
#include "RE/NetImmerse/NiPoint.h"
#include "RE/NetImmerse/NiSmartPointer.h"

#include "physics-interaction/weapon/equip/EquippedWeaponVisualState.h"
#include "physics-interaction/weapon/grip/WeaponGripTransfer.h"

#include <array>
#include <chrono>
#include <cstdint>

namespace RE
{
    class TESObjectWEAP;
}

namespace rock
{
    class EquipVisualBridge
    {
    public:
        struct BeginInput
        {
            RE::NiPointer<RE::NiAVObject> worldModel;
            std::uint32_t weaponFormID = 0;
            bool isLeftHand = false;
            const weapon_grip_transfer::Pair* pairedGrips = nullptr;
            const weapon_grip_transfer::HandGrip* singleGrip = nullptr;
            bool supportOnly = false;
            RE::TESObjectWEAP* weapon = nullptr;
            bool hasFiringHandWeaponLocal = false;
            RE::NiTransform firingHandWeaponLocal{};
            float timeoutSeconds = 1.0f;
            float blendSeconds = 0.15f;
            bool equippedModelSource = false;
        };

        struct UpdateInput
        {
            float deltaSeconds = 0.0f;
            bool advanceLifetime = true;
            bool presentModel = true;
            const equipped_weapon_visual_state::Snapshot* nativeVisual = nullptr;
            bool leftCarrySolvedWeaponWorldValid = false;
            RE::NiTransform leftCarrySolvedWeaponWorld{};
        };

        EquipVisualBridge() = default;
        ~EquipVisualBridge();

        EquipVisualBridge(const EquipVisualBridge&) = delete;
        EquipVisualBridge& operator=(const EquipVisualBridge&) = delete;
        EquipVisualBridge(EquipVisualBridge&&) = delete;
        EquipVisualBridge& operator=(EquipVisualBridge&&) = delete;

        bool begin(const BeginInput& input);

        void update(const UpdateInput& input);

        void advancePresentationLease(float deltaSeconds);

        void release(const char* reason);

        void shutdown();

        void abandonSceneGraph();

        [[nodiscard]] bool isActive() const noexcept { return _active; }

        [[nodiscard]] bool presentationLeaseWouldExpire(float deltaSeconds) const noexcept;

        [[nodiscard]] bool hasVisualModel() const noexcept { return _model != nullptr; }

        [[nodiscard]] bool isModelPresented() const noexcept { return _modelPresented; }

        [[nodiscard]] RE::NiAVObject* presentedModel() const noexcept
        {
            return _modelPresented ? _model.get() : nullptr;
        }

        [[nodiscard]] const RE::NiAVObject* traceModel() const noexcept { return _model.get(); }

        [[nodiscard]] bool isLeftHandForTrace() const noexcept { return _isLeftHand; }

        [[nodiscard]] bool ownsNativeInstanceCull(const RE::NiAVObject* node) const noexcept;

        [[nodiscard]] bool isHandPoseHandoffActive() const noexcept { return _handPoseHandoffActive; }

        [[nodiscard]] bool handPoseHandoffIsLeft() const noexcept { return _isLeftHand; }

        [[nodiscard]] bool hasPairedHandPoseHandoff() const noexcept { return _capturedGrips.valid(); }

        [[nodiscard]] bool hasSupportOnlyHandPoseHandoff() const noexcept { return _supportOnly; }

        [[nodiscard]] bool hasCapturedHandPoseHandoff() const noexcept
        {
            return _handPoseHandoffActive && _capturedGrips.primary.valid();
        }

        [[nodiscard]] std::uint32_t weaponBaseFormID() const noexcept { return _weaponFormID; }

        void completeHandPoseHandoff(const char* reason);
        void tryCompleteHandPoseHandoff();
        void synchronizeEquippedPresentation(RE::NiNode* weaponNode);
        void finalizePresentationVisibility(const equipped_weapon_visual_state::Snapshot& nativeVisual);

    private:
        void tracePoseHandoff(const char* stage, const RE::NiTransform& targetWorld);
        void rememberPresentedPose();
        RE::NiTransform _lastPresentedInDriver{};
        bool _lastPresentedInDriverValid = false;
        unsigned _poseAuditSamples = 0;
        unsigned _handPoseAuditMask = 0;
        bool _registrationAuditLogged = false;
        bool tryAttachToWorldRoot();
        bool publishHandPoseHandoff();
        bool publishCapturedHandWorld(RE::NiAVObject* model, bool equippedModel);
        bool publishCapturedHandsAt(const RE::NiTransform& world, const RE::NiPoint3& displacement);
        void synchronizeNativeInstanceCull(const equipped_weapon_visual_state::Snapshot* nativeVisual,
            bool bridgePresented);
        void restoreNativeInstanceCull();
        void clearModel(const char* reason, bool detachFromParent);
        void clearHandPoseHandoff(const char* reason, bool logCompletion, bool discardPayload);
        void clear(const char* reason, bool detachFromParent, bool restoreNativeCull = true);
        [[nodiscard]] bool advancePresentationLeaseImpl(float deltaSeconds, bool presentedForLogging);

        weapon_grip_transfer::Pair _capturedGrips{};
        bool _supportOnly = false;
        bool _pairedSupportBlockEngaged = false;
        RE::NiPointer<RE::NiAVObject> _model;
        RE::NiPointer<RE::NiAVObject> _culledNativeInstance;
        // Non-owning; validated each frame against _model->parent before use.
        RE::NiNode* _parent = nullptr;
        RE::NiTransform _modelInHandLocal{};
        RE::NiTransform _physicalHandInWandLocal{};
        RE::NiPoint3 _supportGripInWandLocal{};
        bool _followEquippedPose = false;
        RE::NiTransform _firingHandWeaponLocal{};
        bool _hasFiringHandWeaponLocal = false;
        bool _hasPhysicalHandInWandLocal = false;
        std::array<RE::NiTransform, 15> _handoffFingerLocalTransforms{};
        std::uint16_t _handoffFingerLocalTransformMask = 0;
        float _elapsedSeconds = 0.0f;
        float _lifetimeSeconds = 0.0f;
        float _blendSeconds = 0.15f;
        // Wall-clock safety lease (blend itself uses game time).
        float _presentationLeaseSeconds = 1.0f;
        std::chrono::steady_clock::time_point _presentationLeaseStartedAt{};
        std::uint32_t _weaponFormID = 0;
        bool _meleeWeapon = false;
        bool _isLeftHand = false;
        bool _modelPresented = false;
        bool _equippedModelSource = false;
        bool _culledNativeInstanceWasVisible = false;
        bool _handPoseHandoffActive = false;
        bool _handPoseBlockEngaged = false;
        bool _nativeCarrierTraceLogged = false;
        bool _nativeCarrierWasUsable = false;
        std::uint32_t _equippedSourceTraceFrames = 0;
        bool _active = false;
    };
}
