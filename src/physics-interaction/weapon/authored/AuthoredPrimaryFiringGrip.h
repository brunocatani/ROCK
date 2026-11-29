// AuthoredPrimaryFiringGripRuntime: publishes the animation-authored firing
// grip and support relation to TwoHandedGrip (see AuthoredPrimaryFiringGrip.cpp).
#pragma once

#include "physics-interaction/weapon/authored/AuthoredWeaponGripLibrary.h"
#include "physics-interaction/weapon/authored/HoldingGripMath.h"

#include <array>
#include <cstdint>
#include <string_view>

namespace RE
{
    class NiNode;
    class TESObjectWEAP;
}

namespace rock
{
    class TwoHandedGrip;

    struct AuthoredPrimaryFiringGripFrameInput
    {
        RE::NiNode* weaponNode{ nullptr };
        const RE::TESObjectWEAP* weapon{ nullptr };
        std::uint64_t weaponOwnershipKey{ 0 };
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint64_t weaponInstanceContentKey{ 0 };
        std::uint64_t weaponKeywordFlags{ 0 };
        bool weaponInstanceContentKnown{ false };
        bool meleeWeapon{ false };
        // The model's mirror planes (WeaponCollision mirror offsets): z is its
        // flat-side centre, and plane(meleeWeapon) mirrors a seat to the left hand.
        holding_grip_math::MirrorOffsets holdingMirrorOffsets{};
        bool runtimeInitialized{ false };
        bool visualAuthorityAvailable{ false };
        bool localSkeletonReady{ false };
        bool menuBlocking{ false };
        bool compatibilityBlocking{ false };
        bool weaponDrawn{ false };
        bool weaponVisible{ false };
        bool nativeReloadAuthorityActive{ false };
        bool conflictingWeaponTransformAuthorityActive{ false };
        bool weaponVisualReturnActive{ false };
        bool equippedWeaponTransitionActive{ false };
        bool primaryHandHoldingObject{ false };
        bool rockFiringHandIsLeft{ false };
        bool pendingLeftFiringGrip{ false };
        bool inPowerArmor{ false };
    };

    // ROCK derives one generation-bound, modeler-authored primary grip and
    // seats it on ROCK's controller aim at the physical palm. The paired support relation
    // is captured while Bethesda's native right-primary topology is intact,
    // then republished as a frame-scoped candidate. A fully validated stable
    // snapshot bridges transient firing-animation capture gaps only while all
    // weapon/canonical identity witnesses match. Only acquisition can latch
    // it; the downstream support-grab policy then chooses authored, a matched
    // provider target, qualified dynamic fallback, or rejection.
    class AuthoredPrimaryFiringGripRuntime
    {
    public:
        void update(const AuthoredPrimaryFiringGripFrameInput& input, TwoHandedGrip& weaponAuthority);
        void reset(const char* reason, TwoHandedGrip& weaponAuthority);

    private:
        struct StableAuthoredSupportGripSnapshot
        {
            // Non-owning identity witness only; never dereferenced. The value
            // transforms remain usable across transient native graph gaps and
            // ROCK's physical-left reparent only while every weapon/canonical
            // identity key still matches.
            RE::NiNode* weaponNodeIdentity{ nullptr };
            RE::NiTransform handWeaponLocal{};
            std::array<RE::NiTransform, 15> fingerLocalTransforms{};
            std::uint16_t fingerLocalTransformMask{ 0 };
            std::uint64_t weaponOwnershipKey{ 0 };
            std::uint64_t weaponGenerationKey{ 0 };
            std::uint64_t weaponInstanceContentKey{ 0 };
            std::uint64_t primaryGripCaptureSequence{ 0 };
            std::uint64_t supportCaptureSequence{ 0 };
            // Value witness of the authored canonical this relation was
            // captured against; sequences alone are not identity because the
            // same authored pose is republished under new sequences when its
            // source changes.
            RE::NiTransform canonicalHandWeaponLocal{};
            bool inPowerArmor{ false };
            bool weaponInstanceContentKnown{ false };
            bool valid{ false };
        };

        // Convergence witness over consecutive live support captures. The
        // anchor is the first value of the current run; a capture that
        // leaves the value epsilon restarts the run. Only a converged run
        // may enter the stable snapshot or the authored library.
        struct LiveSupportCaptureWitness
        {
            RE::NiTransform anchorHandWeaponLocal{};
            std::uint32_t agreeingFrames{ 0 };
        };

        void endSession(const char* reason);
        void clearStableAuthoredSupportGripSnapshot();

        // Non-owning identity witness only; never dereferenced. This catches
        // an equip before WeaponCollision has published the new generation.
        RE::NiNode* _weaponNodeIdentity{ nullptr };
        std::uint64_t _weaponOwnershipKey{ 0 };
        std::uint32_t _weaponFormId{ 0 };
        std::string_view _lastSuspensionReason{}; // Static reason literals only.
        std::uint64_t _lastSuspensionLogMs{ 0 };
        bool _reportPoseSuspension{ false };
        std::uint64_t _captureSequenceFloor{ 0 };
        std::uint64_t _supportCaptureSequenceFloor{ 0 };
        StableAuthoredSupportGripSnapshot _stableAuthoredSupportGrip{};
        LiveSupportCaptureWitness _liveSupportWitness{};
        authored_weapon_grip_library::FiringFingerPose _mirroredLeftFingerPose{};
        std::uint64_t _mirroredFingerPoseCaptureSequence{ 0 };
        bool _active{ false };
        bool _nativeReloadWasActive{ false };
        bool _sessionLogged{ false };
        bool _applyFailureLogged{ false };
        bool _canonicalPublishFailureLogged{ false };
        bool _libraryPublishFailureLogged{ false };
        bool _positionOnlyHoldPublishFailureLogged{ false };
        std::uint32_t _supportCaptureFailureReasonLogged{ 0 };
        std::uint16_t _supportCaptureFailureMaskLogged{ 0 };
        bool _supportCaptureFailureLogged{ false };
        bool _mirroredFingerPoseValid{ false };
        bool _fingerMirrorFailureLogged{ false };
    };
}
