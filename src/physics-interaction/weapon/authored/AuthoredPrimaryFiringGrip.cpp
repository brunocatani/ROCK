#include "physics-interaction/weapon/authored/AuthoredPrimaryFiringGrip.h"
#include "physics-interaction/hand/HandFingerMirrorMath.h"
#include "physics-interaction/weapon/authored/HoldingGripRecords.h"
#include "physics-interaction/weapon/grip/KnifeReverseGrip.h"
#include "physics-interaction/weapon/grip/WeaponGripSeat.h"

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/TransformMath.h"
#include "physics-interaction/VectorMath.h"
#include "physics-interaction/animation/AuthoredWeaponGripCapture.h"
#include "physics-interaction/animation/AuthoredWeaponGripCapturePolicy.h"
#include "physics-interaction/hand/HandFrame.h"
#include "physics-interaction/visual/FrikVisualAuthorityBridge.h"
#include "physics-interaction/weapon/authored/AuthoredWeaponGripLibrary.h"
#include "physics-interaction/weapon/authored/VanillaWeaponGripFrame.h"
#include "physics-interaction/weapon/grip/TwoHandedGrip.h"

#include "RE/NetImmerse/NiNode.h"
#include "RE/NetImmerse/NiTransform.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace rock
{
    namespace
    {
        [[nodiscard]] float translationDistance(const RE::NiTransform& lhs, const RE::NiTransform& rhs)
        {
            return vector_math::distance(lhs.translate, rhs.translate);
        }

        [[nodiscard]] float rotationMatrixMaxDelta(const RE::NiTransform& lhs, const RE::NiTransform& rhs)
        {
            float maximum = 0.0f;
            for (int row = 0; row < 3; ++row) {
                for (int column = 0; column < 3; ++column) {
                    maximum =
                        (std::max)(maximum, std::abs(lhs.rotate.entry[row][column] - rhs.rotate.entry[row][column]));
                }
            }
            return maximum;
        }
    }

    void AuthoredPrimaryFiringGripRuntime::endSession(const char* reason)
    {
        const std::string_view suspensionReason{ reason ? reason : "unknown" };
        if (_reportPoseSuspension && suspensionReason != "weapon-boundary" &&
            _lastSuspensionReason != suspensionReason) {
            const auto now = GetTickCount64();
            if (_lastSuspensionLogMs == 0 || now - _lastSuspensionLogMs >= 2000) {
                ROCK_LOG_INFO(Animation,
                    "Authored primary pose suspended formID={:08X} weaponKey={:016X} reason={} previouslyActive={}",
                    _weaponFormId, _weaponOwnershipKey, suspensionReason, _active);
                _lastSuspensionReason = suspensionReason;
                _lastSuspensionLogMs = now;
            }
        }
        if (!_active) {
            return;
        }

        ROCK_LOG_DEBUG(Animation, "Authored primary firing grip weapon alignment suspended reason={}",
            reason ? reason : "unknown");
        _active = false;
        _sessionLogged = false;
    }

    void AuthoredPrimaryFiringGripRuntime::clearStableAuthoredSupportGripSnapshot() { _stableAuthoredSupportGrip = {}; }

    void AuthoredPrimaryFiringGripRuntime::reset(const char* reason, TwoHandedGrip& weaponAuthority)
    {
        weaponAuthority.setAuthoredPrimaryFiringGripFingerPoseSuppressed(false);
        weaponAuthority.clearAuthoredPrimaryFiringGripCanonical(reason);
        endSession(reason);
        _weaponNodeIdentity = nullptr;
        _weaponOwnershipKey = 0;
        _weaponFormId = 0;
        _lastSuspensionReason = {};
        _lastSuspensionLogMs = 0;
        _reportPoseSuspension = false;
        _captureSequenceFloor = 0;
        _supportCaptureSequenceFloor = 0;
        clearStableAuthoredSupportGripSnapshot();
        _liveSupportWitness = {};
        _mirroredLeftFingerPose = {};
        _mirroredFingerPoseCaptureSequence = 0;
        _mirroredFingerPoseValid = false;
        _fingerMirrorFailureLogged = false;
        _nativeReloadWasActive = false;
        _sessionLogged = false;
        _applyFailureLogged = false;
        _canonicalPublishFailureLogged = false;
        _libraryPublishFailureLogged = false;
        _positionOnlyHoldPublishFailureLogged = false;
        _supportCaptureFailureReasonLogged = 0;
        _supportCaptureFailureMaskLogged = 0;
        _supportCaptureFailureLogged = false;
    }

    void AuthoredPrimaryFiringGripRuntime::update(const AuthoredPrimaryFiringGripFrameInput& input,
        TwoHandedGrip& weaponAuthority)
    {
        _weaponFormId = input.weapon ? input.weapon->formID : 0;
        _reportPoseSuspension = _weaponFormId != 0 && input.weaponDrawn && input.weaponVisible && !input.menuBlocking &&
            !input.compatibilityBlocking && !input.nativeReloadAuthorityActive &&
            !input.equippedWeaponTransitionActive && !input.primaryHandHoldingObject &&
            !input.weaponVisualReturnActive && !input.rockFiringHandIsLeft;
        weaponAuthority.clearAuthoredSupportGripCandidate();
        const auto captureStatus = authored_weapon_grip_capture::queryPrimaryFiringGripCaptureStatus();
        const auto supportCaptureStatus = authored_weapon_grip_capture::queryAuthoredSupportGripCaptureStatus();

        weaponAuthority.setAuthoredPrimaryFiringGripFingerPoseSuppressed(input.nativeReloadAuthorityActive);

        if (input.nativeReloadAuthorityActive) {
            if (!_nativeReloadWasActive) {
                _captureSequenceFloor = captureStatus.captureSequence;
                _supportCaptureSequenceFloor = supportCaptureStatus.captureSequence;
                _liveSupportWitness = {};
                const auto& stable = _stableAuthoredSupportGrip;
                const bool preserveLeftSupportSnapshot = input.rockFiringHandIsLeft && stable.valid &&
                    stable.weaponNodeIdentity == input.weaponNode && input.weaponOwnershipKey != 0 &&
                    stable.weaponOwnershipKey == input.weaponOwnershipKey && stable.weaponInstanceContentKnown &&
                    input.weaponInstanceContentKnown &&
                    stable.weaponInstanceContentKey == input.weaponInstanceContentKey;
                if (!preserveLeftSupportSnapshot) {
                    clearStableAuthoredSupportGripSnapshot();
                }
            }
            _nativeReloadWasActive = true;
            endSession("native-reload-authority");
            return;
        }
        if (_nativeReloadWasActive) {
            _nativeReloadWasActive = false;
            _captureSequenceFloor = captureStatus.captureSequence;
            _supportCaptureSequenceFloor = supportCaptureStatus.captureSequence;
            _liveSupportWitness = {};
            endSession("native-reload-ended-awaiting-fresh-capture");
            return;
        }

        const std::uint64_t currentWeaponKey = input.weaponNode ? input.weaponOwnershipKey : 0;
        if (input.weaponNode != _weaponNodeIdentity || currentWeaponKey != _weaponOwnershipKey) {
            weaponAuthority.clearAuthoredPrimaryFiringGripCanonical("weapon-boundary");
            endSession("weapon-boundary");
            _weaponNodeIdentity = input.weaponNode;
            _weaponOwnershipKey = currentWeaponKey;
            _lastSuspensionReason = {};
            _captureSequenceFloor = captureStatus.captureSequence;
            _supportCaptureSequenceFloor = supportCaptureStatus.captureSequence;
            _liveSupportWitness = {};
            if (!_stableAuthoredSupportGrip.weaponInstanceContentKnown) {
                clearStableAuthoredSupportGripSnapshot();
            }
            _sessionLogged = false;
            _applyFailureLogged = false;
            _canonicalPublishFailureLogged = false;
            _libraryPublishFailureLogged = false;
            _positionOnlyHoldPublishFailureLogged = false;
            _supportCaptureFailureLogged = false;
            _mirroredLeftFingerPose = {};
            _mirroredFingerPoseCaptureSequence = 0;
            _mirroredFingerPoseValid = false;
            _fingerMirrorFailureLogged = false;

        }

        const auto variant = authored_weapon_grip_library::identifyWeaponVariant(input.weaponNode,
            input.weaponInstanceContentKey, input.weaponInstanceContentKnown);
        const auto nativeSeat = weapon_grip_seat::resolveNative({
            .weapon = input.weapon,
            .weaponRoot = input.weaponNode,
            .variant = variant,
            .keywordFlags = input.weaponKeywordFlags,
            .inPowerArmor = input.inPowerArmor,
        });
        if (!nativeSeat.modelRegistered) {
            weaponAuthority.clearAuthoredPrimaryFiringGripCanonical("invalid-model-registration");
            weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
            clearStableAuthoredSupportGripSnapshot();
            endSession("invalid-model-registration");
            return;
        }
        auto authoredLookup = nativeSeat.lookup;
        const RE::NiPoint3& modelDisplacement = nativeSeat.modelDisplacement;
        const bool compiledMinigunFiringSeat = nativeSeat.compiledMinigun;
        const RE::NiTransform& fixedFiringHandInWeapon = nativeSeat.rightHandWeaponLocal;
        const bool harvestedRelationAvailable = nativeSeat.harvested();
        const auto& userOffset = nativeSeat.userOffset;
        const bool userSeat = nativeSeat.userSeat;
        const bool fixedFiringSeat = nativeSeat.fixedSeat();
        const bool holdingGripsApply = !userOffset || userOffset->keepsHandPose;
        const auto* customRight = holdingGripsApply
            ? holding_grips::find(input.weapon, input.weaponNode, false, input.weaponGenerationKey, input.inPowerArmor)
            : nullptr;
        const auto* customLeft = holdingGripsApply
            ? holding_grips::find(input.weapon, input.weaponNode, true, input.weaponGenerationKey, input.inPowerArmor)
            : nullptr;
        const auto mirrorPlane = input.holdingMirrorOffsets.plane(input.meleeWeapon);
        RE::NiTransform customRightWrist{};
        RE::NiTransform customLeftWrist{};
        if (customRight &&
            !weapon_grip_seat::customWrist(nativeSeat, *customRight, false, mirrorPlane, customRightWrist)) {
            customRight = nullptr;
        }
        if (customLeft && !weapon_grip_seat::customWrist(nativeSeat, *customLeft, true, mirrorPlane, customLeftWrist)) {
            customLeft = nullptr;
        }
        const RE::NiTransform nativeRightHandInWeapon = nativeSeat.rightHandWeaponLocal;
        const RE::NiTransform& selectedRightHandInWeapon = customRight ? customRightWrist : nativeRightHandInWeapon;
        const auto* rightFingerPose = harvestedRelationAvailable && authoredLookup.rightFiringFingerPose.complete()
            ? &authoredLookup.rightFiringFingerPose
            : nullptr;
        if (rightFingerPose && _mirroredFingerPoseCaptureSequence != authoredLookup.captureSequence) {
            _mirroredLeftFingerPose = {};
            _mirroredFingerPoseValid = weapon_grip_seat::mirrorFingerPose(*rightFingerPose, _mirroredLeftFingerPose);
            _mirroredFingerPoseCaptureSequence = authoredLookup.captureSequence;
            if (!_mirroredFingerPoseValid && !_fingerMirrorFailureLogged) {
                ROCK_LOG_WARN(Animation,
                    "Authored primary firing grip could not mirror exact native-idle finger pose for left firing "
                    "weaponKey=0x{:X} capture={}",
                    currentWeaponKey, authoredLookup.captureSequence);
                _fingerMirrorFailureLogged = true;
            }
        }
        const auto* leftFingerPose = rightFingerPose && _mirroredFingerPoseValid ? &_mirroredLeftFingerPose : nullptr;
        weaponAuthority.setHoldingGripInputs(nativeRightHandInWeapon, customLeft ? &customLeftWrist : nullptr,
            customRight != nullptr);
        if (customLeft)
            leftFingerPose = &customLeft->fingers;
        if (customRight) {
            authoredLookup.rightHandWeaponLocal = customRightWrist;
            rightFingerPose = &customRight->fingers;
        }

        const bool librarySupportAuthoritative = harvestedRelationAvailable && authoredLookup.hasSupportRelation &&
            authored_weapon_grip_library::isNativeIdleAuthority(authoredLookup.supportSource) &&
            authoredLookup.supportCaptureSequence != 0 && authoredLookup.supportFingerPose.complete();
        const auto publishLibraryAuthoredSupportCandidate = [&]() {
            if (harvestedRelationAvailable && authoredLookup.supportPoseAbsent &&
                authored_weapon_grip_library::isNativeIdleAuthority(authoredLookup.source)) {
                _stableAuthoredSupportGrip = {};
                return weaponAuthority.setAuthoredSupportGripAbsent(input.weaponNode, input.weaponGenerationKey,
                    authoredLookup.captureSequence);
            }
            if (!librarySupportAuthoritative || !input.weaponNode || input.weaponGenerationKey == 0) {
                return false;
            }
            RE::NiTransform supportHandWeaponLocal = authoredLookup.supportHandWeaponLocal;
            if (userOffset) {
                supportHandWeaponLocal.scale /= userOffset->weaponScale();
            }
            return weaponAuthority.setAuthoredSupportGripCandidate(input.weaponNode, supportHandWeaponLocal,
                authoredLookup.supportFingerPose.localTransforms,
                authoredLookup.supportFingerPose.enabledMask, input.weaponGenerationKey,
                authoredLookup.supportCaptureSequence);
        };
        if (userOffset) {
            clearStableAuthoredSupportGripSnapshot();
            _liveSupportWitness = {};
        }
        bool librarySupportPublished = publishLibraryAuthoredSupportCandidate();
        if (userOffset && !librarySupportPublished) {
            (void)weaponAuthority.setAuthoredSupportGripAbsent(input.weaponNode, input.weaponGenerationKey,
                authoredLookup.captureSequence != 0 ? authoredLookup.captureSequence
                                                    : (std::max<std::uint64_t>)(_supportCaptureSequenceFloor, 1));
            librarySupportPublished = true;
        }
        const auto traceLiveSupportAgainstLibrary = [&]() {
            RE::NiTransform liveSupportHandInWeapon{};
            std::array<RE::NiTransform, 15> liveFingerLocals{};
            std::uint16_t liveFingerMask = 0;
            std::uint64_t liveCaptureSequence = 0;
            if (!supportCaptureStatus.valid || supportCaptureStatus.captureSequence <= _supportCaptureSequenceFloor ||
                !authored_weapon_grip_capture::tryResolveAuthoredSupportGrip(input.weaponNode, liveSupportHandInWeapon,
                    liveFingerLocals, liveFingerMask, liveCaptureSequence)) {
                return;
            }
            liveSupportHandInWeapon =
                vanilla_weapon_grip_frame::translateGrip(liveSupportHandInWeapon, modelDisplacement);
            ROCK_LOG_SAMPLE_DEBUG(Animation, 2000,
                "Authored support library-vs-live trace weaponKey=0x{:X} libraryT=({:.3f},{:.3f},{:.3f}) "
                "liveT=({:.3f},{:.3f},{:.3f}) deltaT={:.3f}gu valueMatch={}",
                currentWeaponKey, authoredLookup.supportHandWeaponLocal.translate.x,
                authoredLookup.supportHandWeaponLocal.translate.y, authoredLookup.supportHandWeaponLocal.translate.z,
                liveSupportHandInWeapon.translate.x, liveSupportHandInWeapon.translate.y,
                liveSupportHandInWeapon.translate.z,
                translationDistance(authoredLookup.supportHandWeaponLocal, liveSupportHandInWeapon),
                authored_weapon_grip_authority_policy::handRelationValueMatches(authoredLookup.supportHandWeaponLocal,
                    liveSupportHandInWeapon)
                    ? "yes"
                    : "no");
        };

        const auto supportCaptureFailureReason = static_cast<std::uint32_t>(supportCaptureStatus.failureReason);
        if (!supportCaptureStatus.valid) {
            const bool captureFailed = supportCaptureStatus.failureReason !=
                authored_weapon_grip_capture::AuthoredSupportGripCaptureFailureReason::None;
            if (captureFailed &&
                (!_supportCaptureFailureLogged || supportCaptureFailureReason != _supportCaptureFailureReasonLogged ||
                    supportCaptureStatus.invalidOrMissingFingerMask != _supportCaptureFailureMaskLogged)) {
                ROCK_LOG_WARN(Animation,
                    "Live authored support grip capture unavailable weaponKey=0x{:X} reason={} secondaryPass={} "
                    "capture={} fingerMask=0x{:04X} libraryFound={} librarySupport={} stableSupportCurrent={}",
                    currentWeaponKey,
                    authored_weapon_grip_capture::authoredSupportGripCaptureFailureReasonName(
                        supportCaptureStatus.failureReason),
                    supportCaptureStatus.secondaryPassSequence, supportCaptureStatus.captureSequence,
                    supportCaptureStatus.invalidOrMissingFingerMask, authoredLookup.found,
                    authoredLookup.hasSupportRelation,
                    _stableAuthoredSupportGrip.valid &&
                        _stableAuthoredSupportGrip.weaponNodeIdentity == input.weaponNode &&
                        _stableAuthoredSupportGrip.weaponOwnershipKey == input.weaponOwnershipKey);
                _supportCaptureFailureReasonLogged = supportCaptureFailureReason;
                _supportCaptureFailureMaskLogged = supportCaptureStatus.invalidOrMissingFingerMask;
                _supportCaptureFailureLogged = true;
            }
        } else {
            _supportCaptureFailureLogged = false;
        }

        const auto publishLiveAuthoredSupportCandidate = [&](const std::uint64_t primaryGripCaptureSequence,
                                                             const RE::NiTransform& canonicalHandWeaponLocal) {
            RE::NiTransform authoredSupportHandInWeapon{};
            std::array<RE::NiTransform, 15> authoredSupportFingerLocals{};
            std::uint16_t authoredSupportFingerMask = 0;
            std::uint64_t authoredSupportCaptureSequence = 0;
            if (!supportCaptureStatus.valid || supportCaptureStatus.captureSequence <= _supportCaptureSequenceFloor ||
                !authored_weapon_grip_capture::tryResolveAuthoredSupportGrip(input.weaponNode,
                    authoredSupportHandInWeapon, authoredSupportFingerLocals, authoredSupportFingerMask,
                    authoredSupportCaptureSequence) ||
                authoredSupportCaptureSequence <= _supportCaptureSequenceFloor) {
                return false;
            }

            const auto rawSupportHandInWeapon = authoredSupportHandInWeapon;
            authoredSupportHandInWeapon =
                vanilla_weapon_grip_frame::translateGrip(authoredSupportHandInWeapon, modelDisplacement);
            if (!weaponAuthority.setAuthoredSupportGripCandidate(input.weaponNode, authoredSupportHandInWeapon,
                    authoredSupportFingerLocals, authoredSupportFingerMask, input.weaponGenerationKey,
                    authoredSupportCaptureSequence)) {
                return false;
            }

            const bool valueMatchesAnchor = _liveSupportWitness.agreeingFrames != 0 &&
                authored_weapon_grip_authority_policy::handRelationValueMatches(
                    _liveSupportWitness.anchorHandWeaponLocal, authoredSupportHandInWeapon);
            _liveSupportWitness.agreeingFrames =
                authored_weapon_grip_capture_policy::advanceStableAuthoredSupportCaptureWitness(
                    _liveSupportWitness.agreeingFrames, valueMatchesAnchor);
            if (!valueMatchesAnchor) {
                _liveSupportWitness.anchorHandWeaponLocal = authoredSupportHandInWeapon;
            }
            if (!authored_weapon_grip_capture_policy::stableAuthoredSupportCaptureConverged(
                    _liveSupportWitness.agreeingFrames)) {
                return true;
            }

            _stableAuthoredSupportGrip = StableAuthoredSupportGripSnapshot{
                .weaponNodeIdentity = input.weaponNode,
                .handWeaponLocal = authoredSupportHandInWeapon,
                .fingerLocalTransforms = authoredSupportFingerLocals,
                .fingerLocalTransformMask = authoredSupportFingerMask,
                .weaponOwnershipKey = currentWeaponKey,
                .weaponGenerationKey = input.weaponGenerationKey,
                .weaponInstanceContentKey = input.weaponInstanceContentKey,
                .primaryGripCaptureSequence = primaryGripCaptureSequence,
                .supportCaptureSequence = authoredSupportCaptureSequence,
                .canonicalHandWeaponLocal = canonicalHandWeaponLocal,
                .inPowerArmor = input.inPowerArmor,
                .weaponInstanceContentKnown = input.weaponInstanceContentKnown,
                .valid = true,
            };
            if (input.weaponInstanceContentKnown) {
                authored_weapon_grip_library::FiringFingerPose supportPose{};
                supportPose.localTransforms = authoredSupportFingerLocals;
                supportPose.enabledMask = authoredSupportFingerMask;
                (void)authored_weapon_grip_library::publishSupportRelation(input.weapon, variant, input.inPowerArmor,
                    rawSupportHandInWeapon, supportPose, authoredSupportCaptureSequence,
                    authored_weapon_grip_library::CaptureSource::LiveEquippedGraph);
            }
            return true;
        };

        const auto canonicalRelationMatchesSnapshot = [&](const std::uint64_t primaryGripCaptureSequence,
                                                          const RE::NiTransform& currentCanonical) {
            const auto& stable = _stableAuthoredSupportGrip;
            if (primaryGripCaptureSequence == 0 || stable.primaryGripCaptureSequence == 0) {
                return false;
            }
            return primaryGripCaptureSequence == stable.primaryGripCaptureSequence ||
                authored_weapon_grip_authority_policy::handRelationValueMatches(stable.canonicalHandWeaponLocal,
                    currentCanonical);
        };

        const auto rebindStableAuthoredSupportCandidate = [&](const std::uint64_t primaryGripCaptureSequence,
                                                              const RE::NiTransform& currentCanonical) {
            auto& stable = _stableAuthoredSupportGrip;
            if (!authored_weapon_grip_capture_policy::shouldRebindStableAuthoredSupportGrip(
                    authored_weapon_grip_capture_policy::StableAuthoredSupportGripRebindInput{
                        .snapshotValid = stable.valid,
                        .weaponNodeValid = input.weaponNode != nullptr,
                        .weaponNodeMatches = stable.weaponNodeIdentity == input.weaponNode,
                        .currentWeaponOwnershipKey = currentWeaponKey,
                        .snapshotWeaponOwnershipKey = stable.weaponOwnershipKey,
                        .currentWeaponGenerationKey = input.weaponGenerationKey,
                        .snapshotWeaponGenerationKey = stable.weaponGenerationKey,
                        .currentWeaponInstanceContentKnown = input.weaponInstanceContentKnown,
                        .snapshotWeaponInstanceContentKnown = stable.weaponInstanceContentKnown,
                        .currentWeaponInstanceContentKey = input.weaponInstanceContentKey,
                        .snapshotWeaponInstanceContentKey = stable.weaponInstanceContentKey,
                        .canonicalRelationMatches =
                            canonicalRelationMatchesSnapshot(primaryGripCaptureSequence, currentCanonical),
                        .powerArmorMatches = stable.inPowerArmor == input.inPowerArmor,
                        .snapshotSupportGripCaptureSequence = stable.supportCaptureSequence,
                        .snapshotFingerLocalTransformMask = stable.fingerLocalTransformMask,
                    })) {
                return false;
            }

            const std::uint64_t previousGeneration = stable.weaponGenerationKey;
            stable.weaponGenerationKey = input.weaponGenerationKey;
            ROCK_LOG_INFO(Animation,
                "Authored left-carry support snapshot rebound across same-content generation old=0x{:X} new=0x{:X} "
                "weaponKey=0x{:X} content=0x{:X}",
                previousGeneration, stable.weaponGenerationKey, currentWeaponKey, stable.weaponInstanceContentKey);
            return true;
        };

        const auto adoptStableAuthoredSupportCandidate = [&](const std::uint64_t primaryGripCaptureSequence,
                                                             const RE::NiTransform& currentCanonical) {
            auto& stable = _stableAuthoredSupportGrip;
            if (stable.weaponNodeIdentity == input.weaponNode && stable.weaponOwnershipKey == currentWeaponKey &&
                stable.weaponGenerationKey == input.weaponGenerationKey) {
                return false;
            }
            if (!authored_weapon_grip_capture_policy::shouldAdoptStableAuthoredSupportGrip(
                    authored_weapon_grip_capture_policy::StableAuthoredSupportGripAdoptInput{
                        .snapshotValid = stable.valid,
                        .weaponNodeValid = input.weaponNode != nullptr,
                        .currentWeaponOwnershipKey = currentWeaponKey,
                        .currentWeaponGenerationKey = input.weaponGenerationKey,
                        .currentWeaponInstanceContentKnown = input.weaponInstanceContentKnown,
                        .snapshotWeaponInstanceContentKnown = stable.weaponInstanceContentKnown,
                        .currentWeaponInstanceContentKey = input.weaponInstanceContentKey,
                        .snapshotWeaponInstanceContentKey = stable.weaponInstanceContentKey,
                        .canonicalRelationMatches =
                            canonicalRelationMatchesSnapshot(primaryGripCaptureSequence, currentCanonical),
                        .powerArmorMatches = stable.inPowerArmor == input.inPowerArmor,
                        .snapshotSupportGripCaptureSequence = stable.supportCaptureSequence,
                        .snapshotFingerLocalTransformMask = stable.fingerLocalTransformMask,
                    })) {
                return false;
            }

            stable.weaponNodeIdentity = input.weaponNode;
            stable.weaponOwnershipKey = currentWeaponKey;
            stable.weaponGenerationKey = input.weaponGenerationKey;
            stable.primaryGripCaptureSequence = primaryGripCaptureSequence;
            stable.canonicalHandWeaponLocal = currentCanonical;
            ROCK_LOG_INFO(Animation,
                "Authored support snapshot adopted across weapon boundary weaponKey=0x{:X} generation=0x{:X} "
                "content=0x{:X} canonical={}",
                currentWeaponKey, stable.weaponGenerationKey, stable.weaponInstanceContentKey,
                primaryGripCaptureSequence);
            return true;
        };

        const auto seedStableAuthoredSupportFromLibrary = [&](const std::uint64_t primaryGripCaptureSequence,
                                                              const RE::NiTransform& currentCanonical) {
            const auto& stable = _stableAuthoredSupportGrip;
            const bool snapshotOwnsCurrentContent = stable.valid && stable.weaponInstanceContentKnown &&
                input.weaponInstanceContentKnown && stable.weaponInstanceContentKey == input.weaponInstanceContentKey;
            if (snapshotOwnsCurrentContent || !authoredLookup.found || !authoredLookup.hasSupportRelation ||
                !input.weaponNode || currentWeaponKey == 0 || input.weaponGenerationKey == 0 ||
                primaryGripCaptureSequence == 0 || !input.weaponInstanceContentKnown ||
                authoredLookup.supportCaptureSequence == 0 || !authoredLookup.supportFingerPose.complete()) {
                return false;
            }

            _stableAuthoredSupportGrip = StableAuthoredSupportGripSnapshot{
                .weaponNodeIdentity = input.weaponNode,
                .handWeaponLocal = authoredLookup.supportHandWeaponLocal,
                .fingerLocalTransforms = authoredLookup.supportFingerPose.localTransforms,
                .fingerLocalTransformMask = authoredLookup.supportFingerPose.enabledMask,
                .weaponOwnershipKey = currentWeaponKey,
                .weaponGenerationKey = input.weaponGenerationKey,
                .weaponInstanceContentKey = input.weaponInstanceContentKey,
                .primaryGripCaptureSequence = primaryGripCaptureSequence,
                .supportCaptureSequence = authoredLookup.supportCaptureSequence,
                .canonicalHandWeaponLocal = currentCanonical,
                .inPowerArmor = input.inPowerArmor,
                .weaponInstanceContentKnown = true,
                .valid = true,
            };
            ROCK_LOG_INFO(Animation,
                "Authored support snapshot seeded from library weaponKey=0x{:X} generation=0x{:X} content=0x{:X} "
                "supportCapture={}",
                currentWeaponKey, input.weaponGenerationKey, input.weaponInstanceContentKey,
                authoredLookup.supportCaptureSequence);
            return true;
        };

        const auto publishStableAuthoredSupportCandidate = [&](const std::uint64_t primaryGripCaptureSequence,
                                                               const RE::NiTransform& currentCanonical) {
            const auto& stable = _stableAuthoredSupportGrip;
            if (!authored_weapon_grip_capture_policy::shouldReuseStableAuthoredSupportGrip(
                    authored_weapon_grip_capture_policy::StableAuthoredSupportGripReuseInput{
                        .snapshotValid = stable.valid,
                        .weaponNodeValid = input.weaponNode != nullptr,
                        .weaponNodeMatches = stable.weaponNodeIdentity == input.weaponNode,
                        .currentWeaponOwnershipKey = currentWeaponKey,
                        .snapshotWeaponOwnershipKey = stable.weaponOwnershipKey,
                        .currentWeaponGenerationKey = input.weaponGenerationKey,
                        .snapshotWeaponGenerationKey = stable.weaponGenerationKey,
                        .canonicalRelationMatches =
                            canonicalRelationMatchesSnapshot(primaryGripCaptureSequence, currentCanonical),
                        .powerArmorMatches = stable.inPowerArmor == input.inPowerArmor,
                        .snapshotSupportGripCaptureSequence = stable.supportCaptureSequence,
                        .snapshotFingerLocalTransformMask = stable.fingerLocalTransformMask,
                    })) {
                return false;
            }

            return weaponAuthority.setAuthoredSupportGripCandidate(input.weaponNode, stable.handWeaponLocal,
                stable.fingerLocalTransforms, stable.fingerLocalTransformMask, stable.weaponGenerationKey,
                stable.supportCaptureSequence);
        };

        const bool supportOnlyCarry = weaponAuthority.isFiringGripDetached();
        if (input.rockFiringHandIsLeft || supportOnlyCarry || input.pendingLeftFiringGrip) {
            const bool canonicalReady = input.runtimeInitialized && input.visualAuthorityAvailable &&
                input.localSkeletonReady && !input.menuBlocking && !input.compatibilityBlocking && input.weaponDrawn &&
                (input.weaponVisible || input.equippedWeaponTransitionActive) && currentWeaponKey != 0 &&
                input.weaponGenerationKey != 0 && harvestedRelationAvailable && rightFingerPose && leftFingerPose;
            if (input.pendingLeftFiringGrip) {
                ROCK_LOG_SAMPLE_INFO(Weapon, 1000,
                    "Pending left firing canonical formID={:08X} ownership={:016X} generation={:016X} ready={} "
                    "rightHolding={} drawn={} visible={} transition={} harvested={} fingers=({},{}) runtime=({},{},{}) "
                    "blocked=({},{})",
                    _weaponFormId, currentWeaponKey, input.weaponGenerationKey, canonicalReady,
                    input.primaryHandHoldingObject, input.weaponDrawn, input.weaponVisible,
                    input.equippedWeaponTransitionActive, harvestedRelationAvailable, rightFingerPose != nullptr,
                    leftFingerPose != nullptr, input.runtimeInitialized, input.visualAuthorityAvailable,
                    input.localSkeletonReady, input.menuBlocking, input.compatibilityBlocking);
            }
            if (canonicalReady) {
                if (weaponAuthority.setAuthoredPrimaryFiringGripCanonical(input.weaponNode, selectedRightHandInWeapon,
                        input.weaponGenerationKey, currentWeaponKey,
                        input.weaponInstanceContentKnown ? input.weaponInstanceContentKey : 0,
                        authoredLookup.captureSequence, rightFingerPose, leftFingerPose)) {
                    _canonicalPublishFailureLogged = false;
                    if (input.rockFiringHandIsLeft && !supportOnlyCarry) {
                        (void)weaponAuthority.publishAuthoredPrimaryFiringGripFingerPose(true);
                    }
                } else if (!_canonicalPublishFailureLogged) {
                    ROCK_LOG_WARN(Animation,
                        "Authored primary firing grip could not bind manual-carry canonical weaponKey=0x{:X} "
                        "generation=0x{:X} capture={}",
                        currentWeaponKey, input.weaponGenerationKey, authoredLookup.captureSequence);
                    _canonicalPublishFailureLogged = true;
                }
                bool stableSupportPublished = librarySupportPublished;
                if (!stableSupportPublished) {
                    (void)rebindStableAuthoredSupportCandidate(authoredLookup.captureSequence,
                        selectedRightHandInWeapon);
                    stableSupportPublished = publishStableAuthoredSupportCandidate(authoredLookup.captureSequence,
                        selectedRightHandInWeapon);
                }
                if (!stableSupportPublished &&
                    adoptStableAuthoredSupportCandidate(authoredLookup.captureSequence, selectedRightHandInWeapon)) {
                    stableSupportPublished = publishStableAuthoredSupportCandidate(authoredLookup.captureSequence,
                        selectedRightHandInWeapon);
                }
                if (!stableSupportPublished &&
                    seedStableAuthoredSupportFromLibrary(authoredLookup.captureSequence, selectedRightHandInWeapon)) {
                    stableSupportPublished = publishStableAuthoredSupportCandidate(authoredLookup.captureSequence,
                        selectedRightHandInWeapon);
                }
                if (!stableSupportPublished) {
                    const auto& stable = _stableAuthoredSupportGrip;
                    ROCK_LOG_SAMPLE_WARN(Animation, 2000,
                        "Authored manual-carry support snapshot unavailable weaponKey=0x{:X} generation=0x{:X} "
                        "canonical={} stable=(valid={} nodeMatch={} ownership=0x{:X} generation=0x{:X} canonical={} "
                        "support={})",
                        currentWeaponKey, input.weaponGenerationKey, authoredLookup.captureSequence, stable.valid,
                        stable.weaponNodeIdentity == input.weaponNode, stable.weaponOwnershipKey,
                        stable.weaponGenerationKey, stable.primaryGripCaptureSequence, stable.supportCaptureSequence);
                }
            }
            endSession(supportOnlyCarry           ? "support-carry-canonical-only"
                    : input.pendingLeftFiringGrip ? "pending-left-firing-canonical-only"
                                                  : "physical-left-firing-canonical-only");
            return;
        }

        const authored_weapon_grip_capture_policy::AuthoredPrimaryFiringGripEligibility eligibility{
            .runtimeInitialized = input.runtimeInitialized,
            .visualAuthorityAvailable = input.visualAuthorityAvailable,
            .localSkeletonReady = input.localSkeletonReady,
            .menuBlocking = input.menuBlocking,
            .compatibilityBlocking = input.compatibilityBlocking,
            .weaponDrawn = input.weaponDrawn,
            .weaponVisible = input.weaponVisible,
            .equippedWeaponTransitionActive = input.equippedWeaponTransitionActive,
            .weaponKeyValid = currentWeaponKey != 0,
            .captureValid = harvestedRelationAvailable || captureStatus.valid,
            .captureNewerThanWeaponBoundary =
                harvestedRelationAvailable || captureStatus.captureSequence > _captureSequenceFloor,
            .nativeReloadAuthorityActive = input.nativeReloadAuthorityActive,
            .conflictingWeaponTransformAuthorityActive = input.conflictingWeaponTransformAuthorityActive,
            .weaponVisualReturnActive = input.weaponVisualReturnActive,
            .primaryHandHoldingObject = input.primaryHandHoldingObject,
            .rockFiringHandIsLeft = input.rockFiringHandIsLeft,
        };
        const auto authoredDecision =
            authored_weapon_grip_capture_policy::evaluateAuthoredPrimaryFiringGrip(eligibility);
        if (authoredDecision.action != authored_weapon_grip_capture_policy::AuthoredPrimaryAction::Apply) {
            const bool retainRequested =
                authoredDecision.action == authored_weapon_grip_capture_policy::AuthoredPrimaryAction::RetainPoseOnly;
            const bool retainedForHandoff = retainRequested &&
                weaponAuthority.retainAuthoredPrimaryFiringGripFingerPoseForHandoff(input.weaponNode,
                    input.weaponGenerationKey, currentWeaponKey);
            if (retainedForHandoff &&
                authoredDecision.reason ==
                    authored_weapon_grip_capture_policy::AuthoredPrimaryDecisionReason::ConflictingWeaponAuthority) {
                if (!librarySupportPublished && authoredLookup.found) {
                    (void)publishStableAuthoredSupportCandidate(authoredLookup.captureSequence,
                        selectedRightHandInWeapon);
                }
            }
            if (!input.rockFiringHandIsLeft && !retainedForHandoff) {
                weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
            }
            endSession(retainRequested && !retainedForHandoff
                    ? "handoff-pose-unavailable"
                    : authored_weapon_grip_capture_policy::authoredPrimaryDecisionReasonName(authoredDecision.reason));
            return;
        }

        RE::NiTransform liveWeaponWorld{};
        RE::NiTransform trackedHandWorld{};
        // Read physical driver, not presented hand (which is ROCK's own output).
        if (!weaponAuthority.tryGetAuthoredPrimaryTrackedFiringHandWorld(trackedHandWorld)) {
            weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
            endSession("physical-hand-frame-unavailable");
            return;
        }
        if (!weaponAuthority.tryGetRightWeaponAimWorld(input.weaponNode->world.scale, liveWeaponWorld) ||
            !transform_math::isNonCollapsedTransform(trackedHandWorld)) {
            weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
            endSession("live-transform-invalid");
            return;
        }

        RE::NiTransform solvedWeaponWorld{};
        RE::NiTransform currentAuthoredHandWorld{};
        RE::NiTransform authoredPrimaryHandInWeapon{};
        RE::NiTransform rawPrimaryHandInWeapon{};
        std::uint64_t resolvedCaptureSequence = 0;
        bool alignmentResolved = false;
        if (harvestedRelationAvailable) {
            authoredPrimaryHandInWeapon = authoredLookup.rightHandWeaponLocal;
            resolvedCaptureSequence = authoredLookup.captureSequence;
            currentAuthoredHandWorld = transform_math::composeTransforms(liveWeaponWorld, authoredPrimaryHandInWeapon);
            alignmentResolved =
                transform_math::isNonCollapsedTransform(authoredPrimaryHandInWeapon) && transform_math::isNonCollapsedTransform(currentAuthoredHandWorld);
        } else {
            alignmentResolved = authored_weapon_grip_capture::tryGetPrimaryFiringGripRelation(input.weaponNode,
                                    authoredPrimaryHandInWeapon, resolvedCaptureSequence) &&
                resolvedCaptureSequence > _captureSequenceFloor;
            if (alignmentResolved) {
                currentAuthoredHandWorld =
                    transform_math::composeTransforms(liveWeaponWorld, authoredPrimaryHandInWeapon);
                alignmentResolved = transform_math::isNonCollapsedTransform(currentAuthoredHandWorld);
            }
        }
        if (alignmentResolved && customRight) {
            authoredPrimaryHandInWeapon = customRightWrist;
            currentAuthoredHandWorld = transform_math::composeTransforms(liveWeaponWorld, authoredPrimaryHandInWeapon);
        } else if (alignmentResolved && fixedFiringSeat) {
            authoredPrimaryHandInWeapon = fixedFiringHandInWeapon;
            currentAuthoredHandWorld = transform_math::composeTransforms(liveWeaponWorld, authoredPrimaryHandInWeapon);
            alignmentResolved = transform_math::isNonCollapsedTransform(currentAuthoredHandWorld);
        }
        if (alignmentResolved && !harvestedRelationAvailable && !fixedFiringSeat) {
            rawPrimaryHandInWeapon = authoredPrimaryHandInWeapon;
            authoredPrimaryHandInWeapon =
                vanilla_weapon_grip_frame::translateGrip(authoredPrimaryHandInWeapon, modelDisplacement);
            if (userOffset && !customRight) {
                authoredPrimaryHandInWeapon = frik_weapon_offsets::seat(*userOffset, authoredPrimaryHandInWeapon);
            }
            currentAuthoredHandWorld = transform_math::composeTransforms(liveWeaponWorld, authoredPrimaryHandInWeapon);
            alignmentResolved = transform_math::isNonCollapsedTransform(currentAuthoredHandWorld);
        }
        if (!alignmentResolved) {
            weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
            endSession("capture-resolution-failed");
            return;
        }

        const bool reversedKnife =
            input.meleeWeapon && input.weapon && knife_reverse_grip::reversed(false, input.weapon->formID);
        const RE::NiTransform presentedPrimaryHandInWeapon = reversedKnife
            ? knife_reverse_grip::reverseSeat(authoredPrimaryHandInWeapon, false, input.holdingMirrorOffsets.z)
            : authoredPrimaryHandInWeapon;
        if (input.meleeWeapon) {
            if (!TwoHandedGrip::tryGetMeleeWeaponAimWorld(false, trackedHandWorld, presentedPrimaryHandInWeapon,
                    input.weaponNode->world.scale, liveWeaponWorld)) {
                weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
                endSession("melee-authored-aim-invalid");
                return;
            }
            currentAuthoredHandWorld = transform_math::composeTransforms(liveWeaponWorld, presentedPrimaryHandInWeapon);
        }

        // Guard against mid-equip/workbench weapon nodes sitting thousands of gu away.
        constexpr float kMaxPlausibleHandMismatchGameUnits = 50.0f;
        const float liveHandMismatch = translationDistance(trackedHandWorld, currentAuthoredHandWorld);
        if (!(liveHandMismatch <= kMaxPlausibleHandMismatchGameUnits)) {
            ROCK_LOG_SAMPLE_WARN(Animation, 1000,
                "Authored primary firing grip suspended on implausible hand mismatch weaponKey=0x{:X} "
                "mismatch={:.1f}gu bound={:.1f}gu",
                currentWeaponKey, liveHandMismatch, kMaxPlausibleHandMismatchGameUnits);
            weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
            endSession("authored-hand-mismatch-implausible");
            return;
        }

        const RE::NiPoint3 authoredGripWeaponLocal =
            computeGrabPalmPointWorldFromHandBasis(presentedPrimaryHandInWeapon, false);
        const RE::NiPoint3 trackedPalmWorld = computeGrabPalmPointWorldFromHandBasis(trackedHandWorld, false);
        solvedWeaponWorld = authored_weapon_grip_capture_policy::resolveAuthoredPrimaryWeaponWorldPositionOnly(
            liveWeaponWorld, authoredGripWeaponLocal, trackedPalmWorld,
            [](const RE::NiTransform& transform, const RE::NiPoint3& point) {
                return transform_math::localPointToWorld(transform, point);
            });
        if (!transform_math::isNonCollapsedTransform(solvedWeaponWorld)) {
            weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
            endSession("position-only-alignment-invalid");
            return;
        }

        const RE::NiTransform solvedFiringHandWorld =
            transform_math::composeTransforms(solvedWeaponWorld, presentedPrimaryHandInWeapon);
        if (!transform_math::isNonCollapsedTransform(solvedFiringHandWorld)) {
            weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
            endSession("position-only-hand-target-invalid");
            return;
        }

        RE::NiTransform presentedWeaponWorld = solvedWeaponWorld;
        RE::NiTransform presentedFiringHandWorld = solvedFiringHandWorld;
        if (!input.meleeWeapon) {
            (void)weaponAuthority.resolveDrawPresentationBlend(_weaponFormId, false, liveWeaponWorld, trackedHandWorld,
                presentedWeaponWorld, presentedFiringHandWorld);
        }
        (void)weaponAuthority.resolveFiringHandoffBlend(false, presentedWeaponWorld, presentedFiringHandWorld);
        if (!weaponAuthority.applyAuthoredPrimaryGripWeaponAlignment(input.weaponNode, presentedWeaponWorld,
                presentedFiringHandWorld, input.weaponGenerationKey)) {
            if (!_applyFailureLogged) {
                ROCK_LOG_WARN(Animation,
                    "Authored primary firing grip could not apply weapon alignment weaponKey=0x{:X} capture={}",
                    currentWeaponKey, resolvedCaptureSequence);
                _applyFailureLogged = true;
            }
            weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
            endSession("weapon-alignment-failed");
            return;
        }

        if (!weaponAuthority.setAuthoredPrimaryFiringGripCanonical(input.weaponNode, authoredPrimaryHandInWeapon,
                input.weaponGenerationKey, currentWeaponKey,
                input.weaponInstanceContentKnown ? input.weaponInstanceContentKey : 0, resolvedCaptureSequence,
                rightFingerPose, leftFingerPose)) {
            if (!_canonicalPublishFailureLogged) {
                ROCK_LOG_WARN(Animation,
                    "Authored primary firing grip could not publish mirrored-left canonical weaponKey=0x{:X} "
                    "generation=0x{:X} capture={}",
                    currentWeaponKey, input.weaponGenerationKey, resolvedCaptureSequence);
                _canonicalPublishFailureLogged = true;
            }
            weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
        } else {
            _canonicalPublishFailureLogged = false;
            if (rightFingerPose) {
                (void)weaponAuthority.publishAuthoredPrimaryFiringGripFingerPose(false);
            } else {
                weaponAuthority.clearAuthoredPrimaryFiringGripFingerPose();
            }
        }

        bool authoredLibraryEntryAvailable = !fixedFiringSeat && harvestedRelationAvailable;
        if (!fixedFiringSeat && !harvestedRelationAvailable) {
            authoredLibraryEntryAvailable = authored_weapon_grip_library::publishResolvedVariant(input.weapon, variant,
                input.inPowerArmor, rawPrimaryHandInWeapon, resolvedCaptureSequence,
                authored_weapon_grip_library::CaptureSource::LiveEquippedGraph);
        }
        if (!fixedFiringSeat && !authoredLibraryEntryAvailable) {
            if (!_libraryPublishFailureLogged) {
                ROCK_LOG_WARN(Animation,
                    "Authored primary firing grip could not publish loose-weapon relation weaponKey=0x{:X} capture={}",
                    currentWeaponKey, resolvedCaptureSequence);
                _libraryPublishFailureLogged = true;
            }
        } else {
            _libraryPublishFailureLogged = false;
        }

        if (!reversedKnife && !userOffset) {
            const RE::NiTransform rightPositionOnlyHandWeaponLocal =
                transform_math::composeTransforms(transform_math::invertTransform(solvedWeaponWorld), trackedHandWorld);
            const RE::NiPoint3 cachedPositionOnlyGripWeaponLocal =
                computeGrabPalmPointWorldFromHandBasis(rightPositionOnlyHandWeaponLocal, false);
            const float positionOnlyHoldGripErrorTolerance =
                authored_weapon_grip_capture_policy::positionOnlyHoldGripErrorTolerance(
                    (std::max)({ std::fabs(solvedWeaponWorld.translate.x), std::fabs(solvedWeaponWorld.translate.y),
                        std::fabs(solvedWeaponWorld.translate.z), std::fabs(trackedHandWorld.translate.x),
                        std::fabs(trackedHandWorld.translate.y), std::fabs(trackedHandWorld.translate.z) }));
            const float positionOnlyHoldGripError =
                vector_math::distance(cachedPositionOnlyGripWeaponLocal, authoredGripWeaponLocal);
            const bool positionOnlyHoldValid = transform_math::isNonCollapsedTransform(rightPositionOnlyHandWeaponLocal) &&
                std::isfinite(positionOnlyHoldGripError) &&
                positionOnlyHoldGripError <= positionOnlyHoldGripErrorTolerance;
            const bool positionOnlyHoldPublished = compiledMinigunFiringSeat ||
                (authoredLibraryEntryAvailable && positionOnlyHoldValid &&
                    authored_weapon_grip_library::publishPositionOnlyHold(input.weapon, input.inPowerArmor,
                        resolvedCaptureSequence, rightPositionOnlyHandWeaponLocal));
            if (!positionOnlyHoldPublished) {
                if (!_positionOnlyHoldPublishFailureLogged) {
                    ROCK_LOG_WARN(Animation,
                        "Authored position-only loose hold publication failed weaponKey=0x{:X} capture={} entry={} "
                        "valid={} gripError={:.4f}gu tolerance={:.4f}gu",
                        currentWeaponKey, resolvedCaptureSequence, authoredLibraryEntryAvailable ? "yes" : "no",
                        positionOnlyHoldValid ? "yes" : "no", positionOnlyHoldGripError,
                        positionOnlyHoldGripErrorTolerance);
                    _positionOnlyHoldPublishFailureLogged = true;
                }
            } else {
                _positionOnlyHoldPublishFailureLogged = false;
                if (!compiledMinigunFiringSeat) {
                    ROCK_LOG_SAMPLE_DEBUG(Animation, 1000,
                        "Authored position-only loose hold cached weaponKey=0x{:X} capture={} gripError={:.4f}gu",
                        currentWeaponKey, resolvedCaptureSequence, positionOnlyHoldGripError);
                }
            }
        }

        _active = true;
        _lastSuspensionReason = {};
        _applyFailureLogged = false;

        const RE::NiPoint3 publishedGripWorld =
            transform_math::localPointToWorld(input.weaponNode->world, authoredGripWeaponLocal);
        ROCK_LOG_SAMPLE_DEBUG(Animation, 1000,
            "Authored position-only trace weaponKey=0x{:X} generation=0x{:X} palmError={:.4f}gu "
            "rotationReadbackMaxDelta={:.7f} scaleDelta={:.7f}",
            currentWeaponKey, input.weaponGenerationKey, vector_math::distance(publishedGripWorld, trackedPalmWorld),
            rotationMatrixMaxDelta(liveWeaponWorld, input.weaponNode->world),
            std::abs(liveWeaponWorld.scale - input.weaponNode->world.scale));

        if (userOffset) {
            // Library relation or support absence was published above.
        } else if (librarySupportPublished) {
            traceLiveSupportAgainstLibrary();
        } else if (!publishLiveAuthoredSupportCandidate(resolvedCaptureSequence, authoredPrimaryHandInWeapon)) {
            bool stableSupportPublished =
                publishStableAuthoredSupportCandidate(resolvedCaptureSequence, authoredPrimaryHandInWeapon);
            if (!stableSupportPublished &&
                adoptStableAuthoredSupportCandidate(resolvedCaptureSequence, authoredPrimaryHandInWeapon)) {
                stableSupportPublished =
                    publishStableAuthoredSupportCandidate(resolvedCaptureSequence, authoredPrimaryHandInWeapon);
            }
            if (!stableSupportPublished &&
                seedStableAuthoredSupportFromLibrary(resolvedCaptureSequence, authoredPrimaryHandInWeapon)) {
                (void)publishStableAuthoredSupportCandidate(resolvedCaptureSequence, authoredPrimaryHandInWeapon);
            }
        }

        if (!_sessionLogged) {
            ROCK_LOG_INFO(Animation,
                "Authored primary firing grip weapon alignment active weaponKey=0x{:X} generation=0x{:X} capture={} "
                "source={} exactFingerPose={} handMismatch={:.3f}gu "
                "weaponCorrection={:.3f}gu originalWeaponT=({:.3f},{:.3f},{:.3f}) "
                "alignedWeaponT=({:.3f},{:.3f},{:.3f}) alignedLocalT=({:.3f},{:.3f},{:.3f}) "
                "mode={} primaryHand=weapon-relative-authored physicalLeftSource=authored-seat-plus-weapon-aim",
                currentWeaponKey, input.weaponGenerationKey, resolvedCaptureSequence,
                userSeat && userOffset->keepsHandPose ? "frik-weapon-offset-rock-hand-pose"
                    : userSeat                   ? "frik-user-weapon-offset"
                    : compiledMinigunFiringSeat  ? "compiled-minigun-frik-seat"
                    : harvestedRelationAvailable ? "native-idle-preharvest"
                                                 : "live-equipped-fallback",
                rightFingerPose ? (leftFingerPose ? "right-and-left" : "right-only") : "fallback",
                translationDistance(trackedHandWorld, currentAuthoredHandWorld),
                translationDistance(liveWeaponWorld, solvedWeaponWorld), liveWeaponWorld.translate.x,
                liveWeaponWorld.translate.y, liveWeaponWorld.translate.z, input.weaponNode->world.translate.x,
                input.weaponNode->world.translate.y, input.weaponNode->world.translate.z,
                input.weaponNode->local.translate.x, input.weaponNode->local.translate.y,
                input.weaponNode->local.translate.z, input.meleeWeapon ? "authored-melee" : "position-only");
            _sessionLogged = true;
        }
    }
}
