#include <chrono>
#include "physics-interaction/weapon/collision/DynamicWeaponCollision.h"
#include "physics-interaction/weapon/grip/TwoHandedGripInternal.h"

namespace rock
{
    bool TwoHandedGrip::canRetainOnSurface() const
    {
        RE::NiTransform pose{};
        return _surfaceSupportRuntime && _session.weaponNode && _session.equippedWeaponOwnershipKey != 0 &&
            _surfaceSupportRuntime->tryGetLatchedSurfacePose(_session.weaponNode, _session.weaponGenerationKey, pose);
    }

    bool TwoHandedGrip::retainOnSurface(const bool releaseBoth)
    {
        RE::NiTransform pose{};
        if (!_surfaceSupportRuntime || !_session.weaponNode ||
            !_surfaceSupportRuntime->tryGetLatchedSurfacePose(_session.weaponNode, _session.weaponGenerationKey, pose))
            return false;
        return retainHandsFree(pose, releaseBoth);
    }

    bool TwoHandedGrip::retainHandsFree(const RE::NiTransform& pose, const bool releaseBoth)
    {
        const auto started = std::chrono::steady_clock::now();
        if (!_session.weaponNode || !isFiniteTransform(pose) || !blockFrikPrimaryWeaponPose())
            return false;
        const char* reason = "bipod-hands-free";

        const bool firingGripReleased = isFiringGripOccupied();
        if (firingGripReleased)
            beginHandVisualReturn(isFiringHandLeft(), reason);
        for (const bool left : { false, true }) {
            if (partGrip(left).active && (releaseBoth || !partGrip(left).attachOnly))
                releasePartGrip(left, reason, true);
            clearPrimaryGripFingerPose(left);
            clearPrimaryGripWorldAuthority(left);
            clearPrimaryDetachVisualAuthority(left);
        }
        clearDynamicSupportAcquisition(reason, true);
        clearSupportInputBaselines(reason);
        clearWeaponVisualReturn(reason, true, false);
        releaseFiringHandWeaponNodeOwnership(_session.weaponNode);
        clearWeaponPoseHandoffBlend(reason, true);
        _firing.persistentCarryActive = false;
        _firing.primaryReleaseIntent = {};
        _firing.primaryReleaseDebounce = {};
        _retainedWeaponWorld = pose;
        const auto previousState = _session.state;
        _session.state = TwoHandedState::SurfaceSupported;
        recordFiringGripDetachedHaptic();
        const bool renderedValid = _visuals.hasLastRenderedWeaponWorld;
        const float poseDelta = renderedValid
            ? dynamic_weapon_collision_policy::translationDeltaGameUnits(_visuals.lastRenderedWeaponWorld, pose)
            : -1.0f;
        const float angleDelta = renderedValid
            ? dynamic_weapon_collision_policy::rotationDeltaDegrees(_visuals.lastRenderedWeaponWorld, pose)
            : -1.0f;
        const bool published = publishHandsFreeWeaponPose(_session.weaponNode, 0.0f);
        ROCK_LOG_INFO(Weapon,
            "Hands-free retained reason={} firingHand={} previousState={} generation={:016X} ownership={:016X} "
            "firingReleased={} handReturn={} poseDelta=({:.3f}gu,{:.3f}deg) published={} transitionMs={:.3f}",
            reason, firingHandName(), static_cast<unsigned>(previousState), _session.weaponGenerationKey,
            _session.equippedWeaponOwnershipKey, firingGripReleased, isHandVisualReturnActive(isFiringHandLeft()),
            poseDelta, angleDelta, published,
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count());
        return true;
    }

    bool TwoHandedGrip::publishHandsFreeWeaponPose(RE::NiNode* weaponNode, const float dt)
    {
        if (!isHandsFreeRetained() || weaponNode != _session.weaponNode ||
            !applyWeaponVisualAuthority(weaponNode, _retainedWeaponWorld))
            return false;
        _lastSolvedWeaponTransform = _retainedWeaponWorld;
        _hasSolvedWeaponTransform = true;
        for (const bool left : { false, true }) {
            if (!partGrip(left).active || !partGrip(left).attachOnly)
                continue;
            RE::NiTransform hand{};
            const auto* tracked = tryGetSolverHandTransform(left, hand) ? &hand : nullptr;
            publishGripHandPoses(left);
            if (!applyPartGripLockedVisual(left, weaponNode, dt, tracked))
                releasePartGrip(left, "retained-operating-visual-lost");
        }
        return true;
    }

    bool TwoHandedGrip::hasAuthoredSupportCarryPair() const noexcept
    {
        const auto describe = [](const WeaponPartGrip& grip) {
            return weapon_part_grip_report_policy::CarryGripInput{
                .active = grip.active,
                .authoredSupportSeat = grip.authoredRole == loose_weapon_authored_grab_policy::Role::Support,
                .providerAuthorityActive = grip.providerPartAuthority.active,
                .attachOnly = grip.attachOnly,
            };
        };
        return isPartCarryActive() &&
            weapon_part_grip_report_policy::usesAuthoredSupportCarryPair(describe(partGrip(true)),
                describe(partGrip(false)));
    }

    bool TwoHandedGrip::handoffAuthoredSupportCarry(const bool releasingHandIsLeft)
    {
        if (!hasAuthoredSupportCarryPair() || _partCarry.pivotIsLeft != releasingHandIsLeft) {
            return true;
        }

        const bool nextCarrierIsLeft = !releasingHandIsLeft;
        SupportInputBaselineState baseline{};
        const char* failure = nullptr;
        if (!tryBuildPartCarryInputBaseline(nextCarrierIsLeft, baseline, failure)) {
            ROCK_LOG_SAMPLE_WARN(Weapon, 1000,
                "TwoHandedGrip: authored support carry handoff deferred hand={} reason={}",
                nextCarrierIsLeft ? "left" : "right", failure);
            return false;
        }

        clearSupportInputBaselines("authored-carry-handoff");
        partGrip(nextCarrierIsLeft).supportInputBaseline = baseline;
        _partCarry.pivotIsLeft = nextCarrierIsLeft;
        _partCarry.gripSeparationWorld = 0.0f;
        _partCarry.lastSolveSource = nullptr;
        _partCarry.driverInWandValid = false;
        clearWeaponPoseHandoffBlend("authored-support-carry-handoff", true);
        ROCK_LOG_INFO(Weapon,
            "TwoHandedGrip: authored support carry handoff from={} to={} poseSource=last-rendered grip={} "
            "generation={:016X}",
            releasingHandIsLeft ? "left" : "right", nextCarrierIsLeft ? "left" : "right",
            partGrip(nextCarrierIsLeft).gripSequence, _session.weaponGenerationKey);
        return true;
    }

    bool TwoHandedGrip::tryBuildPartCarryInputBaseline(const bool carryHandIsLeft,
        SupportInputBaselineState& outBaseline, const char*& outFailureReason) const
    {
        outBaseline = {};
        outFailureReason = "carry-identity-unavailable";

        const WeaponPartGrip& carryGrip = partGrip(carryHandIsLeft);
        if (!_session.weaponNode || _session.weaponGenerationKey == 0 || _session.equippedWeaponOwnershipKey == 0 ||
            !carryGrip.active || !carryGrip.hasHandWeaponLocal) {
            return false;
        }
        if (carryGrip.weaponGenerationKey == 0 || carryGrip.weaponGenerationKey != _session.weaponGenerationKey ||
            carryGrip.gripSequence == 0) {
            outFailureReason = "carry-grip-identity-stale";
            return false;
        }
        if (!_visuals.hasLastRenderedWeaponWorld || !isInvertibleTransform(_visuals.lastRenderedWeaponWorld)) {
            outFailureReason = "no-rendered-frame";
            return false;
        }

        const auto& carryDriver = _scope.currentHandDriverFrames[carryHandIsLeft ? 0u : 1u];
        if (!carryDriver.valid || !isInvertibleTransform(carryDriver.world)) {
            outFailureReason = "no-raw-carry-driver";
            return false;
        }
        RE::NiTransform calibratedCarryDriverWorld = carryDriver.world;
        calibratedCarryDriverWorld.rotate = orthonormalizeStoredRotation(calibratedCarryDriverWorld.rotate);
        if (!isInvertibleTransform(calibratedCarryDriverWorld)) {
            outFailureReason = "invalid-raw-carry-driver";
            return false;
        }

        const RE::NiTransform authoredGripTargetWorld = weapon_visual_authority_math::weaponLocalFrameToWorld(
            _visuals.lastRenderedWeaponWorld, carryGrip.handWeaponLocal);
        RE::NiTransform driverToGripTargetLocal{};
        RE::NiTransform driverToWeaponLocal{};
        if (!isInvertibleTransform(authoredGripTargetWorld) ||
            !weapon_support_acquisition_math::tryCaptureSupportInputBaseline(calibratedCarryDriverWorld,
                authoredGripTargetWorld, driverToGripTargetLocal) ||
            !weapon_support_acquisition_math::tryCaptureSupportInputBaseline(calibratedCarryDriverWorld,
                _visuals.lastRenderedWeaponWorld, driverToWeaponLocal)) {
            outFailureReason = "driver-baseline-capture-failed";
            return false;
        }

        outBaseline = {
            .inputToGripTargetLocal = driverToGripTargetLocal,
            .inputToWeaponLocal = driverToWeaponLocal,
            .weaponWorldAtCapture = _visuals.lastRenderedWeaponWorld,
            .weaponGenerationKey = carryGrip.weaponGenerationKey,
            .equippedWeaponOwnershipKey = _session.equippedWeaponOwnershipKey,
            .gripSequence = carryGrip.gripSequence,
            .supportHandIsLeft = carryHandIsLeft,
            .kind = SupportInputBaselineKind::PartCarry,
            .active = true,
            .firstPublicationPending = true,
        };
        outFailureReason = "driver-calibrated";
        return true;
    }

    bool TwoHandedGrip::transitionToPartCarry()
    {
        if (_session.state == TwoHandedState::PartCarry) {
            return true;
        }

        const bool carryHandIsLeft = isSupportHandLeft();
        SupportInputBaselineState partCarryBaseline{};
        const char* poseHandoffFailure = nullptr;
        if (!tryBuildPartCarryInputBaseline(carryHandIsLeft, partCarryBaseline, poseHandoffFailure)) {
            ROCK_LOG_SAMPLE_WARN(Weapon, 1000,
                "TwoHandedGrip: primary detach deferred; carry pose calibration unavailable hand={} reason={}",
                carryHandIsLeft ? "left" : "right", poseHandoffFailure);
            return false;
        }

        if (!blockFrikPrimaryWeaponPose()) {
            ROCK_LOG_WARN(Weapon,
                "TwoHandedGrip: primary detach skipped because hFRIK primary weapon-pose blocker is unavailable");
            return false;
        }
        clearDynamicSupportAcquisition("transition-to-part-carry", true);
        clearSupportInputBaselines("primary-detach-part-carry");
        beginHandVisualReturn(isFiringHandLeft(), "primary-detach-part-carry");
        clearPrimaryGripFingerPose(isFiringHandLeft());
        clearPrimaryGripWorldAuthority(isFiringHandLeft());
        if (usesLeftFiringCarry()) {
            _firing.leftDampedFollowFrame = {};
            clearLeftFiringSupportReleaseReturn("primary-detach-part-carry");
        }
        _visuals.primaryHandLerp = {};
        WeaponPartGrip& carryGrip = partGrip(carryHandIsLeft);
        carryGrip.visualLerp = {};
        lockPartGripToWeaponRoot(carryHandIsLeft);
        carryGrip.supportInputBaseline = partCarryBaseline;
        _support.rotationBlend = 1.0f;
        _partCarry.pivotIsLeft = carryHandIsLeft;
        _partCarry.detachAuthority = _handlingSettings.detachAuthority;
        _partCarry.gripSeparationWorld = 0.0f;
        _partCarry.lastSolveSource = nullptr;
        _partCarry.driverInWandValid = false;
        clearWeaponPoseHandoffBlend("primary-detach-part-carry", true);
        _session.state = TwoHandedState::PartCarry;
        recordFiringGripDetachedHaptic();
        ROCK_LOG_INFO(Weapon,
            "TwoHandedGrip: firing hand detached; part grips own equipped weapon authority source={} driver={}-raw "
            "poseSource=last-rendered",
            immersive_weapon_policy::authorityName(_handlingSettings.detachAuthority),
            carryHandIsLeft ? "left" : "right");
        return true;
    }

    bool TwoHandedGrip::republishPartCarryWeaponTransform(RE::NiNode* weaponNode)
    {
        if (!isFiringGripDetached() || !_hasSolvedWeaponTransform || !weaponNode) {
            return false;
        }
        return applyWeaponVisualAuthority(weaponNode, _lastSolvedWeaponTransform);
    }

    void TwoHandedGrip::updatePartCarryGrip(RE::NiNode* weaponNode, float dt,
        const EquippedWeaponGripFrameInput& frameInput, const WeaponInteractionContact& leftWeaponContact,
        const WeaponInteractionContact& rightWeaponContact, const WeaponCollision& weaponCollision,
        std::uint64_t currentWeaponGenerationKey, std::uint64_t currentEquippedWeaponOwnershipKey,
        const WeaponInteractionRuntimeState& leftRuntimeState, const WeaponInteractionRuntimeState& rightRuntimeState,
        const WeaponInteractionDecision& supportAcquisitionDecision)
    {
        performance_profiler::ScopedTimer gripStageTimer(performance_profiler::Scope::EquippedGripSolve);
        const bool hadAuthoredSupportPair = hasAuthoredSupportCarryPair();
        const bool supportHandIsLeft = isSupportHandLeft();
        const bool firingHandIsLeft = isFiringHandLeft();
        const WeaponInteractionContact& firingHandContact = firingHandIsLeft ? leftWeaponContact : rightWeaponContact;
        const WeaponInteractionContact& supportHandContact = supportHandIsLeft ? leftWeaponContact : rightWeaponContact;
        const WeaponInteractionRuntimeState& firingRuntimeState =
            firingHandIsLeft ? leftRuntimeState : rightRuntimeState;
        const WeaponInteractionRuntimeState& supportRuntimeState =
            supportHandIsLeft ? leftRuntimeState : rightRuntimeState;
        const bool supportGripHeld = supportHandIsLeft ? frameInput.leftGripHeld : frameInput.rightGripHeld;
        const bool supportHandHoldingObject =
            supportHandIsLeft ? frameInput.leftHandHoldingObject : frameInput.rightHandHoldingObject;
        const bool firingHandHoldingObject =
            firingHandIsLeft ? frameInput.leftHandHoldingObject : frameInput.rightHandHoldingObject;
        const bool supportHandAvailableForAcquisition = supportHandIsLeft ? frameInput.leftHandAvailableForAcquisition
                                                                          : frameInput.rightHandAvailableForAcquisition;
        const bool firingHandAvailableForAcquisition =
            firingHandIsLeft ? frameInput.leftHandAvailableForAcquisition : frameInput.rightHandAvailableForAcquisition;
        const bool authoredProviderAuthorityActive =
            leftRuntimeState.providerPartAuthority.active || rightRuntimeState.providerPartAuthority.active;
        const bool authoredAttachOnlyAuthorityActive =
            weapon_part_grip_report_policy::providerGrabModeIsAttachOnly(leftRuntimeState.providerPartAuthority.active,
                leftRuntimeState.providerPartAuthority.grabMode) ||
            weapon_part_grip_report_policy::providerGrabModeIsAttachOnly(rightRuntimeState.providerPartAuthority.active,
                rightRuntimeState.providerPartAuthority.grabMode) ||
            (partGrip(true).active && partGrip(true).attachOnly) ||
            (partGrip(false).active && partGrip(false).attachOnly);

        struct FiringGripReattachCandidate
        {
            bool isLeft;
            bool eligible;
            bool gripHeld;
            const WeaponInteractionContact* contact;
        };

        const FiringGripReattachCandidate reattachCandidates[2] = {
            { firingHandIsLeft, firingHandIsLeft ? frameInput.leftReattachEligible : frameInput.rightReattachEligible,
                frameInput.primaryGripInput.held, &firingHandContact },
            { supportHandIsLeft, supportHandIsLeft ? frameInput.leftReattachEligible : frameInput.rightReattachEligible,
                supportGripHeld, &supportHandContact },
        };
        firing_grip_reattach_zone_policy::ZoneInput reattachInput{};
        const bool reattachInputValid = tryBuildFiringGripZoneInput(weaponNode, currentWeaponGenerationKey,
            _session.equippedWeaponOwnershipKey, _handlingSettings.firingGripReattachRadiusGameUnits, reattachInput);
        const auto traceReattachRefusal = [&](const FiringGripReattachCandidate& candidate, const char* stage,
                                              const firing_grip_reattach_zone_policy::ZoneResult* zone) {
            if (!candidate.gripHeld)
                return;
            ROCK_LOG_SAMPLE_INFO(Weapon, 250,
                "REATTACH refused hand={} stage={} firingHand={} eligible={} available={} partGrip={} ambidextrous={} "
                "canBegin={} zoneInput={} shape={} inside={} along={:.2f} perp={:.2f} down={:.2f} fwd={:.2f}",
                candidate.isLeft ? "left" : "right", stage, firingHandIsLeft ? "left" : "right", candidate.eligible,
                candidate.isLeft ? frameInput.leftHandAvailableForAcquisition
                                 : frameInput.rightHandAvailableForAcquisition,
                partGrip(candidate.isLeft).active, _handlingSettings.ambidextrousHandoffEnabled,
                canBeginPrimaryOnlyGripForHand(candidate.isLeft), reattachInputValid,
                firing_grip_reattach_zone_policy::shapeName(reattachInput.shape), zone && zone->inside,
                zone ? zone->alongAxisGameUnits : -1.0f, zone ? zone->perpendicularDistanceGameUnits : -1.0f,
                zone ? zone->downGameUnits : 0.0f, zone ? zone->forwardGameUnits : 0.0f);
        };
        for (const FiringGripReattachCandidate& candidate : reattachCandidates) {
            if (candidate.isLeft != firingHandIsLeft &&
                (!_handlingSettings.ambidextrousHandoffEnabled || !canBeginPrimaryOnlyGripForHand(candidate.isLeft))) {
                traceReattachRefusal(candidate, "other-hand-takeover", nullptr);
                continue;
            }
            if (!candidate.eligible || partGrip(candidate.isLeft).active) {
                traceReattachRefusal(candidate, candidate.eligible ? "part-grip-active" : "not-eligible", nullptr);
                continue;
            }
            firing_grip_reattach_zone_policy::ZoneResult reattachZone{};
            if (!reattachInputValid ||
                !tryEvaluateFiringGripZoneForHand(candidate.isLeft, reattachInput, reattachZone)) {
                traceReattachRefusal(candidate, reattachInputValid ? "hand-transform" : "zone-input", nullptr);
                continue;
            }
            _firing.reattachDebugSnapshot.hands[candidate.isLeft ? 0u : 1u].gripHeld = candidate.gripHeld;
            const bool reattachRequested =
                weapon_two_handed_grip_math::shouldReattachFiringGripOnGrab(candidate.gripHeld, reattachZone.inside);
            if (!_firing.reattachHoverInsideZone &&
                weapon_two_handed_grip_math::isFiringGripReattachHoverCandidate(candidate.gripHeld,
                    reattachZone.inside)) {
                _firing.reattachHoverInsideZone = true;
                _firing.reattachHoverHandIsLeft = candidate.isLeft;
                updateFiringGripZoneIndicator(weaponNode, currentWeaponGenerationKey, candidate.isLeft, reattachZone);
            }
            const bool reattached = reattachRequested &&
                tryReattachFiringGrip(candidate.isLeft, weaponNode, *candidate.contact, authoredProviderAuthorityActive,
                    authoredAttachOnlyAuthorityActive);
            if (!reattached)
                traceReattachRefusal(candidate, reattachZone.inside ? "reattach-refused" : "outside-zone",
                    &reattachZone);
            if (reattached) {
                ROCK_LOG_INFO(Weapon,
                    "TwoHandedGrip: firing-grip reattach hand={} source={} shape={} inside={} side={} along={:.2f} "
                    "perp={:.2f} down={:.2f} fwd={:.2f} reach={:.2f} radius={:.2f}",
                    candidate.isLeft ? "left" : "right", "grip-zone",
                    firing_grip_reattach_zone_policy::shapeName(reattachInput.shape),
                    reattachZone.inside ? "yes" : "no", firing_grip_reattach_zone_policy::sideName(reattachZone.side),
                    reattachZone.alongAxisGameUnits, reattachZone.perpendicularDistanceGameUnits,
                    reattachZone.downGameUnits, reattachZone.forwardGameUnits,
                    _handlingSettings.firingGripReattachRadiusGameUnits,
                    _handlingSettings.firingGripReattachCylinderRadiusGameUnits);
                const bool newSupportHandIsLeft = isSupportHandLeft();
                if (partGrip(newSupportHandIsLeft).active) {
                    const RE::NiPoint3 supportGripWorld =
                        resolvePartGripWorld(partGrip(newSupportHandIsLeft), weaponNode);
                    const RE::NiPoint3 firingGripWorld = weaponLocalToWorld(_firing.primaryGripLocal, weaponNode);
                    const RE::NiPoint3 separationDelta = sub(supportGripWorld, firingGripWorld);
                    const float separation = std::sqrt(dot(separationDelta, separationDelta));
                    if (std::isfinite(separation)) {
                        _support.lockedGripSeparationWorld = separation;
                    }
                    if (candidate.isLeft != firingHandIsLeft) {
                        _support.rotationBlend = 0.0f;
                    }
                    _session.state = TwoHandedState::Gripping;
                    _partCarry.detachAuthority = immersive_weapon_policy::DetachAuthority::None;
                    WeaponPartGrip& reattachedSupportGrip = partGrip(newSupportHandIsLeft);
                    if (weapon_support_authority_policy::shouldUseDynamicSupportAcquisition(_session.authorityMode,
                            reattachedSupportGrip.authoredSupportGrip,
                            reattachedSupportGrip.providerPartAuthority.active, reattachedSupportGrip.attachOnly) &&
                        !initializeDynamicSupportBaseline(weaponNode, newSupportHandIsLeft,
                            "part-carry-firing-grip-reattach")) {
                        ROCK_LOG_WARN(Weapon,
                            "TwoHandedGrip: part-carry reattach failed closed because the zero-delta dynamic baseline "
                            "could not be captured");
                        transitionToInactive(false);
                        return;
                    }
                    armWeaponPoseHandoffBlend("firing-grip-reattach");
                    updateFullWeaponAuthorityGrip(weaponNode, dt);
                } else {
                    if (usesNativeRightCarry() && ownsWeaponTransform()) {
                        beginWeaponVisualReturn("part-carry-reattached-primary-only");
                    }
                    const bool primaryOnlyActive = transitionToPrimaryOnly(weaponNode, currentWeaponGenerationKey,
                        currentEquippedWeaponOwnershipKey, "part-carry-reattached-firing-grip");
                    if (primaryOnlyActive && usesLeftFiringCarry()) {
                        (void)solveLeftFiringWeaponCarry(weaponNode, dt);
                    }
                }
                return;
            }
        }

        const auto occupancy = getGripOccupancy();
        const bool allowLastHandDrop = (_handlingSettings.lastGripReleaseDropEnabled || canRetainOnSurface()) &&
            equipped_weapon_drop_policy::canStartAutoDrop(occupancy.left.carriesWeapon(),
                occupancy.right.carriesWeapon(), false);

        const auto gripCarries = [](const WeaponPartGrip& grip) {
            return weapon_part_grip_report_policy::partGripCountsAsCarry(grip.active, grip.attachOnly);
        };

        WeaponPartGrip& supportGrip = partGrip(supportHandIsLeft);
        WeaponPartGrip& freeHandGrip = partGrip(firingHandIsLeft);
        if (hasAuthoredSupportCarryPair()) {
            for (const bool isLeft : { supportHandIsLeft, firingHandIsLeft }) {
                const auto& runtime = isLeft ? leftRuntimeState : rightRuntimeState;
                if (runtime.supportGripAllowed)
                    continue;
                const auto& remainingRuntime = isLeft ? rightRuntimeState : leftRuntimeState;
                if (!remainingRuntime.supportGripAllowed || !handoffAuthoredSupportCarry(isLeft)) {
                    transitionToInactive(false);
                    return;
                }
                releasePartGrip(isLeft, "authored-support-hand-reserved", true);
            }
        }
        if (supportGripHeld)
            supportGrip.releaseRequiresNewHold = false;
        if (frameInput.primaryGripInput.held)
            freeHandGrip.releaseRequiresNewHold = false;
        if (supportGrip.active) {
            if (!providerPartAuthorityStillCurrent(supportGrip, currentWeaponGenerationKey) ||
                !supportRuntimeState.supportGripAllowed) {
                if (isHandsFreeRetained()) {
                    releasePartGrip(supportHandIsLeft, "retained-operating-authority-lost", true);
                } else {
                    ROCK_LOG_INFO(Weapon,
                        "TwoHandedGrip: clearing part-carry authority because provider revoked the support part grip");
                    transitionToInactive(false);
                    return;
                }
            } else if (!weapon_two_handed_grip_math::shouldContinueSupportGrip(supportGripHeld,
                           supportHandHoldingObject)) {
                if (weapon_two_handed_grip_math::canReleaseCarryGrip(gripCarries(supportGrip),
                        gripCarries(freeHandGrip), allowLastHandDrop, supportGrip.releaseRequiresNewHold)) {
                    if (gripCarries(supportGrip) && !gripCarries(freeHandGrip)) {
                        (void)requestEquippedWeaponDrop("support-carry-released",
                            supportHandIsLeft ? equipped_weapon_drop_policy::SourceHand::Left
                                              : equipped_weapon_drop_policy::SourceHand::Right,
                            equipped_weapon_drop_policy::releaseMode(g_rockConfig.rockWeaponReleaseMode), dt, false,
                            true);
                        return;
                    }
                    if (handoffAuthoredSupportCarry(supportHandIsLeft)) {
                        releasePartGrip(supportHandIsLeft, "support-grip-released", true);
                    } else {
                        recordGripReleaseRetained(supportHandIsLeft, "authored-support-handoff-unavailable");
                    }
                } else {
                    recordGripReleaseRetained(supportHandIsLeft, "part-carry-last-carrier");
                }
            }
        }

        if (freeHandGrip.active) {
            if (!providerPartAuthorityStillCurrent(freeHandGrip, currentWeaponGenerationKey)) {
                releasePartGrip(firingHandIsLeft, "provider-part-authority-lost");
            } else if (!weapon_two_handed_grip_math::shouldContinueSupportGrip(frameInput.primaryGripInput.held,
                           firingHandHoldingObject)) {
                if (weapon_two_handed_grip_math::canReleaseCarryGrip(gripCarries(freeHandGrip),
                        gripCarries(supportGrip), allowLastHandDrop, freeHandGrip.releaseRequiresNewHold)) {
                    if (gripCarries(freeHandGrip) && !gripCarries(supportGrip)) {
                        (void)requestEquippedWeaponDrop("part-carry-released",
                            firingHandIsLeft ? equipped_weapon_drop_policy::SourceHand::Left
                                             : equipped_weapon_drop_policy::SourceHand::Right,
                            equipped_weapon_drop_policy::releaseMode(g_rockConfig.rockWeaponReleaseMode), dt, false,
                            true);
                        return;
                    }
                    if (handoffAuthoredSupportCarry(firingHandIsLeft)) {
                        releasePartGrip(firingHandIsLeft, "free-hand-grip-released", true);
                    } else {
                        recordGripReleaseRetained(firingHandIsLeft, "authored-support-handoff-unavailable");
                    }
                } else {
                    recordGripReleaseRetained(firingHandIsLeft, "part-carry-last-carrier");
                }
            }
        }

        if (freeHandGrip.active && !freeHandGrip.providerPartAuthority.active &&
            firingRuntimeState.providerPartAuthority.active &&
            firingRuntimeState.providerPartAuthority.bodyId == freeHandGrip.contactBodyId &&
            weapon_part_grip_report_policy::partGripCountsAsCarry(supportGrip.active, supportGrip.attachOnly)) {
            const WeaponInteractionDecision freeHandDecision =
                routeWeaponInteraction(firingHandContact, firingRuntimeState);
            if (freeHandDecision.kind == WeaponInteractionKind::SupportGrip &&
                handoffAuthoredSupportCarry(firingHandIsLeft)) {
                ROCK_LOG_INFO(Weapon,
                    "TwoHandedGrip: recapturing free-hand part grip under newly matched provider weapon-part target");
                releasePartGrip(firingHandIsLeft, "provider-part-target-newly-matched");
                (void)capturePartGrip(firingHandIsLeft, weaponNode, freeHandDecision, weaponCollision,
                    firingRuntimeState.providerPartAuthority, false, false);
            }
        }
        if (supportGrip.active && !supportGrip.providerPartAuthority.active &&
            supportRuntimeState.providerPartAuthority.active &&
            supportRuntimeState.providerPartAuthority.bodyId == supportGrip.contactBodyId &&
            weapon_part_grip_report_policy::partGripCountsAsCarry(freeHandGrip.active, freeHandGrip.attachOnly)) {
            const WeaponInteractionDecision supportDecision =
                routeWeaponInteraction(supportHandContact, supportRuntimeState);
            if (supportDecision.kind == WeaponInteractionKind::SupportGrip &&
                handoffAuthoredSupportCarry(supportHandIsLeft)) {
                ROCK_LOG_INFO(Weapon,
                    "TwoHandedGrip: recapturing support part grip under newly matched provider weapon-part target");
                releasePartGrip(supportHandIsLeft, "provider-part-target-newly-matched");
                (void)capturePartGrip(supportHandIsLeft, weaponNode, supportDecision, weaponCollision,
                    supportRuntimeState.providerPartAuthority, false, false);
            }
        }

        const bool authoredFreeHandSeatAvailable =
            authoredSupportSeatAvailable(firingHandIsLeft, currentWeaponGenerationKey, firingRuntimeState);
        const bool freeHandGrabRequested =
            frameInput.primaryGripInput.pressed || (authoredFreeHandSeatAvailable && frameInput.primaryGripInput.held);
        if (!freeHandGrip.active && firingHandAvailableForAcquisition && freeHandGrabRequested) {
            WeaponInteractionDecision freeHandDecision = routeWeaponInteraction(firingHandContact, firingRuntimeState);
            if (authoredFreeHandSeatAvailable) {
                freeHandDecision = {
                    .kind = WeaponInteractionKind::SupportGrip,
                    .partKind = WeaponPartKind::Other,
                    .gripPose = WeaponGripPoseId::ReceiverSupport,
                    .bodyId = 0x7FFF'FFFFu,
                    .interactionRoot = weaponNode,
                    .sourceRoot = weaponNode,
                    .weaponGenerationKey = currentWeaponGenerationKey,
                    .acquisitionSource = WeaponInteractionAcquisitionSource::AuthoredSeat,
                };
            }
            if (weapon_two_handed_grip_math::canStartFreeHandPartGrip(freeHandDecision.kind ==
                        WeaponInteractionKind::SupportGrip,
                    freeHandGrabRequested, firingHandHoldingObject, freeHandGrip.active)) {
                const auto partGrabSelection = immersive_weapon_policy::resolveDetachedFiringHandPartGrab(
                    immersive_weapon_policy::DetachedFiringHandPartGrabInput{
                        .partCarryAuthority = _partCarry.detachAuthority,
                        .authoredOnlySupportGrabsEnabled = _handlingSettings.authoredOnlySupportGrabsEnabled,
                        .exactProviderPartTargetActive = firingRuntimeState.providerPartAuthority.active,
                        .authoredSupportSeatAvailable = authoredFreeHandSeatAvailable,
                    });
                if (partGrabSelection == immersive_weapon_policy::DetachedFiringHandPartGrabSelection::Reject) {
                    ROCK_LOG_INFO(Weapon,
                        "TwoHandedGrip: detached firing-hand part grip rejected hand={} "
                        "reason=authored-seat-or-exact-provider-target-required bodyId={} generation={:016X}",
                        firingHandIsLeft ? "left" : "right", freeHandDecision.bodyId,
                        freeHandDecision.weaponGenerationKey);
                } else if (authored_support_grab_policy::captured(
                               capturePartGrip(firingHandIsLeft, weaponNode, freeHandDecision, weaponCollision,
                                   firingRuntimeState.providerPartAuthority, false, false))) {
                    if (freeHandGrip.attachOnly) {
                        ROCK_LOG_INFO(Weapon,
                            "TwoHandedGrip: free-hand part grip captured as provider attach-only glue");
                    } else {
                        lockPartGripToWeaponRoot(firingHandIsLeft);
                        if (weapon_part_grip_report_policy::partGripCountsAsCarry(supportGrip.active,
                                supportGrip.attachOnly)) {
                            _partCarry.gripSeparationWorld = partCarryGripSeparation(weaponNode);
                            _support.rotationBlend = 0.0f;
                        }
                    }
                }
            }
        }

        if (!supportGrip.active && supportHandAvailableForAcquisition) {
            const auto& supportDecision = supportAcquisitionDecision;
            if (supportDecision.kind == WeaponInteractionKind::SupportGrip &&
                weapon_two_handed_grip_math::canStartSupportGrip(true, supportGripHeld, supportHandHoldingObject)) {
                if (authored_support_grab_policy::captured(capturePartGrip(supportHandIsLeft, weaponNode,
                        supportDecision, weaponCollision, supportRuntimeState.providerPartAuthority, false, false))) {
                    if (supportGrip.attachOnly) {
                        ROCK_LOG_INFO(Weapon,
                            "TwoHandedGrip: support-hand part grip captured as provider attach-only glue");
                    } else {
                        lockPartGripToWeaponRoot(supportHandIsLeft);
                        if (weapon_part_grip_report_policy::partGripCountsAsCarry(freeHandGrip.active,
                                freeHandGrip.attachOnly)) {
                            _partCarry.gripSeparationWorld = partCarryGripSeparation(weaponNode);
                            _support.rotationBlend = 0.0f;
                        }
                    }
                }
            }
        }

        if (!gripCarries(supportGrip) && !gripCarries(freeHandGrip)) {
            if (isHandsFreeRetained()) {
                (void)publishHandsFreeWeaponPose(weaponNode, dt);
                return;
            }
            releasePartGrip(supportHandIsLeft, "carry-authority-lost", true);
            releasePartGrip(firingHandIsLeft, "carry-authority-lost", true);
            transitionToInactive(false);
            return;
        }

        if (isHandsFreeRetained()) {
            _session.state = TwoHandedState::PartCarry;
            _partCarry.pivotIsLeft = gripCarries(partGrip(true));
            _partCarry.detachAuthority = _handlingSettings.detachAuthority;
            clearWeaponPoseHandoffBlend("retained-carrier-acquired", true);
        }

        if (!weapon_part_grip_report_policy::partGripCountsAsCarry(partGrip(_partCarry.pivotIsLeft).active,
                partGrip(_partCarry.pivotIsLeft).attachOnly)) {
            _partCarry.pivotIsLeft = !_partCarry.pivotIsLeft;
        }

        if (!hadAuthoredSupportPair && hasAuthoredSupportCarryPair()) {
            ROCK_LOG_INFO(Weapon,
                "TwoHandedGrip: authored handguard pair carrier={} visualSupport={} firingGrip=vacant "
                "generation={:016X}",
                _partCarry.pivotIsLeft ? "left" : "right", _partCarry.pivotIsLeft ? "right" : "left",
                currentWeaponGenerationKey);
        }
        (void)solvePartCarryWeaponAuthority(weaponNode, dt);
    }

    float TwoHandedGrip::partCarryGripSeparation(RE::NiNode* weaponNode) const
    {
        const RE::NiPoint3 leftGripWorld = resolvePartGripWorld(partGrip(true), weaponNode);
        const RE::NiPoint3 rightGripWorld = resolvePartGripWorld(partGrip(false), weaponNode);
        const RE::NiPoint3 delta = sub(leftGripWorld, rightGripWorld);
        const float separation = std::sqrt(dot(delta, delta));
        return std::isfinite(separation) ? separation : 0.0f;
    }

    bool TwoHandedGrip::solvePartCarryWeaponAuthority(RE::NiNode* weaponNode, float dt)
    {
        const bool pivotIsLeft = _partCarry.pivotIsLeft;
        WeaponPartGrip& pivotGrip = partGrip(pivotIsLeft);
        const WeaponPartGrip& aimGrip = partGrip(!pivotIsLeft);
        const bool authoredVisualSupport = hasAuthoredSupportCarryPair();
        const bool aimGripCarries = !authoredVisualSupport &&
            weapon_part_grip_report_policy::partGripCountsAsCarry(aimGrip.active, aimGrip.attachOnly);
        if (!pivotGrip.active || !pivotGrip.hasHandWeaponLocal) {
            _hasSolvedWeaponTransform = false;
            ROCK_LOG_WARN(Weapon,
                "TwoHandedGrip: clearing part-carry grip because captured hand frames are unavailable");
            transitionToInactive(false);
            return false;
        }

        const bool partCarryBaselineDeclared = pivotGrip.supportInputBaseline.active &&
            pivotGrip.supportInputBaseline.kind == SupportInputBaselineKind::PartCarry;
        const bool partCarryBaselineActive = isPartCarryInputBaselineActive(pivotIsLeft, pivotGrip);
        if (partCarryBaselineDeclared && !partCarryBaselineActive) {
            _hasSolvedWeaponTransform = false;
            ROCK_LOG_WARN(Weapon,
                "TwoHandedGrip: clearing calibrated part-carry grip because its weapon, ownership, pivot, generation, "
                "or grip identity became stale");
            transitionToInactive(false);
            return false;
        }

        const auto notePartCarrySolveSource = [&](const char* source) {
            if (_partCarry.lastSolveSource == source && _partCarry.lastSolvePivotIsLeft == pivotIsLeft)
                return;
            const auto& baseline = pivotGrip.supportInputBaseline;
            ROCK_LOG_INFO(Weapon,
                "PART_CARRY_ZERO solve {}->{} pivot={} declared={} active={} baseline(active={} kind={} hand={}) "
                "grip={}/{} generation={:016X}/{:016X} ownership={:016X}/{:016X} state={} statePivot={} aim(active={} "
                "attachOnly={} authoredVisual={})",
                _partCarry.lastSolveSource ? _partCarry.lastSolveSource : "none", source,
                pivotIsLeft ? "left" : "right", partCarryBaselineDeclared, partCarryBaselineActive, baseline.active,
                static_cast<int>(baseline.kind), baseline.supportHandIsLeft ? "left" : "right", baseline.gripSequence,
                pivotGrip.gripSequence, baseline.weaponGenerationKey, pivotGrip.weaponGenerationKey,
                baseline.equippedWeaponOwnershipKey, _session.equippedWeaponOwnershipKey,
                twoHandedStateDiagnosticName(_session.state), _partCarry.pivotIsLeft ? "left" : "right", aimGrip.active,
                aimGrip.attachOnly, authoredVisualSupport);
            _partCarry.lastSolveSource = source;
            _partCarry.lastSolvePivotIsLeft = pivotIsLeft;
        };

        RE::NiTransform pivotHandTransform{};
        RE::NiTransform calibratedPartCarryWeaponWorld{};
        if (partCarryBaselineActive) {
            const auto& pivotDriver = _scope.currentHandDriverFrames[pivotIsLeft ? 0u : 1u];
            RE::NiTransform calibratedPivotDriverWorld{};
            if (pivotDriver.valid) {
                calibratedPivotDriverWorld = pivotDriver.world;
                calibratedPivotDriverWorld.rotate = orthonormalizeStoredRotation(calibratedPivotDriverWorld.rotate);
            }
            if (!pivotDriver.valid || !isInvertibleTransform(calibratedPivotDriverWorld) ||
                !weapon_support_acquisition_math::tryResolveSupportInputTarget(calibratedPivotDriverWorld,
                    pivotGrip.supportInputBaseline.inputToGripTargetLocal, pivotHandTransform) ||
                !weapon_support_acquisition_math::tryResolveSupportInputTarget(calibratedPivotDriverWorld,
                    pivotGrip.supportInputBaseline.inputToWeaponLocal, calibratedPartCarryWeaponWorld)) {
                _hasSolvedWeaponTransform = false;
                ROCK_LOG_WARN(Weapon,
                    "TwoHandedGrip: clearing calibrated part-carry grip because the raw pivot driver or its captured "
                    "targets are unavailable hand={} driver={}",
                    pivotIsLeft ? "left" : "right", pivotDriver.valid ? "valid" : "missing");
                transitionToInactive(false);
                return false;
            }
            RE::NiTransform pivotWand{};
            if (frik_hand_world_authority::tryGetTrackedWandWorld(pivotIsLeft, pivotWand) &&
                isInvertibleTransform(pivotWand = transform_math::orthonormalizedTransform(pivotWand))) {
                const RE::NiTransform driverInWand = transform_math::composeTransforms(
                    transform_math::invertTransform(pivotWand), calibratedPivotDriverWorld);
                if (pivotGrip.supportInputBaseline.firstPublicationPending || !_partCarry.driverInWandValid) {
                    _partCarry.driverInWandAtCalibration = driverInWand;
                    _partCarry.lastDriverInWand = driverInWand;
                    _partCarry.driverInWandValid = true;
                }
                const float stepUnits = hand_visual_lerp_math::distanceGameUnits(_partCarry.lastDriverInWand.translate,
                    driverInWand.translate);
                const float stepDegrees =
                    hand_visual_lerp_math::rotationDistanceDegrees(_partCarry.lastDriverInWand, driverInWand);
                const float driftUnits = hand_visual_lerp_math::distanceGameUnits(
                    _partCarry.driverInWandAtCalibration.translate, driverInWand.translate);
                const float driftDegrees =
                    hand_visual_lerp_math::rotationDistanceDegrees(_partCarry.driverInWandAtCalibration, driverInWand);
                if (stepUnits > 0.5f || stepDegrees > 2.0f) {
                    ROCK_LOG_SAMPLE_INFO(Weapon, 250,
                        "PART_CARRY_ZERO driver step pivot={} step={:.2f}gu/{:.2f}deg "
                        "driftSinceCalibration={:.2f}gu/{:.2f}deg",
                        pivotIsLeft ? "left" : "right", stepUnits, stepDegrees, driftUnits, driftDegrees);
                }
                ROCK_LOG_SAMPLE_INFO(Weapon, 1000,
                    "PART_CARRY_ZERO driver drift pivot={} driftSinceCalibration={:.2f}gu/{:.2f}deg",
                    pivotIsLeft ? "left" : "right", driftUnits, driftDegrees);
                _partCarry.lastDriverInWand = driverInWand;
            }
        } else if (!tryGetSolverHandTransform(pivotIsLeft, pivotHandTransform)) {
            _hasSolvedWeaponTransform = false;
            ROCK_LOG_WARN(Weapon,
                "TwoHandedGrip: clearing part-carry grip because authoritative hand transforms are unavailable");
            transitionToInactive(false);
            return false;
        }

        if (aimGripCarries) {
            notePartCarrySolveSource("two-anchor");
            RE::NiTransform aimHandTransform{};
            if (!tryGetSolverHandTransform(!pivotIsLeft, aimHandTransform)) {
                _hasSolvedWeaponTransform = false;
                ROCK_LOG_WARN(Weapon,
                    "TwoHandedGrip: clearing part-carry grip because aim hand transform is unavailable");
                transitionToInactive(false);
                return false;
            }

            _support.rotationBlend = (std::min)(1.0f, _support.rotationBlend + dt * ROTATION_BLEND_SPEED);

            // Use captured weapon-local points; live animated part nodes integrate into carry drift.
            const RE::NiPoint3 pivotPalm = computeGrabPalmPointWorldFromHandBasis(pivotHandTransform, pivotIsLeft);
            const RE::NiPoint3 aimPalm = computeGrabPalmPointWorldFromHandBasis(aimHandTransform, !pivotIsLeft);
            const RE::NiPoint3 currentAimGripWorld = weaponLocalToWorld(aimGrip.gripLocal, weaponNode);
            const RE::NiPoint3 currentPivotGripWorld = weaponLocalToWorld(pivotGrip.gripLocal, weaponNode);
            const RE::NiPoint3 currentSeparationDelta = sub(currentAimGripWorld, currentPivotGripWorld);
            const float currentSeparation = std::sqrt(dot(currentSeparationDelta, currentSeparationDelta));
            const float lockedSeparation =
                _partCarry.gripSeparationWorld > 0.0f ? _partCarry.gripSeparationWorld : currentSeparation;
            const RE::NiPoint3 lockedAimTarget =
                makeLockedSupportGripTarget(pivotPalm, aimPalm, currentAimGripWorld, lockedSeparation, 0.001f);
            const RE::NiPoint3 blendedAimTarget =
                lerpPoint(currentAimGripWorld, lockedAimTarget, _support.rotationBlend);

            WeaponTwoHandedSolverInput<RE::NiTransform, RE::NiPoint3> solverInput{};
            solverInput.weaponWorldTransform = weaponNode->world;
            solverInput.primaryGripLocal = pivotGrip.gripLocal;
            solverInput.supportGripLocal = aimGrip.gripLocal;
            solverInput.primaryTargetWorld = pivotPalm;
            solverInput.supportTargetWorld = blendedAimTarget;
            solverInput.supportNormalLocal = aimGrip.normalLocal;
            solverInput.supportNormalTargetWorld = computePalmNormalFromHandBasis(aimHandTransform, !pivotIsLeft);
            solverInput.useSupportNormalTwist = true;
            solverInput.supportNormalTwistFactor = SUPPORT_NORMAL_TWIST_FACTOR;

            const auto solved = solveTwoHandedWeaponTransformFrikPivot(solverInput);
            if (!solved.solved) {
                return true;
            }

            // Re-orthonormalize: part-carry feeds its own rotation back each frame.
            RE::NiTransform stabilizedWeaponWorld = solved.weaponWorldTransform;
            stabilizedWeaponWorld.rotate = orthonormalizeStoredRotation(stabilizedWeaponWorld.rotate);
            stabilizedWeaponWorld = resolveWeaponPoseHandoffBlend(stabilizedWeaponWorld, dt);

            if (!applyWeaponVisualAuthority(weaponNode, stabilizedWeaponWorld)) {
                _hasSolvedWeaponTransform = false;
                ROCK_LOG_WARN(Weapon,
                    "TwoHandedGrip: clearing part-carry grip because ROCK visual weapon authority failed");
                transitionToInactive(false);
                return false;
            }

            static_assert(weapon_visual_authority_math::handPosePrecedesLockedHandAuthority());
            static_assert(weapon_visual_authority_math::weaponVisualPrecedesLockedHandAuthority());
            publishGripHandPoses(pivotIsLeft);
            publishGripHandPoses(!pivotIsLeft);

            if (!applyPartGripLockedVisual(pivotIsLeft, weaponNode, dt, &pivotHandTransform) ||
                !applyPartGripLockedVisual(!pivotIsLeft, weaponNode, dt, &aimHandTransform)) {
                _hasSolvedWeaponTransform = false;
                ROCK_LOG_WARN(Weapon,
                    "TwoHandedGrip: clearing part-carry grip because ROCK part grip hand authority failed");
                transitionToInactive(false);
                return false;
            }
        } else {
            RE::NiTransform solvedWeaponWorld{};
            if (partCarryBaselineActive) {
                notePartCarrySolveSource("calibrated");
                solvedWeaponWorld = calibratedPartCarryWeaponWorld;
            } else if (pivotGrip.hasSourceFrames && pivotGrip.hasAttachmentWeaponLocal &&
                resolveCurrentSupportAttachmentRoot(pivotGrip, weaponNode)) {
                notePartCarrySolveSource("attachment-source");
                const RE::NiTransform solvedSourceWorld = transform_math::composeTransforms(pivotHandTransform,
                    transform_math::invertTransform(pivotGrip.handSourceLocal));
                solvedWeaponWorld = transform_math::composeTransforms(solvedSourceWorld,
                    transform_math::invertTransform(pivotGrip.attachmentWeaponLocal));
            } else {
                notePartCarrySolveSource("hand-local");
                solvedWeaponWorld = transform_math::composeTransforms(pivotHandTransform,
                    transform_math::invertTransform(pivotGrip.handWeaponLocal));
            }
            if (!isFiniteTransform(solvedWeaponWorld)) {
                _hasSolvedWeaponTransform = false;
                ROCK_LOG_WARN(Weapon,
                    "TwoHandedGrip: clearing part-carry grip because single-anchor weapon solve produced invalid "
                    "transform");
                transitionToInactive(false);
                return false;
            }
            solvedWeaponWorld = resolveWeaponPoseHandoffBlend(solvedWeaponWorld, dt);

            if (!applyWeaponVisualAuthority(weaponNode, solvedWeaponWorld)) {
                _hasSolvedWeaponTransform = false;
                ROCK_LOG_WARN(Weapon,
                    "TwoHandedGrip: clearing part-carry grip because ROCK visual weapon authority failed");
                transitionToInactive(false);
                return false;
            }

            static_assert(weapon_visual_authority_math::handPosePrecedesLockedHandAuthority());
            publishGripHandPoses(pivotIsLeft);
            if (!applyPartGripLockedVisual(pivotIsLeft, weaponNode, dt, &pivotHandTransform)) {
                _hasSolvedWeaponTransform = false;
                ROCK_LOG_WARN(Weapon,
                    "TwoHandedGrip: clearing part-carry grip because ROCK part grip hand authority failed");
                transitionToInactive(false);
                return false;
            }
        }

        if (aimGrip.active && (aimGrip.attachOnly || authoredVisualSupport)) {
            RE::NiTransform attachHandTransform{};
            const RE::NiTransform* liveAttachHandWorld =
                tryGetSolverHandTransform(!pivotIsLeft, attachHandTransform) ? &attachHandTransform : nullptr;
            publishGripHandPoses(!pivotIsLeft);
            if (!applyPartGripLockedVisual(!pivotIsLeft, weaponNode, dt, liveAttachHandWorld)) {
                releasePartGrip(!pivotIsLeft, "carry-support-visual-authority-failed");
            }
        }

        _lastSolvedWeaponTransform = weaponNode->world;
        _hasSolvedWeaponTransform = true;

        if (partCarryBaselineActive && pivotGrip.supportInputBaseline.firstPublicationPending) {
            const auto& baseline = pivotGrip.supportInputBaseline;
            const float weaponTranslationDeltaGameUnits = hand_visual_lerp_math::distanceGameUnits(
                baseline.weaponWorldAtCapture.translate, weaponNode->world.translate);
            const float weaponRotationDeltaDegrees =
                hand_visual_lerp_math::rotationDistanceDegrees(baseline.weaponWorldAtCapture, weaponNode->world);
            const RE::NiTransform publishedGripTargetWorld = resolvePartGripHandWorld(pivotGrip, weaponNode);
            const float handTargetTranslationDeltaGameUnits = hand_visual_lerp_math::distanceGameUnits(
                pivotHandTransform.translate, publishedGripTargetWorld.translate);
            const float handTargetRotationDeltaDegrees =
                hand_visual_lerp_math::rotationDistanceDegrees(pivotHandTransform, publishedGripTargetWorld);
            constexpr float kTranslationWarningGameUnits = 0.01f;
            constexpr float kRotationWarningDegrees = 0.05f;
            const bool firstPublicationExact = std::isfinite(weaponTranslationDeltaGameUnits) &&
                std::isfinite(weaponRotationDeltaDegrees) && std::isfinite(handTargetTranslationDeltaGameUnits) &&
                std::isfinite(handTargetRotationDeltaDegrees) &&
                weaponTranslationDeltaGameUnits <= kTranslationWarningGameUnits &&
                weaponRotationDeltaDegrees <= kRotationWarningDegrees &&
                handTargetTranslationDeltaGameUnits <= kTranslationWarningGameUnits &&
                handTargetRotationDeltaDegrees <= kRotationWarningDegrees;
            if (firstPublicationExact) {
                ROCK_LOG_INFO(Weapon,
                    "TwoHandedGrip: calibrated part-carry first publication poseHandoff=driver-calibrated "
                    "weaponDelta=({:.5f}gu,{:.5f}deg) authoredHandDelta=({:.5f}gu,{:.5f}deg)",
                    weaponTranslationDeltaGameUnits, weaponRotationDeltaDegrees, handTargetTranslationDeltaGameUnits,
                    handTargetRotationDeltaDegrees);
            } else {
                ROCK_LOG_WARN(Weapon,
                    "TwoHandedGrip: calibrated part-carry first publication exceeded zero-delta witness "
                    "weaponDelta=({:.5f}gu,{:.5f}deg) authoredHandDelta=({:.5f}gu,{:.5f}deg)",
                    weaponTranslationDeltaGameUnits, weaponRotationDeltaDegrees, handTargetTranslationDeltaGameUnits,
                    handTargetRotationDeltaDegrees);
            }
            pivotGrip.supportInputBaseline.firstPublicationPending = false;
        }

        if (++_gripLogCounter >= 90) {
            _gripLogCounter = 0;
            const RE::NiPoint3 pivotGripFinal = resolvePartGripWorld(pivotGrip, weaponNode);
            ROCK_LOG_DEBUG(Weapon,
                "TwoHandedGrip: part-carry authority pivot={} anchors={} pivotGrip=({:.1f},{:.1f},{:.1f}) "
                "handLerp=({:.2f}/{:.3f}s,{:.2f}/{:.3f}s)",
                pivotIsLeft ? "left" : "right", aimGripCarries ? 2 : 1, pivotGripFinal.x, pivotGripFinal.y,
                pivotGripFinal.z, pivotGrip.visualLerp.lastAlpha, pivotGrip.visualLerp.durationSeconds,
                aimGrip.visualLerp.lastAlpha, aimGrip.visualLerp.durationSeconds);
        }
        return true;
    }
}
