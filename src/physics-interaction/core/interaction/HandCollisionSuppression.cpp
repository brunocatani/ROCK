// Hand and native-player collision suppression: contact evidence ownership,
// dominant-weapon and weapon-support hand suppression, post-drop suppression,
// and native player physical-pair ownership.
#include "physics-interaction/collision/ContactPipelinePolicy.h"
#include "physics-interaction/core/PhysicsInteraction.h"
#include "physics-interaction/core/RockRuntimeState.h"
#include "physics-interaction/hand/HandSkeleton.h"
#include "physics-interaction/native/NativeMemory.h"
#include "physics-interaction/native/havok/BodyCollisionControl.h"
#include "physics-interaction/native/havok/PhysicsUtils.h"
#include "physics-interaction/object/ObjectDetection.h"
#include "rock_support/Fo4VrRuntime.h"
#include "physics-interaction/native/havok/HavokWorldLock.h"
#include "physics-interaction/core/NativePlayerCollisionFilter.h"

namespace rock
{
    // Pull flight excludes every body collider and both hands' colliders at once.
    static_assert(kBodyBoneColliderBodyCount + 2 * hand_collider_semantics::kHandColliderBodyCountPerHand + 2 <=
            native_player_collision::kMaximumHeldExclusionColliders,
        "held exclusion collider capacity below body colliders plus both hands");

    void PhysicsInteraction::clearLeftWeaponContact()
    {
        _weaponContact.left.bodyId.store(INVALID_CONTACT_BODY_ID, std::memory_order_release);
        _weaponContact.left.partKind.store(static_cast<std::uint32_t>(WeaponPartKind::Other),
            std::memory_order_release);
        _weaponContact.left.reloadRole.store(static_cast<std::uint32_t>(WeaponReloadRole::None),
            std::memory_order_release);
        _weaponContact.left.supportRole.store(static_cast<std::uint32_t>(WeaponSupportGripRole::None),
            std::memory_order_release);
        _weaponContact.left.socketRole.store(static_cast<std::uint32_t>(WeaponSocketRole::None),
            std::memory_order_release);
        _weaponContact.left.actionRole.store(static_cast<std::uint32_t>(WeaponActionRole::None),
            std::memory_order_release);
        _weaponContact.left.gripPose.store(static_cast<std::uint32_t>(WeaponGripPoseId::None),
            std::memory_order_release);
        _weaponContact.left.missedFrames.store(WEAPON_CONTACT_TIMEOUT_FRAMES + 1, std::memory_order_release);
        _equipped.weaponInteractionAcquisitionStates[0] = {};
    }

    void PhysicsInteraction::clearRightWeaponContact()
    {
        _weaponContact.right.bodyId.store(INVALID_CONTACT_BODY_ID, std::memory_order_release);
        _weaponContact.right.partKind.store(static_cast<std::uint32_t>(WeaponPartKind::Other),
            std::memory_order_release);
        _weaponContact.right.reloadRole.store(static_cast<std::uint32_t>(WeaponReloadRole::None),
            std::memory_order_release);
        _weaponContact.right.supportRole.store(static_cast<std::uint32_t>(WeaponSupportGripRole::None),
            std::memory_order_release);
        _weaponContact.right.socketRole.store(static_cast<std::uint32_t>(WeaponSocketRole::None),
            std::memory_order_release);
        _weaponContact.right.actionRole.store(static_cast<std::uint32_t>(WeaponActionRole::None),
            std::memory_order_release);
        _weaponContact.right.gripPose.store(static_cast<std::uint32_t>(WeaponGripPoseId::None),
            std::memory_order_release);
        _weaponContact.right.missedFrames.store(WEAPON_CONTACT_TIMEOUT_FRAMES + 1, std::memory_order_release);
        _equipped.weaponInteractionAcquisitionStates[1] = {};
    }

    bool PhysicsInteraction::isHandContactEvidenceSuppressed(bool isLeft) const
    {
        /*
         * Native hknp contact callbacks can run on the physics boundary while
         * game-frame ownership is changing. Use only atomic state here: the
         * physics thread needs ROCK's "hand collision disabled while owned"
         * answer without reading Hand::_state directly.
         */
        const Hand& hand = isLeft ? _leftHand : _rightHand;
        return hand.hasContactEvidenceSuppressedAtomic() ||
            (!isLeft && weaponHandSuppressedFor(false, WeaponHandReason::Dominant)) ||
            weaponHandSuppressedFor(isLeft, WeaponHandReason::Grip);
    }

    void PhysicsInteraction::clearContactEvidenceForHand(bool isLeft)
    {
        if (isLeft) {
            _leftHand.clearSemanticContactEvidence();
        } else {
            _rightHand.clearSemanticContactEvidence();
        }
    }

    void PhysicsInteraction::synchronizeContactEvidenceOwnership(bool rightHandWeaponAuthorityActive,
        bool leftSupportGripActive, bool rightPartGripActive)
    {
        /*
         * ROCK disables generated hand collision when a grab or two-hand/tool
         * owner has the hand. Clear semantic contact state at the same
         * authority transition so callbacks cannot leave a stale touch owner.
         */
        if (_rightHand.hasContactEvidenceSuppressedAtomic() || rightHandWeaponAuthorityActive || rightPartGripActive ||
            weaponHandSuppressedFor(false, WeaponHandReason::Dominant) ||
            weaponHandSuppressedFor(false, WeaponHandReason::Grip)) {
            clearContactEvidenceForHand(false);
        }

        if (_leftHand.hasContactEvidenceSuppressedAtomic() || leftSupportGripActive ||
            weaponHandSuppressedFor(true, WeaponHandReason::Grip)) {
            clearContactEvidenceForHand(true);
        }
    }

    /*
     * While a hand owns an equipped weapon (dominant firing hand, a part or
     * support grip, the moment after it drops the weapon, or the second
     * weapon it holds), its generated collider bodies (and arm bodies after a
     * drop) stop colliding with that weapon's bodies only, so they cannot
     * become a second physical owner of it. Everything else, including the
     * other weapon, keeps colliding. The native simulation pair
     * filter removes those pairs (suppressWeaponHandContact); contact evidence
     * from the owning hand is gated separately. The exclusion ends when no
     * reason remains and any requested restore delay has elapsed. During that
     * delay the hand's dynamic proxy is back on the world and the other hand
     * and is only kept off the weapon it let go of (refreshWeaponHandSuppression).
     */
    void PhysicsInteraction::setWeaponHandSuppression(RE::hknpWorld* world, bool isLeft, WeaponHandReason reason,
        bool active, float restoreDelaySeconds)
    {
        auto& state = _suppression.weaponHands[isLeft ? 1 : 0];
        const auto bit = static_cast<std::uint8_t>(reason);
        if (active) {
            state.active |= bit;
            state.lingering &= static_cast<std::uint8_t>(~bit);
        } else if ((state.active & bit) != 0) {
            state.active &= static_cast<std::uint8_t>(~bit);
            if (restoreDelaySeconds > 0.0f) {
                state.lingering |= bit;
                state.restoreSeconds = (std::max)(state.restoreSeconds, restoreDelaySeconds);
            }
        }
        refreshWeaponHandSuppression(world, isLeft);
    }

    /*
     * A hand owns the weapon through its firing grip. When it lets go it is
     * still inside the weapon, so its dynamic proxy would wake against the
     * weapon's proxy and hold the rendered hand back while it reaches for the
     * bolt (12 gu behind the controller on a bolt rifle). For a moment only
     * that pair is removed: the hand colliders, whose contacts grabbing reads,
     * and the proxy's pairs with the world and the other hand are untouched.
     */
    void PhysicsInteraction::leaseHandProxyOffWeapon(RE::hknpWorld* world, bool isLeft)
    {
        constexpr float kFiringDetachLeaseSeconds = 0.5f;
        setWeaponHandSuppression(world, isLeft, WeaponHandReason::FiringDetach, true);
        setWeaponHandSuppression(world, isLeft, WeaponHandReason::FiringDetach, false, kFiringDetachLeaseSeconds);
        ROCK_LOG_INFO(Hand, "Firing grip let go: {} hand proxy ignores the weapon's collision for {:.2f}s",
            isLeft ? "left" : "right", kFiringDetachLeaseSeconds);
    }

    void PhysicsInteraction::setRightFiringWeaponOwnership(RE::hknpWorld* world, bool active, bool weaponEquipped)
    {
        const bool wasActive =
            (_suppression.weaponHands[0].active & static_cast<std::uint8_t>(WeaponHandReason::Dominant)) != 0;
        setWeaponHandSuppression(world, false, WeaponHandReason::Dominant, active);
        if (wasActive && !active && weaponEquipped)
            leaseHandProxyOffWeapon(world, false);
    }

    void PhysicsInteraction::clearWeaponHandSuppression(RE::hknpWorld* world, bool isLeft)
    {
        auto& state = _suppression.weaponHands[isLeft ? 1 : 0];
        state.active = 0;
        state.lingering = 0;
        state.restoreSeconds = 0.0f;
        refreshWeaponHandSuppression(world, isLeft);
    }

    void PhysicsInteraction::abandonWeaponHandSuppression()
    {
        for (auto& state : _suppression.weaponHands) {
            state.bodyCount = 0;
            state.active = 0;
            state.lingering = 0;
            state.restoreSeconds = 0.0f;
            state.published.store(0, std::memory_order_release);
        }
        native_player_collision::publishWeaponHands(nullptr, {});
    }

    void PhysicsInteraction::updateWeaponHandSuppression(RE::hknpWorld* world, float deltaSeconds)
    {
        for (const bool isLeft : { false, true }) {
            auto& state = _suppression.weaponHands[isLeft ? 1 : 0];
            if (state.active == 0 && state.lingering != 0) {
                state.restoreSeconds -= deltaSeconds;
                if (state.restoreSeconds <= 0.0f) {
                    state.lingering = 0;
                    state.restoreSeconds = 0.0f;
                }
            }
            refreshWeaponHandSuppression(world, isLeft);
        }
    }

    void PhysicsInteraction::refreshWeaponHandSuppression(RE::hknpWorld* world, bool isLeft)
    {
        auto& state = _suppression.weaponHands[isLeft ? 1 : 0];
        const std::uint8_t reasons = state.active | state.lingering;
        state.published.store(reasons, std::memory_order_release);

        // Recreated hand bodies get new IDs, so the set is rebuilt each time.
        state.bodyCount = 0;
        constexpr auto secondWeaponBit = static_cast<std::uint8_t>(WeaponHandReason::SecondWeapon);
        constexpr auto firingDetachBit = static_cast<std::uint8_t>(WeaponHandReason::FiringDetach);
        const bool secondWeapon = (reasons & secondWeaponBit) != 0;
        const bool firstWeapon = (reasons & static_cast<std::uint8_t>(~(secondWeaponBit | firingDetachBit))) != 0;
        if (firstWeapon || secondWeapon) {
            const bool dropped = (reasons & static_cast<std::uint8_t>(WeaponHandReason::Drop)) != 0;
            Hand& hand = isLeft ? _leftHand : _rightHand;
            std::array<std::uint32_t, kGrabCollisionSuppressionBodyCountPerHand> bodies{};
            std::size_t count = 0;
            const std::uint32_t colliderCount = hand.getHandColliderBodyCount();
            if (colliderCount > 0) {
                for (std::uint32_t i = 0; i < colliderCount && count < bodies.size(); ++i) {
                    bodies[count++] = hand.getHandColliderBodyIdAtomic(i);
                }
            } else if (hand.hasCollisionBody()) {
                bodies[count++] = hand.getCollisionBodyId().value;
            }
            if (dropped && count < bodies.size()) {
                count += _bodyBoneColliders.copyGrabSuppressionArmBodyIdsAtomic(isLeft, bodies.data() + count,
                    bodies.size() - count);
            }
            for (const auto bodyId : std::span(bodies).first(count)) {
                if (bodyId != INVALID_CONTACT_BODY_ID) {
                    state.bodies[state.bodyCount++] = {
                        .bodyId = bodyId,
                        .firstWeapon = firstWeapon,
                        .secondWeapon = secondWeapon,
                        .includeLooseWeapons = dropped,
                    };
                }
            }
        }
        // While a grip is held the dynamic proxy does not collide at all. In the
        // delay after a grip lets go it collides with everything except the
        // weapon it was holding.
        constexpr auto gripBit = static_cast<std::uint8_t>(WeaponHandReason::Grip);
        const bool proxyOffFirstWeapon = (state.lingering & (gripBit | firingDetachBit)) != 0;
        const bool proxyOffSecondWeapon = (state.lingering & secondWeaponBit) != 0;
        if ((proxyOffFirstWeapon || proxyOffSecondWeapon) && state.bodyCount < state.bodies.size()) {
            const auto proxyBodyId = _dynamicHandCollision.proxyBodyIdAtomic(isLeft);
            if (proxyBodyId != INVALID_CONTACT_BODY_ID) {
                state.bodies[state.bodyCount++] = {
                    .bodyId = proxyBodyId,
                    .firstWeapon = proxyOffFirstWeapon,
                    .secondWeapon = proxyOffSecondWeapon,
                };
            }
        }
        publishWeaponHandExclusion(world);
    }

    /*
     * A body a hand holds is never a dynamic proxy obstacle, even when it is
     * keyframed or static (a car such as power armor, or a fixed prop the
     * grab has not converted yet): the prop-row pair rule lets the proxies
     * pass through it. The bodies are published each frame; the filter
     * rebuilds bodies only on change.
     */
    void PhysicsInteraction::publishHeldProxyExclusion(RE::hknpWorld* world)
    {
        std::array<std::uint32_t, native_player_collision::kMaximumHeldBodies> bodies{};
        std::size_t count = 0;
        for (const Hand* hand : { &_rightHand, &_leftHand }) {
            // A mesh-reach lease passes the proxies through the leased object
            // like a held one (Hand::updateMeshReachLease).
            for (const auto bodyId : hand->meshReachLeaseBodies()) {
                if (count < bodies.size()) {
                    bodies[count++] = bodyId;
                }
            }
            if (!hand->isHolding()) {
                continue;
            }
            for (const auto bodyId : hand->getHeldBodyIds()) {
                if (count < bodies.size()) {
                    bodies[count++] = bodyId;
                }
            }
        }
        native_player_collision::publishHeldBodies(world, std::span(bodies).first(count));
    }

    /*
     * A held object must not solve against the arm holding it: the holding
     * side's forearm and wrist body colliders, and for a loose weapon every
     * body collider except the other arm's forearm and wrist, which may
     * support it. Only those pairs are removed; the body keeps colliding with
     * everything else. After release the forearm and wrist exclusion lasts as
     * long as the hand colliders' delayed restore, against the last held
     * bodies. A weapon the hand just threw starts inside the thrower: a rifle's
     * rear sits in the chest during a forend carry, and those colliders would
     * stop it dead. For a moment it passes through every body collider.
     */
    void PhysicsInteraction::publishHeldBodyExclusion(RE::hknpWorld* world, float deltaSeconds)
    {
        using native_player_collision::HeldExclusionBody;
        std::array<HeldExclusionBody, native_player_collision::kMaximumHeldExclusionColliders> colliders{};
        std::array<HeldExclusionBody, native_player_collision::kMaximumHeldExclusionHeldBodies> held{};
        std::size_t colliderCount = 0;
        std::size_t heldCount = 0;
        auto add = [](auto& bodies, std::size_t& count, std::uint32_t bodyId, std::uint8_t bit) {
            for (std::size_t i = 0; i < count; ++i) {
                if (bodies[i].bodyId == bodyId) {
                    bodies[i].handMask |= bit;
                    return;
                }
            }
            if (count < bodies.size()) {
                bodies[count++] = { .bodyId = bodyId, .handMask = bit };
            }
        };

        for (const bool isLeft : { false, true }) {
            const Hand& hand = isLeft ? _leftHand : _rightHand;
            auto& state = _suppression.heldBodyExclusions[isLeft ? 1 : 0];
            if (hand.isHolding()) {
                const auto& ids = hand.getHeldBodyIds();
                state.heldCount = (std::min)(ids.size(), state.heldBodies.size());
                std::copy_n(ids.begin(), state.heldCount, state.heldBodies.begin());
                state.looseWeapon = hand.isHoldingLooseWeapon();
                state.thrownSeconds = 0.0f;
            } else if (state.thrownSeconds > 0.0f) {
                state.thrownSeconds -= deltaSeconds;
                if (state.thrownSeconds <= 0.0f)
                    state = {};
            } else if (hand.isGrabHandCollisionRestorePending()) {
                state.looseWeapon = false;
            } else {
                state = {};
            }
            if (state.heldCount == 0) {
                continue;
            }

            const std::uint8_t bit = isLeft ? 2 : 1;
            const auto ownSide = isLeft ? body_zone::BodyZoneSide::Left : body_zone::BodyZoneSide::Right;
            const std::uint32_t bodyCount = _bodyBoneColliders.getBodyCount();
            for (std::uint32_t i = 0; i < bodyCount; ++i) {
                const auto bodyId = _bodyBoneColliders.getBodyIdAtomic(i);
                BodyBoneColliderMetadata metadata{};
                if (!_bodyBoneColliders.tryGetBodyMetadataAtIndexAtomic(i, bodyId, metadata) || !metadata.valid) {
                    continue;
                }
                const bool armSegment = metadata.role == body_collider::Role::ForearmSegment ||
                    metadata.role == body_collider::Role::HandSegment;
                const bool holdingArm = armSegment && metadata.side == ownSide;
                const bool supportArm = armSegment && !holdingArm && metadata.side != body_zone::BodyZoneSide::Center;
                if (state.thrownSeconds > 0.0f || holdingArm || (state.looseWeapon && !supportArm)) {
                    add(colliders, colliderCount, bodyId, bit);
                }
            }
            for (std::size_t i = 0; i < state.heldCount; ++i) {
                if (state.heldBodies[i] != INVALID_BODY_ID) {
                    add(held, heldCount, state.heldBodies[i], bit);
                }
            }
        }
        /*
         * Mesh-reach lease: a grab refused because no finger touched the mesh
         * lets that hand's colliders through the object's collision, which
         * often sits well off the visible surface, so the fingers can reach
         * the mesh. Only the leasing hand's pairs with that object drop.
         */
        for (const bool isLeft : { false, true }) {
            const Hand& hand = isLeft ? _leftHand : _rightHand;
            const auto leased = hand.meshReachLeaseBodies();
            if (leased.empty()) {
                continue;
            }
            const std::uint8_t bit = isLeft ? 2 : 1;
            const std::uint32_t handColliderCount = hand.getHandColliderBodyCount();
            for (std::uint32_t i = 0; i < handColliderCount; ++i) {
                const auto bodyId = hand.getHandColliderBodyIdAtomic(i);
                if (bodyId != INVALID_BODY_ID) {
                    add(colliders, colliderCount, bodyId, bit);
                }
            }
            if (handColliderCount == 0 && hand.hasCollisionBody()) {
                add(colliders, colliderCount, hand.getCollisionBodyId().value, bit);
            }
            for (const auto bodyId : leased) {
                add(held, heldCount, bodyId, bit);
            }
        }
        /*
         * A pulled object flies to the hand through the player: from launch
         * until it is caught or its catch window closes it passes every body
         * collider and the pulling hand's colliders, so the chest or the
         * fingers never knock it away before the catch seats it. HIGGS keeps
         * a pulled object out of the player's own collision the same way.
         */
        for (const bool isLeft : { false, true }) {
            const Hand& hand = isLeft ? _leftHand : _rightHand;
            const auto pulled = hand.pullFlightBodyIds();
            if (pulled.empty()) {
                continue;
            }
            const std::uint8_t bit = isLeft ? 2 : 1;
            const std::uint32_t bodyCount = _bodyBoneColliders.getBodyCount();
            for (std::uint32_t i = 0; i < bodyCount; ++i) {
                const auto bodyId = _bodyBoneColliders.getBodyIdAtomic(i);
                BodyBoneColliderMetadata metadata{};
                if (_bodyBoneColliders.tryGetBodyMetadataAtIndexAtomic(i, bodyId, metadata) && metadata.valid) {
                    add(colliders, colliderCount, bodyId, bit);
                }
            }
            const std::uint32_t handColliderCount = hand.getHandColliderBodyCount();
            for (std::uint32_t i = 0; i < handColliderCount; ++i) {
                const auto bodyId = hand.getHandColliderBodyIdAtomic(i);
                if (bodyId != INVALID_BODY_ID) {
                    add(colliders, colliderCount, bodyId, bit);
                }
            }
            if (handColliderCount == 0 && hand.hasCollisionBody()) {
                add(colliders, colliderCount, hand.getCollisionBodyId().value, bit);
            }
            for (const auto bodyId : pulled) {
                add(held, heldCount, bodyId, bit);
            }
        }
        /*
         * A hinge or slider moves with the hand that holds it: that hand and its
         * whole arm, whose elbow follows the hand, would push it back against
         * the pull. Only their pairs with that body drop; the torso still blocks.
         */
        for (const bool isLeft : { false, true }) {
            TouchGrabRuntime::HandReport report{};
            if (!_touchGrabRuntime.getHandReport(isLeft, report) ||
                report.kind == ::rock::api::touch::TouchGrabKind::FixedAnchor) {
                continue;
            }
            const Hand& hand = isLeft ? _leftHand : _rightHand;
            const std::uint8_t bit = isLeft ? 2 : 1;
            const auto ownSide = isLeft ? body_zone::BodyZoneSide::Left : body_zone::BodyZoneSide::Right;
            const std::uint32_t bodyCount = _bodyBoneColliders.getBodyCount();
            for (std::uint32_t i = 0; i < bodyCount; ++i) {
                const auto bodyId = _bodyBoneColliders.getBodyIdAtomic(i);
                BodyBoneColliderMetadata metadata{};
                if (_bodyBoneColliders.tryGetBodyMetadataAtIndexAtomic(i, bodyId, metadata) && metadata.valid &&
                    metadata.side == ownSide) {
                    add(colliders, colliderCount, bodyId, bit);
                }
            }
            const std::uint32_t handColliderCount = hand.getHandColliderBodyCount();
            for (std::uint32_t i = 0; i < handColliderCount; ++i) {
                const auto bodyId = hand.getHandColliderBodyIdAtomic(i);
                if (bodyId != INVALID_BODY_ID) {
                    add(colliders, colliderCount, bodyId, bit);
                }
            }
            const auto proxyId = _dynamicHandCollision.proxyBodyIdForDebug(isLeft, 0).value;
            if (proxyId != INVALID_BODY_ID) {
                add(colliders, colliderCount, proxyId, bit);
            }
            add(held, heldCount, report.bodyId, bit);
            // Keyframed, it never collided with its cabinet, frame or floor; held, it still must not.
            for (std::size_t i = 0; i < heldCount; ++i) {
                if (held[i].bodyId == report.bodyId) {
                    held[i].passesStatic = report.keyframedMechanism;
                }
            }
        }
        native_player_collision::publishHeldExclusions(world, std::span(colliders).first(colliderCount),
            std::span(held).first(heldCount));
    }

    void PhysicsInteraction::publishWeaponHandExclusion(RE::hknpWorld* world)
    {
        std::array<native_player_collision::WeaponHandBody, native_player_collision::kMaximumWeaponHandBodies> bodies{};
        std::size_t count = 0;
        for (const auto& state : _suppression.weaponHands) {
            for (std::size_t i = 0; i < state.bodyCount && count < bodies.size(); ++i) {
                bodies[count++] = state.bodies[i];
            }
        }
        native_player_collision::publishWeaponHands(world, std::span(bodies).first(count));
    }

    void PhysicsInteraction::captureHandColliderBones()
    {
        performance_profiler::ScopedTimer captureTimer(performance_profiler::Scope::HandBoneCapture);
        (void)_handColliderBoneReader.capture(skeleton_bone_debug_math::DebugSkeletonBoneMode::HandsAndForearmsOnly,
            skeleton_bone_debug_math::DebugSkeletonBoneSource::GameRootFlattenedBoneTree,
            SkeletonBoneCaptureSpace::Controller, _handColliderBoneSnapshot);
    }

    void PhysicsInteraction::updateHandCollisions(const PhysicsFrameContext& frame)
    {
        performance_profiler::ScopedTimer profilerTimer(performance_profiler::Scope::HandColliderUpdate);

        if (!runtime_state::isLocalSkeletonReady()) {
            return;
        }

        auto* world = frame.hknpWorld;

        if (!_rightHand.hasCollisionBody() || !_leftHand.hasCollisionBody()) {
            if (frame.reloadBoundaryActive) {
                return;
            }
            if (_lifecycle.handColliderCreateRetrySeconds > 0.0f) {
                _lifecycle.handColliderCreateRetrySeconds -= (std::max)(0.0f, frame.deltaSeconds);
                return;
            }

            ROCK_LOG_SAMPLE_WARN(Hand, 2000,
                "Hand collider runtime missing generated bodies; recreating rightBody={} leftBody={}",
                _rightHand.hasCollisionBody() ? "yes" : "no", _leftHand.hasCollisionBody() ? "yes" : "no");
            destroyHandCollisions(frame.bhkWorld);
            // createHandCollisions sets the pause itself: none while the
            // skeleton pose is unreadable, so the hands return the frame it is.
            if (createHandCollisions(frame.hknpWorld, frame.bhkWorld)) {
                markGeneratedBodiesRebuilt(frame.bhkWorld, frame.hknpWorld);
            }
            return;
        }

        _rightHand.updateDelayedGrabHandCollisionRestore(world, frame.deltaSeconds);
        _leftHand.updateDelayedGrabHandCollisionRestore(world, frame.deltaSeconds);
        updateWeaponHandSuppression(world, frame.deltaSeconds);

        if (frame.right.disabled && frame.left.disabled) {
            return;
        }
        captureHandColliderBones();
        // An invalid capture still reaches each owner's drive-failure/rebuild
        // handling; makeBoneLookup rejects it before any pose is queued.
        // Neither collider update writes the skeleton or hand-chain transport.
        // Both sides therefore consume the same freshly copied controller pose.
        if (!frame.right.disabled) {
            _rightHand.updateCollisionTransform(world, frame.right.rawHandWorld, frame.deltaSeconds,
                _handColliderBoneSnapshot);
        }
        if (!frame.left.disabled) {
            _leftHand.updateCollisionTransform(world, frame.left.rawHandWorld, frame.deltaSeconds,
                _handColliderBoneSnapshot);
        }
    }

    void PhysicsInteraction::updateBodyBoneCollisions(const PhysicsFrameContext& frame)
    {
        performance_profiler::ScopedTimer profilerTimer(performance_profiler::Scope::BodyColliderUpdate);

        if (!runtime_state::isLocalSkeletonReady()) {
            return;
        }

        if (!_bodyBoneColliders.hasBodies()) {
            if (frame.reloadBoundaryActive) {
                return;
            }
            if (_lifecycle.bodyBoneColliderCreateRetrySeconds > 0.0f) {
                _lifecycle.bodyBoneColliderCreateRetrySeconds -= (std::max)(0.0f, frame.deltaSeconds);
                return;
            }

            (void)createBodyBoneCollisions(frame.hknpWorld, frame.bhkWorld);
            return;
        }

        _bodyBoneColliders.update(frame.hknpWorld, frame.deltaSeconds);
    }

    bool PhysicsInteraction::isNativePlayerCollisionBody(RE::bhkWorld* bhk, RE::hknpWorld* hknp,
        std::uint32_t bodyId) const
    {
        if (!bhk || !hknp || !contact_pipeline_policy::isValidBodyId(bodyId)) {
            return false;
        }

        if (bodyId == _rightHand.getCollisionBodyId().value || bodyId == _leftHand.getCollisionBodyId().value ||
            _rightHand.isHandColliderBodyId(bodyId) || _leftHand.isHandColliderBodyId(bodyId) ||
            _rightHand.isHeldBodyId(bodyId) || _leftHand.isHeldBodyId(bodyId) ||
            _weaponCollision.isWeaponBodyIdAtomic(bodyId) || _secondaryWeaponCollision.isWeaponBodyIdAtomic(bodyId) ||
            _bodyBoneColliders.isColliderBodyIdAtomic(bodyId)) {
            return false;
        }

        std::uint32_t filterInfo = 0;
        if (!body_collision::tryReadFilterInfo(hknp, RE::hknpBodyId{ bodyId }, filterInfo)) {
            return false;
        }

        const std::uint32_t layer = filterInfo & collision_layer_policy::FO4_LAYER_FILTER_MASK;
        if (!collision_layer_policy::isNativePlayerCollisionBodyLayer(layer)) {
            return false;
        }

        auto* resolvedRef = resolveBodyToRef(bhk, hknp, RE::hknpBodyId{ bodyId });
        auto* player = RE::PlayerCharacter::GetSingleton();
        if (resolvedRef) {
            return resolvedRef == player;
        }
        // Unresolved ownership is accepted only with positive player-tree
        // ancestry, never merely because reference resolution failed.
        const auto snapshot = havok_runtime::snapshotBodyIdentity(hknp, RE::hknpBodyId{ bodyId });
        auto* firstPerson = f4vr::getFirstPersonSkeleton();
        auto* thirdPerson = f4vr::getWorldRootNode();
        auto* node = havok_runtime::getOwnerNodeFromCollisionObject(snapshot.collisionObject);
        for (unsigned depth = 0; node && depth < 64; ++depth) {
            if (node == firstPerson || node == thirdPerson) {
                return true;
            }
            RE::NiNode* parent = nullptr;
            if (!native_memory::tryReadValue(&node->parent, parent) || parent == node) {
                ROCK_LOG_SAMPLE_WARN(PhysicsSafety, 5000,
                    "Native player body identity rejected: bodyId={} stage=owner-ancestry depth={}", bodyId, depth);
                return false;
            }
            node = parent;
        }
        return false;
    }

    void PhysicsInteraction::clearNativePlayerCollisionFilter(RE::hknpWorld* hknp)
    {
        native_player_collision::publish(hknp, {});
        _suppression.nativePlayerRefreshSeconds = 0.0f;
    }

    void PhysicsInteraction::updateNativePlayerCollisionFilter(RE::bhkWorld* bhk, RE::hknpWorld* hknp,
        float deltaSeconds)
    {
        if (!bhk || !hknp) {
            native_player_collision::abandon();
            return;
        }

        // Rescan the player's bodies every 30/90 s (the historical 30-frame
        // cadence at the 90 Hz tuning baseline), rate-independent in seconds.
        constexpr float kNativePlayerRefreshSeconds = 30.0f / 90.0f;
        if (_suppression.nativePlayerRefreshSeconds > 0.0f) {
            if (std::isfinite(deltaSeconds) && deltaSeconds > 0.0f) {
                _suppression.nativePlayerRefreshSeconds -= deltaSeconds;
            }
            return;
        }
        _suppression.nativePlayerRefreshSeconds = kNativePlayerRefreshSeconds;

        performance_profiler::ScopedTimer profilerTimer(performance_profiler::Scope::NativePlayerRefresh);

        struct NativePlayerBodyScanContext
        {
            PhysicsInteraction* self = nullptr;
            RE::bhkWorld* bhk = nullptr;
            RE::hknpWorld* hknp = nullptr;
            std::array<std::uint32_t, native_player_collision::kMaximumPlayerBodies> bodyIds{};
            std::uint32_t bodyCount = 0;
            bool overflow = false;
            std::array<std::uint32_t, 512> visited{};

            bool alreadyVisited(std::uint32_t bodyId)
            {
                const auto key = bodyId + 1u; // Scanner admits only IDs <= 0xFFFFF.
                std::size_t slot = (bodyId * 2654435761u) & (visited.size() - 1);
                for (std::size_t probe = 0; probe < visited.size(); ++probe) {
                    if (visited[slot] == key)
                        return true;
                    if (visited[slot] == 0) {
                        visited[slot] = key;
                        return false;
                    }
                    slot = (slot + 1) & (visited.size() - 1);
                }
                return false; // Full scratch never prevents discovery.
            }

            bool contains(std::uint32_t bodyId) const
            {
                for (std::uint32_t i = 0; i < bodyCount && i < bodyIds.size(); ++i) {
                    if (bodyIds[i] == bodyId) {
                        return true;
                    }
                }
                return false;
            }

            void append(std::uint32_t bodyId)
            {
                if (alreadyVisited(bodyId))
                    return;
                if (!self || !self->isNativePlayerCollisionBody(bhk, hknp, bodyId) || contains(bodyId)) {
                    return;
                }
                if (bodyCount >= bodyIds.size()) {
                    overflow = true;
                    return;
                }
                bodyIds[bodyCount++] = bodyId;
            }
        } scanContext{ this, bhk, hknp };

        auto visitBody = [](std::uint32_t bodyId, void* userData) {
            auto* context = static_cast<NativePlayerBodyScanContext*>(userData);
            if (!context) {
                return false;
            }
            context->append(bodyId);
            return true;
        };

        auto scanCollisionObject = [&](RE::NiCollisionObject* collisionObject) {
            havok_runtime::forEachPhysicsSystemBodyIdDetailed(collisionObject, hknp, 256, visitBody, &scanContext);
        };

        auto scanNode = [&](auto&& self, RE::NiAVObject* node, int depth) -> void {
            if (!node || depth <= 0) {
                return;
            }

            scanCollisionObject(node->collisionObject.get());
            if (auto* niNode = node->IsNode()) {
                auto& children = niNode->GetRuntimeData().children;
                for (auto i = decltype(children.size()){ 0 }; i < children.size(); ++i) {
                    if (auto* child = children[i].get()) {
                        self(self, child, depth - 1);
                    }
                }
            }
        };

        {
            // Freeze membership only during discovery.
            havok_world_lock::ScopedWorldReadLock readLock(hknp);
            if (auto* player = RE::PlayerCharacter::GetSingleton()) {
                if (player->currentProcess && player->currentProcess->middleHigh &&
                    player->currentProcess->middleHigh->poseBound) {
                    scanCollisionObject(player->currentProcess->middleHigh->poseBound.get());
                }
            }
            scanNode(scanNode, f4vr::getFirstPersonSkeleton(), 64);
            scanNode(scanNode, f4vr::getWorldRootNode(), 64);
        }

        if (scanContext.overflow && !_suppression.nativePlayerOverflowLogged) {
            _suppression.nativePlayerOverflowLogged = true;
            ROCK_LOG_WARN(Hand,
                "Native player contact filter capacity exceeded; additional bodies retain native collision "
                "(capacity={})",
                native_player_collision::kMaximumPlayerBodies);
        } else if (!scanContext.overflow) {
            _suppression.nativePlayerOverflowLogged = false;
        }

        std::array<native_player_collision::BodyIdentity, native_player_collision::kMaximumPlayerBodies> bodies{};
        std::size_t count = 0;
        for (std::uint32_t i = 0; i < scanContext.bodyCount; ++i) {
            const auto body = havok_runtime::snapshotBodyIdentity(hknp, RE::hknpBodyId{ scanContext.bodyIds[i] });
            auto* ownerNode =
                body.valid ? havok_runtime::getOwnerNodeFromCollisionObject(body.collisionObject) : nullptr;
            if (body.valid && body.collisionObject && ownerNode) {
                bodies[count++] = { body.bodyId.value, body.motionIndex,
                    reinterpret_cast<std::uintptr_t>(body.collisionObject),
                    reinterpret_cast<std::uintptr_t>(ownerNode) };
            }
        }
        native_player_collision::publish(hknp, { bodies.data(), count });
    }
}
