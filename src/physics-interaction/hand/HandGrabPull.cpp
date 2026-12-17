// Far grabs: the dynamic pull that flies a selected object toward the hand
// (startDynamicPull, updateDynamicPull) and the pull-preparation state an
// object keeps while it is pulled, restored or handed to a physical drop when
// the pull ends without a grab.
#include "physics-interaction/hand/HandGrabInternal.h"
#include "physics-interaction/hand/HandGrabHeldBodyFlags.h"
#include "physics-interaction/hand/HandGrabHeldBodyMotion.h"
#include "physics-interaction/hand/HandGrabLifecycleRestore.h"
#include "physics-interaction/hand/HandGrabMeshLongAxis.h"
#include "physics-interaction/weapon/classification/WeaponEffectGeometry.h"

namespace rock
{

    namespace
    {
        std::uint32_t bodySetRejectCount(const object_physics_body_set::ObjectPhysicsBodySet& bodySet,
            physics_body_classifier::BodyRejectReason reason)
        {
            const auto index = static_cast<std::size_t>(reason);
            if (index >= bodySet.diagnostics.rejectCounts.size()) {
                return 0;
            }
            return bodySet.diagnostics.rejectCounts[index];
        }

        held_object_drive_policy::HeldBodySetDriveDecision classifyHeldBodySetDrive(
            const object_physics_body_set::ObjectPhysicsBodySet& beforePrepBodySet,
            const object_physics_body_set::ObjectPhysicsBodySet& preparedBodySet, bool incompleteNativeScan,
            bool carriedRigidAssembly)
        {
            const auto uniqueMotionCount = preparedBodySet.forEachUniqueAcceptedMotion([](const auto&) {});
            return held_object_drive_policy::evaluateHeldBodySetDrive(held_object_drive_policy::HeldBodySetDriveInput{
                .acceptedBodyCount = static_cast<std::uint32_t>(preparedBodySet.acceptedCount()),
                .uniqueMotionCount = static_cast<std::uint32_t>(uniqueMotionCount),
                .rejectedFixedOrNonDynamicCount =
                    bodySetRejectCount(preparedBodySet, physics_body_classifier::BodyRejectReason::StaticMotion) +
                    bodySetRejectCount(preparedBodySet,
                        physics_body_classifier::BodyRejectReason::NotDynamicAfterActivePrep),
                .scanFailureCount =
                    beforePrepBodySet.diagnostics.scanFailures + preparedBodySet.diagnostics.scanFailures,
                .invalidPhysicsSystemCount = beforePrepBodySet.diagnostics.invalidPhysicsSystems +
                    preparedBodySet.diagnostics.invalidPhysicsSystems,
                .incompleteNativeScan = incompleteNativeScan,
                .carriedRigidAssembly = carriedRigidAssembly,
            });
        }

        // The pulled mesh point in Havok units, carried by the primary body.
        bool resolvePulledMeshPointHavok(RE::hknpWorld* world, std::uint32_t primaryBodyId,
            const RE::NiPoint3& meshPointBodyLocal, RE::NiPoint3& outHavok)
        {
            RE::NiTransform bodyWorld{};
            if (!tryGetBodyWorldTransform(world, RE::hknpBodyId{ primaryBodyId }, bodyWorld)) {
                return false;
            }
            const auto pointHavok = niPointToHkVector(transform_math::localPointToWorld(bodyWorld, meshPointBodyLocal));
            outHavok = RE::NiPoint3{ pointHavok.x, pointHavok.y, pointHavok.z };
            return std::isfinite(outHavok.x) && std::isfinite(outHavok.y) && std::isfinite(outHavok.z);
        }

        // The visual mesh point a pull brings to the palm: the surface point
        // nearest the mesh's bounds centre, or nearest the aimed hit.
        bool choosePulledMeshPoint(const std::vector<TriangleData>& triangles, bool useAimedPoint,
            const RE::NiPoint3& aimedPointWorld, RE::NiPoint3& outPointWorld)
        {
            if (triangles.empty()) {
                return false;
            }
            RE::NiPoint3 minimum = triangles.front().v0;
            RE::NiPoint3 maximum = minimum;
            for (const auto& triangle : triangles) {
                for (const auto* vertex : { &triangle.v0, &triangle.v1, &triangle.v2 }) {
                    minimum.x = (std::min)(minimum.x, vertex->x);
                    minimum.y = (std::min)(minimum.y, vertex->y);
                    minimum.z = (std::min)(minimum.z, vertex->z);
                    maximum.x = (std::max)(maximum.x, vertex->x);
                    maximum.y = (std::max)(maximum.y, vertex->y);
                    maximum.z = (std::max)(maximum.z, vertex->z);
                }
            }
            const RE::NiPoint3 target = useAimedPoint ? aimedPointWorld : (minimum + maximum) * 0.5f;
            float bestDistanceSquared = (std::numeric_limits<float>::max)();
            for (const auto& triangle : triangles) {
                float distanceSquared = 0.0f;
                const RE::NiPoint3 candidate = closestPointOnTriangleToPoint(target, triangle, distanceSquared);
                if (distanceSquared < bestDistanceSquared) {
                    bestDistanceSquared = distanceSquared;
                    outPointWorld = candidate;
                }
            }
            return bestDistanceSquared < (std::numeric_limits<float>::max)();
        }

        // Below this remaining flight time the seat turn runs at 1/this rate.
        constexpr float kPullSeatMinTurnSeconds = 0.1f;

        /*
         * Shortest rotation turning current into target, in world space. Built
         * from the world images of each frame's local axes (world = M * local),
         * so it assumes no row/column storage convention: R = D * C^T maps the
         * current axes onto the target axes. False when already aligned.
         */
        bool shortestRotationWorld(const RE::NiTransform& current, const RE::NiTransform& target,
            RE::NiPoint3& outAxis, float& outAngle)
        {
            const RE::NiPoint3 units[3]{ { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } };
            RE::NiPoint3 c[3];
            RE::NiPoint3 d[3];
            for (int i = 0; i < 3; ++i) {
                c[i] = normalizeOrZero(transform_math::localVectorToWorld(current, units[i]));
                d[i] = normalizeOrZero(transform_math::localVectorToWorld(target, units[i]));
                if (vector_math::lengthSquared(c[i]) < 0.5f || vector_math::lengthSquared(d[i]) < 0.5f) {
                    return false;
                }
            }
            const auto component = [](const RE::NiPoint3& v, int index) {
                return index == 0 ? v.x : (index == 1 ? v.y : v.z);
            };
            float r[3][3]{};
            for (int row = 0; row < 3; ++row) {
                for (int column = 0; column < 3; ++column) {
                    for (int i = 0; i < 3; ++i) {
                        r[row][column] += component(d[i], row) * component(c[i], column);
                    }
                }
            }
            const float cosine = std::clamp((r[0][0] + r[1][1] + r[2][2] - 1.0f) * 0.5f, -1.0f, 1.0f);
            outAngle = std::acos(cosine);
            if (!std::isfinite(outAngle) || outAngle < 0.005f) {
                return false;
            }
            RE::NiPoint3 axis{ r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1] };
            if (vector_math::lengthSquared(axis) < 1.0e-8f) {
                // Half turn: R + I = 2 a a^T, so its largest column is the axis.
                int best = 0;
                float bestLength = -1.0f;
                for (int column = 0; column < 3; ++column) {
                    const RE::NiPoint3 candidate{ r[0][column] + (column == 0 ? 1.0f : 0.0f),
                        r[1][column] + (column == 1 ? 1.0f : 0.0f), r[2][column] + (column == 2 ? 1.0f : 0.0f) };
                    if (vector_math::lengthSquared(candidate) > bestLength) {
                        bestLength = vector_math::lengthSquared(candidate);
                        best = column;
                    }
                }
                axis = RE::NiPoint3{ r[0][best] + (best == 0 ? 1.0f : 0.0f), r[1][best] + (best == 1 ? 1.0f : 0.0f),
                    r[2][best] + (best == 2 ? 1.0f : 0.0f) };
            }
            outAxis = normalizeOrZero(axis);
            return vector_math::lengthSquared(outAxis) > 0.5f;
        }

        void setHeldLinearVelocity(RE::hknpWorld* world, RE::hknpBodyId primaryBodyId,
            const std::vector<std::uint32_t>& heldBodyIds, const RE::NiPoint3& linearVelocity,
            float angularVelocityKeep = 1.0f, bool includeConnectedBodies = true)
        {
            setHeldVelocity(world, primaryBodyId, heldBodyIds, linearVelocity, RE::NiPoint3{}, false,
                angularVelocityKeep, includeConnectedBodies, false);
        }
    }

    void Hand::clearPullPrepTracking()
    {
        _pullActiveLifecycle.clear();
        _pullPrep.hknpWorld = nullptr;
        _pullPrep.rootNode.reset();
        _pullPrep.refr.reset();
        _pullPrep.targetKind = grab_target::Kind::LooseObject;
        _pullPrep.originalMotionPropsId = 1;
        _pullPrep.restoreArmed = false;
    }

    void Hand::restorePullPrepIfActive(const char* context)
    {
        if (!_pullPrep.restoreArmed) {
            return;
        }

        const std::uint32_t primaryBodyId =
            _pulledPrimaryBodyId != INVALID_BODY_ID ? _pulledPrimaryBodyId : active_grab_body_lifecycle::kInvalidBodyId;
        RE::NiAVObject* liveRoot = liveObjectRootForRestore(_pullPrep.refr.get());

        restoreActiveGrabLifecycle(_pullPrep.hknpWorld, liveRoot, _pullActiveLifecycle,
            _pullActiveLifecycle.restorePlanForFailure(), primaryBodyId, handName(),
            context ? context : "pull-prep-abandoned");
        if (liveRoot && _pullActiveLifecycle.hasIncompleteNativeScan()) {
            restoreIncompleteActivePrepRoot(liveRoot, _pullPrep.originalMotionPropsId, handName(),
                context ? context : "pull-prep-abandoned-incomplete-scan");
        }

        clearPullPrepTracking();
    }

    void Hand::finishPullPrepAsPhysicalDropIfActive(const char* context)
    {
        if (!_pullPrep.restoreArmed) {
            return;
        }

        const std::uint32_t primaryBodyId =
            _pulledPrimaryBodyId != INVALID_BODY_ID ? _pulledPrimaryBodyId : active_grab_body_lifecycle::kInvalidBodyId;
        const auto releaseRestorePolicy =
            active_grab_body_lifecycle::releaseRestorePolicyForTargetKind(_pullPrep.targetKind);
        const auto releasePlan = _pullActiveLifecycle.restorePlanForRelease(releaseRestorePolicy, _pullPrep.targetKind,
            active_grab_body_lifecycle::BodyReleaseIntent::PhysicalDrop);

        RE::NiAVObject* liveRoot = liveObjectRootForRestore(_pullPrep.refr.get());
        restoreActiveGrabLifecycle(_pullPrep.hknpWorld, liveRoot, _pullActiveLifecycle, releasePlan, primaryBodyId,
            handName(), context ? context : "pull-physical-drop");

        if (liveRoot && _pullActiveLifecycle.hasIncompleteNativeScan()) {
            if (active_grab_body_lifecycle::shouldSkipIncompleteScanRootRestore(releasePlan,
                    _pullPrep.originalMotionPropsId)) {
                ROCK_LOG_DEBUG(Hand,
                    "{} hand {}: skipped recursive root restore for converted loose-object physical pull drop "
                    "root='{}' motionProps={} preservedMotion={}",
                    handName(), context ? context : "pull-physical-drop", nodeDebugName(liveRoot),
                    _pullPrep.originalMotionPropsId, releasePlan.preservedConvertedMotionCount);
            } else {
                restoreIncompleteActivePrepRoot(liveRoot, _pullPrep.originalMotionPropsId, handName(),
                    context ? context : "pull-physical-drop-incomplete-scan");
            }
        }

        if (_pullPrep.hknpWorld && primaryBodyId != INVALID_BODY_ID) {
            const auto releaseActivation = activateHeldObjectBodySet(_pullPrep.hknpWorld, primaryBodyId, _pulledBodyIds);
            if (releaseActivation.failedActivationCount > 0) {
                ROCK_LOG_WARN(Hand,
                    "{} hand PULL physical-drop activation incomplete: primaryBody={} bodies={} activated={} failed={}",
                    handName(), primaryBodyId, releaseActivation.bodyCount, releaseActivation.activatedCount,
                    releaseActivation.failedActivationCount);
            }
        }

        clearPullPrepTracking();
    }

    bool Hand::consumePullPrepLifecycleForActiveGrab(RE::TESObjectREFR* refr,
        active_grab_body_lifecycle::BodyLifecycleSnapshot& outLifecycle)
    {
        if (!_pullPrep.restoreArmed || !refr || refr != _pullPrep.refr.get()) {
            return false;
        }

        outLifecycle = _pullActiveLifecycle;
        ROCK_LOG_DEBUG(Hand,
            "{} hand consumed pull prep lifecycle for held grab: formID={:08X} bodies={} incompleteScan={}", handName(),
            refr->GetFormID(), outLifecycle.size(), outLifecycle.hasIncompleteNativeScan() ? "yes" : "no");
        clearPullPrepTracking();
        return true;
    }

    void Hand::capturePullSeat(RE::hknpWorld* world, RE::NiAVObject* rootNode, const RE::NiPoint3& pulledMeshPointWorld)
    {
        _pullSeat.valid = false;
        saved_grab_offset::HandOffset offset{};
        bool fixedAidPose = false;
        if (!resolveAuthoredGrabOffset(_currentSelection, selectedLooseWeaponForm(_currentSelection) != nullptr, true,
                false, offset, fixedAidPose)) {
            return;
        }

        // The node the catch will place, by the same rule as the seat: the
        // root, or the grabbed body's node for an offset saved against it.
        // An object whose bodies move apart has no root seat to fly to.
        const RE::NiAVObject* frameNode = rootNode;
        const bool bodiesMoveApart = _pulledBodyIds.size() > 1 &&
            count_based_ammo::resolve(_currentSelection.refr).variant == count_based_ammo::Variant::None;
        if (!fixedAidPose && !offset.bodyNode.empty()) {
            const auto* ownerNode = getOwnerNodeFromBody(world, RE::hknpBodyId{ _pulledPrimaryBodyId });
            frameNode = ownerNode && offset.bodyNode == nodeDebugName(ownerNode) ? ownerNode : nullptr;
        } else if (!fixedAidPose && bodiesMoveApart) {
            frameNode = nullptr;
        }

        RE::NiTransform bodyWorld{};
        if (!frameNode || !isInvertiblePositiveScaleTransform(frameNode->world) ||
            !tryGetGrabAuthorityBodyWorldTransform(world, RE::hknpBodyId{ _pulledPrimaryBodyId }, bodyWorld)) {
            ROCK_LOG_DEBUG(Hand, "{} hand PULL flies without in-flight alignment: authored seat has no frame "
                                 "(bodyNode='{}' bodies={})",
                handName(), offset.bodyNode, _pulledBodyIds.size());
            return;
        }

        _pullSeat.objectProxyLocal = transform_math::makeIdentityTransform<RE::NiTransform>();
        _pullSeat.objectProxyLocal.translate = { offset.translateGame[0], offset.translateGame[1],
            offset.translateGame[2] };
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                _pullSeat.objectProxyLocal.rotate.entry[row][column] = offset.rotate[row * 3 + column];
            }
        }
        _pullSeat.bodyInFrame = transform_math::composeTransforms(transform_math::invertTransform(frameNode->world), bodyWorld);
        _pullSeat.frameScale = std::isfinite(frameNode->world.scale) && frameNode->world.scale > 0.0001f
            ? frameNode->world.scale
            : 1.0f;
        _pullSeat.meshPointBody = transform_math::worldPointToLocal(bodyWorld, pulledMeshPointWorld);
        _pullSeat.valid = isInvertiblePositiveScaleTransform(_pullSeat.bodyInFrame);
        ROCK_LOG_DEBUG(Hand, "{} hand PULL aligns in flight to the {} seat (frame '{}')", handName(),
            fixedAidPose ? "aid" : "authored", nodeDebugName(frameNode));
    }

    bool Hand::tryComputePullSeatBodyWorld(const RE::NiTransform& rawHandWorld, RE::NiTransform& outBodyWorld) const
    {
        RE::NiTransform proxyWorld{};
        if (!_pullSeat.valid || !tryComputeGrabProxyFrameForRawHand(rawHandWorld, proxyWorld)) {
            return false;
        }
        // The same placement the catch makes (tryResolveSavedGrabOffsetAttach,
        // resolveLooseWeaponPrimaryAttachFrame), on the live palm.
        auto frameWorld = grab_frame_math::objectFromGeneratedProxyLocalSpace(proxyWorld, _pullSeat.objectProxyLocal);
        frameWorld.scale = _pullSeat.frameScale;
        outBodyWorld = transform_math::composeTransforms(frameWorld, _pullSeat.bodyInFrame);
        return isInvertiblePositiveScaleTransform(outBodyWorld);
    }

    bool Hand::startDynamicPull(RE::hknpWorld* world, const RE::NiTransform& handWorldTransform)
    {
        /*
         * Long-range pull remains a dynamic-object operation. ROCK promotes the
         * selected object tree through FO4VR's recursive wrappers, scans the
         * resulting dynamic body set, and then sets a guided velocity on the
         * accepted motions every frame until arrival (PullFlightPolicy.h). It
         * avoids a keyframed object path that would conflict with the dynamic
         * grab constraint used after arrival.
         */
        if (!world || _state != HandState::SelectionLocked || !_currentSelection.isValid() ||
            !_currentSelection.isFarSelection) {
            return false;
        }
        _pullDriveDecision = {};

        auto* selectedRef = _currentSelection.refr;
        if (!selectedRef || selectedRef->IsDeleted() || selectedRef->IsDisabled()) {
            clearSelectionState(true);
            return false;
        }

        if (!grab_target::canUseRockDynamicPull(_currentSelection.targetKind)) {
            ROCK_LOG_DEBUG(Hand,
                "{} hand PULL blocked: targetKind={} formID={:08X}; actor targets require the loot/SCISSORS path",
                handName(), grab_target::name(_currentSelection.targetKind), selectedRef->GetFormID());
            clearSelectionState(true);
            return false;
        }

        auto* rootNode = selectedRef->Get3D();
        if (!rootNode) {
            ROCK_LOG_WARN(Hand, "{} hand PULL failed: selected ref has no 3D root", handName());
            clearSelectionState(true);
            return false;
        }

        restorePullPrepIfActive("new-pull");

        auto* ownerCell = selectedRef->GetParentCell();
        auto* bhkWorld = ownerCell ? ownerCell->GetbhkWorld() : nullptr;
        if (!bhkWorld) {
            ROCK_LOG_WARN(Hand, "{} hand PULL failed: selected ref has no bhkWorld", handName());
            clearSelectionState(true);
            return false;
        }

        auto* selectedBase = selectedRef->GetObjectReference();
        const char* selectedType = selectedBase ? selectedBase->GetFormTypeString() : "???";
        auto selectedNameView = selectedBase ? RE::TESFullName::GetFullName(*selectedBase, false) : std::string_view{};
        const std::string selectedName =
            selectedNameView.empty() ? std::string("(unnamed)") : std::string(selectedNameView);
        const bool selectedIsWeapon = selectedType && std::string_view(selectedType) == "WEAP";

        std::uint16_t selectedOriginalMotionPropsId = 1;
        auto selectedOriginalMotionType = physics_body_classifier::BodyMotionType::Unknown;
        if (_currentSelection.bodyId.value != INVALID_BODY_ID) {
            havok_runtime::tryReadBodyMotionPropertiesId(world, _currentSelection.bodyId,
                selectedOriginalMotionPropsId);
            if (auto* selectedBody = havok_runtime::getBody(world, _currentSelection.bodyId)) {
                selectedOriginalMotionType = physics_body_classifier::motionTypeFromBodyFlags(selectedBody->flags);
            }
        }

        const auto scanOptions = makeActiveGrabBodyScanOptions(_currentSelection);

        object_physics_body_set::ObjectPhysicsBodySet beforePrepBodySet;
        bool beforePrepScanCacheHit =
            tryUseGrabAcquisitionBeforePrepCache(bhkWorld, world, _currentSelection, scanOptions, beforePrepBodySet);
        if (!beforePrepScanCacheHit) {
            performance_profiler::ScopedTimer profilerTimer(performance_profiler::Scope::GrabAcquisitionBodyScan);
            beforePrepBodySet =
                object_physics_body_set::scanObjectPhysicsBodySet(bhkWorld, world, selectedRef, scanOptions);
        }
        active_grab_body_lifecycle::BodyLifecycleSnapshot pullLifecycle;
        pullLifecycle.captureBeforeActivePrep(beforePrepBodySet);
        bool motionConverted = false;
        bool collisionEnabled = false;
        {
            performance_profiler::ScopedTimer profilerTimer(performance_profiler::Scope::GrabAcquisitionActivePrep);
            motionConverted = physics_recursive_wrappers::setMotionRecursive(rootNode,
                physics_recursive_wrappers::MotionPreset::Dynamic, true, true, true);
            collisionEnabled = physics_recursive_wrappers::enableCollisionRecursive(rootNode, true, true, true);
        }
        auto restoreFailedPullPrep = [&]() {
            RE::NiAVObject* liveRoot = liveObjectRootForRestore(selectedRef);
            restoreActiveGrabLifecycle(world, liveRoot, pullLifecycle, pullLifecycle.restorePlanForFailure(),
                _pulledPrimaryBodyId != INVALID_BODY_ID ? _pulledPrimaryBodyId : _currentSelection.bodyId.value,
                handName(), "failed-pull-setup");
            if (liveRoot && pullLifecycle.hasIncompleteNativeScan()) {
                restoreIncompleteActivePrepRoot(liveRoot, selectedOriginalMotionPropsId, handName(),
                    "failed-pull-setup-incomplete-scan");
            } else if (liveRoot &&
                active_object_prep_policy::shouldRestoreMotionAfterFailedActivePrep(motionConverted,
                    selectedOriginalMotionPropsId)) {
                physics_recursive_wrappers::setMotionRecursive(liveRoot,
                    motionPresetFromMotionType(selectedOriginalMotionType, selectedOriginalMotionPropsId), true, true,
                    false);
            }
        };
        object_physics_body_set::ObjectPhysicsBodySet preparedBodySet;
        bool preparedBodySetPostPrepComplete = false;
        bool preparedScanCacheHit = tryBuildGrabAcquisitionPreparedBodySetFromCache(bhkWorld, world, _currentSelection,
            scanOptions, preparedBodySet, preparedBodySetPostPrepComplete);
        if (!preparedScanCacheHit || preparedBodySet.acceptedCount() == 0) {
            preparedScanCacheHit = false;
            preparedBodySetPostPrepComplete = true;
            performance_profiler::ScopedTimer profilerTimer(performance_profiler::Scope::GrabAcquisitionBodyScan);
            preparedBodySet =
                object_physics_body_set::scanObjectPhysicsBodySet(bhkWorld, world, selectedRef, scanOptions);
        }
        pullLifecycle.markPreparedBodies(preparedBodySet);
        if (preparedScanCacheHit && !preparedBodySetPostPrepComplete) {
            pullLifecycle.markIncompleteNativeScan();
        }
        // Count-based loose ammo flies as one rigid object led by its visible
        // branch body; the arrival grab restores the relation again.
        const bool carriedAmmoAssembly = restoreCountBasedAmmoAssembly(world, count_based_ammo::resolve(selectedRef),
            preparedBodySet, "pull");
        _pullDriveDecision = classifyHeldBodySetDrive(beforePrepBodySet, preparedBodySet,
            pullLifecycle.hasIncompleteNativeScan(), carriedAmmoAssembly);
        ROCK_LOG_DEBUG(Hand,
            "{} hand PULL scan: type={} weapon={} name='{}' formID={:08X} seedBody={} beforeBodies={} afterBodies={} "
            "accepted={} rejected={} "
            "seeded={} scanSource={}/{} preparedComplete={} cachedBodyIds={} cacheHits={} scanFailures={} "
            "invalidSystems={} benignSkips={} foreignSkips={} unresolvedAccepted={} unresolvedSkips={} "
            "collisionObjects={} visitedNodes={} driveMode={} driveReason={} linearScope={} angularScope={}",
            handName(), selectedType ? selectedType : "???", selectedIsWeapon ? "yes" : "no", selectedName,
            selectedRef->GetFormID(), scanOptions.seedBodyId, beforePrepBodySet.records.size(),
            preparedBodySet.records.size(), preparedBodySet.acceptedCount(), preparedBodySet.rejectedCount(),
            preparedBodySet.diagnostics.seedBodiesAdded, beforePrepScanCacheHit ? "cache" : "direct",
            preparedScanCacheHit ? "cache" : "direct", preparedBodySetPostPrepComplete ? "yes" : "no",
            preparedBodySet.diagnostics.cachedBodyIds, preparedBodySet.diagnostics.cachedScanHits,
            preparedBodySet.diagnostics.scanFailures, preparedBodySet.diagnostics.invalidPhysicsSystems,
            preparedBodySet.diagnostics.benignScanSkips, preparedBodySet.diagnostics.foreignRefBodySkips,
            preparedBodySet.diagnostics.unresolvedRefBodiesAccepted, preparedBodySet.diagnostics.unresolvedRefBodySkips,
            preparedBodySet.diagnostics.collisionObjects, preparedBodySet.diagnostics.visitedNodes,
            held_object_drive_policy::modeName(_pullDriveDecision.mode), _pullDriveDecision.reason,
            _pullDriveDecision.includeConnectedLinearVelocity ? "bodySet" : "primaryOnly",
            _pullDriveDecision.includeConnectedAngularVelocity ? "bodySet" : "primaryOnly");
        const RE::NiPoint3 grabPivotAForPrimaryChoice = computeGrabPivotAWorld(world, handWorldTransform);
        const RE::NiPoint3 primaryChoiceTarget =
            _currentSelection.hasHitPoint ? _currentSelection.hitPointWorld : grabPivotAForPrimaryChoice;
        const auto primaryChoice = carriedAmmoAssembly
            ? object_physics_body_set::PrimaryBodyChoice{ .bodyId = _ammoCarry.primaryBodyId,
                  .reason = object_physics_body_set::PrimaryBodyChoiceReason::SurfaceOwnerAccepted }
            : preparedBodySet.choosePrimaryBody(_currentSelection.bodyId.value,
                  object_physics_body_set::PurePoint3{ primaryChoiceTarget });

        if (primaryChoice.bodyId == INVALID_BODY_ID) {
            const auto* rejectedBody = diagnosticRejectedBodyRecord(preparedBodySet, _currentSelection.bodyId.value);
            ROCK_LOG_WARN(Hand,
                "{} hand PULL failed: no accepted dynamic body after recursive prep formID={:08X} beforeBodies={} "
                "afterBodies={} accepted={} rejected={} "
                "seeded={} scanFailures={} invalidSystems={} benignSkips={} foreignSkips={} unresolvedAccepted={} "
                "unresolvedSkips={} rejectReason={} rejectBody={} rejectLayer={} rejectMotion={} rejectFlags=0x{:08X} "
                "rejectMotionProps={} setMotion={} enableCollision={}",
                handName(), selectedRef->GetFormID(), beforePrepBodySet.records.size(), preparedBodySet.records.size(),
                preparedBodySet.acceptedCount(), preparedBodySet.rejectedCount(),
                preparedBodySet.diagnostics.seedBodiesAdded, preparedBodySet.diagnostics.scanFailures,
                preparedBodySet.diagnostics.invalidPhysicsSystems, preparedBodySet.diagnostics.benignScanSkips,
                preparedBodySet.diagnostics.foreignRefBodySkips,
                preparedBodySet.diagnostics.unresolvedRefBodiesAccepted,
                preparedBodySet.diagnostics.unresolvedRefBodySkips,
                rejectedBody ? physics_body_classifier::rejectReasonName(rejectedBody->rejectReason) : "none",
                rejectedBody ? rejectedBody->bodyId : INVALID_BODY_ID, rejectedBody ? rejectedBody->collisionLayer : 0,
                rejectedBody ? bodyMotionTypeName(rejectedBody->motionType) : "none",
                rejectedBody ? rejectedBody->bodyFlags : 0, rejectedBody ? rejectedBody->motionPropertiesId : 0,
                motionConverted ? "ok" : "failed", collisionEnabled ? "ok" : "failed");
            restoreFailedPullPrep();
            clearSelectionState(true);
            _pullDriveDecision = {};
            return false;
        }

        _pulledPrimaryBodyId = primaryChoice.bodyId;
        _pulledBodyIds = preparedBodySet.acceptedBodyIds();
        if (_pulledBodyIds.empty()) {
            _pulledBodyIds.push_back(_pulledPrimaryBodyId);
        }
        armPullCatchIntent(selectedRef, _pulledPrimaryBodyId, _currentSelection.targetKind);

        for (const auto bodyId : _pulledBodyIds) {
            physics_recursive_wrappers::activateBody(world, bodyId);
        }

        _currentSelection.bodyId = RE::hknpBodyId{ _pulledPrimaryBodyId };
        if (!_currentSelection.visualNode) {
            _currentSelection.visualNode = rootNode;
        }
        if (!_currentSelection.hitNode) {
            _currentSelection.hitNode = getOwnerNodeFromBody(world, RE::hknpBodyId{ _pulledPrimaryBodyId });
        }

        auto* motion = havok_runtime::getBodyMotion(world, RE::hknpBodyId{ _pulledPrimaryBodyId });
        if (!motion) {
            ROCK_LOG_WARN(Hand, "{} hand PULL failed: primary dynamic body has no motion bodyId={}", handName(),
                _pulledPrimaryBodyId);
            restoreFailedPullPrep();
            clearPullRuntimeState();
            clearSelectionState(true);
            return false;
        }

        const auto grabPivotWorld = computeGrabPivotAWorld(world, handWorldTransform);
        const auto grabPivotHavok = niPointToHkVector(grabPivotWorld);
        RE::NiTransform primaryBodyWorld{};
        const bool hasPrimaryBodyWorld =
            tryGetBodyWorldTransform(world, RE::hknpBodyId{ _pulledPrimaryBodyId }, primaryBodyWorld);

        /*
         * The pull brings the visual mesh to the palm, never the collision:
         * object collision often sits well off the visible surface, so flying
         * its centre of mass to the hand left the mesh short of the fingers.
         * The pulled point is the mesh surface point nearest the mesh's bounds
         * centre (PullToObjectCenterEnabled; a ray hit at selection range is aim
         * noise) or nearest the aimed hit, stored in the primary body's BODY
         * frame so it turns with the object. Arrival hands that point to the
         * catch as its selection hit, and the catch seats a mesh point on the
         * palm. An object without a visual mesh is not pulled.
         *
         * A weapon's mesh is the geometry its collision is generated from. Its
         * effect shapes (laser and flashlight beams, dots, reticles, glows)
         * reach metres past the gun; a bounds centre taken over them put the
         * pulled point in mid-air, and the gun flew past the hand to bring
         * that point to the palm.
         */
        RE::NiAVObject* pulledMeshNode = _currentSelection.visualNode ? _currentSelection.visualNode : rootNode;
        std::vector<TriangleData> pulledMeshTriangles;
        MeshExtractionStats pulledMeshStats;
        if (pulledMeshNode) {
            std::vector<GrabSurfaceTriangleData> pulledSurfaceTriangles;
            extractAllSurfaceTriangles(pulledMeshNode, pulledMeshTriangles, pulledSurfaceTriangles,
                (std::max)(1, g_rockConfig.rockObjectPhysicsTreeMaxDepth), &pulledMeshStats, false,
                selectedIsWeapon ? &weapon_effect_geometry::isEffectShape : nullptr);
        }
        RE::NiPoint3 pulledMeshPointWorld{};
        if (!choosePulledMeshPoint(pulledMeshTriangles,
                !g_rockConfig.rockPullToObjectCenterEnabled && _currentSelection.hasHitPoint,
                _currentSelection.hitPointWorld, pulledMeshPointWorld) ||
            !hasPrimaryBodyWorld) {
            ROCK_LOG_WARN(Hand, "{} hand PULL refused: no visual mesh to pull formID={:08X} meshNode='{}' triangles={}",
                handName(), selectedRef->GetFormID(), nodeDebugName(pulledMeshNode), pulledMeshTriangles.size());
            restoreFailedPullPrep();
            clearPullRuntimeState();
            clearSelectionState(true);
            return false;
        }
        _pullFlight.meshPointBodyLocal = transform_math::worldPointToLocal(primaryBodyWorld, pulledMeshPointWorld);

        /*
         * Long-object presentation capture: PCA of the same mesh at pull
         * start. The axis is frozen in primary-body local space so the flight
         * servo in updateDynamicPull can re-derive it from the live body pose
         * without touching nodes per frame.
         */
        _pullPresentation.axisBodyLocal = {};
        _pullPresentation.valid = false;
        if (g_rockConfig.rockPullLongAxisPresentationEnabled && hasPrimaryBodyWorld) {
            const auto longAxis = computeGrabMeshLongAxis(pulledMeshTriangles);
            if (longAxis.valid && longAxis.elongationRatio >= g_rockConfig.rockPullPresentationMinElongationRatio) {
                const RE::NiPoint3 axisBodyLocal =
                    normalizeOrZero(transform_math::worldVectorToLocal(primaryBodyWorld, longAxis.axisWorld));
                if (vector_math::lengthSquared(axisBodyLocal) > 0.000001f) {
                    _pullPresentation.axisBodyLocal = axisBodyLocal;
                    _pullPresentation.valid = true;
                }
            }
            ROCK_LOG_DEBUG(Hand,
                "{} hand PULL presentation axis: valid={} elongation={:.2f} tris={} reason={} "
                "axisLocal=({:.3f},{:.3f},{:.3f})",
                handName(), _pullPresentation.valid ? "yes" : "no", longAxis.elongationRatio, longAxis.triangleCount,
                longAxis.reason, _pullPresentation.axisBodyLocal.x, _pullPresentation.axisBodyLocal.y,
                _pullPresentation.axisBodyLocal.z);
        }
        // An object without a pose of its own borrows one from the library, so
        // it flies to a seat like an authored object.
        prepareLibraryGrabPose(selectedRef, rootNode, pulledMeshTriangles,
            _pulledBodyIds.size() <= 1 || carriedAmmoAssembly);
        capturePullSeat(world, rootNode, pulledMeshPointWorld);

        RE::NiPoint3 objectPointHavok{};
        if (!resolvePulledMeshPointHavok(world, _pulledPrimaryBodyId, _pullFlight.meshPointBodyLocal, objectPointHavok)) {
            const auto pointHavok = niPointToHkVector(pulledMeshPointWorld);
            objectPointHavok = RE::NiPoint3{ pointHavok.x, pointHavok.y, pointHavok.z };
        }
        const RE::NiPoint3 grabPivotPointHavok{ grabPivotHavok.x, grabPivotHavok.y, grabPivotHavok.z };
        const float pullDistance = (grabPivotPointHavok - objectPointHavok).Length();

        _pullFlight.elapsedSeconds = 0.0f;
        _pullFlight.durationSeconds = pull_motion_math::computePullDurationSeconds(pullDistance);
        _pullFlight.targetVelocity = {};
        _pullFlight.progress = {};
        _pullFlight.hasPreviousObjectPoint = false;
        const auto transition = applyTransition(HandTransitionRequest{ .event = HandInteractionEvent::BeginPull });
        if (!transition.accepted) {
            clearPullRuntimeState(false, "begin-pull-rejected");
            clearPullCatchIntent("beginPullRejected");
            restoreFailedPullPrep();
            return false;
        }
        _pullActiveLifecycle = pullLifecycle;
        _pullPrep.hknpWorld = world;
        _pullPrep.rootNode.reset(rootNode);
        _pullPrep.refr.reset(selectedRef);
        _pullPrep.targetKind = _currentSelection.targetKind;
        _pullPrep.originalMotionPropsId = selectedOriginalMotionPropsId;
        _pullPrep.restoreArmed = true;
        stopSelectionHighlight();

        ROCK_LOG_INFO(Hand,
            "{} hand PULL start: type={} weapon={} formID={:08X} primaryBody={} bodyCount={} driveMode={} "
            "linearScope={} angularScope={} seeded={} scanFailures={} invalidSystems={} benignSkips={} "
            "unresolvedAccepted={} distanceHk={:.3f} duration={:.3f}s setMotion={} enableCollision={} "
            "meshTriangles={} effectShapesIgnored={} pointFromBody={:.1f}",
            handName(), selectedType ? selectedType : "???", selectedIsWeapon ? "yes" : "no", selectedRef->GetFormID(),
            _pulledPrimaryBodyId, _pulledBodyIds.size(), held_object_drive_policy::modeName(_pullDriveDecision.mode),
            _pullDriveDecision.includeConnectedLinearVelocity ? "bodySet" : "primaryOnly",
            _pullDriveDecision.includeConnectedAngularVelocity ? "bodySet" : "primaryOnly",
            preparedBodySet.diagnostics.seedBodiesAdded, preparedBodySet.diagnostics.scanFailures,
            preparedBodySet.diagnostics.invalidPhysicsSystems, preparedBodySet.diagnostics.benignScanSkips,
            preparedBodySet.diagnostics.unresolvedRefBodiesAccepted, pullDistance, _pullFlight.durationSeconds,
            motionConverted ? "ok" : "failed", collisionEnabled ? "ok" : "failed", pulledMeshTriangles.size(),
            pulledMeshStats.filteredShapes, _pullFlight.meshPointBodyLocal.Length());
        return true;
    }

    bool Hand::updateDynamicPull(RE::hknpWorld* world, const RE::NiTransform& handWorldTransform, float deltaTime)
    {
        if (_state != HandState::Pulled || !world || _pulledPrimaryBodyId == INVALID_BODY_ID ||
            !_currentSelection.isValid()) {
            return false;
        }

        auto* selectedRef = _currentSelection.refr;
        if (!selectedRef || selectedRef->IsDeleted() || selectedRef->IsDisabled()) {
            ROCK_LOG_DEBUG(Hand, "{} hand PULL invalidated before arrival: selected ref unavailable", handName());
            clearSelectionState(true);
            return false;
        }

        auto* motion = havok_runtime::getBodyMotion(world, RE::hknpBodyId{ _pulledPrimaryBodyId });
        if (!motion) {
            ROCK_LOG_DEBUG(Hand, "{} hand PULL invalidated before arrival: primary motion missing bodyId={}",
                handName(), _pulledPrimaryBodyId);
            clearSelectionState(true);
            return false;
        }

        const auto grabPivotWorld = computeGrabPivotAWorld(world, handWorldTransform);
        const auto grabPivotHavokVector = niPointToHkVector(grabPivotWorld);
        const RE::NiPoint3 grabPivotHavok{ grabPivotHavokVector.x, grabPivotHavokVector.y, grabPivotHavokVector.z };
        RE::NiPoint3 objectPointHavok{};
        if (!resolvePulledMeshPointHavok(world, _pulledPrimaryBodyId, _pullFlight.meshPointBodyLocal, objectPointHavok)) {
            ROCK_LOG_DEBUG(Hand, "{} hand PULL invalidated before arrival: pulled mesh point unreadable bodyId={}",
                handName(), _pulledPrimaryBodyId);
            clearSelectionState(true);
            return false;
        }

        /*
         * With an authored seat the pulled mesh point flies to where the catch
         * will seat it on the live palm, and the body turns toward its seated
         * orientation for the whole flight. Without one it flies to the palm
         * pivot and the catch seats it dynamically.
         */
        RE::NiTransform seatBodyWorld{};
        const bool seatTracked = tryComputePullSeatBodyWorld(handWorldTransform, seatBodyWorld);
        RE::NiPoint3 flightTargetHavok = grabPivotHavok;
        RE::NiPoint3 seatTurnAxisWorld{};
        float seatTurnAngle = 0.0f;
        bool seatTurnNeeded = false;
        if (seatTracked) {
            const auto seatedPointHavok =
                niPointToHkVector(transform_math::localPointToWorld(seatBodyWorld, _pullSeat.meshPointBody));
            flightTargetHavok = RE::NiPoint3{ seatedPointHavok.x, seatedPointHavok.y, seatedPointHavok.z };
            RE::NiTransform bodyWorld{};
            seatTurnNeeded = tryGetGrabAuthorityBodyWorldTransform(world, RE::hknpBodyId{ _pulledPrimaryBodyId }, bodyWorld) &&
                shortestRotationWorld(bodyWorld, seatBodyWorld, seatTurnAxisWorld, seatTurnAngle);
        }
        // The target's own motion: arm, walking, turning. The flight leads it.
        pull_motion_math::updateTargetVelocity(_pullFlight.targetVelocity, flightTargetHavok, deltaTime);

        const float distanceGameUnits = (flightTargetHavok - objectPointHavok).Length() * havokToGameScale();
        _currentSelection.distance = distanceGameUnits;
        const float configuredAutoGrabDistance = pull_motion_math::kAutoGrabDistanceGameUnits;
        const float nearConvergeDistance =
            (std::max)(configuredAutoGrabDistance, g_rockConfig.rockGrabNearConvergeDistanceGameUnits);
        const float pocketBand = (std::max)(0.0f, g_rockConfig.rockGrabPocketRadiusGameUnits);
        const float arrivalDistance = (std::max)(configuredAutoGrabDistance,
            (std::min)(nearConvergeDistance, configuredAutoGrabDistance + pocketBand));
        const RE::NiPoint3 closestApproachHavok = _pullFlight.hasPreviousObjectPoint
            ? pull_motion_math::closestPointOnSegment(_pullFlight.previousObjectPointHavok, objectPointHavok, flightTargetHavok)
            : objectPointHavok;
        const float closestApproachGameUnits =
            (flightTargetHavok - closestApproachHavok).Length() * havokToGameScale();
        _pullFlight.previousObjectPointHavok = objectPointHavok;
        _pullFlight.hasPreviousObjectPoint = true;
        RE::NiPoint3 arrivalPointHavok = objectPointHavok;
        if (distanceGameUnits > arrivalDistance && closestApproachGameUnits <= arrivalDistance) {
            // The object crossed the catch sphere between frames. Put it back at
            // its closest approach, where a faster frame would have caught it.
            auto passBack = transform_math::makeIdentityTransform<RE::NiTransform>();
            passBack.translate = (closestApproachHavok - objectPointHavok) * havokToGameScale();
            const auto moved = moveBodySetRigidly(world, _pulledPrimaryBodyId, _pulledBodyIds, passBack);
            if (moved != 0)
                arrivalPointHavok = closestApproachHavok;
            ROCK_LOG_INFO(Hand,
                "{} hand PULL crossed the catch sphere between frames dist={:.1f} closest={:.1f} arrival={:.1f} "
                "movedBack={}",
                handName(), distanceGameUnits, closestApproachGameUnits, arrivalDistance, moved);
        }
        if (distanceGameUnits <= arrivalDistance || closestApproachGameUnits <= arrivalDistance) {
            _currentSelection.isFarSelection = false;
            _currentSelection.hitPointWorld = RE::NiPoint3{
                arrivalPointHavok.x * havokToGameScale(),
                arrivalPointHavok.y * havokToGameScale(),
                arrivalPointHavok.z * havokToGameScale(),
            };
            _currentSelection.hasHitPoint = true;
            /*
             * Arrival ends the flight at the hand: the object keeps the hand's
             * own motion and loses the homing speed (up to the flight's 10 m/s
             * cap at a 0.1 s time to go). Grab held now catches it as before;
             * without grab it falls free from the hand, inside the catch radius
             * for the catch window, instead of coasting on across the room.
             */
            setHeldVelocity(world, RE::hknpBodyId{ _pulledPrimaryBodyId }, _pulledBodyIds,
                _pullFlight.targetVelocity.velocityHavok, RE::NiPoint3{}, true, 1.0f,
                _pullDriveDecision.includeConnectedLinearVelocity, _pullDriveDecision.includeConnectedAngularVelocity);
            markPullCatchIntentArrived();
            _pullFlight.elapsedSeconds = 0.0f;
            _pullFlight.durationSeconds = 0.0f;
            applyTransition(HandTransitionRequest{ .event = HandInteractionEvent::PullArrivedClose });
            ROCK_LOG_DEBUG(Hand,
                "{} hand PULL arrived -> close grab window dist={:.1f} arrival={:.1f} configuredAuto={:.1f} "
                "near={:.1f} pocketBand={:.1f} seat={} seatAngleDeg={:.1f}",
                handName(), distanceGameUnits, arrivalDistance, configuredAutoGrabDistance, nearConvergeDistance,
                pocketBand, seatTracked ? "tracked" : (_pullSeat.valid ? "lost" : "none"),
                seatTurnNeeded ? seatTurnAngle * 57.29578f : 0.0f);
            return true;
        }

        // A flight that stops closing in on the hand is blocked by the world.
        const float distanceHavok = (flightTargetHavok - objectPointHavok).Length();
        if (pull_motion_math::updatePullProgress(_pullFlight.progress, distanceHavok, deltaTime)) {
            ROCK_LOG_INFO(Hand,
                "{} hand PULL blocked: closed less than {:.1f} in {:.2f}s dist={:.1f} closest={:.1f} elapsed={:.3f}s "
                "-> physical drop",
                handName(), pull_motion_math::kStallProgressHavok * havokToGameScale(),
                pull_motion_math::kStallSeconds, distanceGameUnits,
                _pullFlight.progress.closestDistanceHavok * havokToGameScale(), _pullFlight.elapsedSeconds);
            finishPullPrepAsPhysicalDropIfActive("pull-blocked");
            clearSelectionState(true);
            return false;
        }

        const auto flight = pull_motion_math::computePullFlight<RE::NiPoint3>(pull_motion_math::PullFlightInput<RE::NiPoint3>{
            .targetHavok = flightTargetHavok,
            .targetVelocityHavok = _pullFlight.targetVelocity.velocityHavok,
            .objectPointHavok = objectPointHavok,
            .elapsedSeconds = _pullFlight.elapsedSeconds,
            .durationSeconds = _pullFlight.durationSeconds,
        });
        _pullFlight.elapsedSeconds += (std::max)(0.0f, std::isfinite(deltaTime) ? deltaTime : 0.0f);
        if (!flight.valid) {
            ROCK_LOG_SAMPLE_WARN(Hand, g_rockConfig.rockLogSampleMilliseconds,
                "{} hand PULL flight solve not finite; body keeps its velocity this frame dist={:.1f}", handName(),
                distanceGameUnits);
            for (const auto bodyId : _pulledBodyIds) {
                physics_recursive_wrappers::activateBody(world, bodyId);
            }
            return false;
        }
        ROCK_LOG_SAMPLE_DEBUG(Hand, g_rockConfig.rockLogSampleMilliseconds,
            "{} hand PULL flight dist={:.1f} closest={:.1f} timeToGo={:.3f}s targetSpeed={:.2f} speed={:.2f} "
            "elapsed={:.3f}s duration={:.3f}s",
            handName(), distanceGameUnits, _pullFlight.progress.closestDistanceHavok * havokToGameScale(),
            flight.timeToGoSeconds, pull_motion_math::vectorLength(_pullFlight.targetVelocity.velocityHavok),
            pull_motion_math::vectorLength(flight.velocityHavok), _pullFlight.elapsedSeconds, _pullFlight.durationSeconds);

        /*
         * Seat turn: the angular velocity is SET each frame to cover the
         * remaining angle in the flight's time to go, never slower than the
         * presentation gain and capped by the presentation speed limit.
         * Recomputed from the live body and the live palm each frame, so it
         * follows the hand and cannot overshoot (rate * frame < 1).
         */
        RE::NiPoint3 seatAngularVelocity{};
        if (seatTurnNeeded) {
            const float timeToGo = flight.timeToGoSeconds;
            const float rate = (std::max)((std::max)(0.0f, g_rockConfig.rockPullPresentationAngularGainPerSecond),
                1.0f / (std::max)(timeToGo, kPullSeatMinTurnSeconds));
            const float angularSpeed = (std::min)(seatTurnAngle * rate,
                (std::max)(0.0f, g_rockConfig.rockPullPresentationMaxAngularSpeedRadiansPerSecond));
            seatAngularVelocity = seatTurnAxisWorld * angularSpeed;
            ROCK_LOG_SAMPLE_DEBUG(Hand, g_rockConfig.rockLogSampleMilliseconds,
                "{} hand PULL seat turn angleDeg={:.1f} speed={:.2f}rad/s timeToGo={:.3f}s dist={:.1f}", handName(),
                seatTurnAngle * 57.29578f, angularSpeed, timeToGo, distanceGameUnits);
        }

        /*
         * Long-object presentation (flight only): servo the mesh principal
         * axis toward the hand's cross-palm (thumb->pinky) line while the pull
         * drive owns the object, so long props arrive oriented for the grab.
         * The angular velocity is SET each frame from the remaining angle
         * (kinematic servo with exponential decay), so it cannot overshoot.
         * This path ends at pull arrival, before capture freezes the relation;
         * held objects keep the no-rotate rule.
         */
        RE::NiPoint3 presentationAngularVelocity = seatAngularVelocity;
        bool presentationActive = seatTurnNeeded;
        // An authored seat owns the orientation; the long-axis presentation is
        // for objects the catch will seat dynamically.
        if (!_pullSeat.valid && _pullPresentation.valid && g_rockConfig.rockPullLongAxisPresentationEnabled) {
            RE::NiTransform pulledBodyWorld{};
            if (tryGetBodyWorldTransform(world, RE::hknpBodyId{ _pulledPrimaryBodyId }, pulledBodyWorld)) {
                const RE::NiPoint3 currentAxisWorld = normalizeOrZero(
                    transform_math::localVectorToWorld(pulledBodyWorld, _pullPresentation.axisBodyLocal));
                /*
                 * The grip line is not pure cross-palm Z: the thumb sits in the
                 * way, so the natural long-object hold tilts a few degrees
                 * toward the fingers-forward X axis (tuned via settings).
                 */
                const RE::NiPoint3 crossPalmWorld =
                    transformHandspaceDirection(handWorldTransform, RE::NiPoint3{ 0.0f, 0.0f, 1.0f }, _isLeft);
                const RE::NiPoint3 fingerForwardWorld =
                    transformHandspaceDirection(handWorldTransform, RE::NiPoint3{ 1.0f, 0.0f, 0.0f }, _isLeft);
                RE::NiPoint3 targetAxisWorld = grab_three_phase::buildGripPresentationAxisTowardFingertips(
                    crossPalmWorld, fingerForwardWorld, g_rockConfig.rockPullPresentationGripAxisTiltDegrees);
                if (vector_math::lengthSquared(currentAxisWorld) > 0.000001f && vector_math::lengthSquared(targetAxisWorld) > 0.000001f) {
                    // The mesh axis has no sign: always rotate toward the nearest hemisphere.
                    if (vector_math::dot(currentAxisWorld, targetAxisWorld) < 0.0f) {
                        targetAxisWorld = RE::NiPoint3{ -targetAxisWorld.x, -targetAxisWorld.y, -targetAxisWorld.z };
                    }
                    const RE::NiPoint3 rotationAxis = vector_math::cross(currentAxisWorld, targetAxisWorld);
                    const float sinAngle = std::sqrt((std::max)(0.0f, vector_math::lengthSquared(rotationAxis)));
                    const float cosAngle = std::clamp(vector_math::dot(currentAxisWorld, targetAxisWorld), -1.0f, 1.0f);
                    const float angleRadians = std::atan2(sinAngle, cosAngle);
                    if (sinAngle > 0.000001f && angleRadians > 0.005f) {
                        const float angularSpeed = (std::min)(angleRadians *
                                (std::max)(0.0f, g_rockConfig.rockPullPresentationAngularGainPerSecond),
                            (std::max)(0.0f, g_rockConfig.rockPullPresentationMaxAngularSpeedRadiansPerSecond));
                        const float invSin = 1.0f / sinAngle;
                        presentationAngularVelocity = RE::NiPoint3{
                            rotationAxis.x * invSin * angularSpeed,
                            rotationAxis.y * invSin * angularSpeed,
                            rotationAxis.z * invSin * angularSpeed,
                        };
                        presentationActive = angularSpeed > 0.0f;
                    }
                }
            }
        }
        if (presentationActive) {
            setHeldVelocity(world, RE::hknpBodyId{ _pulledPrimaryBodyId }, _pulledBodyIds, flight.velocityHavok,
                presentationAngularVelocity, true, 1.0f, _pullDriveDecision.includeConnectedLinearVelocity,
                _pullDriveDecision.includeConnectedAngularVelocity);
        } else {
            setHeldLinearVelocity(world, RE::hknpBodyId{ _pulledPrimaryBodyId }, _pulledBodyIds,
                flight.velocityHavok, pull_motion_math::angularVelocityKeepForDamping(deltaTime),
                _pullDriveDecision.includeConnectedLinearVelocity);
        }
        for (const auto bodyId : _pulledBodyIds) {
            physics_recursive_wrappers::activateBody(world, bodyId);
        }

        return false;
    }

    bool Hand::pullCatchPointWithin(RE::hknpWorld* world, const RE::NiPoint3& originWorld, float radiusGameUnits,
        RE::NiPoint3* outPointWorld, float* outDistanceGameUnits) const
    {
        if (!world || !_pullCatchIntent.active || _pullCatchIntent.primaryBodyId == INVALID_BODY_ID ||
            !std::isfinite(radiusGameUnits) || radiusGameUnits <= 0.0f) {
            return false;
        }
        RE::NiPoint3 pointHavok{};
        if (!resolvePulledMeshPointHavok(world, _pullCatchIntent.primaryBodyId, _pullFlight.meshPointBodyLocal, pointHavok)) {
            return false;
        }
        const RE::NiPoint3 pointWorld = pointHavok * havokToGameScale();
        const float distance = vector_math::distance(originWorld, pointWorld);
        if (outPointWorld) {
            *outPointWorld = pointWorld;
        }
        if (outDistanceGameUnits) {
            *outDistanceGameUnits = distance;
        }
        return std::isfinite(distance) && distance <= radiusGameUnits;
    }

}
