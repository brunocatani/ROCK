#pragma once

#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string_view>
#include <vector>
#include "RE/NetImmerse/NiTransform.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/TransformMath.h"
#include "physics-interaction/VectorMath.h"
#include "physics-interaction/grab/GeneratedGrabFingerCalibration.h"
#include "physics-interaction/grab/GrabFingerPoseMath.h"
#include "physics-interaction/grab/MeshGrab.h"
#include "physics-interaction/hand/HandFrame.h"
#include "physics-interaction/hand/HandSkeleton.h"
#include "physics-interaction/hand/HandVisual.h"
#include "physics-interaction/performance/PerformanceProfiler.h"

namespace rock::grab_finger_pose_runtime
{
    /*
     * ROCK solves grasped fingers from the held object's triangle geometry and
     * lets FRIK own the rendered skeleton. Probe bases, open vectors, and palm
     * curl normals come directly from the live root flattened finger bones.
     */
    constexpr std::size_t kMaxFingerPoseCandidateTriangles = 2048;

    inline constexpr std::size_t kFingerSweepDebugProbeCount = 3;
    inline constexpr std::size_t kFingerSweepDebugPointsPerProbe = 9;

    enum class FingerPoseMeshRelation : std::uint8_t
    {
        CurrentMeshRequiresVirtualSeat,
        AlreadyAtCommandedSeat
    };

    [[nodiscard]] inline RE::NiPoint3 resolveFingerSweepBaseWorld(const RE::NiPoint3& liveProximalBaseWorld,
        const RE::NiPoint3& seatPointWorld, const RE::NiPoint3& grabAnchorWorld, bool useWholeMeshForMissingTargets,
        std::size_t explicitTargetCount, FingerPoseMeshRelation meshRelation)
    {
        const bool needsVirtualSeatShift = meshRelation == FingerPoseMeshRelation::CurrentMeshRequiresVirtualSeat &&
            useWholeMeshForMissingTargets && explicitTargetCount == 0;
        return needsVirtualSeatShift ? liveProximalBaseWorld + (seatPointWorld - grabAnchorWorld)
                                     : liveProximalBaseWorld;
    }

    enum class FingerSweepDebugState : std::uint8_t
    {
        Hit,
        ClosedLimit,
        MissFallback,
        OutOfReach,
        OverOpen
    };

    [[nodiscard]] inline const char* fingerSweepDebugStateName(FingerSweepDebugState state)
    {
        switch (state) {
        case FingerSweepDebugState::Hit:
            return "HIT";
        case FingerSweepDebugState::ClosedLimit:
            return "HIT@CLOSE-LIMIT";
        case FingerSweepDebugState::OutOfReach:
            return "OUT-OF-REACH";
        case FingerSweepDebugState::OverOpen:
            return "OVER-OPEN";
        case FingerSweepDebugState::MissFallback:
        default:
            return "MISS->FALLBACK";
        }
    }

    [[nodiscard]] inline const char* fingerSweepDebugFingerName(std::size_t finger)
    {
        constexpr std::array<const char*, 5> kNames{ "THUMB", "INDEX", "MIDDLE", "RING", "PINKY" };
        return finger < kNames.size() ? kNames[finger] : "UNKNOWN";
    }

    [[nodiscard]] inline const char* fingerSweepDebugProbeName(grab_finger_pose_math::CalibratedFingerProbe probe)
    {
        switch (probe) {
        case grab_finger_pose_math::CalibratedFingerProbe::Outer:
            return "OUTER";
        case grab_finger_pose_math::CalibratedFingerProbe::Inner:
            return "INNER";
        case grab_finger_pose_math::CalibratedFingerProbe::Tip:
        default:
            return "TIP";
        }
    }

    struct FingerSweepDebugFingerCapture
    {
        std::array<std::array<RE::NiPoint3, kFingerSweepDebugPointsPerProbe>, kFingerSweepDebugProbeCount>
            probePointsObjectLocal{};
        std::array<std::uint8_t, kFingerSweepDebugProbeCount> probePointCount{};
        std::array<grab_finger_pose_math::CalibratedFingerProbe, kFingerSweepDebugProbeCount> probeKind{
            grab_finger_pose_math::CalibratedFingerProbe::Tip,
            grab_finger_pose_math::CalibratedFingerProbe::Outer,
            grab_finger_pose_math::CalibratedFingerProbe::Inner,
        };
        std::array<RE::NiPoint3, kFingerSweepDebugProbeCount> authoredOpenPointObjectLocal{};
        std::array<std::uint8_t, kFingerSweepDebugProbeCount> authoredOpenPointValid{};
        std::array<float, kFingerSweepDebugProbeCount> probeStartOpenValue{};
        std::array<float, kFingerSweepDebugProbeCount> probeEndOpenValue{};
        RE::NiPoint3 pivotObjectLocal{};
        RE::NiPoint3 contactCenterObjectLocal{};
        RE::NiPoint3 hitPointObjectLocal{};
        RE::NiPoint3 hitNormalObjectLocal{};
        float contactRadiusObjectLocal = 0.0f;
        float publishedValue = 0.0f;
        float rawCurveValue = 0.0f;
        FingerSweepDebugState state = FingerSweepDebugState::MissFallback;
        grab_finger_calibration_data::BakedGrabThumbLane thumbLane =
            grab_finger_calibration_data::BakedGrabThumbLane::Wrap;
        std::uint8_t selectedProbeIndex = 0xFF;
        bool hasPivot = false;
        bool hasContact = false;
        bool hasHitPoint = false;
        bool hasHitNormal = false;
        bool valid = false;
    };

    struct FingerSweepDebugCapture
    {
        std::array<FingerSweepDebugFingerCapture, 5> fingers{};
        std::uint32_t spatialNodeVisits = 0;
        std::uint32_t spatialTriangleTests = 0;
        std::uint32_t candidateTriangleCount = 0;
        bool isLeft = false;
        bool inPowerArmor = false;
        bool valid = false;
    };

    struct FingerSweepDebugSnapshot
    {
        FingerSweepDebugCapture capture{};
        RE::NiTransform objectWorld{};
        bool valid = false;
    };

    inline constexpr std::uint8_t kCompleteFingerContactMask = 0x1Fu;

    struct SolvedGrabFingerPose
    {
        std::array<float, 5> values{ 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
        std::array<float, 15> jointValues{};
        std::array<RE::NiPoint3, 5> probeStart{};
        std::array<RE::NiPoint3, 5> probeEnd{};
        std::array<RE::NiPoint3, 5> surfaceAimTarget{};
        std::array<RE::NiPoint3, 5> surfaceAimNormal{};
        std::array<std::uint8_t, 5> surfaceAimTargetValid{};
        std::array<std::uint8_t, 5> surfaceAimNormalValid{};
        std::array<RE::NiPoint3, 5> surfaceAimTargetObjectLocal{};
        std::array<RE::NiPoint3, 5> surfaceAimNormalObjectLocal{};
        std::array<std::uint8_t, 5> surfaceAimTargetObjectLocalValid{};
        std::array<std::uint8_t, 5> surfaceAimNormalObjectLocalValid{};
        std::array<grab_finger_pose_math::FingerCurlValue::HitKind, 5> hitKind{};
        /*
         * Signed in-plane rotation (about the unsigned palm curl normal, baked
         * normal-sign already applied) from the arc zero to the contact row
         * each finger selected. Valid only for swept front contacts on
         * the palm-plane arc (thumb: Wrap lane only - alternate lanes solve in
         * a different plane). Diagnostics-only: the target-space solve can
         * report the exact calibrated contact row without re-reading rendered
         * finger geometry.
         */
        std::array<float, 5> contactArcRotationRadians{};
        std::array<std::uint8_t, 5> contactArcRotationValid{};
        std::uint8_t contactValidMask = 0;
        int hitCount = 0;
        int candidateTriangleCount = 0;
        int poseTargetCount = 0;
        std::uint32_t spatialNodeVisitCount = 0;
        std::uint32_t spatialTriangleTestCount = 0;
        bool solved = false;
        bool hasJointValues = false;
        bool hasObjectLocalSurfaceAim = false;
        bool usedSpatialIndex = false;
        bool usedAlternateThumbCurve = false;
        bool usedAlternateThumbSurfaceHit = false;
        bool thumbSurfaceFollowAllowed = true;
        grab_finger_calibration_data::BakedGrabThumbLane selectedThumbLane =
            grab_finger_calibration_data::BakedGrabThumbLane::Wrap;
        float selectedThumbLaneNormalBlend = 0.0f;
        float selectedThumbLaneLocalCorrectionStrength = 0.0f;
        bool usedLiveRootFlattenedFingerBones = false;
        bool hasThumbAlternateCurveFrame = false;
        RE::NiPoint3 thumbAlternateCurveBaseWorld{};
        RE::NiPoint3 thumbAlternateCurveOpenDirectionWorld{};
        RE::NiPoint3 thumbAlternateCurveNormalWorld{};
        float thumbAlternateCurveMaxCurlAngleRadians = 0.0f;
        bool hasThumbCurveDiagnostics = false;
        grab_finger_pose_math::FingerCurlValue thumbPrimaryCurve{};
        grab_finger_pose_math::FingerCurlValue thumbAlternateCurve{};
        grab_finger_pose_math::FingerCurlValue thumbSidePadCurve{};
    };

    [[nodiscard]] inline bool hasCompleteFingerContactEvidence(const SolvedGrabFingerPose& pose)
    {
        return pose.solved && pose.contactValidMask == kCompleteFingerContactMask;
    }

    enum class OppositionPocketKind : std::uint8_t
    {
        None = 0,
        ThumbIndex = 1,
        ThumbPinky = 2,
    };

    struct OppositionPocketEvidence
    {
        RE::NiPoint3 surfacePointWorld{};
        float fingerGapGameUnits = 0.0f;
        float gripToSurfaceDistanceGameUnits = (std::numeric_limits<float>::infinity)();
        std::uint8_t endpointMask = 0;
        std::uint8_t directEndpointMask = 0;
        std::size_t opposedFingerIndex = 0;
        OppositionPocketKind kind = OppositionPocketKind::None;
        bool valid = false;
    };

    [[nodiscard]] inline const char* oppositionPocketKindName(OppositionPocketKind kind)
    {
        switch (kind) {
        case OppositionPocketKind::ThumbIndex:
            return "thumb-index";
        case OppositionPocketKind::ThumbPinky:
            return "thumb-pinky";
        case OppositionPocketKind::None:
        default:
            return "none";
        }
    }

    /*
     * Weapon parts are not eligible for the regular whole-object pinch-size
     * test: a small slide or control often belongs to a much larger weapon.
     * This local witness instead requires the selected weapon surface to cross
     * the live pad-to-pad segment near the captured grip point, plus at least
     * one direct endpoint contact from the calibrated sweep. It can therefore
     * authorize one coherent opposition pose without treating an arbitrary
     * four-of-five contact mask as complete evidence.
     */
    [[nodiscard]] inline OppositionPocketEvidence findLocalOppositionPocketEvidence(
        const std::vector<TriangleData>& worldTriangles,
        const root_flattened_finger_skeleton_runtime::Snapshot& snapshot, const RE::NiPoint3& gripPointWorld,
        std::uint8_t directContactMask, float minFingerGapGameUnits, float maxFingerGapGameUnits,
        float maxGripToSurfaceDistanceGameUnits, float segmentProbeRadiusGameUnits = 0.5f)
    {
        OppositionPocketEvidence best{};
        const auto finitePoint = [](const RE::NiPoint3& point) {
            return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
        };
        if (!snapshot.valid || worldTriangles.empty() || !finitePoint(gripPointWorld)) {
            return best;
        }

        const float minGap = (std::max)(0.0f, std::isfinite(minFingerGapGameUnits) ? minFingerGapGameUnits : 1.0f);
        const float maxGap = (std::max)(minGap, std::isfinite(maxFingerGapGameUnits) ? maxFingerGapGameUnits : 12.0f);
        const float maxGripDistance = (std::max)(0.0f,
            std::isfinite(maxGripToSurfaceDistanceGameUnits) ? maxGripToSurfaceDistanceGameUnits : 8.0f);
        const float probeRadius =
            std::clamp(std::isfinite(segmentProbeRadiusGameUnits) ? segmentProbeRadiusGameUnits : 0.5f, 0.0f, 2.0f);

        const auto evaluatePair = [&](const std::size_t opposedFinger, const OppositionPocketKind kind) {
            OppositionPocketEvidence candidate{};
            if (opposedFinger >= snapshot.fingers.size() || !snapshot.fingers[0].valid ||
                !snapshot.fingers[opposedFinger].valid) {
                return candidate;
            }
            const std::uint8_t endpointMask = static_cast<std::uint8_t>((1u << 0u) | (1u << opposedFinger));
            const std::uint8_t directEndpointMask = static_cast<std::uint8_t>(directContactMask & endpointMask);
            if (directEndpointMask == 0) {
                return candidate;
            }

            const RE::NiPoint3 thumbPad = snapshot.fingers[0].points[2];
            const RE::NiPoint3 opposedPad = snapshot.fingers[opposedFinger].points[2];
            if (!finitePoint(thumbPad) || !finitePoint(opposedPad)) {
                return candidate;
            }
            const RE::NiPoint3 segment = opposedPad - thumbPad;
            const float gapSquared = grab_finger_pose_math::lengthSquared(segment);
            if (!std::isfinite(gapSquared) || gapSquared <= 0.000001f) {
                return candidate;
            }
            const float gap = std::sqrt(gapSquared);
            if (gap < minGap || gap > maxGap) {
                return candidate;
            }
            const RE::NiPoint3 direction = segment * (1.0f / gap);

            float bestGripDistance = (std::numeric_limits<float>::infinity)();
            RE::NiPoint3 bestSurfacePoint{};
            for (const auto& triangle : worldTriangles) {
                const grab_finger_pose_math::Triangle<RE::NiPoint3> mathTriangle{
                    triangle.v0,
                    triangle.v1,
                    triangle.v2,
                };
                float travel = 0.0f;
                RE::NiPoint3 surfacePoint{};
                if (grab_finger_pose_math::rayTriangleIntersection(thumbPad, direction, mathTriangle, gap, travel)) {
                    surfacePoint = thumbPad + direction * travel;
                } else if (probeRadius > 0.0f &&
                    grab_finger_pose_math::probeCapsuleTriangleIntersection(thumbPad, direction, mathTriangle, gap,
                        probeRadius, travel, &surfacePoint)) {
                    // The bounded capsule admits near-tangent mesh contact,
                    // while the grip-distance gate below keeps it local.
                } else {
                    continue;
                }

                const float gripDistanceSquared =
                    grab_finger_pose_math::lengthSquared(grab_finger_pose_math::sub(gripPointWorld, surfacePoint));
                if (!std::isfinite(gripDistanceSquared)) {
                    continue;
                }
                const float gripDistance = std::sqrt(gripDistanceSquared);
                if (gripDistance <= maxGripDistance && gripDistance < bestGripDistance) {
                    bestGripDistance = gripDistance;
                    bestSurfacePoint = surfacePoint;
                }
            }

            if (!std::isfinite(bestGripDistance)) {
                return candidate;
            }
            candidate.surfacePointWorld = bestSurfacePoint;
            candidate.fingerGapGameUnits = gap;
            candidate.gripToSurfaceDistanceGameUnits = bestGripDistance;
            candidate.endpointMask = endpointMask;
            candidate.directEndpointMask = directEndpointMask;
            candidate.opposedFingerIndex = opposedFinger;
            candidate.kind = kind;
            candidate.valid = true;
            return candidate;
        };

        const auto thumbIndex = evaluatePair(1, OppositionPocketKind::ThumbIndex);
        const auto thumbPinky = evaluatePair(4, OppositionPocketKind::ThumbPinky);
        if (thumbIndex.valid) {
            best = thumbIndex;
        }
        if (thumbPinky.valid &&
            (!best.valid || thumbPinky.gripToSurfaceDistanceGameUnits < best.gripToSurfaceDistanceGameUnits)) {
            best = thumbPinky;
        }
        return best;
    }

    /*
     * The arc zero reference reconstructed from the COMMANDED hand model:
     * chain bone origins of hFRIK's authored fully-open pose in hand-bone
     * space - the identical zero definition the offline bake uses
     * (normalize(distal_open_origin - base_origin)). Rendered finger bones
     * anchor the regular target-space solve: ROCK's own surface-aim local
     * transforms bend the rendered chain, so measuring the arc zero from
     * rendered geometry makes the result depend on the pose currently being
     * replaced. The authored-open direction is immutable and exactly matches
     * the calibration bake's reference.
     */
    [[nodiscard]] inline std::array<RE::NiPoint3, 5> computeCommandedOpenDirectionsHandLocal(
        const RE::NiTransform* openLocalTransforms /* 15 finger bones, finger-major */)
    {
        std::array<RE::NiPoint3, 5> result{};
        if (!openLocalTransforms) {
            return result;
        }
        for (std::size_t finger = 0; finger < result.size(); ++finger) {
            const RE::NiTransform& bone1 = openLocalTransforms[finger * 3];
            const RE::NiTransform bone2 = transform_math::composeTransforms(bone1, openLocalTransforms[finger * 3 + 1]);
            const RE::NiTransform bone3 = transform_math::composeTransforms(bone2, openLocalTransforms[finger * 3 + 2]);
            const RE::NiPoint3 span = bone3.translate - bone1.translate;
            const float lengthSquared = span.x * span.x + span.y * span.y + span.z * span.z;
            if (!std::isfinite(lengthSquared) || lengthSquared <= 0.000001f) {
                // Zero vector = "invalid" downstream; callers gate on magnitude.
                continue;
            }
            const float inverseLength = 1.0f / std::sqrt(lengthSquared);
            result[finger] = RE::NiPoint3{ span.x * inverseLength, span.y * inverseLength, span.z * inverseLength };
        }
        return result;
    }

    struct GrabFingerPoseTargetSet
    {
        std::array<RE::NiPoint3, 5> targets{};
        std::array<RE::NiPoint3, 5> targetNormals{};
        std::array<std::uint8_t, 5> targetValid{};
        std::array<std::uint8_t, 5> targetNormalValid{};
        RE::NiPoint3 seatPointWorld{};
        RE::NiPoint3 seatNormalWorld{};
        bool seatPointValid = false;
        bool seatNormalValid = false;
        bool useSeatPointForMissingTargets = true;
        bool useWholeMeshForMissingTargets = false;
        std::uint32_t targetCount = 0;
    };

    struct FingerPadSurfaceEvidence
    {
        RE::NiPoint3 startWorld{};
        RE::NiPoint3 endWorld{};
        RE::NiPoint3 hitPointWorld{};
        RE::NiPoint3 hitNormalWorld{};
        float distanceGameUnits = 0.0f;
        float quality = 0.0f;
        bool hit = false;
        bool fromClosestSurface = false;
        bool padMayBeInsideSurface = false;
    };

    struct FingerPadProbeOptions
    {
        float probeRadiusGameUnits = 1.0f;
        float probeDistanceGameUnits = 6.0f;
        float closestSurfaceMaxDistanceGameUnits = 4.0f;
        float targetOverrideMinQuality = 0.5f;
    };


    void captureSurfaceAimObjectLocal(SolvedGrabFingerPose& pose, const RE::NiTransform& objectWorldTransform);

    void useThumbIndexCurveOnlyPose(SolvedGrabFingerPose& pose);

    [[nodiscard]] SolvedGrabFingerPose resolveSurfaceAimObjectLocal(const SolvedGrabFingerPose& pose,
        const RE::NiTransform& objectWorldTransform);

    inline RE::NiPoint3 normalizedOrFallback(const RE::NiPoint3& value, const RE::NiPoint3& fallback)
    {
        const float lengthSquared = vector_math::lengthSquared(value);
        if (lengthSquared <= 0.000001f) {
            return normalizeDirection(fallback);
        }

        const float inv = 1.0f / std::sqrt(lengthSquared);
        return RE::NiPoint3(value.x * inv, value.y * inv, value.z * inv);
    }

    inline float distanceSquared(const RE::NiPoint3& a, const RE::NiPoint3& b)
    {
        const float dx = a.x - b.x;
        const float dy = a.y - b.y;
        const float dz = a.z - b.z;
        return dx * dx + dy * dy + dz * dz;
    }

    inline bool isFinitePoint(const RE::NiPoint3& point) { return vector_math::hasFiniteComponents(point); }

    struct FingerPoseSpatialQueryStats
    {
        std::uint32_t nodeVisits = 0;
        std::uint32_t triangleTests = 0;
    };

    /*
     * Immutable, object-local BVH for the bounded finger-pose triangle set.
     * A regular grab builds it once at commit, then every swept-arc sphere
     * probe queries the exact same triangles without linearly revisiting all
     * 2048 candidates. Nodes and triangles own no engine pointers, and query
     * uses a fixed stack so the runtime sweep performs no heap allocation.
     */

    class FingerPoseTriangleSpatialIndex
    {
    public:
        void clear();

        template <class TriangleContainer>
        bool buildFromLocalTriangles(const TriangleContainer& localTriangles)
        {
            performance_profiler::ScopedTimer timer(performance_profiler::Scope::GrabFingerIndexBuild);
            clear();
            const std::size_t triangleLimit = (std::min)(localTriangles.size(), kMaxFingerPoseCandidateTriangles);
            _triangles.reserve(triangleLimit);
            for (std::size_t i = 0; i < triangleLimit; ++i) {
                const auto& triangle = localTriangles[i];
                if (!isFinitePoint(triangle.v0) || !isFinitePoint(triangle.v1) || !isFinitePoint(triangle.v2)) {
                    continue;
                }
                _triangles.push_back(grab_finger_pose_math::Triangle<RE::NiPoint3>{
                    .v0 = triangle.v0,
                    .v1 = triangle.v1,
                    .v2 = triangle.v2,
                });
            }
            if (_triangles.empty()) {
                return false;
            }

            // Keep the original float centroid arithmetic, split axes and tie
            // order so indexed queries reproduce the direct sweep byte-for-byte.
            std::vector<TriangleBuildData> prepared;
            prepared.reserve(_triangles.size());
            for (const auto& triangle : _triangles) {
                TriangleBuildData entry{};
                entry.minimum = triangle.v0;
                entry.maximum = triangle.v0;
                expandBounds(entry.minimum, entry.maximum, triangle.v1);
                expandBounds(entry.minimum, entry.maximum, triangle.v2);
                entry.centroid = (triangle.v0 + triangle.v1 + triangle.v2) * (1.0f / 3.0f);
                prepared.push_back(entry);
            }
            _triangleIndices.resize(_triangles.size());
            for (std::size_t i = 0; i < _triangleIndices.size(); ++i) {
                _triangleIndices[i] = static_cast<std::uint32_t>(i);
            }
            _nodes.reserve(_triangles.size() * 2);
            (void)buildNode(prepared, 0, static_cast<std::uint32_t>(_triangleIndices.size()));
            return !_nodes.empty();
        }

        [[nodiscard]] bool empty() const { return _nodes.empty(); }

        [[nodiscard]] std::size_t triangleCount() const { return _triangles.size(); }

        using CandidateMask = std::bitset<kMaxFingerPoseCandidateTriangles>;

        // The caller's world triangles must be this index's same finite, bounded
        // local triangle sequence transformed by objectWorldTransform. Transform
        // node bounds forward, rather than assuming an exactly orthonormal inverse.
        // Candidate bits preserve source order, including the pad solver's last tie.
        CandidateMask collectWorldBoundsCandidates(const RE::NiTransform& objectWorldTransform,
            const RE::NiPoint3& minimum, const RE::NiPoint3& maximum,
            FingerPoseSpatialQueryStats* stats = nullptr) const;

        [[nodiscard]] bool querySphereWorld(const RE::NiTransform& objectWorldTransform,
            const RE::NiPoint3& centerWorld, float radiusWorld, RE::NiPoint3* outPointWorld,
            RE::NiPoint3* outNormalWorld, FingerPoseSpatialQueryStats* stats = nullptr,
            bool orientNormalTowardCenter = true) const;

        [[nodiscard]] bool queryPointInsideWorld(const RE::NiTransform& objectWorldTransform,
            const RE::NiPoint3& pointWorld, FingerPoseSpatialQueryStats* stats = nullptr) const;

    private:
        static constexpr std::uint32_t kInvalidIndex = 0xFFFF'FFFFu;
        static constexpr std::uint32_t kLeafTriangleCount = 8;

        struct TriangleBuildData
        {
            RE::NiPoint3 minimum{};
            RE::NiPoint3 maximum{};
            RE::NiPoint3 centroid{};
        };

        struct Node
        {
            RE::NiPoint3 boundsMin{};
            RE::NiPoint3 boundsMax{};
            std::uint32_t left = kInvalidIndex;
            std::uint32_t right = kInvalidIndex;
            std::uint32_t begin = 0;
            std::uint32_t count = 0;

            [[nodiscard]] bool isLeaf() const { return count > 0; }
        };

        static void expandBounds(RE::NiPoint3& boundsMin, RE::NiPoint3& boundsMax, const RE::NiPoint3& point)
        {
            boundsMin.x = (std::min)(boundsMin.x, point.x);
            boundsMin.y = (std::min)(boundsMin.y, point.y);
            boundsMin.z = (std::min)(boundsMin.z, point.z);
            boundsMax.x = (std::max)(boundsMax.x, point.x);
            boundsMax.y = (std::max)(boundsMax.y, point.y);
            boundsMax.z = (std::max)(boundsMax.z, point.z);
        }

        [[nodiscard]] static float axisValue(const RE::NiPoint3& point, int axis)
        {
            return axis == 0 ? point.x : (axis == 1 ? point.y : point.z);
        }

        [[nodiscard]] static float pointAabbDistanceSquared(const RE::NiPoint3& point, const RE::NiPoint3& boundsMin,
            const RE::NiPoint3& boundsMax);

        std::uint32_t buildNode(const std::vector<TriangleBuildData>& prepared, std::uint32_t begin, std::uint32_t end);

        std::vector<grab_finger_pose_math::Triangle<RE::NiPoint3>> _triangles;
        std::vector<std::uint32_t> _triangleIndices;
        std::vector<Node> _nodes;
    };

    FingerPadSurfaceEvidence solveFingerPadSurfaceEvidenceFromTriangles(
        const std::vector<TriangleData>& triangles, const RE::NiPoint3& padCenterWorld,
        const RE::NiPoint3& probeDirectionWorld, const RE::NiPoint3& preferredSurfaceNormalWorld,
        bool hasPreferredSurfaceNormal, FingerPadProbeOptions options = {},
        const FingerPoseTriangleSpatialIndex* spatialIndex = nullptr,
        const RE::NiTransform* spatialObjectWorldTransform = nullptr, FingerPoseSpatialQueryStats* stats = nullptr);

    bool refineGrabFingerPoseWithPadProbes(SolvedGrabFingerPose& pose,
        const std::vector<TriangleData>& worldTriangles, const GrabFingerPoseTargetSet& poseTargets,
        const root_flattened_finger_skeleton_runtime::Snapshot& liveFingerSnapshot,
        const RE::NiTransform& objectWorldTransform, bool meshFingerPoseEnabled, bool grabFingerPosePublished,
        std::array<FingerPadSurfaceEvidence, 5>& outEvidence, bool allowSurfaceTargetRefinement = true,
        FingerPadProbeOptions options = {}, const FingerPoseTriangleSpatialIndex* spatialIndex = nullptr);

    inline constexpr float kMaxSurfaceContactSplayRadians = 0.08726646259971647f;
    inline constexpr float kDefaultSurfaceContactSplayMaxRadians = kMaxSurfaceContactSplayRadians;

    inline bool hasSurfaceContactSplayCandidates(const SolvedGrabFingerPose& pose)
    {
        for (const auto targetValid : pose.surfaceAimTargetValid) {
            if (targetValid != 0) {
                return true;
            }
        }
        return false;
    }

    bool buildSurfaceContactSplayValues(const SolvedGrabFingerPose& pose,
        const root_flattened_finger_skeleton_runtime::Snapshot& liveFingerSnapshot,
        const std::array<RE::NiPoint3, 5>& commandedOpenDirectionsWorld, std::array<float, 5>& outSplayRadians,
        float maxSplayRadians = kDefaultSurfaceContactSplayMaxRadians);

    inline bool resolveSurfaceContactSplayValues(bool isLeft, const SolvedGrabFingerPose& pose,
        std::array<float, 5>& outSplayRadians, float maxSplayRadians = kDefaultSurfaceContactSplayMaxRadians);

    inline GrabFingerPoseTargetSet makeSharedGripPoseTarget(const RE::NiPoint3& grabGripPoint,
        const RE::NiPoint3& grabGripNormal = RE::NiPoint3{})
    {
        GrabFingerPoseTargetSet targets{};
        targets.seatPointWorld = grabGripPoint;
        targets.seatPointValid = true;
        if (distanceSquared(grabGripNormal, RE::NiPoint3{}) > 0.000001f) {
            targets.seatNormalWorld = normalizeDirection(grabGripNormal);
            targets.seatNormalValid = true;
        }
        targets.useSeatPointForMissingTargets = true;
        return targets;
    }

    SolvedGrabFingerPose solveGrabFingerPoseFromTriangles(const std::vector<TriangleData>& triangles,
        const RE::NiTransform& handTransform, bool isLeft, const RE::NiPoint3& grabAnchorWorld,
        const GrabFingerPoseTargetSet& poseTargets, float minValue, float maxTriangleDistanceSquared = 100.0f,
        bool useCurveSolver = true,
        const root_flattened_finger_skeleton_runtime::Snapshot* liveFingerSnapshot = nullptr,
        bool rejectBacksideHits = true, float surfacePlaneToleranceGameUnits = 1.5f, bool allowSurfaceAimTargets = true,
        float sweepContactRadiusGameUnits = 1.0f, float unreachableFingerOpenValue = -1.0f,
        float thumbSweepMaxOpenValue = grab_finger_pose_math::kMaxOverOpenValue,
        float fingerSweepMaxOpenValue = grab_finger_pose_math::kMaxOverOpenValue,
        const std::array<RE::NiPoint3, 5>* commandedOpenDirectionsWorld = nullptr,
        const FingerPoseTriangleSpatialIndex* spatialIndex = nullptr,
        const RE::NiTransform* spatialObjectWorldTransform = nullptr,
        FingerSweepDebugCapture* outSweepDebugCapture = nullptr,
        FingerPoseMeshRelation meshRelation = FingerPoseMeshRelation::CurrentMeshRequiresVirtualSeat);

    SolvedGrabFingerPose solveGrabFingerPoseFromTriangles(const std::vector<TriangleData>& triangles,
        const RE::NiTransform& handTransform, bool isLeft, const RE::NiPoint3& grabAnchorWorld,
        const RE::NiPoint3& grabGripPoint, float minValue, float maxTriangleDistanceSquared = 100.0f,
        bool useCurveSolver = true,
        const root_flattened_finger_skeleton_runtime::Snapshot* liveFingerSnapshot = nullptr,
        bool rejectBacksideHits = true, float surfacePlaneToleranceGameUnits = 1.5f, bool allowSurfaceAimTargets = true,
        float sweepContactRadiusGameUnits = 1.0f, float unreachableFingerOpenValue = -1.0f,
        float thumbSweepMaxOpenValue = grab_finger_pose_math::kMaxOverOpenValue,
        float fingerSweepMaxOpenValue = grab_finger_pose_math::kMaxOverOpenValue,
        const std::array<RE::NiPoint3, 5>* commandedOpenDirectionsWorld = nullptr,
        const FingerPoseTriangleSpatialIndex* spatialIndex = nullptr,
        const RE::NiTransform* spatialObjectWorldTransform = nullptr,
        FingerSweepDebugCapture* outSweepDebugCapture = nullptr,
        FingerPoseMeshRelation meshRelation = FingerPoseMeshRelation::CurrentMeshRequiresVirtualSeat);
}
