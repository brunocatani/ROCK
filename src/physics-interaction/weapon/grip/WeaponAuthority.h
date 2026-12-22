#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string_view>
#include "physics-interaction/TransformMath.h"
#include "physics-interaction/weapon/classification/WeaponTypes.h"

namespace rock::weapon_authority_lifecycle_policy
{
    inline bool isWeaponContactGenerationCurrent(std::uint64_t contactGenerationKey, std::uint64_t currentGenerationKey)
    {
        return contactGenerationKey != 0 && contactGenerationKey == currentGenerationKey;
    }

}

namespace rock::weapon_visual_authority_math
{
    enum class TwoHandedExternalAuthorityStep
    {
        ApplyWeaponVisual,
        PublishHandPose,
        ApplyLockedHandVisual
    };

    enum class LockedHandRole
    {
        Primary,
        Support
    };

    inline constexpr std::array<TwoHandedExternalAuthorityStep, 3> twoHandedExternalAuthorityOrder()
    {
        // FRIK expects final weapon frame first, then hand pose before locked wrist target.
        return { TwoHandedExternalAuthorityStep::ApplyWeaponVisual, TwoHandedExternalAuthorityStep::PublishHandPose,
            TwoHandedExternalAuthorityStep::ApplyLockedHandVisual };
    }

    inline constexpr int authorityOrderIndex(const TwoHandedExternalAuthorityStep step)
    {
        const auto order = twoHandedExternalAuthorityOrder();
        for (int index = 0; index < static_cast<int>(order.size()); ++index) {
            if (order[static_cast<std::size_t>(index)] == step) {
                return index;
            }
        }
        return -1;
    }

    inline constexpr bool handPosePrecedesLockedHandAuthority()
    {
        return authorityOrderIndex(TwoHandedExternalAuthorityStep::PublishHandPose) <
            authorityOrderIndex(TwoHandedExternalAuthorityStep::ApplyLockedHandVisual);
    }

    inline constexpr bool weaponVisualPrecedesLockedHandAuthority()
    {
        return authorityOrderIndex(TwoHandedExternalAuthorityStep::ApplyWeaponVisual) <
            authorityOrderIndex(TwoHandedExternalAuthorityStep::ApplyLockedHandVisual);
    }

    inline constexpr bool shouldPublishTwoHandedGripPose(const LockedHandRole role)
    {
        // Primary hand keeps FRIK's native grip pose.
        return role == LockedHandRole::Support;
    }

    // Exact inverse: rendered bone worlds drift ~1e-3 from orthonormal, so transpose compounds error.
    template <class Transform>
    [[nodiscard]] inline Transform invertSceneTransform(const Transform& transform)
    {
        const auto& m = transform.rotate.entry;
        const double a = m[0][0], b = m[0][1], c = m[0][2];
        const double d = m[1][0], e = m[1][1], f = m[1][2];
        const double g = m[2][0], h = m[2][1], i = m[2][2];
        const double determinant = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
        const double inverse[3][3] = {
            { (e * i - f * h) / determinant, (c * h - b * i) / determinant, (b * f - c * e) / determinant },
            { (f * g - d * i) / determinant, (a * i - c * g) / determinant, (c * d - a * f) / determinant },
            { (d * h - e * g) / determinant, (b * g - a * h) / determinant, (a * e - b * d) / determinant },
        };
        const double scale = static_cast<double>(transform.scale);
        const double origin[3] = { transform.translate.x, transform.translate.y, transform.translate.z };
        double translate[3]{};
        auto result = transform_math::makeIdentityTransform<Transform>();
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                result.rotate.entry[row][column] = static_cast<float>(inverse[row][column]);
                // composeTransforms applies translation through B^T; solve world.t + B^T * x * s = 0.
                translate[column] -= inverse[row][column] * origin[row] / scale;
            }
        }
        result.translate.x = static_cast<float>(translate[0]);
        result.translate.y = static_cast<float>(translate[1]);
        result.translate.z = static_cast<float>(translate[2]);
        result.scale = static_cast<float>(1.0 / scale);
        return result;
    }

    template <class Transform>
    inline Transform worldTargetToParentLocal(const Transform& parentWorld, const Transform& targetWorld)
    {
        return transform_math::composeTransforms(invertSceneTransform(parentWorld), targetWorld);
    }

    template <class Transform>
    inline Transform weaponLocalFrameToWorld(const Transform& weaponWorld, const Transform& weaponLocalFrame)
    {
        return transform_math::composeTransforms(weaponWorld, weaponLocalFrame);
    }

    template <class Transform>
    [[nodiscard]] inline Transform makePresentationWorldDelta(const Transform& oldWeaponWorld,
        const Transform& newWeaponWorld)
    {
        return transform_math::composeTransforms(newWeaponWorld, invertSceneTransform(oldWeaponWorld));
    }

    template <class Transform>
    [[nodiscard]] inline Transform applyPresentationWorldDelta(const Transform& presentationWorldDelta,
        const Transform& presentationWorld)
    {
        return transform_math::composeTransforms(presentationWorldDelta, presentationWorld);
    }

}

namespace rock::native_scope_rotation_math
{
    template <class Transform>
    [[nodiscard]] inline Transform makePitchYawRollLocal(const float pitchDegrees, const float yawDegrees,
        const float rollDegrees)
    {
        constexpr float kDegreesToRadians = 0.017453292519943295769f;

        const auto makePitchStored = [](const float radians) {
            Transform result = transform_math::makeIdentityTransform<Transform>();
            if (radians == 0.0f) {
                return result;
            }
            const float cosine = std::cos(radians);
            const float sine = std::sin(radians);
            result.rotate.entry[1][1] = cosine;
            result.rotate.entry[1][2] = sine;
            result.rotate.entry[2][1] = -sine;
            result.rotate.entry[2][2] = cosine;
            return result;
        };
        const auto makeYawStored = [](const float radians) {
            Transform result = transform_math::makeIdentityTransform<Transform>();
            if (radians == 0.0f) {
                return result;
            }
            const float cosine = std::cos(radians);
            const float sine = std::sin(radians);
            result.rotate.entry[0][0] = cosine;
            result.rotate.entry[0][1] = sine;
            result.rotate.entry[1][0] = -sine;
            result.rotate.entry[1][1] = cosine;
            return result;
        };
        const auto makeRollStored = [](const float radians) {
            Transform result = transform_math::makeIdentityTransform<Transform>();
            if (radians == 0.0f) {
                return result;
            }
            const float cosine = std::cos(radians);
            const float sine = std::sin(radians);
            result.rotate.entry[0][0] = cosine;
            result.rotate.entry[0][2] = -sine;
            result.rotate.entry[2][0] = sine;
            result.rotate.entry[2][2] = cosine;
            return result;
        };

        const Transform pitch = makePitchStored(pitchDegrees * kDegreesToRadians);
        const Transform yaw = makeYawStored(yawDegrees * kDegreesToRadians);
        const Transform roll = makeRollStored(rollDegrees * kDegreesToRadians);

        Transform result = transform_math::makeIdentityTransform<Transform>();
        result.rotate = transform_math::multiplyStoredRotations(
            transform_math::multiplyStoredRotations(pitch.rotate, yaw.rotate), roll.rotate);
        return result;
    }
}

namespace rock::native_scope_camera_follow_math
{
    template <class Point>
    [[nodiscard]] inline Point rearPlaneCenterFromSightBounds(const Point& sightBoundsMinWeaponLocal,
        const Point& sightBoundsMaxWeaponLocal)
    {
        Point result = sightBoundsMinWeaponLocal;
        result.x = (sightBoundsMinWeaponLocal.x + sightBoundsMaxWeaponLocal.x) * 0.5f;
        result.y = sightBoundsMinWeaponLocal.y;
        result.z = (sightBoundsMinWeaponLocal.z + sightBoundsMaxWeaponLocal.z) * 0.5f;
        return result;
    }

    // FRIK camera basis maps X/Y/Z to weapon Y/Z/X; resolve roll from weapon +Z.
    template <class Rotation>
    [[nodiscard]] inline bool tryBuildWeaponAlignedCameraRotation(const Rotation& cameraWeaponLocal, Rotation& result)
    {
        const auto& row = cameraWeaponLocal.entry[0];
        const double length = std::sqrt(static_cast<double>(row[0]) * row[0] + static_cast<double>(row[1]) * row[1] +
            static_cast<double>(row[2]) * row[2]);
        if (!std::isfinite(length) || length <= 0.000001)
            return false;
        const double x = row[0] / length, y = row[1] / length, z = row[2] / length;
        const double rightLength = std::sqrt(x * x + y * y);
        if (rightLength <= 0.000001)
            return false;
        const double rightX = y / rightLength, rightY = -x / rightLength;
        result = {};
        transform_math::detail::setMatrixEntry(result, 0, 0, x);
        transform_math::detail::setMatrixEntry(result, 0, 1, y);
        transform_math::detail::setMatrixEntry(result, 0, 2, z);
        transform_math::detail::setMatrixEntry(result, 1, 0, rightY * z);
        transform_math::detail::setMatrixEntry(result, 1, 1, -rightX * z);
        transform_math::detail::setMatrixEntry(result, 1, 2, rightX * y - rightY * x);
        transform_math::detail::setMatrixEntry(result, 2, 0, rightX);
        transform_math::detail::setMatrixEntry(result, 2, 1, rightY);
        return true;
    }

    template <class Rotation>
    [[nodiscard]] inline float weaponLocalCameraRollDegrees(const Rotation& cameraWeaponLocal)
    {
        Rotation aligned{};
        if (!tryBuildWeaponAlignedCameraRotation(cameraWeaponLocal, aligned)) {
            return std::numeric_limits<float>::quiet_NaN();
        }
        double up = 0.0, right = 0.0;
        for (int column = 0; column < 3; ++column) {
            up += static_cast<double>(cameraWeaponLocal.entry[1][column]) * aligned.entry[1][column];
            right += static_cast<double>(cameraWeaponLocal.entry[1][column]) * aligned.entry[2][column];
        }
        if (!std::isfinite(up) || !std::isfinite(right) || std::hypot(up, right) <= 0.000001) {
            return std::numeric_limits<float>::quiet_NaN();
        }
        return static_cast<float>(std::atan2(right, up) * 57.29577951308232);
    }

    template <class Transform, class Point>
    [[nodiscard]] inline bool tryCaptureRigidAnchorFrameWeaponLocal(const Transform& weaponWorld,
        const Transform& nativeScopeCameraWorld, const Point& anchorWeaponLocal, Transform& result)
    {
        result = {};
        result.scale = 0.0f;
        if (!std::isfinite(weaponWorld.scale) || weaponWorld.scale <= 0.0001f ||
            !std::isfinite(nativeScopeCameraWorld.scale) || nativeScopeCameraWorld.scale <= 0.0001f ||
            !std::isfinite(anchorWeaponLocal.x) || !std::isfinite(anchorWeaponLocal.y) ||
            !std::isfinite(anchorWeaponLocal.z))
            return false;
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                if (!std::isfinite(weaponWorld.rotate.entry[row][column]) ||
                    !std::isfinite(nativeScopeCameraWorld.rotate.entry[row][column]))
                    return false;
            }
        }
        const auto cameraWeaponLocal = transform_math::multiplyStoredRotations(nativeScopeCameraWorld.rotate,
            transform_math::transposeRotation(weaponWorld.rotate));
        Transform captured{};
        if (!tryBuildWeaponAlignedCameraRotation(cameraWeaponLocal, captured.rotate))
            return false;
        captured.translate = anchorWeaponLocal;
        captured.scale = nativeScopeCameraWorld.scale / weaponWorld.scale;
        if (!std::isfinite(captured.scale) || captured.scale <= 0.0001f)
            return false;
        result = captured;
        return true;
    }

    // Rotate in place so the anchor translation does not orbit.
    template <class Transform>
    [[nodiscard]] inline Transform applyWeaponLocalRotationOffset(const Transform& scopeFrameWeaponLocal,
        const float pitchDegrees, const float yawDegrees, const float rollDegrees)
    {
        const Transform rotationOffset =
            native_scope_rotation_math::makePitchYawRollLocal<Transform>(pitchDegrees, yawDegrees, rollDegrees);
        Transform result = scopeFrameWeaponLocal;
        result.rotate = transform_math::multiplyStoredRotations(scopeFrameWeaponLocal.rotate, rotationOffset.rotate);
        return result;
    }

    template <class Transform>
    [[nodiscard]] inline Transform resolveRigidAnchorFrameWorld(const Transform& weaponWorld,
        const Transform& scopeFrameWeaponLocal)
    {
        return transform_math::composeTransforms(weaponWorld, scopeFrameWeaponLocal);
    }

}

namespace rock::native_scope_overlay_follow_math
{
    // FRIK's unsteered camera-local basis before weapon alignment.
    template <class Transform>
    [[nodiscard]] inline Transform resolveUnsteeredCameraWorld(const Transform& cameraParentWorld,
        const Transform& cameraLocal)
    {
        Transform baseline = cameraLocal;
        baseline.rotate = {};
        baseline.rotate.entry[2][0] = 1.0f;
        baseline.rotate.entry[0][1] = 1.0f;
        baseline.rotate.entry[1][2] = 1.0f;
        return transform_math::composeTransforms(cameraParentWorld, baseline);
    }

    // Drop Bethesda's one-hand translation; keep native overlay rotation and scale.
    template <class Transform>
    [[nodiscard]] inline Transform captureModelRootCalibrationInCameraLocal(const Transform& nativeScopeCameraWorld,
        const Transform& nativeScopeModelRootWorld)
    {
        Transform calibration = transform_math::composeTransforms(
            transform_math::invertTransform(nativeScopeCameraWorld), nativeScopeModelRootWorld);
        calibration.translate = {};
        return calibration;
    }

    template <class Transform>
    [[nodiscard]] inline Transform makeModelRootFineTuneLocal(const float offsetXGameUnits,
        const float offsetYGameUnits, const float offsetZGameUnits, const float pitchDegrees, const float yawDegrees,
        const float rollDegrees)
    {
        Transform fineTune =
            native_scope_rotation_math::makePitchYawRollLocal<Transform>(pitchDegrees, yawDegrees, rollDegrees);
        fineTune.translate.x = offsetXGameUnits;
        fineTune.translate.y = offsetYGameUnits;
        fineTune.translate.z = offsetZGameUnits;
        return fineTune;
    }

    template <class Transform>
    [[nodiscard]] inline Transform resolveScopeModelRootWorld(const Transform& correctedScopeCameraWorld,
        const Transform& modelRootCalibrationInCameraLocal, const Transform& modelRootFineTuneLocal)
    {
        return transform_math::composeTransforms(
            transform_math::composeTransforms(correctedScopeCameraWorld, modelRootCalibrationInCameraLocal),
            modelRootFineTuneLocal);
    }

    template <class Transform>
    [[nodiscard]] inline Transform resolveScopeParentWorldForModelRoot(const Transform& targetScopeModelRootWorld,
        const Transform& scopeModelRootLocal)
    {
        return transform_math::composeTransforms(targetScopeModelRootWorld,
            transform_math::invertTransform(scopeModelRootLocal));
    }
}

namespace rock::left_firing_position_only_math
{
    template <class Transform>
    [[nodiscard]] inline Transform orientationOnly(const Transform& source)
    {
        Transform result = source;
        result.translate = {};
        result.scale = 1.0f;
        return result;
    }

    template <class Transform>
    [[nodiscard]] inline Transform leftAimTrim(const float yawDegrees, const float pitchDegrees)
    {
        constexpr float kDegreesToRadians = 0.017453292519943295769f;
        const float yawRadians = yawDegrees * kDegreesToRadians;
        const float pitchRadians = pitchDegrees * kDegreesToRadians;

        Transform yawTrim = transform_math::makeIdentityTransform<Transform>();
        if (yawRadians != 0.0f) {
            const float cosine = std::cos(yawRadians);
            const float sine = std::sin(yawRadians);
            yawTrim.rotate.entry[0][0] = cosine;
            yawTrim.rotate.entry[0][1] = -sine;
            yawTrim.rotate.entry[1][0] = sine;
            yawTrim.rotate.entry[1][1] = cosine;
        }

        Transform pitchTrim = transform_math::makeIdentityTransform<Transform>();
        if (pitchRadians != 0.0f) {
            const float cosine = std::cos(pitchRadians);
            const float sine = std::sin(pitchRadians);
            pitchTrim.rotate.entry[1][1] = cosine;
            pitchTrim.rotate.entry[1][2] = sine;
            pitchTrim.rotate.entry[2][1] = -sine;
            pitchTrim.rotate.entry[2][2] = cosine;
        }

        return transform_math::composeTransforms(yawTrim, pitchTrim);
    }

    template <class Transform>
    [[nodiscard]] inline Transform mirrorRightWeaponInWandOrientation(const Transform& rightWeaponInWand)
    {
        Transform lateralMirror = transform_math::makeIdentityTransform<Transform>();
        lateralMirror.rotate.entry[0][0] = -1.0f;
        return orientationOnly(transform_math::composeTransforms(lateralMirror,
            transform_math::composeTransforms(orientationOnly(rightWeaponInWand), lateralMirror)));
    }

    // Extract FRIK's hand damping rotation delta and apply it to the raw carrier.
    template <class Transform>
    [[nodiscard]] inline Transform resolveDampedAimCarrierWorld(const Transform& rawCarrierWorld,
        const Transform& referenceHandInCarrierOrientation, const Transform& dampedPhysicalHandWorld)
    {
        const Transform rawHandWorldOrientation = transform_math::composeTransforms(orientationOnly(rawCarrierWorld),
            orientationOnly(referenceHandInCarrierOrientation));
        const Transform dampingWorldRotation = transform_math::composeTransforms(
            orientationOnly(dampedPhysicalHandWorld), transform_math::invertTransform(rawHandWorldOrientation));
        const Transform dampedCarrierOrientation =
            transform_math::composeTransforms(orientationOnly(dampingWorldRotation), orientationOnly(rawCarrierWorld));

        Transform result = rawCarrierWorld;
        result.rotate = dampedCarrierOrientation.rotate;
        return result;
    }

    template <class Transform, class Point>
    [[nodiscard]] inline Transform resolveWeaponWorldPositionOnly(const Transform& leftWandWorld,
        const Transform& leftWeaponInWandOrientation, const Transform& liveWeaponWorld,
        const Point& firingGripWeaponLocal, const Point& physicalGripTargetWorld)
    {
        Transform solvedWeaponWorld =
            transform_math::composeTransforms(leftWandWorld, orientationOnly(leftWeaponInWandOrientation));
        solvedWeaponWorld.translate = liveWeaponWorld.translate;
        solvedWeaponWorld.scale = liveWeaponWorld.scale;

        const Point currentGripWorld = transform_math::localPointToWorld(solvedWeaponWorld, firingGripWeaponLocal);
        solvedWeaponWorld.translate.x += physicalGripTargetWorld.x - currentGripWorld.x;
        solvedWeaponWorld.translate.y += physicalGripTargetWorld.y - currentGripWorld.y;
        solvedWeaponWorld.translate.z += physicalGripTargetWorld.z - currentGripWorld.z;
        return solvedWeaponWorld;
    }

    template <class Transform>
    [[nodiscard]] inline Transform weaponWorldToPhysicalHandLocal(const Transform& physicalHandWorld,
        const Transform& weaponWorld)
    {
        return transform_math::composeTransforms(transform_math::invertTransform(physicalHandWorld), weaponWorld);
    }

    template <class Transform>
    [[nodiscard]] inline Transform physicalHandLocalToWeaponWorld(const Transform& physicalHandWorld,
        const Transform& weaponHandLocal, const float liveWeaponScale)
    {
        Transform weaponWorld = transform_math::composeTransforms(physicalHandWorld, weaponHandLocal);
        weaponWorld.scale = liveWeaponScale;
        return weaponWorld;
    }
}

namespace rock::scope_safe_hand_frame_math
{
    template <class Transform>
    [[nodiscard]] inline Transform captureDriverToHandLocal(const Transform& driverWorld, const Transform& handWorld)
    {
        return transform_math::composeTransforms(transform_math::invertTransform(driverWorld), handWorld);
    }

    template <class Transform>
    [[nodiscard]] inline Transform resolveHandWorld(const Transform& driverWorld, const Transform& driverToHandLocal)
    {
        return transform_math::composeTransforms(driverWorld, driverToHandLocal);
    }

    enum class ResolutionMode
    {
        RootFlattened,
        DriverReconstructed,
        LastKnown,
        Unavailable,
    };

    [[nodiscard]] inline constexpr bool retainDriverFrameAuthority(bool scopeMenuOpen,
        bool manualScopeActivationRequested, bool manualOwnershipActive, bool driverFrameAuthorityWasActive)
    {
        return scopeMenuOpen ||
            (manualScopeActivationRequested && manualOwnershipActive && driverFrameAuthorityWasActive);
    }

    [[nodiscard]] inline constexpr bool canSampleScopeRootHand(bool driverFrameAuthorityActive,
        bool hasDriverToHandLocal, bool rawHandFrameCalibrated)
    {
        return !driverFrameAuthorityActive || (!hasDriverToHandLocal && rawHandFrameCalibrated);
    }

    // Reject unplaced first-person arm samples (~1e5 units from controller).
    inline constexpr float kMaxScopeSeedHandToDriverGameUnits = 50.0f;

    [[nodiscard]] inline constexpr bool isPlausibleScopeSeedHand(float handToDriverGameUnits)
    {
        return handToDriverGameUnits >= 0.0f && handToDriverGameUnits <= kMaxScopeSeedHandToDriverGameUnits;
    }

    [[nodiscard]] inline constexpr bool shouldStartRootRebase(bool manualScopeActivationRequested,
        bool driverFrameAuthorityStoppedThisFrame, bool reconstructedHandValid, bool recentScopedHandAvailable)
    {
        return manualScopeActivationRequested && driverFrameAuthorityStoppedThisFrame &&
            (reconstructedHandValid || recentScopedHandAvailable);
    }

    [[nodiscard]] inline constexpr ResolutionMode resolveMode(bool scopeMenuOpen, bool rootHandValid,
        bool reconstructedHandValid, bool hasLastHandWorld, std::uint32_t consecutiveDriverMissFrames,
        std::uint32_t maxDriverMissGraceFrames)
    {
        if (!scopeMenuOpen) {
            return rootHandValid ? ResolutionMode::RootFlattened : ResolutionMode::Unavailable;
        }
        if (reconstructedHandValid) {
            return ResolutionMode::DriverReconstructed;
        }
        if (rootHandValid) {
            return ResolutionMode::RootFlattened;
        }
        return hasLastHandWorld && consecutiveDriverMissFrames < maxDriverMissGraceFrames ? ResolutionMode::LastKnown
                                                                                          : ResolutionMode::Unavailable;
    }

    [[nodiscard]] inline constexpr ResolutionMode resolveCollisionIsolatedMode(bool collisionPresentationWasLive,
        bool scopeDriverFrameAuthorityActive, bool rootHandValid, bool reconstructedHandValid, bool hasLastHandWorld,
        std::uint32_t consecutiveDriverMissFrames, std::uint32_t maxDriverMissGraceFrames)
    {
        // Previous frame's collision pose is already baked into the root; reconstruct from driver.
        if (collisionPresentationWasLive) {
            return reconstructedHandValid ? ResolutionMode::DriverReconstructed : ResolutionMode::Unavailable;
        }
        return resolveMode(scopeDriverFrameAuthorityActive, rootHandValid, reconstructedHandValid, hasLastHandWorld,
            consecutiveDriverMissFrames, maxDriverMissGraceFrames);
    }

    [[nodiscard]] inline constexpr bool shouldPublishLockedHandVisualAuthority([[maybe_unused]] bool scopeMenuOpen)
    {
        // FRIK v2.3+ culls scope geometry instead of collapsing the root.
        return true;
    }

    enum class HandAuthorityRole : std::uint8_t
    {
        PrimaryGrip = 1u << 0u,
        SupportGrip = 1u << 1u,
        PrimaryDetach = 1u << 2u,
    };

    using HandAuthorityRoleMask = std::uint8_t;

    [[nodiscard]] inline constexpr HandAuthorityRoleMask roleMask(HandAuthorityRole role)
    {
        return static_cast<HandAuthorityRoleMask>(role);
    }

    [[nodiscard]] inline constexpr bool hasRole(HandAuthorityRoleMask mask, HandAuthorityRole role)
    {
        return (mask & roleMask(role)) != 0;
    }

    struct DesiredHandAuthorityInput
    {
        bool gripping{ false };
        bool primaryHandAuthorityEnabled{ false };
        bool firingHandIsLeft{ false };
        bool leftPartGripActive{ false };
        bool rightPartGripActive{ false };
    };

    [[nodiscard]] inline constexpr HandAuthorityRoleMask desiredRolesForHand(const DesiredHandAuthorityInput& input,
        bool isLeft)
    {
        HandAuthorityRoleMask desired = 0;
        if (input.gripping && input.primaryHandAuthorityEnabled && input.firingHandIsLeft == isLeft) {
            desired |= roleMask(HandAuthorityRole::PrimaryGrip);
        }
        if (isLeft ? input.leftPartGripActive : input.rightPartGripActive) {
            desired |= roleMask(HandAuthorityRole::SupportGrip);
        }
        return desired;
    }

    enum class DeferredClearAction
    {
        RetainLiveRole,
        ClearStaleRole,
        WaitForReplacementPublication,
    };

    [[nodiscard]] inline constexpr DeferredClearAction resolveDeferredClearAction(HandAuthorityRole pendingRole,
        HandAuthorityRoleMask desiredRoles, HandAuthorityRoleMask publishedRolesThisFrame)
    {
        if (hasRole(desiredRoles, pendingRole)) {
            return DeferredClearAction::RetainLiveRole;
        }
        if (desiredRoles == 0 || (desiredRoles & publishedRolesThisFrame) != 0) {
            return DeferredClearAction::ClearStaleRole;
        }
        return DeferredClearAction::WaitForReplacementPublication;
    }

    [[nodiscard]] inline constexpr bool canRefreshRightFiringCanonicalFrame(bool scopeMenuOpen,
        bool rightHandRootRebaseActive)
    {
        return !scopeMenuOpen && !rightHandRootRebaseActive;
    }

    [[nodiscard]] inline constexpr bool shouldReuseRightFiringCanonicalGrip(bool scopeMenuOpen, bool firingHandIsLeft,
        bool canonicalValid, std::uint64_t canonicalWeaponGenerationKey, std::uint64_t currentWeaponGenerationKey)
    {
        return scopeMenuOpen && !firingHandIsLeft && canonicalValid && canonicalWeaponGenerationKey != 0 &&
            canonicalWeaponGenerationKey == currentWeaponGenerationKey;
    }

    [[nodiscard]] inline float rebaseAlpha(float elapsedSeconds, float durationSeconds)
    {
        if (!std::isfinite(durationSeconds) || durationSeconds <= 0.0f) {
            return 1.0f;
        }
        const float elapsed = std::isfinite(elapsedSeconds) ? elapsedSeconds : durationSeconds;
        return std::clamp(elapsed / durationSeconds, 0.0f, 1.0f);
    }

    template <class Transform>
    [[nodiscard]] inline Transform interpolateRebaseTransform(const Transform& from, const Transform& to, float alpha)
    {
        const float t = std::clamp(std::isfinite(alpha) ? alpha : 1.0f, 0.0f, 1.0f);
        Transform result = to;
        result.translate.x = from.translate.x + (to.translate.x - from.translate.x) * t;
        result.translate.y = from.translate.y + (to.translate.y - from.translate.y) * t;
        result.translate.z = from.translate.z + (to.translate.z - from.translate.z) * t;
        result.scale = from.scale + (to.scale - from.scale) * t;

        float fromQuaternion[4]{};
        float toQuaternion[4]{};
        transform_math::niRowsToHavokQuaternion(from.rotate, fromQuaternion);
        transform_math::niRowsToHavokQuaternion(to.rotate, toQuaternion);
        const float dot = fromQuaternion[0] * toQuaternion[0] + fromQuaternion[1] * toQuaternion[1] +
            fromQuaternion[2] * toQuaternion[2] + fromQuaternion[3] * toQuaternion[3];
        if (dot < 0.0f) {
            for (float& component : toQuaternion) {
                component = -component;
            }
        }

        float blendedQuaternion[4]{};
        float lengthSquared = 0.0f;
        for (std::size_t index = 0; index < 4; ++index) {
            blendedQuaternion[index] = fromQuaternion[index] + (toQuaternion[index] - fromQuaternion[index]) * t;
            lengthSquared += blendedQuaternion[index] * blendedQuaternion[index];
        }
        if (std::isfinite(lengthSquared) && lengthSquared > 0.000001f) {
            const float inverseLength = 1.0f / std::sqrt(lengthSquared);
            for (float& component : blendedQuaternion) {
                component *= inverseLength;
            }
            result.rotate = transform_math::havokQuaternionToNiRows<decltype(result.rotate)>(blendedQuaternion);
        }
        return result;
    }
}

namespace rock::weapon_muzzle_authority_math
{
    template <class Transform>
    [[nodiscard]] Transform fireNodeLocalFromProjectileWorld(const Transform& projectileWorld)
    {
        return projectileWorld;
    }
}

namespace rock::weapon_visual_composition_policy
{
    inline constexpr std::uint64_t kWeaponVisualCompositionOffset = 1469598103934665603ull;
    inline constexpr std::uint64_t kWeaponVisualCompositionPrime = 1099511628211ull;

    struct VisualRecord
    {
        std::uintptr_t nodeAddress{ 0 };
        std::uintptr_t parentAddress{ 0 };
        std::string_view name{};
        std::uint32_t depth{ 0 };
        std::uint32_t childIndex{ 0 };
        std::uint32_t childCount{ 0 };
        bool visible{ false };
        bool triShape{ false };
        std::uintptr_t rendererData{ 0 };
        std::uintptr_t skinInstance{ 0 };
        std::uintptr_t vertexBlock{ 0 };
        std::uintptr_t triangleBlock{ 0 };
        std::uint64_t vertexDesc{ 0 };
        std::uint32_t numTriangles{ 0 };
        std::uint32_t numVertices{ 0 };
        std::uint32_t geometryType{ 0 };
    };

    inline void mixValue(std::uint64_t& key, std::uint64_t value)
    {
        key ^= value;
        key *= kWeaponVisualCompositionPrime;
    }

    inline void mixString(std::uint64_t& key, std::string_view value)
    {
        for (const char ch : value) {
            mixValue(key, static_cast<unsigned char>(ch));
        }
        mixValue(key, value.size());
    }

    inline void mixVisualRecord(std::uint64_t& key, const VisualRecord& record)
    {
        mixValue(key, record.nodeAddress);
        mixValue(key, record.parentAddress);
        mixString(key, record.name);
        mixValue(key, record.depth);
        mixValue(key, record.childIndex);
        mixValue(key, record.childCount);
        mixValue(key, record.visible ? 1ULL : 0ULL);
        mixValue(key, record.triShape ? 1ULL : 0ULL);
        mixValue(key, record.rendererData);
        mixValue(key, record.skinInstance);
        mixValue(key, record.vertexBlock);
        mixValue(key, record.triangleBlock);
        mixValue(key, record.vertexDesc);
        mixValue(key, record.numTriangles);
        mixValue(key, record.numVertices);
        mixValue(key, record.geometryType);
    }

}

namespace rock::weapon_generated_source_completeness_policy
{
    struct GeneratedSourceCompleteness
    {
        std::uint64_t signature{ 0 };
        std::uint64_t geometryHash{ 0 };
        std::uint64_t boundsExtentScore{ 0 };
        std::size_t sourceCount{ 0 };
        std::size_t pointCount{ 0 };
        std::size_t childClusterCount{ 0 };
        std::uint32_t semanticPartMask{ 0 };
        std::uint32_t gameplayCriticalCount{ 0 };
        std::size_t durableSourceCount{ 0 };
        std::size_t durableChildClusterCount{ 0 };
        std::size_t durablePointCount{ 0 };
        std::uint64_t durableBoundsExtentScore{ 0 };
        std::uint64_t durableGeometryHash{ 0 };
        std::size_t transientReloadSourceCount{ 0 };
        std::uint32_t missingRequiredPackageCoverageMask{ 0 };
        bool firearmLikePackage{ false };
        bool hasRequiredFrontCoverage{ false };
        bool hasRequiredRearCoverage{ false };
    };

    inline std::uint32_t partMask(WeaponPartKind kind)
    {
        const auto index = static_cast<std::uint32_t>(kind);
        if (index >= 31) {
            return 0;
        }
        return 1u << index;
    }

    inline bool hasPart(const GeneratedSourceCompleteness& completeness, WeaponPartKind kind)
    {
        return (completeness.semanticPartMask & partMask(kind)) != 0;
    }

    inline bool hasFrontPackageCoverage(const GeneratedSourceCompleteness& completeness)
    {
        return hasPart(completeness, WeaponPartKind::Barrel) || hasPart(completeness, WeaponPartKind::MuzzleDevice) ||
            hasPart(completeness, WeaponPartKind::Handguard) || hasPart(completeness, WeaponPartKind::Foregrip) ||
            hasPart(completeness, WeaponPartKind::Pump);
    }

    inline bool hasCompactRearPackageCoverage(const GeneratedSourceCompleteness& completeness)
    {
        return hasPart(completeness, WeaponPartKind::Stock) || hasPart(completeness, WeaponPartKind::Grip);
    }

    inline bool hasLongGunRearPackageCoverage(const GeneratedSourceCompleteness& completeness)
    {
        return hasPart(completeness, WeaponPartKind::Stock);
    }

    inline bool hasFirearmActionPackageEvidence(const GeneratedSourceCompleteness& completeness)
    {
        return hasPart(completeness, WeaponPartKind::Magazine) || hasPart(completeness, WeaponPartKind::Magwell) ||
            hasPart(completeness, WeaponPartKind::Bolt) || hasPart(completeness, WeaponPartKind::Slide) ||
            hasPart(completeness, WeaponPartKind::ChargingHandle) ||
            hasPart(completeness, WeaponPartKind::BreakAction) || hasPart(completeness, WeaponPartKind::Cylinder) ||
            hasPart(completeness, WeaponPartKind::Chamber) || hasPart(completeness, WeaponPartKind::LaserCell) ||
            hasPart(completeness, WeaponPartKind::Lever);
    }

    inline bool isFirearmLikeSourcePackage(const GeneratedSourceCompleteness& completeness)
    {
        if (completeness.sourceCount == 0 || !hasPart(completeness, WeaponPartKind::Receiver)) {
            return false;
        }

        const bool actionOrSocketEvidence = hasFirearmActionPackageEvidence(completeness);
        const bool authoredLongGunCoverage =
            hasFrontPackageCoverage(completeness) && hasCompactRearPackageCoverage(completeness);
        const bool sightedWeaponPackage =
            (hasPart(completeness, WeaponPartKind::Sight) || hasPart(completeness, WeaponPartKind::Scope)) &&
            (actionOrSocketEvidence || authoredLongGunCoverage);
        return actionOrSocketEvidence || sightedWeaponPackage || authoredLongGunCoverage;
    }

    inline bool hasLongGunPackageEvidence(const GeneratedSourceCompleteness& completeness)
    {
        return hasPart(completeness, WeaponPartKind::Stock) || hasPart(completeness, WeaponPartKind::Handguard) ||
            hasPart(completeness, WeaponPartKind::Foregrip) || hasPart(completeness, WeaponPartKind::Pump) ||
            hasPart(completeness, WeaponPartKind::Bolt) || hasPart(completeness, WeaponPartKind::ChargingHandle) ||
            hasPart(completeness, WeaponPartKind::Lever);
    }

    inline bool hasRequiredRearPackageCoverage(const GeneratedSourceCompleteness& completeness)
    {
        return hasLongGunPackageEvidence(completeness) ? hasLongGunRearPackageCoverage(completeness)
                                                       : hasCompactRearPackageCoverage(completeness);
    }

    inline std::uint32_t missingRequiredPackageCoverageMask(const GeneratedSourceCompleteness& completeness)
    {
        // Visibility drives collision generation; package coverage fields are telemetry only.
        (void)completeness;
        return 0;
    }

    inline GeneratedSourceCompleteness withDerivedPackageCoverage(GeneratedSourceCompleteness completeness)
    {
        completeness.firearmLikePackage = isFirearmLikeSourcePackage(completeness);
        completeness.hasRequiredFrontCoverage = hasFrontPackageCoverage(completeness);
        completeness.hasRequiredRearCoverage = hasRequiredRearPackageCoverage(completeness);
        completeness.missingRequiredPackageCoverageMask = missingRequiredPackageCoverageMask(completeness);
        return completeness;
    }

    inline std::uint32_t permanentGameplayCriticalPartMask()
    {
        return partMask(WeaponPartKind::Receiver) | partMask(WeaponPartKind::Barrel) |
            partMask(WeaponPartKind::MuzzleDevice) | partMask(WeaponPartKind::Bipod) |
            partMask(WeaponPartKind::Handguard) | partMask(WeaponPartKind::Foregrip) | partMask(WeaponPartKind::Pump) |
            partMask(WeaponPartKind::Stock) | partMask(WeaponPartKind::Grip) | partMask(WeaponPartKind::Magazine) |
            partMask(WeaponPartKind::Magwell) | partMask(WeaponPartKind::Bolt) | partMask(WeaponPartKind::Slide) |
            partMask(WeaponPartKind::ChargingHandle) | partMask(WeaponPartKind::BreakAction) |
            partMask(WeaponPartKind::Cylinder) | partMask(WeaponPartKind::Chamber) |
            partMask(WeaponPartKind::LaserCell) | partMask(WeaponPartKind::Lever);
    }

    inline bool isTransientReloadPart(WeaponPartKind kind)
    {
        return kind == WeaponPartKind::Shell || kind == WeaponPartKind::Round || kind == WeaponPartKind::CosmeticAmmo;
    }

    inline std::uint64_t makeGeneratedWeaponBodySetKey(std::uint64_t equippedWeaponKey,
        const GeneratedSourceCompleteness& sourceCompleteness, std::uint64_t bodySetEpoch)
    {
        if (equippedWeaponKey == 0 || sourceCompleteness.signature == 0 || bodySetEpoch == 0) {
            return 0;
        }

        std::uint64_t key = weapon_visual_composition_policy::kWeaponVisualCompositionOffset;
        weapon_visual_composition_policy::mixString(key, "ROCKGeneratedWeaponBodySetV1");
        weapon_visual_composition_policy::mixValue(key, equippedWeaponKey);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.signature);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.geometryHash);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.boundsExtentScore);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.sourceCount);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.pointCount);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.childClusterCount);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.semanticPartMask);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.gameplayCriticalCount);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.durableSourceCount);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.durableChildClusterCount);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.durablePointCount);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.durableBoundsExtentScore);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.durableGeometryHash);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.transientReloadSourceCount);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.missingRequiredPackageCoverageMask);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.firearmLikePackage ? 1ULL : 0ULL);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.hasRequiredFrontCoverage ? 1ULL : 0ULL);
        weapon_visual_composition_policy::mixValue(key, sourceCompleteness.hasRequiredRearCoverage ? 1ULL : 0ULL);
        weapon_visual_composition_policy::mixValue(key, bodySetEpoch);
        return key;
    }
}

namespace rock::weapon_generation_identity_policy
{
    struct EquippedWeaponGenerationIdentity
    {
        std::uint32_t formID{ 0 };
        std::uintptr_t formAddress{ 0 };
        std::uintptr_t instanceDataAddress{ 0 };
        std::uintptr_t instanceKeywordDataAddress{ 0 };
        std::uint64_t instanceContentKey{ 0 };
        std::uintptr_t objectInstanceExtraAddress{ 0 };
        std::uint64_t objectIndexDataSignature{ 0 };
        std::uint32_t objectIndexDataCount{ 0 };
        std::uint32_t activeModCount{ 0 };
        std::uint32_t disabledModCount{ 0 };
        std::uint32_t effectiveEquipSlotFormID{ 0 };
        std::uint32_t baseEquipSlotFormID{ 0 };
        std::uintptr_t equippedDataAddress{ 0 };
        std::uintptr_t equippedObjectAddress{ 0 };
        std::string_view displayName{};
        float weightGame{ 0.0f };
        bool hasEquippedWeapon{ false };
        bool effectiveEquipSlotUsesInstanceData{ false };
        WeaponSizeClass sizeClass{ WeaponSizeClass::Rifle };
        WeaponClassificationSource classificationSource{ WeaponClassificationSource::None };
        std::uint64_t keywordFlags{ 0 };
        bool usedEffectiveInstanceKeywordData{ false };
        bool classificationResolved{ false };
    };

    inline std::uint64_t makeEquippedWeaponIdentityKey(const EquippedWeaponGenerationIdentity& identity)
    {
        if (!identity.hasEquippedWeapon) {
            return 0;
        }

        std::uint64_t key = weapon_visual_composition_policy::kWeaponVisualCompositionOffset;
        weapon_visual_composition_policy::mixString(key, "ROCKWeaponGenerationIdentityV2");
        weapon_visual_composition_policy::mixValue(key, identity.hasEquippedWeapon ? 1ULL : 0ULL);
        weapon_visual_composition_policy::mixValue(key, identity.formID);
        weapon_visual_composition_policy::mixValue(key, identity.instanceContentKey);
        weapon_visual_composition_policy::mixValue(key, identity.objectIndexDataSignature);
        weapon_visual_composition_policy::mixValue(key, identity.objectIndexDataCount);
        weapon_visual_composition_policy::mixValue(key, identity.activeModCount);
        weapon_visual_composition_policy::mixValue(key, identity.disabledModCount);
        weapon_visual_composition_policy::mixString(key, identity.displayName);
        return key;
    }

    // Prefer instanceData; FO4VR can rebuild equip wrappers while the same weapon stays equipped.
    inline std::uint64_t makeEquippedWeaponOwnershipKey(const EquippedWeaponGenerationIdentity& identity)
    {
        if (!identity.hasEquippedWeapon) {
            return 0;
        }

        std::uint64_t witnessKind = 0;
        std::uintptr_t witnessAddress = 0;
        if (identity.instanceDataAddress != 0) {
            witnessKind = 1;
            witnessAddress = identity.instanceDataAddress;
        } else if (identity.objectInstanceExtraAddress != 0) {
            witnessKind = 2;
            witnessAddress = identity.objectInstanceExtraAddress;
        } else if (identity.equippedObjectAddress != 0) {
            witnessKind = 3;
            witnessAddress = identity.equippedObjectAddress;
        } else if (identity.equippedDataAddress != 0) {
            witnessKind = 4;
            witnessAddress = identity.equippedDataAddress;
        }
        if (witnessAddress == 0) {
            return 0;
        }

        std::uint64_t key = weapon_visual_composition_policy::kWeaponVisualCompositionOffset;
        weapon_visual_composition_policy::mixString(key, "ROCKEquippedWeaponOwnershipV2");
        weapon_visual_composition_policy::mixValue(key, identity.formID);
        weapon_visual_composition_policy::mixValue(key, witnessKind);
        weapon_visual_composition_policy::mixValue(key, witnessAddress);
        return key;
    }

}
