#pragma once

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "RE/NetImmerse/NiPoint.h"
#include "physics-interaction/weapon/handling/GunstockCenteringPolicy.h"
#include "physics-interaction/weapon/native/ShellCasingGracePolicy.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#ifndef MAX_PATH
#define ROCK_DEFINED_MAX_PATH_FOR_FILEWATCH 1
#define MAX_PATH 260
#endif
#include <thomasmonkman-filewatch/FileWatch.hpp>
#if defined(ROCK_DEFINED_MAX_PATH_FOR_FILEWATCH)
#undef MAX_PATH
#undef ROCK_DEFINED_MAX_PATH_FOR_FILEWATCH
#endif

#include "config/RockSettings.h"
#include "physics-interaction/debug/DebugOverlayRuntimeSettings.h"
#include "physics-interaction/hand/HandSelection.h"
#include "physics-interaction/input/ButtonLayoutPolicy.h"
#include "physics-interaction/input/FarPullGesturePolicy.h"
#include "physics-interaction/input/FunctionBindingPolicy.h"
#include "physics-interaction/input/PipboyPauseGesturePolicy.h"
#include "physics-interaction/native/havok/HavokTimingFixPolicy.h"
#include "physics-interaction/weapon/grip/GripZoneIndicatorPolicy.h"

namespace rock::config
{
    class SettingReader;
}

namespace rock
{
    struct RockConfigValues
    {
        bool operator==(const RockConfigValues&) const = default;

        bool rockHavokTimingFixEnabled = true;
        bool rockVatsPhysicsFixes = true;
        float rockHavokTimingFixMinPhysicsFrameRate = havok_timing_fix_policy::kDefaultMinPhysicsFrameRate;
        int rockHavokTimingFixMaxSubsteps = havok_timing_fix_policy::kDefaultMaxSubsteps;

        bool rockSuppressNativeVats = false;
        bool rockOfferSteamVRBinding = true;
        int rockSetupWizardShownEdition = 0;
        int rockFarGrabStyle = static_cast<int>(far_pull_gesture::Mode::Immediate);
        int rockQuickLootPanelPlacement = 2;
        int rockActivatePromptPlacement = 2;
        float rockGrabInputLeewaySeconds = 0.12f;
        float rockGrabInputForceSeconds = 0.08f;
        std::array<button_layout_policy::HandLayout, 2> rockButtonLayouts{};
        function_binding_policy::Bindings rockFunctionBindings = function_binding_policy::homeBindings();
        std::array<float, function_binding_policy::kFunctionCount> rockBindingSeconds = function_binding_policy::homeSeconds();

        bool rockDeveloperModeEnabled = false;

        int rockLogLevel = 2;
        std::string rockLogPattern = "%Y-%m-%d %H:%M:%S.%e [%l] %v";
        int rockLogSampleMilliseconds = 2000;
        bool rockLogFlushImmediate = false;
        bool rockWeaponVisibilityTrace = false;
        bool rockPerformanceProfilerEnabled = false;
        int rockPerformanceProfilerLogIntervalFrames = 300;
        int rockPerformanceProfilerWarmupFrames = 120;

        bool rockImmersiveAidEnabled = true;

        bool rockImmersiveRecoil = true;
        bool rockEmergencyDisableRecoil = false;
        bool rockBipodMode = true;
        bool rockGunstockMode = false;
        int rockGunstockCentering = static_cast<int>(gunstock_mode::kDefaultCentering);
        [[nodiscard]] gunstock_mode::Centering gunstockCentering() const noexcept
        {
            return static_cast<gunstock_mode::Centering>(rockGunstockCentering);
        }
        bool rockFrikUserWeaponOffsets = false;
        bool rockFrikBuiltInWeaponOffsets = false;
        bool rockFrikOffsetsRockHandPose = false;
        float rockBipodHandsFreeRadiusMeters = 2.0f;
        float rockLaserRecoilPercent = 100.0f;
        float rockPistolOneHandRecoilPercent = 300.0f;
        float rockPistolTwoHandRecoilPercent = 80.0f;
        float rockRifleOneHandRecoilPercent = 300.0f;
        float rockRifleTwoHandRecoilPercent = 80.0f;
        float rockShotgunOneHandRecoilPercent = 300.0f;
        float rockShotgunTwoHandRecoilPercent = 80.0f;
        float rockHeavyOneHandRecoilPercent = 300.0f;
        float rockHeavyTwoHandRecoilPercent = 300.0f;
        float rockDefaultOneHandRecoilPercent = 300.0f;
        float rockDefaultTwoHandRecoilPercent = 80.0f;

        bool rockDetachEitherHand = true;
        bool rockAutoEquip = true;
        int rockWeaponReleaseMode = 3;
        int rockWeaponGrabMode = 1;
        float rockAutoEquipSettleSeconds = 0.15f;
        bool rockGrabAnywhereOnWeapon = false;
        float rockMeleeGripPitchDegrees = 0.0f;
        int rockWeaponFilteringPreset = 3;
        float rockScopedFilterRotationSeconds = 0.15f;
        float rockScopedFilterTranslationSeconds = 0.08f;
        float rockScopedFilterReleaseDegreesPerSecond = 45.0f;
        float rockFiringGripReattachRadiusGameUnits = 10.0f;
        float rockFiringGripReattachCylinderRadiusGameUnits = 4.0f;
        float rockGripZoneIndicatorDiameterGameUnits = grip_zone_indicator_policy::kDefaultDiameterGameUnits;
        float rockFiringGripHapticDurationSeconds = 0.10f;
        float rockFiringGripAttachHapticIntensity = 0.85f;
        float rockFiringGripDetachHapticIntensity = 0.30f;
        int rockAmmoCounterStyle = 2;

        bool rockDefaultHandLeft = false;
        float rockLeftFiringAimYawDegrees = 0.0f;
        float rockLeftFiringAimPitchDegrees = 0.0f;
        float rockLeftFiringAimOffsetXGameUnits = 0.0f;
        float rockLeftFiringAimOffsetYGameUnits = 0.0f;
        float rockLeftFiringAimOffsetZGameUnits = 0.0f;
        RE::NiPoint3 rockLeftFiringGripOffsetGameUnits{ 0.0f, 0.0f, 0.0f };
        RE::NiPoint3 rockRightSupportGripOffsetGameUnits{ 0.0f, 0.0f, 0.0f };
        bool rockWeaponCollisionBlocksProjectiles = false;
        bool rockWeaponCollisionBlocksSpells = false;
        float rockWeaponShellCollisionGraceMs = shell_casing_grace::kDefaultMilliseconds;
        bool rockWeaponCollisionPreserveGaps = true;
        float rockWeaponCollisionVisualStabilizationSeconds = 0.0889f;
        float rockWeaponCollisionMaxLinearVelocity = 800.0f;
        float rockWeaponCollisionMaxAngularVelocity = 800.0f;
        float rockWeaponCollisionGripRecoveryDistanceGameUnits = 210.0f;
        float rockWeaponInteractionTouchRadius = 2.0f;
        float rockWeaponInteractionProbeRadius = 12.0f;
        bool rockDebugWeaponSupportDynamicOnly = false;
        float rockFiringGripProximitySupportRadius = 8.0f;
        bool rockImmersiveGrenades = true;
        float rockRealisticGrenadeFuseSeconds = 4.0f;
        bool rockWeaponSupportGripHandLerpEnabled = true;
        float rockWeaponSupportGripHandLerpTimeMin = 0.12f;
        float rockWeaponSupportGripHandLerpTimeMax = 0.20f;
        float rockWeaponSupportGripHandLerpMinDistance = 1.0f;
        float rockWeaponSupportGripHandLerpMaxDistance = 14.0f;
        bool rockWeaponSupportSurfaceSeatEnabled = true;
        float rockWeaponSupportSurfaceSeatMaxDegrees = 35.0f;

        bool rockEnableImmersiveScopes = true;

        float rockNativeScopeFiringGripOffsetXGameUnits = 0.0f;
        float rockNativeScopeFiringGripOffsetYGameUnits = 0.0f;
        float rockNativeScopeFiringGripOffsetZGameUnits = 10.0f;
        float rockNativeScopeFiringGripPitchDegrees = 0.0f;
        float rockNativeScopeFiringGripYawDegrees = 0.0f;
        float rockNativeScopeFiringGripRollDegrees = 0.0f;

        float rockNativeScopeOverlayOffsetXGameUnits = 0.0f;
        float rockNativeScopeOverlayOffsetYGameUnits = 10.0f;
        float rockNativeScopeOverlayOffsetZGameUnits = 0.0f;
        float rockNativeScopeOverlayPitchDegrees = 0.0f;
        float rockNativeScopeOverlayYawDegrees = 0.0f;
        float rockNativeScopeOverlayRollDegrees = 0.0f;

        float rockVanillaMeleeSwingSpeed = 300.0f;
        float rockVanillaGunBashSpeed = 400.0f;

        bool rockHighlightEnabled = true;
        int rockHighlightIntensityMode = 2;
        std::string rockHighlightColor = "blue";

        bool rockDebugShowColliders = false;
        bool rockDebugShowTargetColliders = false;
        bool rockDebugShowHandAxes = false;
        bool rockDebugShowGrabPivots = false;
        bool rockDebugShowGrabPocketNormal = false;
        bool rockDebugDrawGrabForceTorque = false;
        bool rockDebugDrawGrabForceTorqueText = false;
        bool rockDebugDrawGrabPivotSourceCollider = false;
        bool rockDebugDrawGrabPivotSourceEvidence = false;
        bool rockDebugDrawGrabSupportFrame = false;
        bool rockDebugDrawGrabPockets = false;
        bool rockDebugDrawGrabFingerProbes = false;
        bool rockDebugShowPalmVectors = false;
        bool rockDebugDrawHandColliders = false;
        bool rockDebugDrawHandBoneColliders = false;
        bool rockDebugDrawBodyBoneColliders = false;
        bool rockDebugDrawDynamicHandColliders = false;
        bool rockDebugDrawHandBoneContacts = false;
        bool rockDebugDrawGrabAuthorityProxy = false;
        int rockDebugMaxHandBoneBodiesDrawn = 48;
        int rockDebugMaxBodyBoneBodiesDrawn = 32;
        bool rockDebugDrawWeaponColliders = false;
        bool rockDebugDrawGrabbedWeaponPartCollider = false;
        bool rockDebugDrawNativeScopeActivation = false;
        bool rockDebugDrawAuthoredGripActivationZones = false;
        bool rockDebugDrawWeaponAuthority = false;
        bool rockDebugDrawGunstock = false;
        bool rockDebugDrawControllerAim = false;
        bool rockDebugDrawLooseWeaponGripZones = false;
        bool rockDebugDrawDynamicWeaponColliders = false;
        int rockDebugMaxWeaponBodiesDrawn = 100;
        int rockDebugMaxShapeCapturesPerFrame =
            static_cast<int>(debug_overlay_runtime::kDefaultMaxShapeCapturesPerFrame);
        int rockDebugMaxConvexSupportVertices = 8;
        int rockDebugMaxCompoundChildren = static_cast<int>(debug_overlay_policy::kDefaultMaxCompoundChildren);
        int rockDebugMaxCompoundDepth = static_cast<int>(debug_overlay_policy::kDefaultMaxCompoundDepth);
        int rockDebugMaxShapeQueuedJobs = static_cast<int>(debug_overlay_runtime::kDefaultMaxShapeQueuedJobs);
        int rockDebugMaxShapeCompletedJobs = static_cast<int>(debug_overlay_runtime::kDefaultMaxShapeCompletedJobs);
        int rockDebugMaxShapeUploadsPerFrame = static_cast<int>(debug_overlay_runtime::kDefaultMaxShapeUploadsPerFrame);
        int rockDebugMaxShapeCacheEntries = static_cast<int>(debug_overlay_policy::kDefaultShapeCacheBudget);
        int rockDebugMaxShapeCacheBytes = static_cast<int>(debug_overlay_runtime::kDefaultMaxShapeCacheBytes);
        int rockDebugMaxBodyInstances = static_cast<int>(debug_overlay_runtime::kDefaultMaxBodyInstances);
        int rockDebugMaxLineVertices = static_cast<int>(debug_overlay_policy::kDefaultLineVertexBudget);
        bool rockDebugUseBoundsForHeavyConvex = true;
        bool rockDebugVerboseLogging = false;
        bool rockDebugTestbenchTelemetry = false;
        bool rockDebugShowRootFlattenedFingerSkeletonMarkers = false;
        bool rockDebugShowSkeletonBoneVisualizer = false;
        bool rockDebugDrawSkeletonBoneAxes = false;
        bool rockDebugLogSkeletonBones = false;
        int rockDebugSkeletonBoneMode = 1;
        int rockDebugSkeletonBoneSource = 1;
        int rockDebugMaxSkeletonBonesDrawn = 256;
        int rockDebugMaxSkeletonBoneAxesDrawn = 80;
        int rockDebugSkeletonBoneLogIntervalFrames = 120;
        bool rockDebugLogSkeletonBoneTruncation = false;
        float rockDebugRootFlattenedFingerSkeletonMarkerSize = 1.4f;
        float rockDebugSkeletonBonePointSize = 1.4f;
        float rockDebugSkeletonBoneAxisLength = 4.0f;
        std::string rockDebugSkeletonBoneLogFilter = "RArm_Hand,LArm_Hand,RArm_Finger23,LArm_Finger23,Chest,Pelvis";
        std::string rockDebugSkeletonAxisBoneFilter = "";

        bool rockHandCollisionStaticWorldEnabled = true;
        bool rockHandCollisionOtherHandEnabled = true;
        bool rockHandCollisionEquippedWeaponEnabled = true;
        bool rockGlobalSurfaceGrabEnabled = true;
        bool rockSurfaceMeshGrabEnabled = false;
        float rockSurfaceMeshGrabMaxProjectionDistanceGameUnits = 48.0f;
        int rockSurfaceMeshGrabMaxTriangles = 20000;
        std::string rockHandBoneColliderRadiusScaleOverrides = "";
        std::string rockHandPalmColliderDimensionScaleOverrides = "PalmAnchor=0.8,1.0,2.0";
        bool rockHandBoneCollidersRequirePalmAnchor = true;
        float rockHandBoneColliderMaxLinearVelocity = 800.0f;
        float rockHandBoneColliderMaxAngularVelocity = 800.0f;

        int rockObjectPhysicsTreeMaxDepth = 12;

        float rockGrabLinearTau = 0.1f;
        float rockGrabLinearDamping = 0.8f;
        float rockGrabLinearProportionalRecovery = 2.0f;
        float rockGrabLinearConstantRecovery = 1.0f;

        float rockGrabAngularTau = 0.03f;
        float rockGrabAngularDamping = 0.8f;
        float rockGrabAngularProportionalRecovery = 2.0f;
        float rockGrabAngularConstantRecovery = 1.0f;

        float rockGrabConstraintMaxForce = 2000.0f;
        float rockGrabMaxForceToMassRatio = 500.0f;
        float rockGrabFreeLinearAcceleration = 1000.0f;
        float rockGrabFreeAngularAcceleration = 6000.0f;
        float rockForceGrabAttachSettleSeconds = 0.10f;
        float rockGrabEffectiveMotorMassFloor = 2.0f;
        float rockGrabForceFadeInTime = 0.1f;
        RE::NiPoint3 rockRightGrabAuthorityProxyOffsetGameUnits = RE::NiPoint3(0.5f, -1.0f, 0.0f);
        RE::NiPoint3 rockLeftGrabAuthorityProxyOffsetGameUnits = RE::NiPoint3(0.5f, -1.0f, 0.0f);
        float rockGrabLooseWeaponSharedConstraintLinearTauMultiplier = 1.0f;
        float rockGrabLooseWeaponSharedConstraintAngularTauMultiplier = 1.0f;
        float rockGrabLooseWeaponSharedConstraintCollisionTauMultiplier = 1.0f;
        float rockGrabLooseWeaponSharedConstraintLinearDampingMultiplier = 1.0f;
        float rockGrabLooseWeaponSharedConstraintAngularDampingMultiplier = 1.0f;
        float rockGrabLooseWeaponSharedConstraintMaxForceMultiplier = 4.5f;
        float rockGrabLooseWeaponSharedConstraintAngularForceMultiplier = 2.0f;
        float rockGrabLooseWeaponSharedConstraintLinearRecoveryMultiplier = 1.0f;
        float rockGrabLooseWeaponSharedConstraintAngularRecoveryMultiplier = 1.0f;
        float rockGrabTauMin = 0.01f;
        float rockGrabTauLerpSpeed = 0.5f;
        bool rockGrabLongObjectAngularScalingEnabled = true;
        float rockGrabLongObjectReferenceLeverGameUnits = 24.0f;
        float rockGrabLongObjectMinAngularScale = 0.35f;

        float rockGrabMaxInertiaRatio = 10.0f;
        float rockGrabMinInertia = 0.01f;

        float rockThrowVelocityMultiplier = 1.5f;
        bool rockGrabControllerDerivedThrowVelocityEnabled = true;
        float rockGrabThrowMaxVelocityHavok = 12.0f;
        float rockGrabThrowAngularVelocityScale = 1.0f;
        float rockGrabThrowMaxAngularVelocityRadiansPerSecond = 18.0f;
        float rockGrabReleaseHandCollisionDelaySeconds = 0.8f;
        bool rockShoulderStashEnabled = true;
        bool rockEquippedWeaponShoulderStashEnabled = true;
        bool rockShoulderStashUseBodyZoneColliders = true;
        bool rockShoulderStashUseHmdBackVolume = true;
        float rockShoulderStashEnterPaddingGameUnits = 5.0f;
        float rockShoulderStashExitPaddingGameUnits = 8.0f;
        float rockShoulderStashRecentContactSeconds = 0.0444f;
        float rockShoulderStashSustainedContactMissSeconds = 18.0f / 90.0f;
        RE::NiPoint3 rockShoulderStashHmdBackRightOffsetGameUnits = RE::NiPoint3(14.0f, -18.0f, -6.85f);
        RE::NiPoint3 rockShoulderStashHmdBackLeftOffsetGameUnits = RE::NiPoint3(-14.0f, -18.0f, -6.85f);
        float rockShoulderStashHmdBackRadiusGameUnits = 11.0f;
        float rockShoulderStashHmdBackEnterPaddingGameUnits = 0.0f;
        float rockShoulderStashHmdBackExitPaddingGameUnits = 2.0f;
        float rockShoulderStashHmdBackMinBehindGameUnits = 4.0f;
        bool rockShoulderStashShowCollectedNotifications = true;
        bool rockMouthConsumeEnabled = true;
        bool rockMouthConsumeAllowPoison = false;
        RE::NiPoint3 rockMouthConsumeHmdOffsetGameUnits = RE::NiPoint3(0.0f, 7.0f, -7.0f);
        float rockMouthConsumeRadiusGameUnits = 5.5f;
        float rockMouthConsumeEnterPaddingGameUnits = 0.0f;
        float rockMouthConsumeExitPaddingGameUnits = 1.0f;
        float rockMouthConsumeMinDwellSeconds = 0.08f;
        float rockMouthConsumeMaxSpeedGameUnitsPerSecond = 120.0f;
        bool rockGrabHeldMassMovementSlowdownEnabled = true;
        float rockGrabHeldMassMovementMassProportion = 0.675f;
        float rockGrabHeldMassMovementMassExponent = 1.0f;
        float rockGrabHeldMassMovementMaxReduction = 75.0f;
        float rockGrabHeldMassMovementFadeOutSeconds = 5.0f;
        float rockGrabTouchAcquireDistanceGameUnits = 4.0f;
        float rockGrabNearConvergeDistanceGameUnits = 28.0f;
        float rockGrabTwoHandPivotMinSeparationGameUnits = 6.0f;
        float rockGrabPocketDepthGameUnits = 7.0f;
        float rockGrabPocketRadiusGameUnits = 9.0f;
        float rockGrabSeatDepthMaxGameUnits = 30.0f;
        float rockGrabSeatDepthFootprintRadiusGameUnits = 10.0f;
        float rockGrabSeatPenetrationBackstopFootprintRadiusGameUnits = 6.0f;
        float rockGrabSeatDepthSkinGameUnits = 0.5f;
        int rockGrabCloseSeatMode = 0;
        float rockGrabGripInsetGameUnits = 2.0f;
        float rockGrabConvergeMaxTimeSeconds = 0.35f;
        float rockGrabConvergeStableSeconds = 0.0333f;
        float rockGrabConvergeMaxSeparatingSpeedGameUnitsPerSecond = 40.0f;
        float rockGrabAcquisitionVisualStartDistanceGameUnits = 28.0f;
        float rockGrabSurfaceBehindPalmToleranceGameUnits = 1.5f;
        float rockGrabOppositionContactMaxAgeSeconds = 0.0556f;
        bool rockGrabPinchCloseSelectionEnabled = true;
        float rockGrabPinchMaxPocketDistanceGameUnits = 8.0f;
        float rockGrabPinchMinFingerGapGameUnits = 1.0f;
        float rockGrabPinchMaxFingerGapGameUnits = 12.0f;
        float rockGrabPinchThumbIndexMaxOpenValue = 0.45f;
        float rockGrabPinchOtherFingerCurlValue = 0.20f;
        RE::NiPoint3 rockGrabPinchDetectionDirectionHandspace = RE::NiPoint3(1.0f, 0.0f, 0.0f);
        float rockGrabPinchDetectionAxisBlend = 0.65f;
        bool rockGrabHandLerpEnabled = true;
        float rockGrabHandLerpTimeMin = 0.10f;
        float rockGrabHandLerpTimeMax = 0.20f;
        float rockGrabHandLerpMinDistance = 7.0f;
        float rockGrabHandLerpMaxDistance = 14.0f;
        bool rockGrabHandReturnEnabled = true;
        float rockGrabHandReturnTimeMin = 0.10f;
        float rockGrabHandReturnTimeMax = 0.20f;
        float rockGrabHandReturnMinDistance = 7.0f;
        float rockGrabHandReturnMaxDistance = 14.0f;
        float rockGrabHandReturnMinAngleDegrees = 5.0f;
        float rockGrabHandReturnMaxAngleDegrees = 90.0f;
        bool rockWeaponGrabCapsuleProbes = false;
        int rockLooseGrabFingerPoseMode = 0;
        bool rockGrabMeshJointPoseEnabled = true;
        float rockGrabFingerMinValue = 0.2f;
        float rockGrabFingerPoseSmoothingSpeed = 14.0f;
        bool rockGrabMeshLocalTransformPoseEnabled = true;
        float rockGrabFingerLocalTransformSmoothingSpeed = 14.0f;
        float rockGrabFingerLocalTransformMaxCorrectionDegrees = 35.0f;
        float rockGrabFingerSurfaceAimStrength = 0.75f;
        bool rockGrabFingerRejectBacksideHits = true;
        float rockGrabFingerSurfacePlaneToleranceGameUnits = 1.5f;
        float rockGrabFingerSweepContactRadiusGameUnits = 0.6f;
        float rockGrabFingerSweepMaxOpenValue = 2.0f;
        float rockGrabThumbSweepMaxOpenValue = 1.5f;
        float rockGrabThumbOppositionStrength = 1.0f;
        float rockGrabThumbAlternateCurveStrength = 0.65f;
        float rockGrabThumbSurfaceSafetyMarginGameUnits = 1.0f;
        float rockGrabLateralWeight = 0.6f;
        float rockGrabDirectionalWeight = 0.4f;
        float rockGrabMaxTriangleDistance = 100.0f;
        float rockGrabContactPatchMaxNormalAngleDegrees = 35.0f;
        float rockGrabAlignmentMaxSelectionToMeshDistance = 8.0f;
        bool rockSelectedCloseFingerCurlEnabled = true;
        float rockSelectedCloseFingerAnimMaxHandSpeed = 0.9f;
        float rockSelectedCloseFingerAnimValue = 0.9f;
        int rockGrabDirection = selection_query_policy::kDefaultGrabDirection;
        bool rockPullToObjectCenterEnabled = true;
        bool rockPullLongAxisPresentationEnabled = true;
        float rockPullPresentationMinElongationRatio = 2.0f;
        float rockGrabSeatRollMinSecondElongationRatio = 1.25f;
        float rockPullPresentationAngularGainPerSecond = 6.0f;
        float rockPullPresentationMaxAngularSpeedRadiansPerSecond = 8.0f;
        float rockPullPresentationGripAxisTiltDegrees = 15.0f;

        bool rockGrabHapticsEnabled = true;
        float rockGrabHapticDurationSeconds = 0.055f;
        float rockGrabHapticBaseIntensity = 0.12f;
        float rockGrabHapticMaxIntensity = 0.80f;
        float rockGrabHapticMassScale = 0.06f;
        float rockGrabHapticMassExponent = 0.60f;
        float rockPullStartHapticIntensity = 0.18f;
        float rockPullCatchHapticIntensity = 0.22f;
        float rockSelectionLockHapticIntensity = 0.15f;
        float rockSelectionLockReleaseHapticIntensity = 0.10f;
        float rockSelectionLockReleaseHapticDurationSeconds = 0.02f;
        bool rockSurfaceGrabHapticsEnabled = true;
        float rockSurfaceGrabHapticDurationSeconds = 0.075f;
        float rockSurfaceGrabHapticIntensity = 0.85f;
        bool rockHeldImpactHapticsEnabled = true;
        float rockHeldImpactHapticDurationSeconds = 0.035f;
        float rockHeldImpactHapticBaseIntensity = 0.12f;
        float rockHeldImpactHapticMaxIntensity = 0.85f;
        float rockHeldImpactHapticSpeedScale = 0.006f;
        float rockHeldImpactHapticMassScale = 0.035f;
        float rockHeldImpactHapticMassExponent = 0.55f;
        float rockHeldImpactHapticMinSpeedGameUnits = 8.0f;
        float rockHeldImpactHapticCooldownSeconds = 0.12f;
        float rockHeldImpactHapticDampedMultiplier = 0.55f;
        bool rockShoulderStashHapticsEnabled = true;
        float rockShoulderStashCandidateHapticDurationSeconds = 0.075f;
        float rockShoulderStashCandidateHapticBaseIntensity = 0.20f;
        float rockShoulderStashCandidateHapticIntensity = 0.42f;
        float rockShoulderStashCandidateHapticIntervalSeconds = 0.075f;
        float rockShoulderStashCommitHapticDurationSeconds = 0.12f;
        float rockShoulderStashCommitHapticIntensity = 0.85f;
        bool rockMouthConsumeHapticsEnabled = true;
        float rockMouthConsumeCandidateHapticDurationSeconds = 0.050f;
        float rockMouthConsumeCandidateHapticBaseIntensity = 0.22f;
        float rockMouthConsumeCandidateHapticIntensity = 0.45f;
        float rockMouthConsumeCandidateHapticIntervalSeconds = 0.075f;
        float rockMouthConsumeCommitHapticDurationSeconds = 0.12f;
        float rockMouthConsumeCommitHapticIntensity = 0.85f;
    };

    enum class PreviewOwner : std::uint8_t
    {
        ModsConfig,
        DevBench,
    };

    class RockConfig : public RockConfigValues
    {
    public:
        ~RockConfig() { stopFileWatch(); }

        void load();

        void reload();

        [[nodiscard]] static std::vector<config::SettingDefault> compiledDefaults();
        [[nodiscard]] static RockConfigValues parseValues(const config::LoadedValues& source);

        [[nodiscard]] std::uint64_t configRevision() const noexcept
        {
            return _configRevision.load(std::memory_order_acquire);
        }

        [[nodiscard]] std::uint64_t configFileRevision() const noexcept
        {
            return _configFileRevision.load(std::memory_order_acquire);
        }

        using SettingVisitor = void (*)(const config::Setting&, void*) noexcept;
        [[nodiscard]] bool visitSettings(config::Group group, SettingVisitor visitor, void* context) const;
        [[nodiscard]] bool persistSetting(config::Group group, const char* section, const char* key,
            const char* value, std::string& error);

        [[nodiscard]] bool setPreviewValue(PreviewOwner owner, std::string_view table, std::string_view key,
            std::string_view value);
        bool discardPreviewValue(PreviewOwner owner, std::string_view table, std::string_view key);
        std::size_t clearPreviewValues(PreviewOwner owner);

        struct PreviewValue
        {
            PreviewOwner owner;
            std::string table;
            std::string key;
            std::string value;
            bool applies;
        };

        [[nodiscard]] std::vector<PreviewValue> previewValues() const;

        struct SettingValue
        {
            std::string value;
            std::string fileValue;
            config::Group group;
            std::optional<PreviewOwner> previewOwner;
        };

        [[nodiscard]] std::optional<SettingValue> settingValue(std::string_view table, std::string_view key) const;
        void requestImmediateReload() noexcept;

        void processPendingConfigReload();

        void stopFileWatch();

        void subscribeForConfigChanged(const std::string& key, std::function<void(const std::string&)> callback);
        void unsubscribeFromConfigChanged(const std::string& key);
        [[nodiscard]] std::filesystem::path getConfigDirectory() const;

    private:
        void resetToDefaults();

        void readValues(config::SettingReader& ini);

        [[nodiscard]] bool loadStore(bool createConsumer, bool readFiles = true);

        void startFileWatch();

        mutable std::mutex _storeMutex;
        std::unique_ptr<config::Store> _store;
        std::unique_ptr<filewatch::FileWatch<std::string>> _fileWatch;
        std::unordered_map<std::string, std::function<void(const std::string&)>> _onConfigChangedSubscribers;
        std::atomic<std::uint64_t> _configRevision{ 0 };
        std::atomic<std::uint64_t> _configFileRevision{ 0 };
        std::atomic<std::int64_t> _lastFileEventTicks{ 0 };

        struct PreviewEntry
        {
            PreviewOwner owner;
            std::string value;
        };

        std::map<std::string, std::vector<PreviewEntry>, std::less<>> _previewValues;
        std::uint64_t _previewRevision = 0;
        std::uint64_t _appliedStoreRevision = 0;
        std::uint64_t _appliedPreviewRevision = 0;

        std::atomic<bool> _reloadPending = false;
        std::atomic<bool> _immediateReload = false;
        std::atomic<bool> _previewPending = false;
    };

    inline RockConfig g_rockConfig;
}
