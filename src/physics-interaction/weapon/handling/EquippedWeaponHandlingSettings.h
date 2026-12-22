#pragma once

#include <ROCK/Weapon.h>
#include "physics-interaction/weapon/equip/EquippedWeaponToggleGrabPolicy.h"
#include "physics-interaction/weapon/immersive/ImmersiveWeaponPolicy.h"

namespace rock
{
    inline constexpr std::uint32_t kImplementedHandlingFeatures =
        static_cast<std::uint32_t>(api::weapon::HandlingFeature::FiringGripOwnership) |
        static_cast<std::uint32_t>(api::weapon::HandlingFeature::PrimaryDetach) |
        static_cast<std::uint32_t>(api::weapon::HandlingFeature::AmbidextrousHandoff) |
        static_cast<std::uint32_t>(api::weapon::HandlingFeature::GripZoneEquip) |
        static_cast<std::uint32_t>(api::weapon::HandlingFeature::GripZoneHoverHaptics) |
        static_cast<std::uint32_t>(api::weapon::HandlingFeature::FiringGripProximitySupport) |
        static_cast<std::uint32_t>(api::weapon::HandlingFeature::FiringGripCylinderZone);

    struct RockEquippedWeaponHandlingBaseline
    {
        bool leftHandedModeEnabled{ false };
        bool ambidextrousHandoffEnabled{ false };
        bool authoredOnlySupportGrabsEnabled{ true };
        bool meleeWeapon{ false };
        equipped_weapon_toggle_grab_policy::Mode weaponGrabMode{ equipped_weapon_toggle_grab_policy::Mode::HoldBoth };
        bool equippedWeaponShoulderStashEnabled{ false };
        bool lastGripReleaseDropEnabled{ true };
        bool autoEquipEnabled{ false };
        float autoEquipSettleSeconds{ 0.15f };
        immersive_weapon_policy::Config immersiveWeapon{};
        float firingGripReattachCylinderRadiusGameUnits{ 2.0f };
        float firingGripProximitySupportRadiusGameUnits{ 6.0f };
        float leftFiringAimYawDegrees{ 0.0f };
        float leftFiringAimPitchDegrees{ 0.0f };
        float leftFiringAimOffsetXGameUnits{ 0.0f };
        float leftFiringAimOffsetYGameUnits{ 0.0f };
        float leftFiringAimOffsetZGameUnits{ 0.0f };
    };

    struct EquippedWeaponHandlingSettings
    {
        bool externalAuthorityActive{ false };
        bool firingGripOwnershipEnabled{ false };
        bool primaryDetachEnabled{ false };
        immersive_weapon_policy::DetachAuthority detachAuthority{ immersive_weapon_policy::DetachAuthority::None };
        bool ambidextrousHandoffEnabled{ false };
        bool authoredOnlySupportGrabsEnabled{ true };
        equipped_weapon_toggle_grab_policy::Mode weaponGrabMode{ equipped_weapon_toggle_grab_policy::Mode::HoldBoth };
        bool lastGripReleaseDropEnabled{ true };
        bool gripZoneEquipEnabled{ false };
        bool gripZoneHoverHapticsEnabled{ false };
        bool equippedWeaponShoulderStashEnabled{ false };
        bool firingGripCylinderZoneEnabled{ false };
        immersive_weapon_policy::Config immersiveWeapon{};

        float gripZoneEquipRadiusGameUnits{ 3.0f };
        float gripZoneEquipSettleSeconds{ 0.15f };
        float firingGripReattachRadiusGameUnits{ 12.0f };
        float firingGripReattachCylinderRadiusGameUnits{ 2.0f };
        float gripZoneHoverHapticIntensity{ 0.75f };
        float firingGripProximitySupportRadiusGameUnits{ 6.0f };
        float weaponGripHapticDurationSeconds{ 0.10f };
        float firingGripAttachHapticIntensity{ 0.85f };
        float firingGripDetachHapticIntensity{ 0.30f };
        float supportGripHapticIntensity{ 0.50f };
        float leftFiringAimYawDegrees{ 0.0f };
        float leftFiringAimPitchDegrees{ 0.0f };
        float leftFiringAimOffsetXGameUnits{ 0.0f };
        float leftFiringAimOffsetYGameUnits{ 0.0f };
        float leftFiringAimOffsetZGameUnits{ 0.0f };
        float equipVisualBridgeTimeoutSeconds{ 1.0f };
        float equipVisualBridgeBlendSeconds{ 0.15f };
    };

    [[nodiscard]] inline EquippedWeaponHandlingSettings makeEquippedWeaponHandlingSettings(
        const RockEquippedWeaponHandlingBaseline& rockBaseline, const api::weapon::HandlingRequest* request)
    {
        EquippedWeaponHandlingSettings settings{};
        settings.firingGripOwnershipEnabled =
            rockBaseline.ambidextrousHandoffEnabled || rockBaseline.leftHandedModeEnabled;
        settings.primaryDetachEnabled = false;
        settings.ambidextrousHandoffEnabled = rockBaseline.ambidextrousHandoffEnabled;
        settings.authoredOnlySupportGrabsEnabled =
            rockBaseline.authoredOnlySupportGrabsEnabled && !rockBaseline.meleeWeapon;
        settings.weaponGrabMode = rockBaseline.weaponGrabMode;
        settings.lastGripReleaseDropEnabled = rockBaseline.lastGripReleaseDropEnabled;
        settings.equippedWeaponShoulderStashEnabled = rockBaseline.equippedWeaponShoulderStashEnabled;
        settings.gripZoneEquipEnabled = rockBaseline.autoEquipEnabled;
        settings.gripZoneEquipSettleSeconds = rockBaseline.autoEquipSettleSeconds;
        settings.immersiveWeapon = rockBaseline.immersiveWeapon;
        settings.firingGripReattachCylinderRadiusGameUnits = rockBaseline.firingGripReattachCylinderRadiusGameUnits;
        settings.firingGripProximitySupportRadiusGameUnits = rockBaseline.firingGripProximitySupportRadiusGameUnits;
        settings.leftFiringAimYawDegrees = rockBaseline.leftFiringAimYawDegrees;
        settings.leftFiringAimPitchDegrees = rockBaseline.leftFiringAimPitchDegrees;
        settings.leftFiringAimOffsetXGameUnits = rockBaseline.leftFiringAimOffsetXGameUnits;
        settings.leftFiringAimOffsetYGameUnits = rockBaseline.leftFiringAimOffsetYGameUnits;
        settings.leftFiringAimOffsetZGameUnits = rockBaseline.leftFiringAimOffsetZGameUnits;
        if (!request) {
            return settings;
        }

        const auto enabled = [request](const api::weapon::HandlingFeature feature) {
            return (request->features & static_cast<std::uint32_t>(feature)) != 0;
        };
        settings.externalAuthorityActive = true;
        settings.firingGripOwnershipEnabled =
            settings.firingGripOwnershipEnabled || enabled(api::weapon::HandlingFeature::FiringGripOwnership);
        settings.primaryDetachEnabled =
            settings.primaryDetachEnabled || enabled(api::weapon::HandlingFeature::PrimaryDetach);
        settings.ambidextrousHandoffEnabled = enabled(api::weapon::HandlingFeature::AmbidextrousHandoff);
        settings.gripZoneEquipEnabled =
            rockBaseline.autoEquipEnabled || enabled(api::weapon::HandlingFeature::GripZoneEquip);
        settings.gripZoneHoverHapticsEnabled = enabled(api::weapon::HandlingFeature::GripZoneHoverHaptics);
        settings.firingGripCylinderZoneEnabled = enabled(api::weapon::HandlingFeature::FiringGripCylinderZone);
        settings.gripZoneEquipRadiusGameUnits = request->gripZoneEquipRadiusGameUnits;
        if (enabled(api::weapon::HandlingFeature::GripZoneEquip))
            settings.gripZoneEquipSettleSeconds = request->gripZoneEquipSettleSeconds;
        settings.firingGripReattachRadiusGameUnits = request->firingGripReattachRadiusGameUnits;
        settings.gripZoneHoverHapticIntensity = request->gripZoneHoverHapticIntensity;
        if (enabled(api::weapon::HandlingFeature::FiringGripProximitySupport)) {
            settings.firingGripProximitySupportRadiusGameUnits = request->firingGripProximitySupportRadiusGameUnits;
        }
        settings.weaponGripHapticDurationSeconds = request->weaponGripHapticDurationSeconds;
        settings.firingGripAttachHapticIntensity = request->firingGripAttachHapticIntensity;
        settings.firingGripDetachHapticIntensity = request->firingGripDetachHapticIntensity;
        settings.supportGripHapticIntensity = request->supportGripHapticIntensity;
        settings.leftFiringAimYawDegrees = request->leftFiringAimYawDegrees;
        settings.leftFiringAimPitchDegrees = request->leftFiringAimPitchDegrees;
        settings.leftFiringAimOffsetXGameUnits = request->leftFiringAimOffsetGameUnits[0];
        settings.leftFiringAimOffsetYGameUnits = request->leftFiringAimOffsetGameUnits[1];
        settings.leftFiringAimOffsetZGameUnits = request->leftFiringAimOffsetGameUnits[2];
        settings.equipVisualBridgeTimeoutSeconds = request->equipVisualBridgeTimeoutSeconds;
        settings.equipVisualBridgeBlendSeconds = request->equipVisualBridgeBlendSeconds;
        return settings;
    }

    [[nodiscard]] inline constexpr immersive_weapon_policy::Decision resolveEquippedWeaponDetachDecision(
        const EquippedWeaponHandlingSettings& settings) noexcept
    {
        return immersive_weapon_policy::resolve(immersive_weapon_policy::ResolveInput{
            .integrated = settings.immersiveWeapon,
            .firingGripOwnershipEnabled = settings.firingGripOwnershipEnabled,
            .externalPrimaryDetachEnabled = settings.externalAuthorityActive && settings.primaryDetachEnabled,
            .externalReattachRadiusGameUnits = settings.firingGripReattachRadiusGameUnits,
            .externalGripHapticDurationSeconds = settings.weaponGripHapticDurationSeconds,
            .externalGripAttachHapticIntensity = settings.firingGripAttachHapticIntensity,
            .externalGripDetachHapticIntensity = settings.firingGripDetachHapticIntensity,
        });
    }

    [[nodiscard]] inline constexpr bool requiresEquippedWeaponHandlingModeReconcile(
        const EquippedWeaponHandlingSettings& previous, const EquippedWeaponHandlingSettings& current) noexcept
    {
        if (previous.weaponGrabMode != current.weaponGrabMode) {
            return true;
        }

        const bool integratedImmersiveDetachRemoved = previous.immersiveWeapon.firingGripDetachEnabled &&
            !current.immersiveWeapon.firingGripDetachEnabled && !current.primaryDetachEnabled;

        return (previous.firingGripOwnershipEnabled && !current.firingGripOwnershipEnabled) ||
            (previous.primaryDetachEnabled && !current.primaryDetachEnabled) || integratedImmersiveDetachRemoved ||
            (previous.ambidextrousHandoffEnabled && !current.ambidextrousHandoffEnabled);
    }
}
