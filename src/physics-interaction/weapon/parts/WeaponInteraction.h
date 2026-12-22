#pragma once

#include <ROCK/Grab.h>
#include <cstdint>
#include "physics-interaction/weapon/classification/WeaponTypes.h"
#include "physics-interaction/weapon/grip/WeaponSupport.h"

namespace rock
{
    [[nodiscard]] inline bool canAcquireFiringGripHandoff(const bool insideFiringGripZone,
        const WeaponInteractionRuntimeState& runtimeState, const bool providerWhitelistActive)
    {
        return insideFiringGripZone && runtimeState.supportGripAllowed && !runtimeState.providerPartAuthority.active &&
            !providerWhitelistActive;
    }

    namespace weapon_interaction_acquisition_policy
    {
        inline constexpr std::uint8_t kTouchGraceFrames = 2;

        struct State
        {
            std::uint8_t touchGraceFramesRemaining{ 0 };
        };

        [[nodiscard]] inline constexpr WeaponInteractionAcquisitionSource resolve(State& state, bool touchObserved,
            bool candidateResolved)
        {
            if (touchObserved) {
                state.touchGraceFramesRemaining = kTouchGraceFrames;
                return candidateResolved ? WeaponInteractionAcquisitionSource::PhysicalContact
                                         : WeaponInteractionAcquisitionSource::None;
            }

            const bool touchLeaseActive = state.touchGraceFramesRemaining > 0;
            if (touchLeaseActive) {
                --state.touchGraceFramesRemaining;
            }
            if (!candidateResolved) {
                return WeaponInteractionAcquisitionSource::None;
            }
            return touchLeaseActive ? WeaponInteractionAcquisitionSource::PhysicalContact
                                    : WeaponInteractionAcquisitionSource::ProximityProbe;
        }
    }

    inline WeaponInteractionDecision routeWeaponInteraction(const WeaponInteractionContact& contact,
        const WeaponInteractionRuntimeState& runtimeState)
    {
        WeaponInteractionDecision decision{};
        if (!contact.valid) {
            return decision;
        }

        decision.partKind = contact.partKind;
        decision.reloadRole = contact.reloadRole;
        decision.socketRole = contact.socketRole;
        decision.actionRole = contact.actionRole;
        decision.gripPose = contact.fallbackGripPose;
        decision.reloadActionAuthority = contact.reloadActionAuthority;
        decision.grabPoint = contact.grabPoint;
        decision.bodyId = contact.bodyId;
        decision.interactionRoot = contact.interactionRoot;
        decision.sourceRoot = contact.sourceRoot;
        decision.weaponGenerationKey = contact.weaponGenerationKey;
        decision.acquisitionSource = contact.acquisitionSource;

        if (weapon_support_grip_policy::canUseContactForSupportGrip(contact, runtimeState)) {
            decision.kind = WeaponInteractionKind::SupportGrip;
            decision.gripPose = weapon_support_grip_policy::resolveSupportGripPose(contact);
            return decision;
        }

        decision.kind = WeaponInteractionKind::PassiveTouch;
        return decision;
    }
}

namespace rock
{
    enum class OffhandInteractionReservation : std::uint8_t
    {
        Normal,
        ReloadReserved,
        ReloadPoseOverride,
    };

    namespace offhand_interaction_reservation
    {
        inline OffhandInteractionReservation fromProvider(api::grab::HandReservationKind reservation)
        {
            switch (reservation) {
            case api::grab::HandReservationKind::ReloadReserved:
                return OffhandInteractionReservation::ReloadReserved;
            case api::grab::HandReservationKind::ReloadPoseOverride:
                return OffhandInteractionReservation::ReloadPoseOverride;
            case api::grab::HandReservationKind::Normal:
            default:
                return OffhandInteractionReservation::Normal;
            }
        }

        inline bool allowsSupportGrip(OffhandInteractionReservation reservation)
        {
            return reservation == OffhandInteractionReservation::Normal;
        }
    }
}
