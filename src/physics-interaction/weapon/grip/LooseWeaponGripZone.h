#pragma once

#include <span>
#include "RE/NetImmerse/NiPoint.h"
#include "RE/NetImmerse/NiTransform.h"
#include "physics-interaction/weapon/authored/AuthoredWeaponGripActivationPolicy.h"
#include "physics-interaction/weapon/authored/AuthoredWeaponGripPose.h"
#include "physics-interaction/weapon/authored/LooseWeaponAuthoredGrabPolicy.h"

namespace RE
{
    class NiAVObject;
    class TESObjectWEAP;
    class TESObjectREFR;
}

namespace rock::loose_weapon_grip_zone
{
    // Frame thread only.
    struct GripZoneDebug
    {
        bool valid{ false };
        bool palmValid{ false };
        bool insideRadius{ false };
        RE::NiPoint3 gripWorld{};
        RE::NiPoint3 palmWorld{};
        float palmToGripDistance{ 0.0f };
    };

    // Physical right hand; rendered bone is ROCK output while presented.
    struct CanonicalPrimaryHandFrame
    {
        RE::NiTransform handWorld{};
        bool valid{ false };
        bool presentedByRock{ false };
    };

    void publishCanonicalPrimaryHandFrame(const CanonicalPrimaryHandFrame& frame);

    void publishPhysicalLeftHandFrame(const CanonicalPrimaryHandFrame& frame);

    struct NearGrab
    {
        loose_weapon_authored_grab_policy::Role role{ loose_weapon_authored_grab_policy::Role::None };
        loose_weapon_authored_grab_policy::Role nearestRole{ loose_weapon_authored_grab_policy::Role::Firing };
        loose_weapon_authored_grab_policy::Arrangement arrangement{
            loose_weapon_authored_grab_policy::Arrangement::Pending
        };
        RE::NiTransform handWorld{};
        AuthoredWeaponGripPose pose{};
        bool handWorldValid{ false };
    };

    struct AuthoredSupportDebug
    {
        bool valid{ false };
        bool eligible{ false };
        authored_weapon_grip_activation_policy::WeaponFamily family{};
        RE::NiPoint3 seatWorld{};
        RE::NiPoint3 probeWorld{};
        RE::NiPoint3 sideWorld{};
        RE::NiPoint3 downWorld{};
        RE::NiPoint3 referenceWorld{};
        float radius{ 0.0f };
    };

    bool tryResolveNearGrab(bool isLeft, RE::TESObjectREFR* ref, NearGrab& out, bool peerHolding = false);
    bool tryResolveAuthoredGrabPose(bool isLeft, RE::TESObjectREFR* ref, loose_weapon_authored_grab_policy::Role role,
        AuthoredWeaponGripPose& out);
    bool tryResolveAuthoredGrabPoseForModel(bool isLeft, const RE::TESObjectWEAP* weapon, RE::NiAVObject* root,
        loose_weapon_authored_grab_policy::Role role, AuthoredWeaponGripPose& out, std::uint64_t& sequence);
    void updateNearGrabCandidate(bool isLeft, RE::TESObjectREFR* ref, bool peerHolding);
    bool tryGetAuthoredSupportDebug(bool isLeft, AuthoredSupportDebug& out);
    std::size_t collectIndicators(bool isLeft, RE::TESObjectREFR* ref, std::span<RE::NiPoint3> positions);

    void updateHeldLooseWeapon(bool isLeft, bool holdingLooseWeapon, RE::TESObjectREFR* heldRef, bool heldSettled,
        float dt, float equipRadiusGameUnits, bool firingGripEligible, bool supportSeatHeld);

    bool isGripZoneEquipSettled(bool isLeft, float settleSeconds);

    bool tryGetFiringHandWeaponLocal(bool isLeft, RE::NiTransform& outHandWeaponLocal,
        RE::NiPoint3& outFiringGripWeaponLocal);

    bool tryResolveLooseWeaponFiringHandHoldForModel(bool isLeft, const RE::TESObjectWEAP* weapon,
        RE::NiAVObject* weaponRoot, RE::NiTransform& outHandWorld, RE::NiTransform& outHandWeaponLocal,
        const char** outReason);

    void updateHoverCandidateWeapon(bool isLeft, RE::TESObjectREFR* candidateRef, float equipRadiusGameUnits);

    bool isGripZoneHoverInsideRadius(bool isLeft);

    bool tryGetGripZoneDebug(bool isLeft, GripZoneDebug& out);
}
