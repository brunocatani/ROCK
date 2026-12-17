#pragma once

#include "physics-interaction/core/PhysicsInteraction.h"

namespace rock::interaction_observers
{
    struct Access
    {
        static const Hand& leftHand(const PhysicsInteraction& pi) noexcept { return pi._leftHand; }
        static const Hand& rightHand(const PhysicsInteraction& pi) noexcept { return pi._rightHand; }
        static Hand& leftHandMutable(PhysicsInteraction& pi) noexcept { return pi._leftHand; }
        static Hand& rightHandMutable(PhysicsInteraction& pi) noexcept { return pi._rightHand; }
        static const TwoHandedGrip& twoHandedGrip(const PhysicsInteraction& pi) noexcept { return pi._twoHandedGrip; }
        static const EquippedWeaponTransitionCoordinator& transition(const PhysicsInteraction& pi) noexcept
        {
            return pi._equipped.transition;
        }
        static std::uint32_t tracedNativeWeaponState(const PhysicsInteraction& pi) noexcept
        {
            return pi._equipped.tracedNativeWeaponState;
        }
        static bool inventoryEquipActive(const PhysicsInteraction& pi) noexcept { return pi._inventoryEquip.active(); }
        static const WeaponCollision& weaponCollision(const PhysicsInteraction& pi) noexcept
        {
            return pi._weaponCollision;
        }
        static const WeaponCollision& secondaryWeaponCollision(const PhysicsInteraction& pi) noexcept
        {
            return pi._secondaryWeaponCollision;
        }
        static const DynamicHandCollision& dynamicHandCollision(const PhysicsInteraction& pi) noexcept
        {
            return pi._dynamicHandCollision;
        }
        static const DynamicWeaponCollision& dynamicWeaponCollision(const PhysicsInteraction& pi) noexcept
        {
            return pi._dynamicWeaponCollision;
        }
        static const DynamicWeaponCollision& secondaryDynamicWeaponCollision(const PhysicsInteraction& pi) noexcept
        {
            return pi._secondaryDynamicWeaponCollision;
        }
        static const BodyBoneColliderSet& bodyBoneColliders(const PhysicsInteraction& pi) noexcept
        {
            return pi._bodyBoneColliders;
        }
        static const DirectSkeletonBoneSnapshot& finalPoseBoneSnapshot(const PhysicsInteraction& pi) noexcept
        {
            return pi._finalPoseBoneSnapshot;
        }
        static RE::bhkWorld* cachedBhkWorld(const PhysicsInteraction& pi) noexcept { return pi._lifecycle.cachedBhkWorld; }
        static RE::hknpWorld* cachedHknpWorld(const PhysicsInteraction& pi) noexcept { return pi._lifecycle.cachedHknpWorld; }
        static std::uint64_t palmClockGameFrameIndex(const PhysicsInteraction& pi) noexcept
        {
            return pi._frame.palmClockGameFrameIndex.load(std::memory_order_acquire);
        }
        static bool hasProviderWeaponPartOverlayReports(const PhysicsInteraction& pi) noexcept
        {
            return pi._frame.hasProviderWeaponPartOverlayReports;
        }
        static const auto& providerWeaponPartOverlayReports(const PhysicsInteraction& pi) noexcept
        {
            return pi._frame.providerWeaponPartOverlayReports;
        }
        static RE::bhkWorld* getPlayerBhkWorld(const PhysicsInteraction& pi) { return pi.getPlayerBhkWorld(); }
        static RE::hknpWorld* getHknpWorld(RE::bhkWorld* bhk) { return PhysicsInteraction::getHknpWorld(bhk); }
        static equipped_weapon_roster::Roster equippedWeaponRoster(const PhysicsInteraction& pi)
        {
            return pi.equippedWeaponRoster();
        }
        static PhysicsFrameContext buildFrameContext(PhysicsInteraction& pi, RE::bhkWorld* bhk, RE::hknpWorld* hknp)
        {
            return pi.buildFrameContext(bhk, hknp);
        }
    };
}
