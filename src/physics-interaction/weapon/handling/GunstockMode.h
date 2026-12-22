#pragma once

#include "physics-interaction/weapon/grip/WeaponSupport.h"
#include "physics-interaction/weapon/handling/GunstockCenteringPolicy.h"
#include "physics-interaction/weapon/handling/WeaponAimBasis.h"

namespace rock::gunstock_mode
{
    inline bool configureVirtualAim(WeaponTwoHandedSolverInput<RE::NiTransform, RE::NiPoint3>& input,
        const RE::NiTransform& primaryController, const RE::NiTransform& supportController,
        const RE::NiPoint3& primaryRecoilDisplacement, const float acquisitionAlpha, const Centering centering,
        const bool firingLeft)
    {
        if (!transform_math::isInvertibleTransform(primaryController) ||
            !transform_math::isInvertibleTransform(supportController) ||
            !weapon_support_acquisition_math::isFiniteVector(input.primaryGripLocal) ||
            !weapon_support_acquisition_math::isFiniteVector(input.primaryTargetWorld) ||
            !weapon_support_acquisition_math::isFiniteVector(primaryRecoilDisplacement) ||
            !std::isfinite(acquisitionAlpha))
            return false;

        RE::NiTransform seed{};
        if (!weapon_aim_basis::tryResolveWorld(primaryController, input.weaponWorldTransform.scale, seed))
            return false;
        const auto baseline = weaponSolverSub(weaponSolverSub(supportController.translate, primaryController.translate),
            primaryRecoilDisplacement);
        const float separation = weaponSolverLength(baseline);
        if (!std::isfinite(separation) || separation <= input.minimumSeparation)
            return false;

        auto candidate = input;
        candidate.weaponWorldTransform = seed;
        candidate.supportGripLocal = candidate.primaryGripLocal;
        candidate.supportGripLocal.y += separation / seed.scale;
        candidate.useSupportNormalTwist = false;
        candidate.supportNormalTwistFactor = 0;
        const auto forward = transform_math::rotateLocalVectorToWorld(seed.rotate, RE::NiPoint3{ 0, 1, 0 });
        const auto start = weaponSolverScale(forward, separation);
        const float alpha = std::clamp(acquisitionAlpha, 0.0f, 1.0f);
        const auto aimFromPalm = weaponSolverAdd(start, weaponSolverScale(weaponSolverSub(baseline, start), alpha));
        candidate.supportTargetWorld = weaponSolverAdd(candidate.primaryTargetWorld, aimFromPalm);
        if (!weapon_support_acquisition_math::isFiniteVector(candidate.supportGripLocal) ||
            !weapon_support_acquisition_math::isFiniteVector(candidate.supportTargetWorld))
            return false;
        if (centering == Centering::Off) {
            input = candidate;
            return true;
        }

        const auto applySeatX = [&](const float centeredX) {
            candidate.primaryGripLocal.x += (centeredX - candidate.primaryGripLocal.x) * alpha;
            candidate.supportGripLocal.x = candidate.primaryGripLocal.x;
            input = candidate;
        };
        if (centering == Centering::Hand) {
            const float centeredX = handCenteredSeatSideGameUnits(firingLeft) / seed.scale;
            if (!std::isfinite(centeredX))
                return false;
            applySeatX(centeredX);
            return true;
        }

        auto orientation = candidate;
        orientation.weaponWorldTransform.translate = {};
        orientation.primaryTargetWorld = {};
        orientation.supportTargetWorld = aimFromPalm;
        const auto oriented = solveTwoHandedWeaponTransform(orientation);
        if (!oriented.solved)
            return false;
        const auto lateralAxis =
            transform_math::rotateLocalVectorToWorld(oriented.weaponWorldTransform.rotate, RE::NiPoint3{ 1, 0, 0 });
        const auto palmToLine = weaponSolverAdd(weaponSolverSub(primaryController.translate, candidate.primaryTargetWorld),
            primaryRecoilDisplacement);
        const float centeredX = -weaponSolverDot(palmToLine, lateralAxis) / seed.scale;
        if (!std::isfinite(centeredX))
            return false;
        applySeatX(centeredX);
        return true;
    }

    inline WeaponTwoHandedSolverResult<RE::NiTransform> solveVirtualAim(
        const WeaponTwoHandedSolverInput<RE::NiTransform, RE::NiPoint3>& input,
        const RE::NiTransform& primaryController, const RE::NiTransform& supportController,
        const RE::NiPoint3& primaryRecoilDisplacement, float acquisitionAlpha, const Centering centering,
        const bool firingLeft, bool* outBaselineConfigured = nullptr)
    {
        if (outBaselineConfigured) {
            *outBaselineConfigured = false;
        }
        // Solve around a zero pivot so large world coordinates do not lose small recoil offsets.
        auto local = input;
        local.primaryTargetWorld = {};
        auto primaryLocalController = primaryController;
        auto supportLocalController = supportController;
        primaryLocalController.translate = weaponSolverSub(primaryController.translate, input.primaryTargetWorld);
        supportLocalController.translate = weaponSolverSub(supportController.translate, input.primaryTargetWorld);
        if (!configureVirtualAim(local, primaryLocalController, supportLocalController, primaryRecoilDisplacement,
                acquisitionAlpha, centering, firingLeft))
            return {};
        if (outBaselineConfigured) {
            *outBaselineConfigured = true;
        }
        local.weaponWorldTransform.translate = {};
        auto result = solveTwoHandedWeaponTransformFrikPivot(local);
        if (result.solved)
            result.weaponWorldTransform.translate =
                weaponSolverAdd(result.weaponWorldTransform.translate, input.primaryTargetWorld);
        return result;
    }
}
