#include <iostream>
#include <limits>
#include <source_location>
#include "GunstockCapturedFrames.h"
#include "physics-interaction/grab/GrabCore.h"
#include "physics-interaction/weapon/equip/EquipVisualBridgePolicy.h"
#include "physics-interaction/weapon/handling/GunstockMode.h"

using namespace rock;

namespace
{
    bool fail(std::source_location location = std::source_location::current())
    {
        std::cerr << "Geometry failure at line " << location.line() << "\n";
        return false;
    }

    bool nearPoint(const RE::NiPoint3& a, const RE::NiPoint3& b, float tolerance = 0.002f)
    {
        return weaponSolverLength(weaponSolverSub(a, b)) < tolerance;
    }

    bool sameRotation(const RE::NiTransform& a, const RE::NiTransform& b)
    {
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                if (std::abs(a.rotate.entry[r][c] - b.rotate.entry[r][c]) > 0.00002f)
                    return fail();
        return true;
    }

    bool check(const RE::NiTransform& rear, const RE::NiTransform& front, const RE::NiTransform& weapon,
        const RE::NiTransform& primary, const RE::NiTransform& support, const bool firingLeft)
    {
        WeaponTwoHandedSolverInput<RE::NiTransform, RE::NiPoint3> input{};
        input.weaponWorldTransform = weapon;
        input.primaryGripLocal = transform_math::worldPointToLocal(weapon, primary.translate);
        input.supportGripLocal = transform_math::worldPointToLocal(weapon, support.translate);
        input.primaryTargetWorld = primary.translate;
        input.useSupportNormalTwist = true;
        const auto authoredSeat = input.primaryGripLocal;
        if (!gunstock_mode::configureVirtualAim(input, rear, front, {}, 1, gunstock_mode::Centering::Controllers, firingLeft))
            return fail();
        // Only the lateral seat coordinate changes: authored height and depth stay.
        if (std::abs(input.primaryGripLocal.y - authoredSeat.y) > 0.00001f ||
            std::abs(input.primaryGripLocal.z - authoredSeat.z) > 0.00001f)
            return fail();
        const auto solved = gunstock_mode::solveVirtualAim(input, rear, front, {}, 1, gunstock_mode::Centering::Controllers, firingLeft);
        if (!solved.solved ||
            !nearPoint(transform_math::localPointToWorld(solved.weaponWorldTransform, input.primaryGripLocal),
                primary.translate))
            return fail();
        const auto forward =
            transform_math::rotateLocalVectorToWorld(solved.weaponWorldTransform.rotate, RE::NiPoint3{ 0, 1, 0 });
        const auto baseline = weaponSolverNormalize(weaponSolverSub(front.translate, rear.translate));
        if (!nearPoint(forward, baseline, 0.00002f))
            return fail();
        // Both controller origins lie on the model's centerline (weapon X = 0),
        // whatever lateral offset the authored firing seat had. The tolerance
        // covers float spacing at the captured world positions (~73,000).
        for (const auto* controller : { &rear, &front }) {
            if (std::abs(transform_math::worldPointToLocal(solved.weaponWorldTransform, controller->translate).x) >
                0.02f)
                return fail();
        }
        // Centering off: same aim, and the authored firing seat lands on the
        // palm unchanged.
        auto authored = input;
        authored.primaryGripLocal = authoredSeat;
        if (!gunstock_mode::configureVirtualAim(authored, rear, front, {}, 1, gunstock_mode::Centering::Off, firingLeft) ||
            !nearPoint(authored.primaryGripLocal, authoredSeat, 0.00001f))
            return fail();
        const auto uncentered = gunstock_mode::solveVirtualAim(authored, rear, front, {}, 1, gunstock_mode::Centering::Off, firingLeft);
        if (!uncentered.solved || !sameRotation(uncentered.weaponWorldTransform, solved.weaponWorldTransform) ||
            !nearPoint(transform_math::localPointToWorld(uncentered.weaponWorldTransform, authoredSeat),
                primary.translate))
            return fail();
        // Hand centering: the centerline sits the same side distance from the
        // palm on every seat and for every support position, with the aim and
        // the palm seat of the other modes.
        const float handSeatX = gunstock_mode::handCenteredSeatSideGameUnits(firingLeft) / weapon.scale;
        for (const auto& supportController : { front, transform_math::composeTransforms(front, [] {
                 auto moved = RE::NiTransform{};
                 moved.translate = { 6.0f, -3.0f, 4.0f };
                 return moved;
             }()) }) {
            for (const float authoredX : { -0.6f, 0.1f, 0.8f }) {
                auto hand = input;
                hand.primaryGripLocal = authoredSeat;
                hand.primaryGripLocal.x = authoredX;
                const auto handSeat = hand.primaryGripLocal;
                if (!gunstock_mode::configureVirtualAim(hand, rear, supportController, {}, 1,
                        gunstock_mode::Centering::Hand, firingLeft) ||
                    std::abs(hand.primaryGripLocal.x - handSeatX) > 0.00001f ||
                    std::abs(hand.primaryGripLocal.y - authoredSeat.y) > 0.00001f ||
                    std::abs(hand.primaryGripLocal.z - authoredSeat.z) > 0.00001f)
                    return fail();
                auto unconfigured = input;
                unconfigured.primaryGripLocal = handSeat;
                const auto handSolved = gunstock_mode::solveVirtualAim(unconfigured, rear, supportController, {}, 1,
                    gunstock_mode::Centering::Hand, firingLeft);
                if (!handSolved.solved ||
                    !nearPoint(transform_math::localPointToWorld(handSolved.weaponWorldTransform, hand.primaryGripLocal),
                        primary.translate))
                    return fail();
            }
        }
        const auto bridge =equip_visual_bridge_policy::solvePairedGunstockBridge(solved.weaponWorldTransform,
            input.primaryGripLocal, rear, front, gunstock_mode::Centering::Controllers, firingLeft);
        if (!bridge.solved || !sameRotation(bridge.weaponWorldTransform, solved.weaponWorldTransform) ||
            !nearPoint(transform_math::localPointToWorld(bridge.weaponWorldTransform, input.primaryGripLocal),
                primary.translate))
            return fail();
        // The controller baseline changes while inventory/scene replacement is
        // in flight. The visual bridge must follow the same stock solve rather
        // than steer toward a captured, non-collinear authored support seat.
        auto movedFront = front;
        movedFront.translate = weaponSolverAdd(front.translate, RE::NiPoint3{ 2.0f, -1.0f, 3.0f });
        const auto movingBridge = equip_visual_bridge_policy::solvePairedGunstockBridge(solved.weaponWorldTransform,
            input.primaryGripLocal, rear, movedFront, gunstock_mode::Centering::Controllers, firingLeft);
        const auto movingEquipped = gunstock_mode::solveVirtualAim(input, rear, movedFront, {}, 1.0f, gunstock_mode::Centering::Controllers, firingLeft);
        if (!movingBridge.solved || !movingEquipped.solved ||
            !sameRotation(movingBridge.weaponWorldTransform, movingEquipped.weaponWorldTransform) ||
            !nearPoint(movingBridge.weaponWorldTransform.translate, movingEquipped.weaponWorldTransform.translate))
            return fail();

        // Loose grabs drive collision bodies in proxy space. Neither a rotated
        // body frame nor a different body's offset may change weapon +Y or
        // move the captured firing seat when the same item becomes equipped.
        for (float offset : { -9.0f, 14.0f }) {
            auto bodyInWeapon = weapon_aim_basis::weaponInController();
            bodyInWeapon.translate = { offset, 7.0f, -3.0f };
            bodyInWeapon.scale = 0.85f;
            const auto gripInBody = transform_math::worldPointToLocal(bodyInWeapon, input.primaryGripLocal);
            auto loose = input;
            loose.primaryGripLocal = transform_math::localPointToWorld(bodyInWeapon, gripInBody);
            const auto looseSolved = gunstock_mode::solveVirtualAim(loose, rear, front, {}, 1, gunstock_mode::Centering::Controllers, firingLeft);
            if (!looseSolved.solved)
                return fail();
            const auto bodyWorld = transform_math::composeTransforms(looseSolved.weaponWorldTransform, bodyInWeapon);
            auto bodyInProxy = weapon_aim_basis::weaponInController();
            bodyInProxy.translate = { 3.0f, -4.0f, 6.0f };
            const auto proxy = grab_frame_math::generatedProxyFromObjectWorld(bodyWorld, bodyInProxy);
            const auto presentedBody = grab_frame_math::objectFromGeneratedProxyLocalSpace(proxy, bodyInProxy);
            const auto presentedRoot =
                transform_math::composeTransforms(presentedBody, transform_math::invertTransform(bodyInWeapon));
            if (!sameRotation(presentedRoot, solved.weaponWorldTransform) ||
                !nearPoint(transform_math::localPointToWorld(presentedRoot, input.primaryGripLocal), primary.translate,
                    0.025f))
                return fail();
        }

        // Different authored support seats and support-controller wrist roll
        // must not alter the stock orientation at identical controller positions.
        for (const auto seat : { RE::NiPoint3{ -12, 21, 17 }, RE::NiPoint3{ 9, 14, -15 } }) {
            auto other = input;
            other.supportGripLocal = seat;
            auto turnedFront = front;
            turnedFront.rotate = weapon_aim_basis::weaponInController().rotate;
            if (!gunstock_mode::configureVirtualAim(other, rear, turnedFront, {}, 1, gunstock_mode::Centering::Controllers, firingLeft))
                return fail();
            const auto result = gunstock_mode::solveVirtualAim(other, rear, turnedFront, {}, 1, gunstock_mode::Centering::Controllers, firingLeft);
            if (!result.solved || !sameRotation(solved.weaponWorldTransform, result.weaponWorldTransform))
                return fail();
        }
        // Recoil remains a displacement of the rear endpoint against the
        // fixed front, rather than being erased by the collinear aiming rule.
        auto kicked = input;
        const RE::NiPoint3 kick{ 0.4f, -0.2f, 0.8f };
        kicked.primaryTargetWorld = weaponSolverAdd(primary.translate, kick);
        if (!gunstock_mode::configureVirtualAim(kicked, rear, front, kick, 1, gunstock_mode::Centering::Controllers, firingLeft))
            return fail();
        const auto kickResult = gunstock_mode::solveVirtualAim(kicked, rear, front, kick, 1, gunstock_mode::Centering::Controllers, firingLeft);
        const auto kickDirection =
            weaponSolverNormalize(weaponSolverSub(weaponSolverSub(front.translate, rear.translate), kick));
        if (!kickResult.solved ||
            !nearPoint(transform_math::rotateLocalVectorToWorld(kickResult.weaponWorldTransform.rotate,
                           RE::NiPoint3{ 0, 1, 0 }),
                kickDirection, 0.00002f))
            return fail();
        if (!nearPoint(transform_math::localPointToWorld(kickResult.weaponWorldTransform, kicked.primaryGripLocal),
                kicked.primaryTargetWorld))
            return fail();

        auto initial = input;
        RE::NiTransform seed{};
        if (!weapon_aim_basis::tryResolveWorld(rear, weapon.scale, seed) ||
            !gunstock_mode::configureVirtualAim(initial, rear, front, {}, 0, gunstock_mode::Centering::Controllers, firingLeft))
            return fail();
        const auto start = gunstock_mode::solveVirtualAim(initial, rear, front, {}, 0, gunstock_mode::Centering::Controllers, firingLeft);
        if (!start.solved || !sameRotation(start.weaponWorldTransform, seed))
            return fail();

        const auto unchanged = input;
        if (gunstock_mode::configureVirtualAim(input, rear, rear, {}, 1, gunstock_mode::Centering::Controllers, firingLeft))
            return fail();
        if (!sameRotation(input.weaponWorldTransform, unchanged.weaponWorldTransform))
            return fail();
        auto invalid = front;
        invalid.translate.x = (std::numeric_limits<float>::quiet_NaN)();
        if (gunstock_mode::configureVirtualAim(input, rear, invalid, {}, 1, gunstock_mode::Centering::Controllers, firingLeft))
            return fail();
        return true;
    }
}

int main()
{
    using namespace gunstock_fixture;
    bool ok = check(NoHeroics_right_controller, NoHeroics_left_controller, NoHeroics_weapon_after,
        NoHeroics_primary_seat_world, NoHeroics_support_seat_world, false);
    ok &= check(Mk17_right_controller, Mk17_left_controller, Mk17_weapon_after, Mk17_primary_seat_world,
        Mk17_support_seat_world, false);
    // Reverse physical firing roles; geometry and pose preservation must obey
    // the selected hand, not hardcoded left/right controller slots.
    ok &= check(Mk17_left_controller, Mk17_right_controller, Mk17_weapon_after, Mk17_support_seat_world,
        Mk17_primary_seat_world, true);
    auto world = weapon_aim_basis::weaponInController();
    world.translate = { 1100, -850, 92 };
    world.scale = 0.865347f;
    ok &= check(transform_math::composeTransforms(world, NoHeroics_right_controller),
        transform_math::composeTransforms(world, NoHeroics_left_controller),
        transform_math::composeTransforms(world, NoHeroics_weapon_after),
        transform_math::composeTransforms(world, NoHeroics_primary_seat_world),
        transform_math::composeTransforms(world, NoHeroics_support_seat_world), false);
    std::cout << (ok
            ? "Gunstock captured-pose geometry, pivot, role reversal, recoil and invalid-input checks passed.\n"
            : "Gunstock geometry check failed.\n");
    return ok ? 0 : 1;
}
