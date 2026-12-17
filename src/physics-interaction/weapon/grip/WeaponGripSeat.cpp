// Resolves the firing seat for an equipped weapon: the harvested native seat,
// a holding-grip override or the compiled minigun seat, mirrored for the left
// hand.
#include "physics-interaction/weapon/grip/WeaponGripSeat.h"

#include "RockConfig.h"
#include "physics-interaction/TransformMath.h"
#include "physics-interaction/hand/HandFingerMirrorMath.h"
#include "physics-interaction/weapon/authored/HoldingGripAdapter.h"
#include "physics-interaction/weapon/authored/VanillaWeaponGripFrame.h"
#include "physics-interaction/weapon/classification/WeaponTypes.h"
#include "physics-interaction/weapon/grip/WeaponGripCalibration.h"

#include <array>
#include <cmath>
#include <span>

namespace rock::weapon_grip_seat
{
    namespace
    {
        // User-approved Avenger Minigun hFRIK Weapon-in-primary-hand offset
        // (power armor uses the same calibration); inverted below to Hand-in-Weapon.
        constexpr std::array<float, 9> kMinigunWeaponInFiringHandRotation{
            -0.12200000137090683f,
            0.9900000095367432f,
            0.0689999982714653f,
            0.9869999885559082f,
            0.11400000005960464f,
            0.10899999737739563f,
            0.10000000149011612f,
            0.08100000023841858f,
            -0.9919999837875366f,
        };
        constexpr std::array<float, 3> kMinigunWeaponInFiringHandTranslation{
            6.887054443359375f,
            5.837783336639404f,
            8.01791000366211f,
        };
        constexpr float kMinigunWeaponInFiringHandScale = 0.9999999403953552f;

        [[nodiscard]] bool compiledMinigunSeat(RE::NiTransform& outHandInWeapon)
        {
            RE::NiTransform weaponInHand{};
            for (int row = 0; row < 3; ++row) {
                for (int column = 0; column < 3; ++column) {
                    weaponInHand.rotate.entry[row][column] =
                        kMinigunWeaponInFiringHandRotation[static_cast<std::size_t>(row * 3 + column)];
                }
            }
            weaponInHand.translate = { kMinigunWeaponInFiringHandTranslation[0],
                kMinigunWeaponInFiringHandTranslation[1], kMinigunWeaponInFiringHandTranslation[2] };
            weaponInHand.scale = kMinigunWeaponInFiringHandScale;
            if (!transform_math::isNonCollapsedTransform(weaponInHand)) {
                outHandInWeapon = {};
                return false;
            }
            outHandInWeapon = transform_math::invertTransform(weaponInHand);
            return transform_math::isNonCollapsedTransform(outHandInWeapon);
        }
    }

    NativeSeat resolveNative(const Request& request)
    {
        NativeSeat seat{};
        if (!request.weapon ||
            !vanilla_weapon_grip_frame::resolveModelTranslation(request.weapon->formID, request.weaponRoot,
                seat.modelDisplacement)) {
            return seat;
        }
        const RE::NiPoint3& displacement = seat.modelDisplacement;
        seat.modelRegistered = true;
        seat.lookup =
            authored_weapon_grip_library::findResolvedVariant(request.weapon, request.variant, request.inPowerArmor);
        authored_weapon_grip_library::applyPipeDefaultOffset(seat.lookup);
        if (seat.lookup.found) {
            seat.lookup.rightHandWeaponLocal =
                vanilla_weapon_grip_frame::translateGrip(seat.lookup.rightHandWeaponLocal, displacement);
            if (seat.lookup.hasSupportRelation) {
                seat.lookup.supportHandWeaponLocal =
                    vanilla_weapon_grip_frame::translateGrip(seat.lookup.supportHandWeaponLocal, displacement);
            }
        }
        RE::NiTransform minigun{};
        seat.compiledMinigun = hasWeaponKeywordFlag(request.keywordFlags, WeaponKeywordFlag::Minigun) &&
            compiledMinigunSeat(minigun);
        seat.rightHandWeaponLocal = seat.compiledMinigun ? minigun : seat.lookup.rightHandWeaponLocal;
        // FRIK's Weapon offset is in the live Weapon node frame, like the
        // compiled minigun seat, so it takes no model registration shift.
        seat.userOffset = frik_weapon_offsets::find(request.weapon, request.weaponRoot, request.inPowerArmor);
        if (seat.userOffset && (seat.userOffset->replacesSeat() || seat.compiledMinigun || seat.harvested())) {
            seat.rightHandWeaponLocal = frik_weapon_offsets::seat(*seat.userOffset, seat.rightHandWeaponLocal);
            seat.userSeat = true;
        }
        return seat;
    }

    bool leftFiringSeat(const RE::NiTransform& nativeRight, const holding_grip_math::MirrorPlane mirrorPlane,
        RE::NiTransform& outLeft)
    {
        const auto source = holding_grip_math::fromNative(nativeRight);
        if (!holding_grip_math::valid(source)) {
            return false;
        }
        outLeft = weapon_grip_calibration::shiftedHand(
            holding_grip_math::toNative(holding_grip_math::mirroredHandSeat(source, mirrorPlane)),
            g_rockConfig.rockLeftFiringGripOffsetGameUnits, true);
        return true;
    }

    bool mirrorFingerPose(const authored_weapon_grip_library::FiringFingerPose& right,
        authored_weapon_grip_library::FiringFingerPose& outLeft)
    {
        outLeft = {};
        if (!right.complete() ||
            !hand_finger_mirror_math::mirrorFingerLocalsAcrossHands<RE::NiTransform>(
                std::span<const RE::NiTransform>(right.localTransforms),
                std::span<RE::NiTransform>(outLeft.localTransforms))) {
            outLeft = {};
            return false;
        }
        outLeft.enabledMask = right.enabledMask;
        return true;
    }

    bool customWrist(const NativeSeat& native, const holding_grips::Record& custom, const bool isLeft,
        const holding_grip_math::MirrorPlane mirrorPlane, RE::NiTransform& outWrist)
    {
        outWrist = custom.wrist;
        if (!native.userOffset || !native.userOffset->keepsHandPose) {
            return true;
        }
        if (!isLeft) {
            outWrist = frik_weapon_offsets::seat(*native.userOffset, custom.wrist);
            return true;
        }
        RE::NiTransform frikLeft{};
        if (!leftFiringSeat(frik_weapon_offsets::frikSeat(*native.userOffset), mirrorPlane, frikLeft)) {
            return false;
        }
        outWrist = frik_weapon_offsets::anchoredAtPalm(custom.wrist, frikLeft, true);
        return true;
    }

    bool firingSeat(const NativeSeat& native, const holding_grips::Record* custom, const bool isLeft,
        const holding_grip_math::MirrorPlane mirrorPlane, FiringSeat& out)
    {
        out = {};
        const bool keepsHandPose = native.userOffset && native.userOffset->keepsHandPose;
        if (custom && (keepsHandPose || !native.userSeat)) {
            RE::NiTransform wrist{};
            if (!customWrist(native, *custom, isLeft, mirrorPlane, wrist)) {
                return false;
            }
            out = { .handWeaponLocal = wrist, .fingers = custom->fingers, .custom = true };
            return true;
        }
        if (!native.modelRegistered || !native.harvested() || !native.lookup.rightFiringFingerPose.complete()) {
            return false;
        }
        if (!isLeft) {
            out.handWeaponLocal = native.rightHandWeaponLocal;
            out.fingers = native.lookup.rightFiringFingerPose;
            return true;
        }
        return leftFiringSeat(native.rightHandWeaponLocal, mirrorPlane, out.handWeaponLocal) &&
            mirrorFingerPose(native.lookup.rightFiringFingerPose, out.fingers);
    }
}
