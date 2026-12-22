#pragma once

#include "physics-interaction/hand/HandFrame.h"

namespace rock::weapon_grip_calibration
{
    inline RE::NiPoint3 offsetInWeapon(const RE::NiTransform& handWeaponLocal, const RE::NiPoint3& handOffset,
        bool isLeft)
    {
        return transformHandspaceLocalToWorld(handWeaponLocal,
            authoredHandspaceToRawHandspaceForHand(handOffset, isLeft) * handWeaponLocal.scale);
    }

    inline RE::NiTransform shiftedHand(const RE::NiTransform& handWeaponLocal, const RE::NiPoint3& handOffset,
        bool isLeft)
    {
        auto result = handWeaponLocal;
        result.translate += offsetInWeapon(handWeaponLocal, handOffset, isLeft);
        return result;
    }
}
