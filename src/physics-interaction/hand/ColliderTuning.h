#pragma once

#include "RE/NetImmerse/NiPoint.h"
#include "physics-interaction/debug/SkeletonBoneDebugMath.h"
#include "physics-interaction/hand/HandColliderTypes.h"

#include <array>
#include <cstdint>

namespace rock
{
    struct RockConfigValues;
}

namespace rock::collider_tuning
{
    struct HandRole
    {
        float radiusScale = 1.0f;
        RE::NiPoint3 palmDimensionScale{ 1.0f, 1.0f, 1.0f };
    };

    struct HandProfile
    {
        std::uint64_t signature = 0;
        std::array<HandRole, hand_collider_semantics::kHandColliderBodyCountPerHand> roles{};
    };

    HandProfile prepareHand(const RockConfigValues& config, bool powerArmor);
}
