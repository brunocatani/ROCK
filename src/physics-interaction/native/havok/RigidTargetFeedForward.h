#pragma once

#include "RE/Havok/hknpBodyId.h"
#include "RE/NetImmerse/NiPoint.h"
#include "RE/NetImmerse/NiTransform.h"

#include <cstdint>

namespace RE
{
    class hknpWorld;
}

namespace rock::rigid_target_feed_forward
{
    struct State
    {
        RE::NiTransform previousTarget{};
        RE::NiPoint3 previousLinearHavok{};
        RE::NiPoint3 previousAngular{};
        bool hasPreviousTarget = false;
    };

    inline void reset(State& state) { state = {}; }

    void reseed(State& state, const RE::NiTransform& authorityTarget);

    enum class Outcome : std::uint8_t
    {
        Seeded,
        Fed,
        Withheld,
        Failed,
    };

    Outcome advance(RE::hknpWorld* world, RE::hknpBodyId bodyId, State& state, const RE::NiTransform& authorityTarget,
        float driveDeltaSeconds, bool feedAllowed, float maxLinearVelocityHavok, float maxAngularVelocityRadians);
}
