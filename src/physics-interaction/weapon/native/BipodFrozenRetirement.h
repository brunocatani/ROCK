#pragma once

#include <cstdint>
#include "RE/NetImmerse/NiTransform.h"

namespace RE
{
    class bhkWorld;
    class hknpWorld;
    class TESObjectREFR;
}

namespace rock::bipod_frozen_retirement
{
    bool install();
    bool available();
    bool arm(std::uint32_t weaponForm, RE::bhkWorld* world, const RE::NiTransform& pose);
    void finishRemoval(bool committed);
    void service();
    bool pending();
    bool frozen(std::uint32_t reference);
    bool completed();
    void cancelForWorldLoss();
}
