#pragma once

#include "physics-interaction/weapon/handling/FrikWeaponOffsetPolicy.h"

#include "RE/NetImmerse/NiTransform.h"

#include <optional>

namespace RE
{
    class NiAVObject;
    class TESObjectWEAP;
}

namespace rock::frik_weapon_offsets
{
    using frik_weapon_offset_policy::Override;

    [[nodiscard]] std::optional<Override> find(const RE::TESObjectWEAP* weapon, const RE::NiAVObject* weaponRoot,
        bool inPowerArmor);

    [[nodiscard]] RE::NiTransform seat(const Override& override, const RE::NiTransform& nativeHandInWeapon);

    [[nodiscard]] RE::NiTransform frikSeat(const Override& override);

    [[nodiscard]] RE::NiTransform anchoredAtPalm(const RE::NiTransform& rockSeat, const RE::NiTransform& holdSeat,
        bool isLeft);
}
