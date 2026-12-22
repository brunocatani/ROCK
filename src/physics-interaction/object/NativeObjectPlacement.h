#pragma once
#include <cstdint>
#include <span>
#include "RE/NetImmerse/NiTransform.h"

namespace RE
{
    class TESObjectREFR;
    class hknpWorld;
}

namespace rock::native_object_placement
{
    bool available();
    enum class ScriptPreparation
    {
        Ready,
        Pending,
        Rejected
    };
    ScriptPreparation prepareLoadScript(RE::TESObjectREFR* ref, bool start);
    bool anchor(RE::TESObjectREFR* ref, RE::hknpWorld* world, const RE::NiTransform& pose,
        std::span<const std::uint32_t> bodyIds);
    bool anchorRetiredWeapon(RE::TESObjectREFR* ref, RE::hknpWorld* world, const RE::NiTransform& pose,
        std::span<const std::uint32_t> bodyIds);
}
