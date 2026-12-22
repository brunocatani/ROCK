#pragma once

#include "RE/NetImmerse/NiPoint.h"
#include "physics-interaction/native/havok/HavokCompoundShapeBuilder.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace RE
{
    class NiAVObject;
}

namespace rock
{
    struct DroppedWeaponCollision
    {
        struct Step
        {
            std::string name;
            std::uint32_t ordinal{};
            bool node{};
        };

        struct Part
        {
            std::unique_ptr<RE::hknpShape, havok_compound_shape_builder::HavokShapeRelease> shape;
            std::vector<Step> path;
            RE::NiPoint3 sourceCenter{};
            float sourceWorldScale{ 1.0f };
        };

        std::vector<Part> parts;

        static bool capturePath(const RE::NiAVObject* root, const RE::NiAVObject* leaf, std::vector<Step>& out);
        static RE::NiAVObject* resolvePath(RE::NiAVObject* root, const std::vector<Step>& path);
        static std::string describeUnresolved(RE::NiAVObject* root, const std::vector<Step>& path);
    };
}
