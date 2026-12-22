#pragma once

#include "RE/NetImmerse/NiNode.h"

#include <array>
#include <cstdint>
#include <optional>

namespace rock::native_world_ui_anchor
{
    struct FaceFrame
    {
        std::array<float, 3> right;
        std::array<float, 3> up;
        std::array<float, 3> toViewer;
    };

    [[nodiscard]] std::optional<RE::NiTransform> uprightPoseAt(std::uint32_t handleValue, const RE::NiPoint3& eye,
        const RE::NiPoint3& eyeRight, const FaceFrame& face, float handScale, const RE::NiPoint3& faceCenter);

    [[nodiscard]] RE::NiPoint3 boundCenterInRootSpace(const RE::NiAVObject& root);

    [[nodiscard]] std::optional<float> distanceToReference(std::uint32_t handleValue, const RE::NiNode* from);

    void moveTo(RE::NiAVObject* root, RE::NiNode* to);

    bool attachCarrier(RE::NiPointer<RE::NiNode>& carrier, bool& failed, RE::NiNode* parent, const char* name);

    [[nodiscard]] RE::NiTransform carrierLocalFor(const RE::NiTransform& rootWorld, const RE::NiTransform& rootLocal,
        const RE::NiTransform& parentWorld);
}
