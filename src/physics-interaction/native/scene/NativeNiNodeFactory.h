#pragma once

#include "RE/NetImmerse/NiNode.h"

#include <cstdint>

namespace rock::native_scene
{
    [[nodiscard]] RE::NiPointer<RE::NiNode> createEngineNiNode(std::uint16_t childCapacity) noexcept;
}
