#pragma once

#include <cstdint>

namespace RE
{
    class hknpWorld;
}

namespace rock::native_impact_audio
{
    [[nodiscard]] bool install() noexcept;

    void resolveMaterials() noexcept;

    void observeManifold(RE::hknpWorld* world, std::uint32_t bodyA, std::uint32_t bodyB, std::uint32_t shapeKeyA,
        std::uint32_t shapeKeyB) noexcept;
}
