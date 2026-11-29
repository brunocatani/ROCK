#pragma once

#include <cstdint>

namespace RE
{
    class hknpWorld;
}

namespace rock::native_impact_audio
{
    // Process-lifetime hooks installed during Load, before physics callbacks.
    [[nodiscard]] bool install() noexcept;

    // Game thread, once the game's forms are loaded: reads the flesh materials
    // so a weapon collider's touch on flesh sounds as the flesh alone (see the
    // source). Until it has run, and when the game's material data is not
    // what it expects, every impact keeps its native sound.
    void resolveMaterials() noexcept;

    // Physics-callback-only profiler observation of generated-collider
    // manifolds. No engine pointers escape the call.
    void observeManifold(RE::hknpWorld* world, std::uint32_t bodyA, std::uint32_t bodyB, std::uint32_t shapeKeyA,
        std::uint32_t shapeKeyB) noexcept;
}
