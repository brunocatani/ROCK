#pragma once

#include <cstdint>
#include <span>

namespace RE
{
    class hknpWorld;
}

namespace rock::native_player_collision
{
    struct BodyPair;
}

namespace rock::havok_physics_timing
{
    struct PhysicsTimingSample;
}

namespace rock::shell_casing_grace
{
    bool install() noexcept;

    void publishWeapon(std::uint32_t formId, std::uint64_t generation, std::span<const std::uint32_t> bodyIds) noexcept;
    void prepareFrame(RE::hknpWorld* world, float milliseconds, double simulatedSeconds,
        std::uint64_t completedSolve) noexcept;
    void abandon() noexcept;

    void beforeCollide(RE::hknpWorld* world, const havok_physics_timing::PhysicsTimingSample& timing) noexcept;
    void afterSolve(RE::hknpWorld* world, const havok_physics_timing::PhysicsTimingSample& timing) noexcept;
    bool filtersPairsIn(RE::hknpWorld* world) noexcept;
    bool suppressesPair(RE::hknpWorld* world, std::uint32_t bodyA, std::uint32_t bodyB) noexcept;
}
