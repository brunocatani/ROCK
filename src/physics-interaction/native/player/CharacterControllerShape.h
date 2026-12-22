#pragma once

#include <cstdint>

namespace RE
{
    class hknpShape;
    class hknpWorld;
}

namespace rock::character_controller_shape
{
    struct PencilGeometry
    {
        float bottomZ = 0.0f;
        float lowerRingZ = 0.0f;
        float upperRingZ = 0.0f;
        float topZ = 0.0f;
        float ringRadius = 0.0f;
        float radius = 0.0f;
        bool inset = false;

        [[nodiscard]] float height() const noexcept { return topZ - bottomZ; }
        [[nodiscard]] float taper() const noexcept { return lowerRingZ - bottomZ; }
        [[nodiscard]] float apex() const noexcept { return topZ - upperRingZ; }
    };

    struct PlayerPencil
    {
        std::uintptr_t controller = 0;
        void* proxy = nullptr;
        RE::hknpShape* compound = nullptr;
        std::int16_t instanceIndex = -1;
        RE::hknpShape* pencil = nullptr;
        float originX = 0.0f;
        float originY = 0.0f;
        float originZ = 0.0f;
        std::uint32_t bodyId = 0x7FFF'FFFFu;
        RE::hknpWorld* world = nullptr;
        std::int16_t bumperInstanceIndex = -1;
        bool bumperCollides = false;
        bool bumperWanted = false;
    };

    [[nodiscard]] bool nativeReady() noexcept;

    [[nodiscard]] bool resolvePlayerPencil(PlayerPencil& out) noexcept;

    [[nodiscard]] bool readPencilGeometry(const RE::hknpShape* shape, PencilGeometry& out) noexcept;

    [[nodiscard]] RE::hknpShape* createPencil(const PencilGeometry& geometry) noexcept;

    [[nodiscard]] bool applyPencil(const PlayerPencil& target, RE::hknpShape* pencil) noexcept;

    [[nodiscard]] bool setBumperCollides(const PlayerPencil& target, bool collides) noexcept;
}
