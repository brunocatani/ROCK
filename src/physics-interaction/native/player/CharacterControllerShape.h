// The collision hull of the player's native character controller: reading it,
// building one of another height through the engine's own builder, and putting
// it in the controller. PlayerControllerHeight decides the height.
#pragma once

#include <cstdint>

namespace RE
{
    class hknpShape;
    class hknpWorld;
}

namespace rock::character_controller_shape
{
    /*
     * An upright actor's controller hull is the engine's "pencil"
     * (bhkCharacterControllerShapeManager::CreatePencilShape): an eight-sided
     * prism between two rings, a tip below the lower ring that lets it ride up
     * steps, and a shallow apex above the upper ring. Values are Havok units in
     * the shape's own frame, whose z axis is up.
     */
    struct PencilGeometry
    {
        float bottomZ = 0.0f;
        float lowerRingZ = 0.0f;
        float upperRingZ = 0.0f;
        float topZ = 0.0f;
        float ringRadius = 0.0f;
        // The controller radius the hull was built from; the apex rises half of it.
        float radius = 0.0f;
        // The rings sit inside the radius by the engine's convex margin.
        bool inset = false;

        [[nodiscard]] float height() const noexcept { return topZ - bottomZ; }
        [[nodiscard]] float taper() const noexcept { return lowerRingZ - bottomZ; }
        [[nodiscard]] float apex() const noexcept { return topZ - upperRingZ; }
    };

    // The player's hull as the engine holds it this frame. Pointers are
    // transient: use them in the frame that resolved them, or hold a reference.
    struct PlayerPencil
    {
        std::uintptr_t controller = 0;
        void* proxy = nullptr;
        // The compound of hull and character bumper the controller collides with.
        RE::hknpShape* compound = nullptr;
        std::int16_t instanceIndex = -1;
        RE::hknpShape* pencil = nullptr;
        // World position of the hull frame's origin, Havok units.
        float originX = 0.0f;
        float originY = 0.0f;
        float originZ = 0.0f;
        std::uint32_t bodyId = 0x7FFF'FFFFu;
        RE::hknpWorld* world = nullptr;
        // The character bumper: a thin upright rod the engine keeps ahead of
        // the actor, which meets other characters before the hull does. -1
        // when the compound has none.
        std::int16_t bumperInstanceIndex = -1;
        bool bumperCollides = false;
        // The engine's own switch for it (bhkCharacterController::useBumper).
        bool bumperWanted = false;
    };

    // False, with one logged reason, when the game's code is not the build
    // these addresses and layouts were read from.
    [[nodiscard]] bool nativeReady() noexcept;

    // False unless the player has a proxy controller whose active shape is the
    // hull-and-bumper compound with exactly one pencil child at unit scale.
    [[nodiscard]] bool resolvePlayerPencil(PlayerPencil& out) noexcept;

    [[nodiscard]] bool readPencilGeometry(const RE::hknpShape* shape, PencilGeometry& out) noexcept;

    // A new hull; the caller owns the returned reference. Null on failure.
    [[nodiscard]] RE::hknpShape* createPencil(const PencilGeometry& geometry) noexcept;

    // Makes `pencil` the controller's hull and refreshes the proxy's body,
    // bounds and contacts. Frame thread, outside the physics step.
    [[nodiscard]] bool applyPencil(const PlayerPencil& target, RE::hknpShape* pencil) noexcept;

    // Switches the bumper's collision on or off the way the engine does,
    // leaving the engine's own switch as it is. Frame thread, outside the
    // physics step.
    [[nodiscard]] bool setBumperCollides(const PlayerPencil& target, bool collides) noexcept;
}
