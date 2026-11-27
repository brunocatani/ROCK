// Keeps the player's native collision hull as tall as the player stands.
//
// The engine builds the hull once, from the skeleton's bounds, at standing
// height: a crouching, kneeling or lying player still collides as a standing
// one and cannot pass under anything lower. Here the top of the hull follows
// the headset. The feet stay where they are and the hull never rises above its
// native height, so standing behaves as the engine made it. It lowers at once
// and rises only as far as a sweep of its top finds room, so standing up under
// a ceiling never pushes the hull into it.
//
// The hull is the engine's own shape rebuilt at another height by the engine's
// own builder (native/player/CharacterControllerShape.h); the character bumper
// and every other controller field stay untouched. State is process-wide, as
// the controller is: it survives a PhysicsInteraction rebuild, so the native
// hull is never mistaken for a lowered one.
#pragma once

#include "physics-interaction/native/player/CharacterControllerShape.h"

namespace rock::player_controller_height
{
    // Frame thread, once per interaction frame, outside the physics step.
    // hull is the player's hull as resolved this frame, null when it was not
    // recognised; headWorldZGame is the headset's world height in game units.
    void update(const character_controller_shape::PlayerPencil* hull, RE::hknpWorld* world, float headWorldZGame,
        float deltaSeconds) noexcept;

    // Gives the controller its native hull back. Frame thread.
    void restore() noexcept;
}
