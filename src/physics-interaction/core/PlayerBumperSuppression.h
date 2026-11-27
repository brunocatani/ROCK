// Keeps the player's character bumper from colliding.
//
// The bumper is a thin upright rod the engine holds a short way ahead of an
// actor's hull, on a layer that meets only other characters' hulls. On the
// player it reaches an NPC before the player's body does and shoves the NPC
// from a distance, in whatever direction the actor happens to face. The
// player's hull still stops at NPCs, and NPCs keep their own bumpers.
//
// The engine's own switch for the bumper is left alone: only the collision of
// the bumper's child shape is turned off, and restore() puts it back to what
// that switch says.
#pragma once

#include "physics-interaction/native/player/CharacterControllerShape.h"

namespace rock::player_bumper_suppression
{
    // Frame thread, once per interaction frame, outside the physics step.
    // hull is the player's hull as resolved this frame, null when it was not
    // recognised.
    void update(const character_controller_shape::PlayerPencil* hull) noexcept;

    // Frame thread.
    void restore() noexcept;
}
