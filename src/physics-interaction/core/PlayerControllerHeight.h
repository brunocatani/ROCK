#pragma once

#include "physics-interaction/native/player/CharacterControllerShape.h"

namespace rock::player_controller_height
{
    void update(const character_controller_shape::PlayerPencil* hull, RE::hknpWorld* world, float headWorldZGame,
        float deltaSeconds) noexcept;

    void restore() noexcept;
}
