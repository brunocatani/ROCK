#pragma once

#include "physics-interaction/native/player/CharacterControllerShape.h"

namespace rock::player_bumper_suppression
{
    void update(const character_controller_shape::PlayerPencil* hull) noexcept;

    void restore() noexcept;
}
