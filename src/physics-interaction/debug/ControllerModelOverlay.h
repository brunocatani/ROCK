#pragma once

#include <vector>

#include <RPS_UI_Framework/WorldDraw.h>

namespace rock::debug::controller_model
{
    void update(bool enabled) noexcept;

    void appendInstances(std::vector<rpsui::api::world_draw::MeshInstance>& out) noexcept;
}
