// Draws each physical controller's SteamVR render model, as a wireframe, at
// its wand node, for the gunstock and controller-aim debug views: the player
// sees exactly where the tracked controller is against the hands and weapon.
//
// Threads: update() runs on the frame thread and owns loading (OpenVR's
// non-blocking render model load, polled once per frame) and placement. It
// publishes an immutable snapshot; appendInstances() runs on RPS UI's frame
// callback, registers each loaded mesh once and draws the snapshot. Nothing
// is shipped: the model is the one SteamVR has for the connected controller.
#pragma once

#include <vector>

#include <RPS_UI_Framework/WorldDraw.h>

namespace rock::debug::controller_model
{
    // Frame thread. Off clears the drawing; loaded models stay cached.
    void update(bool enabled) noexcept;

    // RPS UI frame-callback thread. Appends one instance per placed controller
    // while out stays within RPS UI's instance capacity.
    void appendInstances(std::vector<rpsui::api::world_draw::MeshInstance>& out) noexcept;
}
