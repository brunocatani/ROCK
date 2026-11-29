// Draws each physical controller's SteamVR render model, as a wireframe, at
// its wand node, for the gunstock and controller-aim debug views: the player
// sees exactly where the tracked controller is against the hands and weapon.
//
// The model is the file SteamVR loads for the connected controller's render
// model name, read from the registered OpenVR runtime folders. Nothing is
// shipped. The runtime's own render model is not used: OpenComposite answers
// with a hand.
//
// Threads: update() runs on the frame thread and owns placement and loading
// (a std::async read of the file, polled once per frame). It publishes an
// immutable snapshot; appendInstances() runs on RPS UI's frame callback,
// registers each loaded mesh once and draws the snapshot.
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
