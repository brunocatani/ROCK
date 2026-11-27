// Keeps the player's body under the headset without teleporting it.
//
// The game leaves the player actor where it is while the headset walks away
// from it in the room, and once the headset is further than
// fVrHMDMovementThreshold it teleports the actor to the headset. Nothing checks
// the destination: a headset past a wall or over a table puts the actor inside
// it, the character controller throws the actor back out, and the view goes
// with it in one frame.
//
// Here the body walks instead. Each physics step, after the game has moved the
// player's character controller for locomotion, the same native move runs once
// more with the velocity that carries the controller to the headset, so walls,
// slopes and steps answer exactly as they do to the thumbstick. The tracking
// origin then moves by the distance the controller really went
// (native/player/VrRoomOrigin.h), which leaves the headset where it is in the
// world.
//
// Where the body cannot follow, the head leads it: over a table, or up to a
// wall. The lead ends at a wall the head itself meets and at kMaxHeadLead; past
// either the origin moves instead of the actor, which holds the view back by
// just the excess, continuously.
//
// Threads. The game's main thread runs the two main-loop patches: the offset
// update, which applies the distance the controller went, and the player's VR
// update, which limits the lead and publishes the distance still to go. The
// controller move runs on the physics job thread that steps the player's
// controller. The two sides share only the atomics in the implementation file;
// the request is single-use, so a frame that publishes nothing moves nothing.
//
// With bEnableSnapWalking the game takes another path and this stays idle.
#pragma once

namespace rock::roomscale_body_follow
{
    // Plugin load. False, with a logged reason and the game's code untouched,
    // when any site is not the code these patches were written for.
    [[nodiscard]] bool install() noexcept;
}
