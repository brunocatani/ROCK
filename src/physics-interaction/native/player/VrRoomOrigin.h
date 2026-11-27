// The game's roomscale bookkeeping: how far the headset stands from the player
// actor, and the tracking origin that distance is measured from.
//
// The game keeps the player actor and the headset apart. Each frame it turns the
// headset's tracked position, less a tracking origin, by the room's rotation
// into an offset from the actor, and draws the headset at actor + offset. Moving
// the origin by a world distance therefore shortens the offset by exactly that
// distance: with the actor moved the same distance, the headset stays where it
// is in the world; with the actor left alone, the view is held back.
#pragma once

namespace rock::vr_room_origin
{
    // False, with one logged reason, when the game's code is not the build
    // this layout was read from.
    [[nodiscard]] bool nativeReady() noexcept;

    // The headset's horizontal offset from the player actor, game units, as
    // the game last computed it. Main thread.
    [[nodiscard]] bool tryReadHeadsetOffset(const void* roomTracking, float& outX, float& outY) noexcept;

    // Moves the tracking origin so the headset offset is shorter by (x, y)
    // game units from the game's next offset update. With `alsoComputedOffset`
    // the offset the game already computed this frame is shortened too, for a
    // caller that runs after that update. Main thread.
    [[nodiscard]] bool shortenHeadsetOffset(void* roomTracking, float x, float y, bool alsoComputedOffset) noexcept;
}
