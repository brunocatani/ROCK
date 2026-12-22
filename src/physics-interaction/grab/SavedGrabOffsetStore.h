#pragma once

#include <ROCK/Grab.h>
#include <cstdint>
#include <string>

#include "physics-interaction/grab/SavedGrabCaptureFormat.h"
#include "physics-interaction/grab/SavedGrabOffsetFormat.h"

// Frame thread only; save() updates in-memory cache immediately and writes atomically via background thread.
namespace rock::saved_grab_offset
{
    [[nodiscard]] constexpr bool participatesInSavedGrabOffsets(bool isWeaponForm, bool isThrowableWeapon)
    {
        return !isWeaponForm || isThrowableWeapon;
    }

    [[nodiscard]] FormRef formRefFromRuntimeId(std::uint32_t runtimeFormId);

    void preload();

    api::Status setDefaultGrabPoses(api::OwnerToken owner, const api::grab::DefaultGrabPoses& request);
    api::Status clearDefaultGrabPoses(api::OwnerToken owner, std::uint32_t baseFormId);
    void clearDefaultGrabPosesForOwner(api::OwnerToken owner);
    bool loadDefaultGrabPose(std::uint32_t baseFormId, bool left, HandOffset& out);

    bool load(const FormRef& object, SavedGrabOffsetFile& out, std::string* outError);

    void save(const SavedGrabOffsetFile& file);

    void saveCapture(const saved_grab_capture::SavedGrabCaptureFile& capture);
}
