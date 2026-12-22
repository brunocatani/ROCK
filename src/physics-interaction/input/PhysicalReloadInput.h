#pragma once
#include <ROCK/Input.h>
#include "physics-interaction/input/InputRemapRuntime.h"

namespace rock::physical_reload_input
{
    api::Status set(api::OwnerToken, const api::input::ReloadGestureRequest&);
    api::Status clear(api::OwnerToken);
    api::Status read(api::input::ReloadGestureState&);
    bool gestureActive(bool left);
    bool nativeActivationPriority(bool left);
    bool takeGestureChange();
    bool routeGesture(bool left, bool tap, bool scopeHeld);
    bool fireBlocked(bool left) noexcept;
    void clearOwner(api::OwnerToken);
    void reset();
    void beginFrame(std::uint64_t frame);
    void adoptWeaponKey(std::uint64_t from, std::uint64_t to);
    bool observe(bool left, const input_remap_runtime::RawButtonState&);
    std::uint64_t gameMask(bool left, std::uint64_t rawPressed) noexcept;
}
