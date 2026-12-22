#pragma once

namespace RE
{
    class ButtonEvent;
}

namespace rock::native_grenade_throw_runtime
{
    [[nodiscard]] float holdSeconds();
    [[nodiscard]] bool active();
    bool begin(RE::ButtonEvent& source);
    void release(RE::ButtonEvent& source);
    void cancel();
}
