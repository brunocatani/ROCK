#pragma once

namespace rock::native_pipboy_hand_markers
{
    [[nodiscard]] bool install() noexcept;

    void onPipboyCodeCall(void* menu) noexcept;
}
