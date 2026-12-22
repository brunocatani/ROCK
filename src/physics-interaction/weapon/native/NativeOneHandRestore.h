#pragma once

namespace rock::native_one_hand_restore
{
    // Disables native 140E714A0 re-equip of displaced one-hand items.
    [[nodiscard]] bool install() noexcept;

    [[nodiscard]] bool disabled() noexcept;
}
