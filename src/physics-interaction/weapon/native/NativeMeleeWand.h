#pragma once

namespace rock::native_melee_wand
{
    [[nodiscard]] bool install() noexcept;

    struct Holders
    {
        bool indexZeroLeft = false;
        bool indexZeroHeld = false;
        bool indexOneHeld = false;
        bool indexOneLeft = false;
    };

    void update(const Holders& holders) noexcept;
}
