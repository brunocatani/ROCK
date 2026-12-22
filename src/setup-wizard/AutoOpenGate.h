#pragma once

#include <string>

namespace rock::setup_wizard::auto_open_gate
{
    struct Reading
    {
        bool inWorld{ false };
        bool menuOpen{ false };
        bool fading{ false };
        bool mirrorOpen{ false };
        bool controlsKnown{ false };
        bool movement{ false };
        bool looking{ false };

        [[nodiscard]] bool ready() const noexcept
        {
            return inWorld && !menuOpen && !fading && !mirrorOpen && controlsKnown && movement && looking;
        }

        bool operator==(const Reading&) const = default;
    };

    [[nodiscard]] Reading read() noexcept;

    [[nodiscard]] std::string describe(const Reading& reading);
}
