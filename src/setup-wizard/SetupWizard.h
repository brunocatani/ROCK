#pragma once

namespace rock::setup_wizard
{
    bool requestOpen() noexcept;

    [[nodiscard]] bool isActive() noexcept;

    void update() noexcept;

    void noteSessionStart(bool newGame) noexcept;

    void onSessionLoaded() noexcept;
}
