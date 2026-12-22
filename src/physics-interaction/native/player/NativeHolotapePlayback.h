#pragma once

#include <cstdint>

namespace RE
{
    class TESBoundObject;
}

namespace rock::native_holotape_playback
{
    enum class PlayResult : std::uint8_t
    {
        Started = 0,
        Unavailable,
        NotHolotape,
        MissingPlayer,
        MissingPipboyManager,
    };

    [[nodiscard]] bool install() noexcept;

    [[nodiscard]] bool isHolotape(const RE::TESBoundObject* baseForm) noexcept;

    [[nodiscard]] PlayResult play(RE::TESBoundObject* baseForm) noexcept;

    [[nodiscard]] const char* playResultName(PlayResult result) noexcept;
}
