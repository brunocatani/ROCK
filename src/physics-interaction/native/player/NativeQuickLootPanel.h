#pragma once

#include <cstdint>
#include <optional>

namespace rock::native_quick_loot_panel
{
    enum class Placement : std::uint8_t
    {
        RightHand = 1,
        CloserHand = 2,
        AtContainer = 3,
    };

    bool install() noexcept;

    void update(Placement placement) noexcept;

    [[nodiscard]] std::optional<std::uint32_t> inputTarget() noexcept;
}
