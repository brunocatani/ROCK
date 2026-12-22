#pragma once

namespace RE
{
    class PlayerCharacter;
}

namespace rock::native_trigger_equip_graph
{
    enum class Result
    {
        Ready,
        Pending,
        Unavailable
    };
    void install() noexcept;
    [[nodiscard]] bool installed() noexcept;
    [[nodiscard]] Result prepare(RE::PlayerCharacter* player) noexcept;
}
