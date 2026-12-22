#pragma once

namespace RE
{
    class NiAVObject;
}

namespace rock::native_weapon_fade_suppression
{
    [[nodiscard]] bool install() noexcept;
    [[nodiscard]] bool installed() noexcept;
    void presentSecondary(RE::NiAVObject* attachment) noexcept;
}
