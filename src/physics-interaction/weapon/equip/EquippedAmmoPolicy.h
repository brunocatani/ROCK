#pragma once

#include <cstdint>

// Mirrors FO4VR 1.2.72 native HUD ammo producer (0x140A193B0), minus rounds loaded in the other slot.
namespace rock::equipped_ammo
{
    struct Facts
    {
        bool weapon{ false };
        bool notPlayable{ false };
        bool hasAmmo{ false };
        std::uint32_t loaded{ 0 };
        std::uint32_t charge{ 0 };
        bool countAsLoaded{ false };
        bool nonPlayableAmmo{ false };
        std::uint32_t capacity{ 0 };
        std::int32_t inventoryCount{ 0 };
        std::uint32_t otherLoadedSameAmmo{ 0 };
    };

    struct Counts
    {
        bool known{ false };
        std::uint32_t loaded{ 0 };
        std::uint32_t reserve{ 0 };
    };

    [[nodiscard]] constexpr Counts resolve(const Facts& facts) noexcept
    {
        if (!facts.weapon || facts.notPlayable)
            return {};
        if (!facts.hasAmmo)
            return { .known = true };
        const bool inventory = !facts.countAsLoaded && !facts.nonPlayableAmmo;
        const std::uint32_t count = facts.countAsLoaded ? facts.loaded
            : facts.nonPlayableAmmo                     ? facts.capacity
            : facts.inventoryCount > 0                  ? static_cast<std::uint32_t>(facts.inventoryCount)
                                                        : 0u;
        if (facts.charge != 0)
            return { .known = true, .loaded = facts.loaded, .reserve = count };
        const std::uint64_t held =
            static_cast<std::uint64_t>(facts.loaded) + (inventory ? facts.otherLoadedSameAmmo : 0u);
        return { .known = true,
            .loaded = facts.loaded,
            .reserve = count > held ? static_cast<std::uint32_t>(count - held) : 0u };
    }
}
