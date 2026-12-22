#pragma once
#include <array>
#include <atomic>
#include "RE/NetImmerse/NiAVObject.h"
#include "WeaponSourceCatalog.h"

namespace rock::provider
{
    // Pins prevent freed-node address reuse from inheriting an old key.
    struct WeaponSourceCatalog
    {
        struct Entry
        {
            RE::NiPointer<RE::NiAVObject> node;
            WeaponSourceRecord value{};
        };

        static constexpr std::size_t Capacity = 4096;
        inline static std::atomic<std::uint64_t> nextKey{ 1 };
        std::array<Entry, Capacity> entries{};
        std::uint32_t count{};
        std::uint64_t generation{};
        RE::NiAVObject* root{};
        bool overflow{};

        void clear()
        {
            for (std::uint32_t i = 0; i < count; ++i)
                entries[i] = {};
            count = 0;
            generation = 0;
            root = nullptr;
            overflow = false;
        }
    };
}
