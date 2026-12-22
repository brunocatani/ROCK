#pragma once

#include "RE/Bethesda/bhkPickData.h"
#include "RE/Havok/hknpAllHitsCollector.h"

namespace rock::physics_query_resources
{
    [[nodiscard]] bool nativeCleanupReady() noexcept;

    using PickData = RE::bhkPickData;

    class AllHitsCollector final
    {
    public:
        AllHitsCollector() = default;
        ~AllHitsCollector() noexcept;
        AllHitsCollector(const AllHitsCollector&) = delete;
        AllHitsCollector& operator=(const AllHitsCollector&) = delete;
        AllHitsCollector(AllHitsCollector&&) = delete;
        AllHitsCollector& operator=(AllHitsCollector&&) = delete;

        [[nodiscard]] RE::hknpAllHitsCollector& get() noexcept { return _native; }

    private:
        RE::hknpAllHitsCollector _native;
    };
}
