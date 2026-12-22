#pragma once

#include <array>
#include <cstdint>

#include "RE/Bethesda/BSPointerHandle.h"
#include "RE/NetImmerse/NiTransform.h"

namespace RE
{
    class hknpWorld;
    class TESObjectREFR;
}

namespace rock::count_based_ammo
{
    class RootBodySync
    {
    public:
        static constexpr std::size_t kCapacity = 16;
        static constexpr float kRestSeconds = 1.0f;

        void track(RE::TESObjectREFR* refr, bool held);

        void update(RE::hknpWorld* world, float deltaSeconds);

        void clear() noexcept { _entries = {}; }

    private:
        struct Entry
        {
            RE::ObjectRefHandle handle{};
            std::uint32_t formId = 0;
            RE::NiTransform rootFromBranch{};
            bool measured = false;
            bool held = false;
            bool touched = false;
            float restSeconds = 0.0f;

            [[nodiscard]] bool active() const noexcept { return formId != 0; }
        };

        std::array<Entry, kCapacity> _entries{};
    };
}
