#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace rock::devbench
{
    struct HandState
    {
        const char* state = "Idle";
        const char* held = "none";
        std::uint32_t heldFormId = 0;
        std::string heldName;
        std::uint32_t selectedFormId = 0;
        std::string selectedName;
        const char* selectedKind = "";
        bool selectionFar = false;
    };

    struct WeaponState
    {
        std::uint32_t formId = 0;
        std::string name;
        const char* hand = "none";
    };

    struct RockState
    {
        bool frikBound = false;
        std::uint32_t frikApiVersion = 0;
        std::uint32_t providerGeneration = 0;
        std::uint32_t skeletonGeneration = 0;
        std::uint64_t configRevision = 0;
        std::uint64_t configFileRevision = 0;

        bool interaction = false;
        bool playerAvailable = false;
        bool weaponDrawn = false;
        bool menuBlocking = false;
        bool inputMenuBlocking = false;
        bool loading = false;
        // [0] left, [1] right.
        std::array<HandState, 2> hands{};
        const char* twoHandedGrip = "Inactive";
        std::array<WeaponState, 2> weapons{};
    };
}
