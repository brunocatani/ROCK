#pragma once

#include <ROCK/WeaponParts.h>
#include <cstdint>

namespace rock::provider
{
    struct PartTarget : api::weaponparts::Target
    {
        std::uintptr_t sourceRoot{ 0 };
    };

    struct PartDrive : api::weaponparts::DriveTarget
    {
        std::uintptr_t sourceRoot{ 0 };
    };

    struct PartQuery
    {
        std::uint64_t weaponGenerationKey{ 0 };
        std::uint32_t bodyId{ api::weaponparts::kNoBody };
        std::uint32_t partKind{ 0 };
        std::uint32_t reloadRole{ 0 };
        std::uint32_t supportRole{ 0 };
        std::uint32_t socketRole{ 0 };
        std::uint32_t actionRole{ 0 };
        std::uintptr_t sourceRoot{ 0 };
        char sourceName[64]{};
    };
}
