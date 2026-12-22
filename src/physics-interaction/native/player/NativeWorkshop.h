#pragma once

#include <cstdint>

namespace rock::native_workshop
{
    enum class Status : std::uint8_t
    {
        Available = 0,
        OutsideBuildArea = 1,
        AlreadyInWorkshop = 2,
        WorkshopUnavailable = 3,
        Unsupported = 0xFF,
    };

    void install();

    [[nodiscard]] Status query();

    Status enter();

    [[nodiscard]] const char* statusName(Status status) noexcept;
}
