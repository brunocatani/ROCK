#pragma once

#include <REL/Relocation.h>

#include <bit>
#include <cstdint>

#include "physics-interaction/native/NativeCodeBytes.h"

namespace rock::native_fault_report
{
    [[nodiscard]] inline bool shouldLogOccurrence(const std::uint64_t occurrence) noexcept
    {
        return occurrence <= 4 || std::has_single_bit(occurrence);
    }

    [[nodiscard]] inline std::uintptr_t gameTextRelativeAddress(const std::uintptr_t address) noexcept
    {
        return native_code::isInGameText(address) ? address - REL::Module::get().base() : 0;
    }
}
