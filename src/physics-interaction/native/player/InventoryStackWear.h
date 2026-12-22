#pragma once

#include "RE/Bethesda/BGSInventoryItem.h"

#include <cstdint>

namespace rock::inventory_stack_wear
{
    [[nodiscard]] inline std::uint32_t wornCopies(const RE::BGSInventoryItem::Stack& stack) noexcept
    {
        using Flag = RE::BGSInventoryItem::Stack::Flag;
        return static_cast<std::uint32_t>(stack.flags.any(Flag::kSlotIndex1)) + stack.flags.any(Flag::kSlotIndex2) +
            stack.flags.any(Flag::kSlotIndex3);
    }

    [[nodiscard]] inline bool hasUnwornCopy(const RE::BGSInventoryItem::Stack& stack) noexcept
    {
        return stack.GetCount() > wornCopies(stack);
    }
}
