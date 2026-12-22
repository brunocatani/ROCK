#pragma once

#include "RE/Bethesda/BGSInventoryItem.h"

namespace rock::native_pipboy_worn_rows
{
    [[nodiscard]] bool install() noexcept;

    [[nodiscard]] bool sameWeaponRow(const RE::BGSInventoryItem::Stack& a, const RE::BGSInventoryItem::Stack& b) noexcept;
}
