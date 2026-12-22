#pragma once

#include "RE/Bethesda/BSTArray.h"

namespace RE
{
    class Actor;
    class IKeywordFormBase;
}

namespace rock::native_primary_weapon_graph
{
    [[nodiscard]] bool install() noexcept;
    [[nodiscard]] bool collect(RE::Actor* actor, RE::BSScrapArray<RE::IKeywordFormBase*>* output);
}
