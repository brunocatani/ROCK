#pragma once

#include <cstdint>
#include "physics-interaction/native/NativeMemory.h"

namespace rock::native_model_ancestry
{
    enum class Relation
    {
        Outside,
        Inside,
        Unreadable
    };

    // NiAVObject::parent at +0x28.
    inline Relation within(const void* node, const void* root) noexcept
    {
        if (!root)
            return Relation::Outside;
        for (std::uint32_t depth = 0; node && depth < 128; ++depth) {
            if (node == root)
                return Relation::Inside;
            const void* parent = nullptr;
            if (!native_memory::tryReadField(node, 0x28, parent))
                return Relation::Unreadable;
            node = parent;
        }
        return node ? Relation::Unreadable : Relation::Outside;
    }
}
