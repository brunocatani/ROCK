#pragma once
#include <cstddef>

namespace rock::storage_scene_lookup
{
    // FO4VR 1.2.72 vtable slot 0x31 (NiNode 1C18500 / NiAVObject 1C233F0); CommonLib flat slot 0x2E hits RET (1C23360) in VR.
    inline constexpr std::size_t kGetObjectByNameSlot = 0x31;

    template <class SceneObject, class FixedString>
    [[nodiscard]] SceneObject* find(SceneObject* root, const FixedString& name)
    {
        if (!root)
            return nullptr;
        using Lookup = SceneObject* (*)(SceneObject*, const FixedString&);
        const auto* table = *reinterpret_cast<Lookup* const*>(root);
        const auto lookup = table ? table[kGetObjectByNameSlot] : nullptr;
        return lookup ? lookup(root, name) : nullptr;
    }
}
