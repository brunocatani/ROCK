#pragma once

namespace rock
{
    // NiTObjectArray is sparse: iterate capacity(), not size().
    template <class Children, class Visitor>
    bool visitWeaponChildSlots(const Children& children, Visitor&& visitor)
    {
        for (decltype(children.capacity()) slot = 0; slot < children.capacity(); ++slot) {
            if (auto* child = children[slot].get(); child && !visitor(child, slot))
                return false;
        }
        return true;
    }
}
