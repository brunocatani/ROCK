#pragma once

namespace rock::ni_reference_ownership
{
    // NiObject starts at refcount 0.
    template <class Object>
    void retain(Object* object)
    {
        if (object)
            object->IncRefCount();
    }

    // NiRefObject: 32-bit count, DeleteThis at vslot 1 (distinct from Havok's packed 16-bit refcount).
    template <class Object>
    void release(Object* object)
    {
        if (object)
            object->DecRefCount();
    }
}
