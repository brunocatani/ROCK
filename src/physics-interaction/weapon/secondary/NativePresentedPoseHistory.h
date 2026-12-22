#pragma once

#include <cstdint>
#include "RE/NetImmerse/NiTransform.h"

namespace rock::native_secondary_pose_transport
{
    class PresentedHistory
    {
        RE::NiTransform _current{}, _previous{};
        std::uint64_t _frame{};

    public:
        const RE::NiTransform& publish(std::uint64_t frame, const RE::NiTransform& world) noexcept
        {
            if (frame != _frame) {
                _previous = _frame && frame == _frame + 1 ? _current : world;
                _frame = frame;
            }
            _current = world;
            return _previous;
        }
    };
}
