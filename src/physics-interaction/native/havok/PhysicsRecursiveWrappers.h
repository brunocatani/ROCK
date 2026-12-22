#pragma once

#include <cstdint>

namespace RE
{
    class NiAVObject;
    class hknpWorld;
}

namespace rock::physics_recursive_wrappers
{
    enum class MotionPreset : std::uint32_t
    {
        Static = 0,
        Dynamic = 1,
        Keyframed = 2,
    };

    inline constexpr std::uint32_t toNativeMotionPreset(MotionPreset preset)
    {
        return static_cast<std::uint32_t>(preset);
    }

    bool setMotionRecursive(RE::NiAVObject* root, MotionPreset preset, bool recursive, bool force, bool activate);

    bool enableCollisionRecursive(RE::NiAVObject* root, bool enable, bool recursive, bool force);

    bool activateBody(RE::hknpWorld* world, std::uint32_t bodyId);
}
