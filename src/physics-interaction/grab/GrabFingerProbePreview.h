#pragma once

#include "RE/NetImmerse/NiPoint.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace rock::grab_finger_probe_preview
{
    enum class FingerState : std::uint8_t
    {
        Free,
        Contact,
        ClosedPastIntersection,
        Blocked,
    };

    inline constexpr std::size_t kMaxSpheresPerHand = 120;
    inline constexpr std::size_t kTipPathPoints = 12;
    inline constexpr float kTouchMarginGameUnits = 0.15f;

    struct Sphere
    {
        RE::NiPoint3 center{};
        float radius = 0.0f;
        std::uint8_t finger = 0;
        bool touching = false;
    };

    struct Finger
    {
        std::array<RE::NiPoint3, kTipPathPoints> tipPath{};
        float curl = 1.0f;
        FingerState state = FingerState::Free;
        std::uint8_t tipPathCount = 0;
        bool valid = false;
    };

    struct Snapshot
    {
        std::array<Sphere, kMaxSpheresPerHand> spheres{};
        std::array<Finger, 5> fingers{};
        RE::NiPoint3 labelAnchor{};
        std::uint32_t sphereCount = 0;
        std::uint32_t triangleCount = 0;
        bool meshCoversWholeObject = true;
        bool meshBetweenThumbAndIndex = false;
        bool holding = false;
        bool valid = false;
    };
}
