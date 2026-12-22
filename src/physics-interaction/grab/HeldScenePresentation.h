#pragma once

#include "RE/NetImmerse/NiTransform.h"

#include <cstddef>
#include <cstdint>

namespace RE
{
    class hknpWorld;
    class NiCollisionObject;
    class NiAVObject;
}

namespace rock::held_scene_presentation
{
    inline constexpr std::size_t kMaxRegisteredBodies = 64;

    struct RegisteredBody
    {
        RE::NiCollisionObject* collisionObject = nullptr;
        RE::hknpWorld* world = nullptr;
        std::uint32_t bodyId = 0x7FFF'FFFFu;
    };

    struct Registration
    {
        RegisteredBody bodies[kMaxRegisteredBodies]{};
        std::size_t count = 0;
        std::uint64_t traceId = 0;
        bool complete = true;
    };

    struct TargetTransportPublication
    {
        bool applied = false;
        RE::NiTransform presentedBodyWorld{};
    };

    [[nodiscard]] bool install() noexcept;
    void publishHeldBodies(bool isLeft, const Registration& registration) noexcept;
    void clearHeldBodies(bool isLeft) noexcept;
    TargetTransportPublication publishTargetTransport(bool isLeft, RE::hknpWorld* world, std::uint32_t bodyId,
        std::uint64_t traceId, const RE::NiTransform& targetBodyWorld, const RE::NiTransform& solvedBodyWorld,
        RE::NiAVObject* referenceRoot, const RE::NiTransform& bodyInRoot, float frameSeconds) noexcept;
    [[nodiscard]] bool tryGetPresentedBodyWorld(RE::hknpWorld* world, std::uint32_t bodyId, std::uint64_t frameIndex,
        RE::NiTransform& outWorld) noexcept;
    [[nodiscard]] bool leftOwnsSharedAssembly() noexcept;
}
