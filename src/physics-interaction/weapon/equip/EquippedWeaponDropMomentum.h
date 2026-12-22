#pragma once

#include <cstdint>

namespace rock::equipped_weapon_drop_momentum
{
    struct BodyIdentityKey
    {
        std::uint32_t bodyId{ 0x7FFF'FFFF };
        std::uint32_t motionId{ 0 };
        std::uint32_t motionFirstBodyId{ 0x7FFF'FFFF };
        std::uintptr_t shapeIdentity{ 0 };
        std::uintptr_t owningNodeIdentity{ 0 };
        std::uintptr_t collisionObjectIdentity{ 0 };
        std::uintptr_t physicsSystemInstanceIdentity{ 0 };
    };

    [[nodiscard]] constexpr bool matchesDiscoveredBody(const BodyIdentityKey& nativeIdentity,
        std::uint32_t discoveredBodyId, std::uint32_t discoveredMotionId,
        std::uintptr_t discoveredSystemInstance) noexcept
    {
        return discoveredBodyId != 0x7FFF'FFFF && discoveredSystemInstance != 0 &&
            nativeIdentity.bodyId == discoveredBodyId && nativeIdentity.motionId == discoveredMotionId &&
            nativeIdentity.physicsSystemInstanceIdentity == discoveredSystemInstance;
    }

    [[nodiscard]] constexpr bool sameBodyIdentity(const BodyIdentityKey& lhs, const BodyIdentityKey& rhs) noexcept
    {
        return lhs.bodyId == rhs.bodyId && lhs.motionId == rhs.motionId &&
            lhs.motionFirstBodyId == rhs.motionFirstBodyId && lhs.shapeIdentity == rhs.shapeIdentity &&
            lhs.owningNodeIdentity == rhs.owningNodeIdentity &&
            lhs.collisionObjectIdentity == rhs.collisionObjectIdentity &&
            lhs.physicsSystemInstanceIdentity == rhs.physicsSystemInstanceIdentity;
    }

    inline bool completedSettleStep(std::uint64_t discoverySequence, std::uint64_t completedSequence) noexcept
    {
        return completedSequence > discoverySequence;
    }

    inline bool publicationProgressStalled(std::uint64_t lastProgressSequence, std::uint64_t completedSequence,
        std::uint64_t maximumIdleSolveSteps) noexcept
    {
        return maximumIdleSolveSteps > 0 && completedSequence >= lastProgressSequence &&
            completedSequence - lastProgressSequence >= maximumIdleSolveSteps;
    }

}
