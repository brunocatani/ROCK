#pragma once

#include "physics-interaction/hand/HandGrabInternal.h"

namespace rock::hand_grab_internal
{
    inline constexpr const char* kHeldObjectDriveName = "proxyConstraint";

    constexpr std::uint32_t heldCollisionParticipationFlags(grab_target::Kind targetKind)
    {
        // 0x40 enables Key-2 manifold events for sustained surface contact.
        return 0x80u | (targetKind == grab_target::Kind::LooseObject ? 0x40u : 0u);
    }

    inline constexpr std::uint32_t kHeldCollisionParticipationFlagMode = 0u;

    inline constexpr std::uint32_t kHeldAuthorityBodyFlags = 0x08000000u;

    inline constexpr std::uint32_t kHeldAuthorityBodyFlagMode = 1u;

    inline std::uintptr_t heldBodyFlagLeaseOwner(const Hand* hand)
    {
        return reinterpret_cast<std::uintptr_t>(hand) ^ 0x524F434B48454C44ull;
    }

    struct HeldBodyActivationSummary
    {
        std::uint32_t bodyCount = 0;
        std::uint32_t activatedCount = 0;
        std::uint32_t failedActivationCount = 0;
    };

    struct HeldBodyFlagLeaseSummary
    {
        std::uint32_t bodyCount = 0;
        std::uint32_t collisionLeaseCount = 0;
        std::uint32_t authorityLeaseCount = 0;
        std::uint32_t failedLeaseCount = 0;
    };

    inline HeldBodyActivationSummary activateHeldObjectBodySet(RE::hknpWorld* world, std::uint32_t primaryBodyId,
        const std::vector<std::uint32_t>& heldBodyIds)
    {
        HeldBodyActivationSummary summary{};
        if (!world) {
            return summary;
        }

        const auto bodyIds = held_object_body_set_policy::makePrimaryFirstUniqueBodyList(primaryBodyId, heldBodyIds);
        summary.bodyCount = static_cast<std::uint32_t>(bodyIds.size());
        for (const auto bodyId : bodyIds) {
            if (physics_recursive_wrappers::activateBody(world, bodyId)) {
                ++summary.activatedCount;
            } else {
                ++summary.failedActivationCount;
            }
        }
        return summary;
    }

    inline HeldBodyFlagLeaseSummary acquireHeldObjectBodyFlagLeases(RE::hknpWorld* world, std::uint32_t primaryBodyId,
        const std::vector<std::uint32_t>& heldBodyIds, grab_target::Kind targetKind, std::uintptr_t ownerToken)
    {
        HeldBodyFlagLeaseSummary summary{};
        if (!world || ownerToken == 0) {
            return summary;
        }

        const auto bodyIds = held_object_body_set_policy::makePrimaryFirstUniqueBodyList(primaryBodyId, heldBodyIds);
        summary.bodyCount = static_cast<std::uint32_t>(bodyIds.size());
        for (const auto bodyId : bodyIds) {
            if (havok_runtime::acquireBodyFlagLease(world, bodyId, heldCollisionParticipationFlags(targetKind),
                    kHeldCollisionParticipationFlagMode, ownerToken)) {
                ++summary.collisionLeaseCount;
            } else {
                ++summary.failedLeaseCount;
            }
        }

        if (primaryBodyId != INVALID_BODY_ID) {
            if (havok_runtime::acquireBodyFlagLease(world, primaryBodyId, kHeldAuthorityBodyFlags,
                    kHeldAuthorityBodyFlagMode, ownerToken)) {
                ++summary.authorityLeaseCount;
            } else {
                ++summary.failedLeaseCount;
            }
        }
        return summary;
    }

    inline HeldBodyFlagLeaseSummary releaseHeldObjectBodyFlagLeases(RE::hknpWorld* world, std::uint32_t primaryBodyId,
        const std::vector<std::uint32_t>& heldBodyIds, grab_target::Kind targetKind, std::uintptr_t ownerToken,
        bool restoreOnFinalLease)
    {
        HeldBodyFlagLeaseSummary summary{};
        if (!world || ownerToken == 0) {
            return summary;
        }

        const auto bodyIds = held_object_body_set_policy::makePrimaryFirstUniqueBodyList(primaryBodyId, heldBodyIds);
        summary.bodyCount = static_cast<std::uint32_t>(bodyIds.size());
        for (const auto bodyId : bodyIds) {
            if (havok_runtime::releaseBodyFlagLease(world, bodyId, heldCollisionParticipationFlags(targetKind),
                    kHeldCollisionParticipationFlagMode, ownerToken, restoreOnFinalLease)) {
                ++summary.collisionLeaseCount;
            } else {
                ++summary.failedLeaseCount;
            }
        }

        if (primaryBodyId != INVALID_BODY_ID) {
            if (havok_runtime::releaseBodyFlagLease(world, primaryBodyId, kHeldAuthorityBodyFlags,
                    kHeldAuthorityBodyFlagMode, ownerToken, restoreOnFinalLease)) {
                ++summary.authorityLeaseCount;
            } else {
                ++summary.failedLeaseCount;
            }
        }
        return summary;
    }
}
