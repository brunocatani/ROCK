#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string_view>

#include "physics-interaction/TransformMath.h"
#include "physics-interaction/VectorMath.h"

#include "RE/NetImmerse/NiTransform.h"

namespace rock::hand_world_claim_registry_policy
{
    inline constexpr std::size_t kMaxClaims = 16;
    inline constexpr std::size_t kTagCapacity = 64;

    inline constexpr double kMaxTargetRotationError = 0.05;

    [[nodiscard]] constexpr std::size_t handIndex(const bool isLeft) noexcept { return isLeft ? 1u : 0u; }

    struct DriverSample
    {
        RE::NiTransform world{};
        bool valid = false;
    };

    struct DriverFrame
    {
        std::uint64_t sequence = 0;
        std::array<DriverSample, 2> hands{};
    };

    struct Claim
    {
        std::array<char, kTagCapacity> tag{};
        std::size_t tagLength = 0;
        bool isLeft = false;
        int priority = 0;
        RE::NiTransform target{};
        std::uint64_t publishOrder = 0;
        bool fallbackReported = false;
        bool valid = false;
    };

    struct Registry
    {
        std::array<Claim, kMaxClaims> claims{};
        std::uint64_t nextPublishOrder = 1;
    };

    [[nodiscard]] inline std::string_view tagView(const Claim& claim) noexcept
    {
        return std::string_view(claim.tag.data(), claim.tagLength);
    }

    [[nodiscard]] inline bool isRegistrableTag(const std::string_view tag) noexcept
    {
        return !tag.empty() && tag.size() < kTagCapacity;
    }

    [[nodiscard]] inline bool isUsableTargetRotation(const RE::NiTransform& transform) noexcept
    {
        const double error = transform_math::storedRotationOrthonormalityError(transform.rotate);
        return std::isfinite(error) && error <= kMaxTargetRotationError;
    }

    [[nodiscard]] inline float translationDeltaGameUnits(const RE::NiTransform& lhs,
        const RE::NiTransform& rhs) noexcept
    {
        return vector_math::distance(lhs.translate, rhs.translate);
    }

    [[nodiscard]] inline float rotationDeltaDegrees(const RE::NiTransform& lhs, const RE::NiTransform& rhs) noexcept
    {
        return transform_math::rotationDeltaDegreesPrecise(lhs.rotate, rhs.rotate);
    }

    [[nodiscard]] inline Claim* find(Registry& registry, const std::string_view tag, const bool isLeft) noexcept
    {
        for (auto& claim : registry.claims) {
            if (claim.valid && claim.isLeft == isLeft && tagView(claim) == tag) {
                return &claim;
            }
        }
        return nullptr;
    }

    [[nodiscard]] inline const Claim* find(const Registry& registry, const std::string_view tag,
        const bool isLeft) noexcept
    {
        for (const auto& claim : registry.claims) {
            if (claim.valid && claim.isLeft == isLeft && tagView(claim) == tag) {
                return &claim;
            }
        }
        return nullptr;
    }

    enum class CommitResult : std::uint8_t
    {
        Inserted,
        Updated,
        InvalidTag,
        InvalidTarget,
        Full,
    };

    [[nodiscard]] inline CommitResult commit(Registry& registry, const std::string_view tag, const bool isLeft,
        const int priority, const RE::NiTransform& target) noexcept
    {
        if (!isRegistrableTag(tag)) {
            return CommitResult::InvalidTag;
        }
        if (!transform_math::isNonCollapsedTransform(target) || !isUsableTargetRotation(target)) {
            return CommitResult::InvalidTarget;
        }

        Claim* claim = find(registry, tag, isLeft);
        const bool inserted = claim == nullptr;
        if (!claim) {
            for (auto& candidate : registry.claims) {
                if (!candidate.valid) {
                    claim = &candidate;
                    break;
                }
            }
        }
        if (!claim) {
            return CommitResult::Full;
        }

        claim->tag.fill('\0');
        std::memcpy(claim->tag.data(), tag.data(), tag.size());
        claim->tagLength = tag.size();
        claim->isLeft = isLeft;
        claim->priority = priority;
        claim->target = target;
        if (inserted) {
            claim->publishOrder = registry.nextPublishOrder++;
            claim->fallbackReported = false;
        }
        claim->valid = true;
        return inserted ? CommitResult::Inserted : CommitResult::Updated;
    }

    [[nodiscard]] inline bool remove(Registry& registry, const std::string_view tag, const bool isLeft) noexcept
    {
        Claim* claim = find(registry, tag, isLeft);
        if (!claim) {
            return false;
        }
        *claim = {};
        return true;
    }

    [[nodiscard]] inline bool hasClaim(const Registry& registry, const bool isLeft) noexcept
    {
        for (const auto& claim : registry.claims) {
            if (claim.valid && claim.isLeft == isLeft) {
                return true;
            }
        }
        return false;
    }

    [[nodiscard]] inline std::size_t claimCount(const Registry& registry) noexcept
    {
        std::size_t count = 0;
        for (const auto& claim : registry.claims) {
            if (claim.valid) {
                ++count;
            }
        }
        return count;
    }

    [[nodiscard]] inline const Claim* winner(const Registry& registry, const bool isLeft,
        const std::string_view excludedTag = {}, const int maximumPriority = (std::numeric_limits<int>::max)()) noexcept
    {
        const Claim* best = nullptr;
        for (const auto& claim : registry.claims) {
            if (!claim.valid || claim.isLeft != isLeft || claim.priority > maximumPriority ||
                (!excludedTag.empty() && tagView(claim) == excludedTag)) {
                continue;
            }
            if (!best || claim.priority > best->priority ||
                (claim.priority == best->priority && claim.publishOrder > best->publishOrder)) {
                best = &claim;
            }
        }
        return best;
    }

    inline void clearAll(Registry& registry) noexcept
    {
        for (auto& claim : registry.claims) {
            claim = {};
        }
        registry.nextPublishOrder = 1;
    }

    struct ConsumedTarget
    {
        RE::NiTransform target{};
        bool valid = false;
    };

    [[nodiscard]] inline ConsumedTarget snapshotConsumedTarget(const Registry& registry, const bool isLeft) noexcept
    {
        const Claim* top = winner(registry, isLeft);
        if (!top) {
            return {};
        }
        return ConsumedTarget{ .target = top->target, .valid = true };
    }
}
