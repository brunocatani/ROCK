#pragma once

#include <cstddef>
#include <cstdint>

namespace rock::authored_weapon_grip_authority_policy
{
    inline constexpr std::uint16_t kCompleteFiringFingerMask = 0x7FFF;

    enum class PublicationAuthority : std::uint8_t
    {
        Unknown,
        LiveEquippedGraph,
        FreshNativeIdle = 3,
    };

    [[nodiscard]] constexpr bool completeFiringFingerPose(const std::uint16_t enabledMask) noexcept
    {
        return enabledMask == kCompleteFiringFingerMask;
    }

    [[nodiscard]] constexpr bool publicationHasRequiredFingerPose(const bool nativeIdlePreharvest,
        const bool completeFingerPose) noexcept
    {
        return !nativeIdlePreharvest || completeFingerPose;
    }

    [[nodiscard]] constexpr bool shouldAcceptPublication(const bool sameIdentity, const PublicationAuthority existing,
        const PublicationAuthority incoming) noexcept
    {
        return !sameIdentity || static_cast<std::uint8_t>(incoming) >= static_cast<std::uint8_t>(existing);
    }

    inline constexpr float kHandRelationRotationEntryEpsilon = 0.05f;
    inline constexpr float kHandRelationTranslationEpsilonGameUnits = 1.0f;

    template <class Transform>
    [[nodiscard]] constexpr bool handRelationValueMatches(const Transform& lhs, const Transform& rhs) noexcept
    {
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                const float delta = lhs.rotate.entry[row][column] - rhs.rotate.entry[row][column];
                if (!(delta <= kHandRelationRotationEntryEpsilon && -delta <= kHandRelationRotationEntryEpsilon)) {
                    return false;
                }
            }
        }
        const float dx = lhs.translate.x - rhs.translate.x;
        const float dy = lhs.translate.y - rhs.translate.y;
        const float dz = lhs.translate.z - rhs.translate.z;
        const float squaredDistance = dx * dx + dy * dy + dz * dz;
        return squaredDistance <= kHandRelationTranslationEpsilonGameUnits * kHandRelationTranslationEpsilonGameUnits;
    }

    enum class LookupSelection : std::uint8_t
    {
        None,
        ExactVariant,
        SoleNativeIdleVariant,
        SoleFormVariant,
    };

    [[nodiscard]] constexpr LookupSelection selectLookup(const bool exactVariantFound,
        const bool exactVariantIsNativeIdle, const bool exactVariantIsGeneric, const std::size_t nativeIdleVariantCount,
        const std::size_t formVariantCount) noexcept
    {
        if (exactVariantFound && exactVariantIsNativeIdle) {
            return LookupSelection::ExactVariant;
        }
        if (nativeIdleVariantCount == 1 && (!exactVariantFound || exactVariantIsGeneric)) {
            return LookupSelection::SoleNativeIdleVariant;
        }
        if (exactVariantFound) {
            return LookupSelection::ExactVariant;
        }
        if (formVariantCount == 1) {
            return LookupSelection::SoleFormVariant;
        }
        return LookupSelection::None;
    }
}
