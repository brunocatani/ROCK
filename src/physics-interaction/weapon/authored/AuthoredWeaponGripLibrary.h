#pragma once

#include "RE/NetImmerse/NiTransform.h"
#include "physics-interaction/weapon/authored/AuthoredWeaponGripAuthorityPolicy.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace RE
{
    class NiAVObject;
    class TESObjectWEAP;
}

namespace rock::authored_weapon_grip_library
{
    inline constexpr std::size_t kFiringFingerBoneCount = 15;
    inline constexpr std::uint16_t kCompleteFiringFingerMask =
        authored_weapon_grip_authority_policy::kCompleteFiringFingerMask;

    enum class CaptureSource : std::uint8_t
    {
        Unknown,
        LiveEquippedGraph,
        NativeIdlePreharvest = 3,
    };

    [[nodiscard]] constexpr bool isNativeIdleAuthority(const CaptureSource source) noexcept
    {
        return source == CaptureSource::NativeIdlePreharvest;
    }

    struct FiringFingerPose
    {
        std::array<RE::NiTransform, kFiringFingerBoneCount> localTransforms{};
        std::uint16_t enabledMask{ 0 };

        [[nodiscard]] bool complete() const noexcept
        {
            return authored_weapon_grip_authority_policy::completeFiringFingerPose(enabledMask);
        }
    };

    struct LookupResult
    {
        bool found{ false };
        RE::NiTransform rightHandWeaponLocal{};
        RE::NiTransform rightPositionOnlyHandWeaponLocal{};
        FiringFingerPose rightFiringFingerPose{};
        RE::NiTransform supportHandWeaponLocal{};
        FiringFingerPose supportFingerPose{};
        std::uint64_t supportCaptureSequence{ 0 };
        std::uint64_t captureSequence{ 0 };
        CaptureSource source{ CaptureSource::Unknown };
        CaptureSource supportSource{ CaptureSource::Unknown };
        bool hasSupportRelation{ false };
        bool supportPoseAbsent{ false };
        bool hasRightPositionOnlyHandWeaponLocal{ false };
        bool usedVariantFallback{ false };
        bool vanillaPipePose{ false };
        const char* reason{ "notEvaluated" };
    };

    struct WeaponVariantIdentity
    {
        std::uint64_t key{ 0 };
        std::uint64_t instanceContentKey{ 0 };
        bool instanceContentKnown{ false };
    };

    [[nodiscard]] WeaponVariantIdentity identifyWeaponVariant(const RE::NiAVObject* weaponRoot,
        std::uint64_t instanceContentKey = 0, bool instanceContentKnown = false) noexcept;

    [[nodiscard]] bool publish(const RE::TESObjectWEAP* weapon, const RE::NiAVObject* weaponRoot, bool inPowerArmor,
        const RE::NiTransform& rightHandWeaponLocal, std::uint64_t captureSequence, CaptureSource source,
        const FiringFingerPose* rightFiringFingerPose = nullptr);

    [[nodiscard]] bool publishResolvedVariant(const RE::TESObjectWEAP* weapon, WeaponVariantIdentity variant,
        bool inPowerArmor, const RE::NiTransform& rightHandWeaponLocal, std::uint64_t captureSequence,
        CaptureSource source, const FiringFingerPose* rightFiringFingerPose = nullptr, bool vanillaPipePose = false);

    void applyPipeDefaultOffset(LookupResult& result) noexcept;

    [[nodiscard]] bool publishPositionOnlyHold(const RE::TESObjectWEAP* weapon, bool inPowerArmor,
        std::uint64_t authoredCaptureSequence, const RE::NiTransform& rightPositionOnlyHandWeaponLocal);

    [[nodiscard]] bool publishSupportRelation(const RE::TESObjectWEAP* weapon, WeaponVariantIdentity variant,
        bool inPowerArmor, const RE::NiTransform& supportHandWeaponLocal, const FiringFingerPose& supportFingerPose,
        std::uint64_t supportCaptureSequence, CaptureSource source);

    [[nodiscard]] bool publishSupportAbsence(const RE::TESObjectWEAP* weapon, WeaponVariantIdentity variant,
        bool inPowerArmor, std::uint64_t captureSequence, CaptureSource source);

    [[nodiscard]] LookupResult find(const RE::TESObjectWEAP* weapon, const RE::NiAVObject* weaponRoot,
        bool inPowerArmor);
    [[nodiscard]] LookupResult findResolvedVariant(const RE::TESObjectWEAP* weapon, WeaponVariantIdentity variant,
        bool inPowerArmor);
}
