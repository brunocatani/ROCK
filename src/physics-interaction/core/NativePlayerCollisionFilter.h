#pragma once

#include "physics-interaction/core/NativePlayerCollisionPolicy.h"

#include <cstddef>
#include <span>

namespace RE
{
    class hknpWorld;
}

namespace rock::havok_runtime
{
    struct BodySnapshot;
}

namespace rock::native_player_collision
{
    inline constexpr std::size_t kMaximumPlayerBodies = 64;

    bool install() noexcept;
    bool installed() noexcept;

    bool isLooseWeaponBody(const havok_runtime::BodySnapshot& body) noexcept;

    void publish(RE::hknpWorld* world, std::span<const BodyIdentity> bodies);
    void publishAuthoredHands(RE::hknpWorld* world, std::span<const BodyIdentity> bodies);

    inline constexpr std::uint32_t kToolContactSlots = 2;
    bool publishToolContactExclusion(std::uint32_t slot, RE::hknpWorld* world, std::uint32_t weaponBody,
        std::uint32_t targetBody);
    bool hasToolContactExclusion(std::uint32_t slot, RE::hknpWorld* world, std::uint32_t weaponBody,
        std::uint32_t targetBody) noexcept;
    bool setToolContactExclusionLayers(std::uint32_t slot, RE::hknpWorld* world, std::uint64_t layers);
    std::uint64_t toolContactRejectedCount() noexcept;
    void clearToolContactExclusion(std::uint32_t slot, RE::hknpWorld* liveWorld);

    struct WeaponHandBody
    {
        std::uint32_t bodyId{ 0x7FFF'FFFFu };
        bool firstWeapon{ false };
        bool secondWeapon{ false };
        bool includeLooseWeapons{ false };
        bool operator==(const WeaponHandBody&) const = default;
    };

    inline constexpr std::size_t kMaximumWeaponHandBodies = 64;
    void publishWeaponHands(RE::hknpWorld* world, std::span<const WeaponHandBody> bodies);

    struct HeldExclusionBody
    {
        std::uint32_t bodyId{ 0x7FFF'FFFFu };
        std::uint8_t handMask{ 0 };
        bool passesStatic{ false };
        bool operator==(const HeldExclusionBody&) const = default;
    };

    inline constexpr std::size_t kMaximumHeldExclusionColliders = 96;
    inline constexpr std::size_t kMaximumHeldExclusionHeldBodies = 128;
    void publishHeldExclusions(RE::hknpWorld* world, std::span<const HeldExclusionBody> colliders,
        std::span<const HeldExclusionBody> held);

    inline constexpr std::size_t kMaximumHeldBodies = 128;
    void publishHeldBodies(RE::hknpWorld* world, std::span<const std::uint32_t> bodies);

    inline constexpr std::size_t kMaximumStaticPassBodies = 128;
    void publishStaticPass(RE::hknpWorld* world, std::span<const std::uint32_t> bodies);

    bool publishMagazineEjection(RE::hknpWorld* world, std::span<const std::uint32_t> magazines,
        std::span<const std::uint32_t> weapons, std::span<const std::uint32_t> handProtected = {},
        std::span<const std::uint32_t> hands = {});
    void clearMagazineEjection(RE::hknpWorld* liveWorld);
    std::uint64_t magazineEjectionRejectedCount() noexcept;
    std::uint64_t takeMagazineEjectionHandPair() noexcept;

    void abandon() noexcept;
}
