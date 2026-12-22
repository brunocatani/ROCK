#pragma once

#include "RE/NetImmerse/NiSmartPointer.h"

#include <cstddef>
#include <cstdint>
#include <span>

namespace RE
{
    class NiAVObject;
    class TESObjectREFR;
    class TESObjectWEAP;
    class TBO_InstanceData;
}

namespace rock::native_idle_grip_preharvest
{
    void observeCandidate(RE::NiPointer<RE::TESObjectREFR> candidate, bool isLeft, bool held) noexcept;
    [[nodiscard]] bool isSubgraphWarm(std::uint64_t handle) noexcept;
    void clearHeldWarmups() noexcept;
    void observeInventoryDisplay(RE::TESObjectWEAP*, RE::NiAVObject*, RE::TBO_InstanceData*) noexcept;

    inline constexpr std::size_t kConsumerWarmCapacity = 8;

    struct ConsumerWarmRequest
    {
        RE::TESObjectWEAP* weapon{ nullptr };
        RE::TBO_InstanceData* instance{ nullptr };
    };

    [[nodiscard]] bool setConsumerWarmSet(std::uint64_t owner, std::span<const ConsumerWarmRequest> requests) noexcept;
    void clearConsumerWarmSet(std::uint64_t owner) noexcept;
    void observeConsumerWarmups() noexcept;

    void observeEquippedWeapon(RE::TESObjectWEAP* weapon, RE::NiAVObject* weaponRoot,
        RE::TBO_InstanceData* instanceData, std::uint64_t instanceContentKey) noexcept;
}
