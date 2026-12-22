#pragma once

#include <ROCK/Abi.h>
#include "physics-interaction/weapon/equip/EquippedAmmoPolicy.h"

#include <cstdint>
#include <span>

namespace RE
{
    class NiNode;
    class NiTransform;
    class TESAmmo;
}

namespace rock::native_secondary_actions
{
    bool install() noexcept;
    [[nodiscard]] bool ownsPlayerGraphManagerSlot(std::uintptr_t function) noexcept;
    void update(RE::NiNode* attachment, float deltaSeconds) noexcept;
    void present(RE::NiNode* attachment) noexcept;
    void carryPresentation(const RE::NiTransform& previous, const RE::NiTransform& target) noexcept;
    void suspend() noexcept;
    void handOffModelPose() noexcept;
    bool requestReload() noexcept;
    void applyRecoil(RE::NiTransform& weapon, RE::NiTransform& hand, const RE::NiTransform& controller) noexcept;
    bool readAmmo(std::uint32_t index, equipped_ammo::Facts& out) noexcept;
    [[nodiscard]] RE::TESAmmo* equippedAmmo(std::uint32_t index) noexcept;
    [[nodiscard]] bool reloading() noexcept;
    [[nodiscard]] std::uint32_t partSourceCount() noexcept;
    [[nodiscard]] bool partSource(std::uint32_t index, std::uint64_t& key, std::uint64_t& parentKey,
        RE::NiTransform& local, const char*& name) noexcept;
    [[nodiscard]] std::uint64_t partSourceKey(std::uintptr_t node) noexcept;
    [[nodiscard]] bool queryPartPose(std::uint64_t key, RE::NiTransform& parentLocal, RE::NiTransform& rootLocal,
        RE::NiTransform& world) noexcept;

    struct PartDriveRequest
    {
        std::uint64_t key;
        const RE::NiTransform* local;
        std::uint32_t leaseFrames;
    };

    api::Status setPartDrives(std::uint64_t owner, std::span<const PartDriveRequest> drives) noexcept;
    void clearPartDrives(std::uint64_t owner) noexcept;
}
