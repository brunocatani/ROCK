#pragma once

#include <cstdint>

#include "RE/Bethesda/BSPointerHandle.h"
#include "RE/NetImmerse/NiPoint.h"

#include <ROCK/Grab.h>
#include "physics-interaction/grenade/LooseGrenadeRuntime.h"
#include "physics-interaction/weapon/authored/AuthoredWeaponGripPose.h"
#include "physics-interaction/weapon/equip/EquippedWeaponDropPolicy.h"

namespace rock
{
    enum class PendingForceGrabCommitPhase : std::uint8_t
    {
        WaitingForReference = 0,
        WaitingForSettle = 1,
        AcquireAndCommitExactTarget = 2,
        WaitingForNativePlacement = 3,
        NativePlacementFailed = 4,
        EquippedSlotReleaseFailed = 5,
    };

    struct PendingForceGrabCommit
    {
        bool active{ false };
        bool isLeft{ false };
        PendingForceGrabCommitPhase phase{ PendingForceGrabCommitPhase::WaitingForSettle };

        RE::ObjectRefHandle targetHandle{};
        bool targetIsLooseThrowable{ false };
        bool inventoryTransfer{ false };
        bool grenadeQuickDraw{ false };
        equipped_weapon_drop_policy::Mode equippedWeaponDropMode{ equipped_weapon_drop_policy::Mode::Off };
        AuthoredWeaponGripPose weaponGripPose{};
        std::uint32_t preferredBodyId{ 0x7FFF'FFFF };
        float maxDistanceGame{ 0.0f };
        bool hasSourcePointOverride{ false };
        RE::NiPoint3 sourcePointOverride{};
        float elapsedSettleSeconds{ 0.0f };
        float elapsedTotalSeconds{ 0.0f };
        float maxTotalSeconds{ 1.5f };

        api::grab::InteractionCommandResult providerResultTemplate{};

        [[nodiscard]] bool isEquippedWeaponTransfer() const noexcept
        {
            return equippedWeaponDropMode != equipped_weapon_drop_policy::Mode::Off;
        }

        [[nodiscard]] bool internallyOwned() const noexcept
        {
            return grenadeQuickDraw || isEquippedWeaponTransfer();
        }
    };
}
