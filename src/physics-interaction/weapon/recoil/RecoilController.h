#pragma once

#include "physics-interaction/weapon/recoil/RecoilMath.h"
#include "physics-interaction/weapon/recoil/RecoilProfiles.h"

namespace rock::weapon_recoil_policy
{
    enum class HandMask : std::uint32_t
    {
        None = 0,
        Primary = 1,
        Offhand = 2
    };

    [[nodiscard]] inline constexpr HandMask deliveryHand(const bool ownedCarry) noexcept
    {
        return ownedCarry ? HandMask::None : HandMask::Primary;
    }

    [[nodiscard]] inline constexpr bool needsOneHandPresentation(const bool kickActive,
        const bool needsNeutralFrame) noexcept
    {
        return kickActive || needsNeutralFrame;
    }

    [[nodiscard]] inline constexpr bool canPresentRightRecoilForGrip(const bool gripping, const bool closeSupportAssist,
        const bool transferredPrimaryGrip) noexcept
    {
        return !gripping || (closeSupportAssist && !transferredPrimaryGrip);
    }

    struct SampleIdentity
    {
        std::uint32_t formID{ 0 };
        Family family{ Family::Default };
        float familyPercent{ 100.0f };
        std::uintptr_t weaponNode{ 0 }; // Identity only; never dereferenced.
        std::uint64_t weaponGeneration{ 0 };
        std::uint64_t equippedOwnership{ 0 };
        Profile profile{ Profile::OneHand };
        bool firingHandIsLeft{ false };
        bool nativePrimaryIsLeft{ false };
        bool fullTwoHanded{ false };
        bool oneHanded{ false };
        bool immersiveRecoil{ true };

        [[nodiscard]] bool operator==(const SampleIdentity&) const = default;
    };

    struct SampleTicket
    {
        SampleIdentity identity{};
        std::uint64_t sequence{ 0 };
        std::uint64_t observed{ 0 };
        bool valid{ false };
        bool ready{ false };

        void invalidate() noexcept
        {
            valid = false;
            ready = false;
        }

        void beginUpdate(const bool enabled) noexcept
        {
            if (!enabled) {
                invalidate();
            }
            ready = valid && sequence != observed;
            observed = sequence;
        }

        [[nodiscard]] bool consume(const SampleIdentity& current) noexcept
        {
            const bool accepted = ready && valid && identity == current;
            ready = false;
            return accepted;
        }
    };
}
