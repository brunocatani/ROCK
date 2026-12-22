#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace RE
{
    class hknpWorld;
}

namespace rock
{
    template <std::size_t MaximumPairs, std::size_t OwnerGroupCount>
    class BasicHavokPairCollisionLeaseSet
    {
    public:
        static_assert(MaximumPairs > 0);
        static_assert(OwnerGroupCount > 0);
        static constexpr std::size_t kMaximumPairs = MaximumPairs;

        struct DesiredPair
        {
            std::uint32_t bodyA{ 0x7FFF'FFFFu };
            std::uint32_t bodyB{ 0x7FFF'FFFFu };
            std::uint8_t ownerGroup{ 0 };
        };

        struct ReconcileResult
        {
            bool filterAvailable{ false };
            const char* filterStage{ "not-requested" };
            std::uint32_t invalidBodies{}, missingOwners{}, nativeRejected{};
            std::uint32_t rejectedBodyA{ 0x7FFFFFFFu }, rejectedBodyB{ 0x7FFFFFFFu };
            std::uint32_t activePairCount{ 0 };
            std::array<std::uint32_t, OwnerGroupCount> activePairsByOwnerGroup{};
        };

        [[nodiscard]] ReconcileResult reconcile(RE::hknpWorld* world, const DesiredPair* desiredPairs,
            std::size_t desiredPairCount) noexcept;

        void abandonWorld() noexcept;

    private:
        struct PairIdentity
        {
            std::uint32_t bodyA{ 0x7FFF'FFFFu };
            std::uint32_t bodyB{ 0x7FFF'FFFFu };
            std::uintptr_t collisionObjectA{ 0 };
            std::uintptr_t collisionObjectB{ 0 };
            std::uint8_t ownerGroup{ 0 };
            bool valid{ false };
        };

        [[nodiscard]] bool resolveFilter(RE::hknpWorld* world, const char*& stage) noexcept;
        [[nodiscard]] bool filterIdentityMatches(RE::hknpWorld* world) const noexcept;

        RE::hknpWorld* _world{ nullptr };
        void* _filter{ nullptr };
        std::array<PairIdentity, kMaximumPairs> _activePairs{};
        std::size_t _activePairCount{ 0 };
    };

    using HavokPairCollisionLeaseSet = BasicHavokPairCollisionLeaseSet<34, 2>;
}
