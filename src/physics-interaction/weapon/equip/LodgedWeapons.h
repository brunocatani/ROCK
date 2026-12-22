#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <span>

#include "RE/Bethesda/TESObjectREFRs.h"
#include "RE/Havok/hknpWorld.h"
#include "RE/NetImmerse/NiAVObject.h"
#include "RE/NetImmerse/NiTransform.h"
#include "physics-interaction/native/havok/HavokPhysicsTiming.h"

namespace rock
{
    // Frame thread (step callbacks paused), except step() on the physics thread.
    class LodgedWeapons
    {
    public:
        static constexpr std::size_t kMaxLodges = 8;
        static constexpr std::size_t kMaxBodies = 8;
        static constexpr float kBreakGame = 8.0f;
        static constexpr float kBreakSeconds = 0.1f;
        static constexpr std::chrono::milliseconds kFollowGrace{ 500 };

        struct Capture
        {
            bool valid{ false };
            std::uint32_t slot{ 0 };
            std::uint32_t body{ 0x7FFF'FFFFu };
            std::uintptr_t collisionObject{ 0 };
            std::uint32_t group{ 0 };
            RE::NiPointer<RE::NiAVObject> bone{};
            RE::NiTransform weaponWorld{};
        };

        struct PlacedBody
        {
            std::uint32_t id{ 0x7FFF'FFFFu };
            bool drive{ false };
            RE::NiTransform placed{};
        };

        [[nodiscard]] static bool capture(RE::hknpWorld* world, std::uint32_t slot, Capture& out);

        bool begin(RE::hknpWorld* world, const RE::ObjectRefHandle& reference, std::uint32_t form,
            const Capture& target, std::span<const PlacedBody> bodies);

        void update(RE::hknpWorld* world, std::span<const RE::TESObjectREFR* const> handReferences);

        void step(RE::hknpWorld* world, const havok_physics_timing::PhysicsTimingSample& timing) noexcept;

        void clear(RE::hknpWorld* liveWorld);

        [[nodiscard]] bool lodged(std::uint32_t form) const noexcept;

    private:
        enum class State : std::uint8_t
        {
            Free,
            Driving
        };
        enum class Failure : std::uint8_t
        {
            None,
            TargetLost,
            BodyLost,
            PushedOff
        };

        struct Body
        {
            std::uint32_t id{ 0x7FFF'FFFFu };
            std::uintptr_t collisionObject{ 0 };
            std::uint32_t filter{ 0 };
            bool drive{ false };
            RE::NiTransform inTarget{};
            RE::NiTransform lastSeat{};
        };

        struct Entry
        {
            std::atomic<State> state{ State::Free };
            std::atomic<Failure> failure{ Failure::None };
            std::atomic<float> offSeat{ 0.0f };
            std::atomic<float> offSeatGame{ 0.0f };
            // 1 = another body, 2 = no pose.
            std::atomic<std::uint8_t> lost{ 0 };
            bool lostPending{ false };
            std::chrono::steady_clock::time_point lostSince{};
            RE::hknpWorld* world{ nullptr };
            RE::ObjectRefHandle reference{};
            std::uint32_t form{ 0 };
            Capture target{};
            std::array<Body, kMaxBodies> bodies{};
            std::uint32_t count{ 0 };
        };

        bool anchor(Entry& entry, RE::hknpWorld* world, std::span<const PlacedBody> placed, bool usePlaced);
        const char* follow(Entry& entry, RE::hknpWorld* world);
        void end(Entry& entry, RE::hknpWorld* liveWorld, const char* reason, bool dropsLoose);

        std::array<Entry, kMaxLodges> _entries{};
    };
}
