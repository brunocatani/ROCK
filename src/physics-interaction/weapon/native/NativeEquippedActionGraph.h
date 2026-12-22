#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include "RE/Bethesda/BSAnimationGraph.h"
#include "RE/Bethesda/TESObjectREFRs.h"
#include "RE/NetImmerse/NiNode.h"

namespace RE
{
    class Actor;
    class TESRace;
}

namespace rock::native_equipped_action_graph
{
    class Graph final
    {
    public:
        enum class Load
        {
            Pending,
            Ready,
            Failed
        };

        struct Event
        {
            RE::BSFixedString tag, payload;
        };

        using Events = std::array<Event, 128>;

        Graph();
        ~Graph();
        Graph(const Graph&) = delete;
        Graph& operator=(const Graph&) = delete;

        static bool validate() noexcept;
        bool start(RE::Actor* player, const RE::BGSObjectInstance& item);
        Load advance();
        bool canDestroy() const noexcept;
        bool notify(const RE::BSFixedString& event);
        void setInt(const RE::BSFixedString& name, std::int32_t value);
        void setFloat(const RE::BSFixedString& name, float value);
        void update(float deltaSeconds);
        std::size_t takeEvents(Events& output);
        bool eventOverflow() const noexcept;
        const char* stage() const noexcept;

        RE::SimpleAnimationGraphManagerHolder* holder() const noexcept;
        RE::BSAnimationGraphManager* manager() const noexcept;
        RE::NiNode* bone(const RE::BSFixedString& name) const noexcept;
        bool place(const RE::NiTransform& weaponWorld) noexcept;

        struct IdleRoot
        {
            RE::BSFixedString name;
            std::uint8_t person{};
            std::uint64_t identifier{};
        };

        std::span<const IdleRoot> idleRoots() const noexcept;

    private:
        struct Impl;
        std::unique_ptr<Impl> _impl;
    };

    void logPlayerIdleRoots(const RE::Actor* player, std::uint32_t form, const char* context);
}
