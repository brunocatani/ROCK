#pragma once

#include "physics-interaction/weapon/secondary/NativeSecondaryActions.h"

#include <Windows.h>
#include <REL/Relocation.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>

#include "RE/Bethesda/BGSDefaultObjectManager.h"
#include "RE/Bethesda/BSAnimationGraph.h"
#include "RE/Bethesda/PlayerCharacter.h"
#include "RE/Bethesda/TESBoundObjects.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/core/RockRuntimeState.h"
#include "physics-interaction/input/NativeSecondaryTrigger.h"
#include "physics-interaction/native/NativeMemory.h"
#include "physics-interaction/weapon/native/NativeEquippedActionGraph.h"
#include "physics-interaction/weapon/native/NativeEquippedAnimationAudio.h"
#include "physics-interaction/weapon/native/NativeHandEquipment.h"
#include "physics-interaction/weapon/native/NativeInventoryHandSlots.h"
#include "physics-interaction/weapon/recoil/RecoilMath.h"
#include "physics-interaction/weapon/secondary/NativeSecondaryBoneBindings.h"

namespace rock::native_secondary_actions::detail
{
    using Graph = native_equipped_action_graph::Graph;
    using View = native_hand_equipment::EquippedView;
    using ManagerRef = RE::BSTSmartPointer<RE::BSAnimationGraphManager>;

    struct NativeKick
    {
        float duration{}, elapsed{}, distance{};
    };

    static_assert(sizeof(NativeKick) == 12);

    template <class F>
    F native(std::uintptr_t rva)
    {
        return reinterpret_cast<F>(REL::Offset(rva).address());
    }

    // The primary's draw clips run at this multiplier
    // (WeaponTransitionAnimationAcceleration).
    constexpr float kDrawAcceleration = 100.0f;
    // Backstop only, logged: a graph without weaponDraw stops accelerating.
    constexpr float kDrawBackstopSeconds = 1.0f;

    extern bool s_installed;
    // Physical hand of the index-1 weapon. Frame writer (update), read by
    // the native haptic queue hooks on the game's calling thread.
    extern std::atomic<bool> s_handLeft;
    extern std::atomic<bool> s_drawn; // Same writer/readers: index 1 equipped and drawn.

    inline const char* handName() noexcept { return s_handLeft.load(std::memory_order_relaxed) ? "left" : "right"; }

    // Refusal: condition/idle dumps of refused actions. Separate from
    // Lifecycle so a held trigger on a refused gun cannot suppress the
    // reload and draw events logged in the same second.
    enum class Trace : std::size_t
    {
        Action,
        Event,
        Lifecycle,
        Fire,
        Recoil,
        Input,
        Refusal
    };

        struct State
        {
            std::unique_ptr<Graph> graph;
            BoneBindings bindings;
            native_equipped_animation_audio::Channel audio;
            std::array<ManagerRef, 2> modelManagers;
            ManagerRef originalParent;
            RE::BGSObjectInstance item{ nullptr, nullptr };
            RE::NiPointer<RE::NiAVObject> model;
            std::uintptr_t data{};
            std::uint64_t frame{};
            DWORD thread{};
            bool retiring{}, failed{}, ready{}, reload{}, reloading{};
            // The private graph's equip draw, run at the primary's draw
            // acceleration until weaponDraw admits attacks.
            bool drawing{};
            float drawSeconds{};
            native_secondary_trigger::Intent trigger;
            std::uint32_t actions{}, events{}, shots{};
            std::uint32_t inputMask{ UINT32_MAX }, inputTraces{};
            const char* tracedStage{};
            NativeKick kick;
            bool kickActive{};
            RE::NiPointer<RE::NiNode> recoilNode;
            std::uint64_t recoilFrame{ UINT64_MAX };
            weapon_recoil_policy::Family recoilFamily{ weapon_recoil_policy::Family::Default };
            std::uint32_t recoilShots{}, recoilSamples{};
            bool rootsTraced{};
            // The owner of the part drives on this weapon's bones.
            std::uint64_t driveOwner{}, driveOwnerExpiresAfterFrame{};

            struct TraceWindow
            {
                std::uint64_t second{ UINT64_MAX };
                std::uint32_t count{}, suppressed{};
            };

            std::array<TraceWindow, 7> traces{};
        };

    inline bool trace(State& s, Trace channel, std::uint32_t limit = 8)
    {
        if (!logger::isDebugEnabled())
            return false;
        auto& window = s.traces[static_cast<std::size_t>(channel)];
        const auto second = GetTickCount64() / 1000;
        if (window.second != second) {
            if (window.suppressed)
                ROCK_LOG_DEBUG(Weapon,
                    "AKIMBO diagnostic sampling form={:08X} channel={} suppressed={} windowSeconds=1",
                    s.item.object ? s.item.object->formID : 0, static_cast<std::size_t>(channel), window.suppressed);
            window = { second, 0, 0 };
        }
        if (window.count < limit) {
            ++window.count;
            return true;
        }
        ++window.suppressed;
        return false;
    }

    inline State& state()
    {
        // No engine calls during DLL static destruction. Native I/O may
        // still be running then; normal frame retirement owns all cleanup.
        static auto* instance = new State();
        return *instance;
    }

        struct Context
        {
            State* state;
            RE::PlayerCharacter* player;
            bool shot{};
            RE::NiAVObject* muzzle{};
            bool prepared{};
            std::uint32_t managerReads{}, idleQueries{}, idleMatches{}, cacheReads{};
            bool recoil{};

            struct Query
            {
                RE::BSFixedString name;
                std::uint32_t id{ UINT32_MAX };
                double value{};
                bool accepted{};
                bool actorState{};
            };

            std::array<Query, 16> queries{};
            std::size_t queryCount{};

            struct IdleQuery
            {
                std::uint32_t candidate{}, selected{};
                std::size_t queryBegin{}, queryEnd{};
            };

            std::array<IdleQuery, 32> idles{};
            std::size_t idleCount{};
            bool traceReload{};
            // Equipment identity resolved once per synchronous native call.
            bool identityChecked{}, identityMatched{};
        };

    extern thread_local Context* t_context;

        struct Scope
        {
            Context* previous;
            native_inventory_hand_slots::Scope inventoryOwner;

            explicit Scope(Context& context) :
                previous(std::exchange(t_context, &context)), inventoryOwner(context.player)
            {}

            ~Scope() { t_context = previous; }
        };

        inline bool sameEquippedData(const State& s, const View& view)
        {
            return view.weapon && view.weapon == s.item.object && view.instance == s.item.instanceData.get() &&
                view.data == s.data;
        }

        inline bool same(const State& s, const View& view)
        {
            return sameEquippedData(s, view) && view.root == s.model.get();
        }

        class RecoilScope
        {
            State& _state;
            RE::PlayerCharacter* _player;
            NativeKick _primary{};
            std::uint8_t _flags{};
            bool _active{};

        public:
            explicit RecoilScope(State& s, RE::PlayerCharacter* player) : _state(s), _player(player)
            {
                if (!player || !native_memory::tryReadField(player, 0x8FC, _primary) ||
                    !native_memory::tryReadField(player, 0x12A4, _flags))
                    return;
                auto* bytes = reinterpret_cast<std::byte*>(player);
                if (!native_memory::tryWriteValue(reinterpret_cast<NativeKick*>(bytes + 0x8FC), s.kick))
                    return;
                const auto flags = static_cast<std::uint8_t>((_flags & ~2u) | (s.kickActive ? 2u : 0u));
                if (!native_memory::tryWriteValue(reinterpret_cast<std::uint8_t*>(bytes + 0x12A4), flags)) {
                    (void)native_memory::tryWriteValue(reinterpret_cast<NativeKick*>(bytes + 0x8FC), _primary);
                    return;
                }
                _active = true;
            }

            ~RecoilScope()
            {
                if (!_active)
                    return;
                std::uint8_t current{};
                const bool read = native_memory::tryReadField(_player, 0x8FC, _state.kick) &&
                    native_memory::tryReadField(_player, 0x12A4, current);
                _state.kickActive = read && (current & 2) != 0;
                auto* bytes = reinterpret_cast<std::byte*>(_player);
                const auto restoreFlags = static_cast<std::uint8_t>((read ? current : _flags) & ~2u) | (_flags & 2u);
                const bool restored =
                    native_memory::tryWriteValue(reinterpret_cast<NativeKick*>(bytes + 0x8FC), _primary) &&
                    native_memory::tryWriteValue(reinterpret_cast<std::uint8_t*>(bytes + 0x12A4),
                        static_cast<std::uint8_t>(restoreFlags));
                if (!read || !restored)
                    ROCK_LOG_ERROR(Weapon, "AKIMBO native recoil record restore failed read={} restored={}", read,
                        restored);
            }

            explicit operator bool() const { return _active; }

            RecoilScope(const RecoilScope&) = delete;
            RecoilScope& operator=(const RecoilScope&) = delete;
        };

    [[nodiscard]] inline std::uint32_t loaded(const View& view)
    {
        std::uint32_t value{};
        return view.data && native_memory::tryReadField(reinterpret_cast<void*>(view.data), 0x18, value) ? value : 0;
    }

    // Implemented in NativeSecondaryActionHooks.cpp
    [[nodiscard]] bool validContext();
    void releaseModelGraphs(State& s, bool restore);
    [[nodiscard]] bool isolateModelGraphs(State& s);
    [[nodiscard]] bool dispatch(State& s, RE::DEFAULT_OBJECT object, bool conditional = false);
    void attackState(State& s, std::uint32_t value);
    void endAttack(State& s, const char* reason);
    [[nodiscard]] bool emptyTrigger(State& s);
    void drain(State& s, bool effects);
    void cancel(State& s, const char* reason);
    [[nodiscard]] bool syncEquipmentAndRetire(State& s, const runtime_state::RuntimeFrameSnapshot& frame,
        const View& view, bool handLeft);
}
