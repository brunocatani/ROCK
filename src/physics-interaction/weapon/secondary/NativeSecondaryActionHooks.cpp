// Native FO4VR action hooks, call-site verification, and private graph dispatch/drain
// for the second equipped weapon (equipment index 1).
#include "physics-interaction/weapon/secondary/NativeSecondaryActionsInternal.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <intrin.h>

#include <RPS/Runtime/HookChain.h>
#include "RockConfig.h"
#include "physics-interaction/input/InputRemapRuntime.h"
#include "physics-interaction/native/EntryTrampolineHook.h"
#include "physics-interaction/native/NativeCodeBytes.h"
#include "rock_support/Fo4VrRuntime.h"

namespace rock::native_secondary_actions
{
    using namespace detail;

    namespace
    {
        using GetManager = bool (*)(void*, ManagerRef*);
        using IdleRoots = bool (*)(void*, RE::Actor*, RE::BSScrapArray<void*>*);
        using DefaultWeapon = std::uint32_t* (*)(RE::Actor*, std::uint32_t*, RE::BGSObjectInstance*);
        using PrepareShot = bool (*)(void*);
        using Muzzle = RE::NiAVObject* (*)(RE::Actor*, std::uint32_t);
        using ModelInt = bool (*)(void*, std::uint32_t, const RE::BSFixedString*, int);
        using Pulse = void (*)(std::uint32_t, float, float);
        using Pattern = void (*)(std::uint32_t, float, float, std::uint32_t, std::uint32_t);
        using SetLoaded = void (*)(void*, std::uint32_t, std::uint32_t);
        using SelectIdle = RE::TESForm* (*)(RE::TESForm*, void*, void*);
        GetManager s_getManager{};
        IdleRoots s_idleRoots{};
        DefaultWeapon s_defaultWeapon{};
        PrepareShot s_prepareShot{};
        Muzzle s_muzzle{};
        ModelInt s_modelInt{};
        Pulse s_pulse{};
        Pattern s_pattern{};
        SetLoaded s_setLoaded{};
        SelectIdle s_selectIdle{};

        // A function ROCK calls: its prologue, or another plugin's detour at the entry.
        using native_code::entryIsNativeOrDetoured;

        // A patched call and what it reached: the native function or another
        // plugin's detour. Filled before the call is patched, then read-only.
        struct CallSite
        {
            std::uintptr_t address{};
            std::uintptr_t callee{};
        };

        // The callee of the patched call that entered the hook; the native
        // function for a direct call from ROCK.
        template <class F, std::size_t N>
        F calleeAt(const std::array<CallSite, N>& sites, void* returnAddress, std::uintptr_t nativeRva) noexcept
        {
            const auto at = reinterpret_cast<std::uintptr_t>(returnAddress) - 5;
            for (const auto& site : sites)
                if (site.address == at && site.callee)
                    return reinterpret_cast<F>(site.callee);
            return reinterpret_cast<F>(REL::Offset(nativeRva).address());
        }

        // Resolves each call against its native target and records what it reached.
        template <std::size_t N>
        bool resolveCalls(const std::array<std::uintptr_t, N>& calls, const std::array<std::uintptr_t, N>& targets,
            std::array<CallSite, N>& sites, std::array<std::array<std::uint8_t, 5>, N>& before) noexcept
        {
            for (std::size_t i = 0; i < N; ++i) {
                const auto address = REL::Offset(calls[i]).address();
                const auto resolved =
                    RPS::Runtime::HookChain::resolveCall(address, REL::Offset(targets[i]).address());
                if (!resolved)
                    return false;
                if (resolved.foreign())
                    ROCK_LOG_INFO(Init, "AKIMBO call at {:#x} already hooked by {}; ROCK calls through it", calls[i],
                        resolved.owner);
                sites[i] = { address, resolved.callee };
                std::memcpy(before[i].data(), reinterpret_cast<const void*>(address), 5);
            }
            return true;
        }

        std::array<CallSite, 4> s_recoilSites{};
        std::array<CallSite, 6> s_cacheSites{};
        // What each variable getter slot held: the native getter or another plugin's.
        template <std::uintptr_t Rva>
        std::uintptr_t s_queryCallee = 0;

        // Set only while one actor-level variable getter is re-run against the
        // player's own AIProcess cache (see variableQuery).
        thread_local bool t_actorVariableLookup{};

        void* recoilAim(RE::Actor* actor, std::uint32_t index)
        {
            if (t_context && actor == t_context->player && (t_context->shot || t_context->recoil)) {
                if (!validContext())
                    return nullptr;
                index = 1;
            }
            return calleeAt<void* (*)(RE::Actor*, std::uint32_t)>(s_recoilSites, _ReturnAddress(), 0xE526A0)(
                actor, index);
        }

        void startRecoil(RE::PlayerCharacter* player)
        {
            const auto original =
                calleeAt<void (*)(RE::PlayerCharacter*)>(s_recoilSites, _ReturnAddress(), 0xEF96B0);
            if (!t_context || !t_context->shot || player != t_context->player) {
                original(player);
                return;
            }
            if (!validContext())
                return;
            auto& s = *t_context->state;
            NativeKick primaryBefore{}, primaryAfter{};
            std::uint8_t flagsBefore{}, flagsAfter{};
            const bool before = native_memory::tryReadField(player, 0x8FC, primaryBefore) &&
                native_memory::tryReadField(player, 0x12A4, flagsBefore);
            {
                RecoilScope record(s, player);
                if (!record) {
                    ROCK_LOG_SAMPLE_WARN(Weapon, 1000, "AKIMBO secondary recoil record unavailable");
                    return;
                }
                original(player);
            }
            const bool primaryPreserved = before && native_memory::tryReadField(player, 0x8FC, primaryAfter) &&
                native_memory::tryReadField(player, 0x12A4, flagsAfter) &&
                std::memcmp(&primaryBefore, &primaryAfter, sizeof(NativeKick)) == 0 &&
                ((flagsBefore ^ flagsAfter) & 2) == 0;
            ++s.recoilShots;
            if (trace(s, Trace::Recoil) || !primaryPreserved)
                ROCK_LOG_INFO(Weapon,
                    "AKIMBO native recoil shot form={:08X} index=1 duration={} distance={} active={} "
                    "primaryPreserved={} primaryElapsed={}->{} sequence={}",
                    s.item.object->formID, s.kick.duration, s.kick.distance, s.kickActive, primaryPreserved,
                    primaryBefore.elapsed, primaryAfter.elapsed, s.recoilShots);
            if (!primaryPreserved)
                ROCK_LOG_ERROR(Weapon, "AKIMBO secondary recoil changed primary native state form={:08X}",
                    s.item.object->formID);
        }

        bool installRecoilCalls()
        {
            constexpr std::array<std::uintptr_t, 4> calls{ 0x333E26, 0xEF96DC, 0xEFD0D0, 0xEFD1E7 };
            constexpr std::array<std::uintptr_t, 4> targets{ 0xEF96B0, 0xE526A0, 0xE526A0, 0xE526A0 };
            std::array<std::array<std::uint8_t, 5>, 4> originals{};
            if (!resolveCalls(calls, targets, s_recoilSites, originals))
                return false;
            const std::array<std::uintptr_t, 4> hooks{ reinterpret_cast<std::uintptr_t>(&startRecoil),
                reinterpret_cast<std::uintptr_t>(&recoilAim), reinterpret_cast<std::uintptr_t>(&recoilAim),
                reinterpret_cast<std::uintptr_t>(&recoilAim) };
            try {
                auto& trampoline = F4SE::GetTrampoline();
                if (trampoline.free_size() < 64)
                    return false;
                for (std::size_t i = 0; i < calls.size(); ++i) {
                    const auto address = REL::Offset(calls[i]).address();
                    (void)trampoline.write_call<5>(address, hooks[i]);
                    std::array<std::uint8_t, 5> call{};
                    std::array<std::uint8_t, 14> relay{};
                    std::int32_t displacement{};
                    std::uintptr_t destination{};
                    bool valid = native_memory::guardedCopyFromMemory(reinterpret_cast<void*>(address), call.data(),
                                     call.size()) &&
                        call[0] == 0xE8;
                    std::memcpy(&displacement, call.data() + 1, 4);
                    valid = valid &&
                        native_memory::guardedCopyFromMemory(reinterpret_cast<void*>(address + 5 + displacement),
                            relay.data(), relay.size());
                    std::memcpy(&destination, relay.data() + 6, 8);
                    constexpr std::array<std::uint8_t, 6> jump{ 0xFF, 0x25, 0, 0, 0, 0 };
                    if (!valid || std::memcmp(relay.data(), jump.data(), jump.size()) || destination != hooks[i])
                        throw std::runtime_error("native recoil call redirect failed");
                }
                if (!FlushInstructionCache(GetCurrentProcess(), nullptr, 0))
                    throw std::runtime_error("native recoil instruction cache failed");
                return true;
            } catch (...) {
                for (std::size_t i = 0; i < calls.size(); ++i)
                    REL::safe_write(REL::Offset(calls[i]).address(), originals[i].data(), originals[i].size());
                FlushInstructionCache(GetCurrentProcess(), nullptr, 0);
                return false;
            }
        }

        bool getManager(void* holder, ManagerRef* out)
        {
            if (t_context && holder == static_cast<RE::IAnimationGraphManagerHolder*>(t_context->player) && out) {
                if (!validContext()) {
                    out->reset();
                    return false;
                }
                ++t_context->managerReads;
                *out = t_context->state->graph->holder()->animationGraphManager;
                return bool(*out);
            }
            return s_getManager(holder, out);
        }

        RE::BSAnimationGraphVariableCache* variableCache(void* process)
        {
            if (t_context && !t_actorVariableLookup && process == t_context->player->currentProcess) {
                if (!validContext())
                    return nullptr;
                auto* manager = t_context->state->graph->manager();
                if (!manager || manager->activeGraph >= manager->graph.size() ||
                    manager->variableCache.graphToCacheFor != manager->graph[manager->activeGraph] ||
                    !manager->variableCache.lock || manager->variableCache.variableQuickLookup.empty())
                    return nullptr;
                ++t_context->cacheReads;
                return &manager->variableCache;
            }
            return calleeAt<RE::BSAnimationGraphVariableCache* (*)(void*)>(s_cacheSites, _ReturnAddress(), 0xEC5590)(
                process);
        }

        template <std::uintptr_t Rva, class Key, class Value>
        bool variableQuery(void* holder, Key key, Value* output)
        {
            const auto original = reinterpret_cast<bool (*)(void*, Key, Value*)>(
                s_queryCallee<Rva> ? s_queryCallee<Rva> : REL::Offset(Rva).address());
            bool accepted = original(holder, key, output);
            const bool player =
                t_context && holder == static_cast<RE::IAnimationGraphManagerHolder*>(t_context->player);
            bool actorState = false;
            if (!accepted && player && validContext()) {
                // Actor getters read AIProcess+8 -> +268, the player's own
                // graph cache. The private weapon graph does not define every
                // actor-level variable native conditions read: a left reload
                // idle requires isReloading, which only the actor cache
                // answers (verified: 18:48 reloads selected 000BDDA6 with
                // isReloading from the actor; without this, nothing selects).
                // Weapon variables still come from this hand's graph first.
                // isReloading itself is this hand's reload, not the player
                // graph's: that one is the first weapon's, and refused this
                // hand's reload until the first weapon's had ended.
                if constexpr (!std::is_integral_v<Key>) {
                    static const RE::BSFixedString isReloading{ "isReloading" };
                    if (key && *key == isReloading && output) {
                        *output = static_cast<Value>(t_context->state->reloading);
                        accepted = true;
                    }
                }
                if (!accepted) {
                    struct ActorVariableLookupScope
                    {
                        bool previous;
                        ActorVariableLookupScope() noexcept : previous(t_actorVariableLookup)
                        {
                            t_actorVariableLookup = true;
                        }
                        ~ActorVariableLookupScope() { t_actorVariableLookup = previous; }
                    };
                    const ActorVariableLookupScope lookupScope;
                    accepted = original(holder, key, output);
                }
                actorState = accepted;
            }
            if (player && t_context->queryCount < t_context->queries.size()) {
                auto& query = t_context->queries[t_context->queryCount++];
                if constexpr (std::is_integral_v<Key>)
                    query.id = key;
                else if (key)
                    query.name = *key;
                query.accepted = accepted;
                query.actorState = actorState;
                if (accepted && output)
                    query.value = static_cast<double>(*output);
            }
            return accepted;
        }

        RE::TESForm* selectIdle(RE::TESForm* candidate, void* conditions, void* history)
        {
            // Trace the native decision tree without changing its conditions,
            // cooldown list or result. Keep the complete parent/child query
            // spans for a rejected reload, including non-variable conditions.
            auto* context = t_context;
            Context::IdleQuery* query = nullptr;
            if (context && context->traceReload && context->idleCount < context->idles.size()) {
                query = &context->idles[context->idleCount++];
                query->candidate = candidate ? candidate->formID : 0;
                query->queryBegin = context->queryCount;
            }
            auto* result = s_selectIdle(candidate, conditions, history);
            if (query) {
                query->selected = result ? result->formID : 0;
                query->queryEnd = context->queryCount;
            }
            return result;
        }

        bool installVariableQueryTrace()
        {
            constexpr std::array<std::uintptr_t, 6> originals{ 0xE15290, 0xE152F0, 0xE15350, 0xE15230, 0xE151D0,
                0xE15170 };
            const std::array<std::uintptr_t, 6> hooks{ reinterpret_cast<std::uintptr_t>(
                                                           &variableQuery<0xE15290, std::uint32_t, float>),
                reinterpret_cast<std::uintptr_t>(&variableQuery<0xE152F0, std::uint32_t, bool>),
                reinterpret_cast<std::uintptr_t>(&variableQuery<0xE15350, std::uint32_t, std::int32_t>),
                reinterpret_cast<std::uintptr_t>(&variableQuery<0xE15230, const RE::BSFixedString*, float>),
                reinterpret_cast<std::uintptr_t>(&variableQuery<0xE151D0, const RE::BSFixedString*, std::int32_t>),
                reinterpret_cast<std::uintptr_t>(&variableQuery<0xE15170, const RE::BSFixedString*, bool>) };
            // Each slot holds the native getter or another plugin's; the trace
            // calls through whichever is there.
            const auto table = REL::Offset(0x2D819C8).address() + 0x80;
            std::array<std::uintptr_t, originals.size()> previous{};
            for (std::size_t i = 0; i < originals.size(); ++i) {
                const auto resolved =
                    RPS::Runtime::HookChain::resolveSlot(table + i * 8, REL::Offset(originals[i]).address());
                if (!resolved)
                    return false;
                if (resolved.foreign())
                    ROCK_LOG_INFO(Init, "AKIMBO variable getter slot {} already replaced by {}; ROCK calls through it",
                        i, resolved.owner);
                previous[i] = resolved.callee;
            }
            s_queryCallee<0xE15290> = previous[0];
            s_queryCallee<0xE152F0> = previous[1];
            s_queryCallee<0xE15350> = previous[2];
            s_queryCallee<0xE15230> = previous[3];
            s_queryCallee<0xE151D0> = previous[4];
            s_queryCallee<0xE15170> = previous[5];
            for (std::size_t i = 0; i < hooks.size(); ++i) {
                REL::safe_write(table + i * 8, hooks[i]);
                std::uintptr_t value{};
                if (!native_memory::tryReadValue(reinterpret_cast<const std::uintptr_t*>(table + i * 8), value) ||
                    value != hooks[i]) {
                    for (std::size_t j = 0; j <= i; ++j)
                        REL::safe_write(table + j * 8, previous[j]);
                    return false;
                }
            }
            return true;
        }

        bool installVariableCacheCalls()
        {
            // Actor's six variable getters bypass GetAnimationGraphManagerImpl
            // and read AIProcess+8 -> +268 directly. Native graph activation
            // builds the SAME named/fixed-ID cache on our private manager.
            constexpr std::array<std::uintptr_t, 6> calls{ 0xE1518C, 0xE151EC, 0xE1524C, 0xE152AB, 0xE1530B, 0xE1536B };
            std::array<std::array<std::uint8_t, 5>, calls.size()> originals{};
            std::array<std::uintptr_t, calls.size()> targets{};
            targets.fill(0xEC5590);
            if (!resolveCalls(calls, targets, s_cacheSites, originals))
                return false;
            std::size_t patched = 0;
            try {
                auto& trampoline = F4SE::GetTrampoline();
                if (trampoline.free_size() < calls.size() * 14)
                    return false;
                for (std::size_t i = 0; i < calls.size(); ++i) {
                    const auto address = REL::Offset(calls[i]).address();
                    ++patched;
                    (void)trampoline.write_call<5>(address, &variableCache);
                    std::array<std::uint8_t, 5> call{};
                    std::array<std::uint8_t, 14> relay{};
                    std::int32_t displacement{};
                    std::uintptr_t destination{};
                    bool valid = native_memory::guardedCopyFromMemory(reinterpret_cast<void*>(address), call.data(),
                                     call.size()) &&
                        call[0] == 0xE8;
                    std::memcpy(&displacement, call.data() + 1, 4);
                    valid = valid &&
                        native_memory::guardedCopyFromMemory(reinterpret_cast<void*>(address + 5 + displacement),
                            relay.data(), relay.size());
                    std::memcpy(&destination, relay.data() + 6, 8);
                    constexpr std::array<std::uint8_t, 6> jump{ 0xFF, 0x25, 0, 0, 0, 0 };
                    if (!valid || std::memcmp(relay.data(), jump.data(), jump.size()) ||
                        destination != reinterpret_cast<std::uintptr_t>(&variableCache))
                        throw std::runtime_error("native variable cache redirect failed");
                }
                if (!FlushInstructionCache(GetCurrentProcess(), nullptr, 0))
                    throw std::runtime_error("native variable cache instruction flush failed");
                return true;
            } catch (...) {
                for (std::size_t i = 0; i < patched; ++i)
                    REL::safe_write(REL::Offset(calls[i]).address(), originals[i].data(), originals[i].size());
                FlushInstructionCache(GetCurrentProcess(), nullptr, 0);
                return false;
            }
        }

        // Diagnostic: per primary weapon identity, the idle roots the native
        // collector returns for the player's own (right-hand) actions and the

        bool idleRoots(void* database, RE::Actor* actor, RE::BSScrapArray<void*>* out)
        {
            if (!t_context || actor != t_context->player || !out)
                return s_idleRoots(database, actor, out);
            if (!validContext())
                return false;
            ++t_context->idleQueries;
            // Native 595C50 still adds the race/base root after this collector.
            // The roots come from this hand's own weapon subgraph request in
            // stored order; none enter the player's primary list.
            const bool traceRoots = !t_context->state->rootsTraced;
            t_context->state->rootsTraced = true;
            for (const auto& entry : t_context->state->graph->idleRoots()) {
                // Native EC5C80 copies each root name and rewrites it through
                // the global behavior alias table (2BB10) before the idle
                // database lookup. Wrapping behaviors (Tactical Reload's
                // Pistol_GunWrappingBehavior) are not idle-database roots; only
                // the aliased name is.
                RE::BSFixedString name{ entry.name };
                native<bool (*)(RE::BSFixedString*)>(0x2BB10)(&name);
                auto* root = native<void* (*)(void*, const char*)>(0x595760)(database, name.c_str());
                if (traceRoots)
                    ROCK_LOG_INFO(Animation,
                        "AKIMBO idle root lookup form={:08X} name='{}' aliased='{}' resolved={:#x}",
                        t_context->state->item.object->formID, entry.name.c_str(), name.c_str(),
                        reinterpret_cast<std::uintptr_t>(root));
                if (root && std::find(out->begin(), out->end(), root) == out->end()) {
                    out->push_back(root);
                    ++t_context->idleMatches;
                }
            }
            return !out->empty();
        }

        std::uint32_t* defaultWeapon(RE::Actor* actor, std::uint32_t* index, RE::BGSObjectInstance* item)
        {
            if (!t_context || actor != t_context->player || !index || !item)
                return s_defaultWeapon(actor, index, item);
            if (!validContext()) {
                *item = RE::BGSObjectInstance{ nullptr, nullptr };
                *index = UINT32_MAX;
                return index;
            }
            native<RE::BGSObjectInstance* (*)(RE::Actor*, RE::BGSObjectInstance*, std::uint32_t)>(
                0xE50DA0)(actor, item, 1);
            *index = 1;
            return index;
        }

        bool prepareShot(void* launch)
        {
            // The native player path chooses the indexed muzzle, but then aims
            // toward the PRIMARY controller's target. Keep native origin/cell
            // preparation and use this gun's muzzle direction for index one.
            if (t_context && t_context->shot && !validContext())
                return false;
            const bool result = s_prepareShot(launch);
            if (!result || !validContext() || !t_context->shot)
                return result;
            RE::Actor* actor{};
            std::uint32_t index{};
            if (!native_memory::tryReadField(launch, 0x20, actor) || actor != t_context->player ||
                !native_memory::tryReadField(launch, 0x48, index) || index != 1)
                return result;
            auto* muzzle = native<RE::NiAVObject* (*)(RE::Actor*, std::uint32_t)>(0xDE85F0)(actor, 1);
            if (!muzzle) {
                ROCK_LOG_SAMPLE_WARN(Weapon, 1000, "AKIMBO second weapon shot rejected: native muzzle unavailable");
                return false;
            }
            // Native 104F661/104F70F read muzzle+80: stored ROW one.
            // Use ROCK's established stored-basis conversion, never column one.
            const auto direction =
                transform_math::rotateLocalVectorToWorld(muzzle->world.rotate, RE::NiPoint3{ 0, 1, 0 });
            float heading{}, pitch{};
            if (!std::isfinite(direction.x) || !std::isfinite(direction.y) || !std::isfinite(direction.z))
                return false;
            native<void (*)(const RE::NiPoint3*, float*, float*)>(0x113A6D0)(&direction, &heading, &pitch);
            const bool prepared = std::isfinite(heading) && std::isfinite(pitch) &&
                native_memory::tryWriteValue(reinterpret_cast<float*>(static_cast<std::byte*>(launch) + 0x4C),
                    heading) &&
                native_memory::tryWriteValue(reinterpret_cast<float*>(static_cast<std::byte*>(launch) + 0x50), pitch);
            t_context->prepared = prepared;
            return prepared;
        }

        RE::NiAVObject* muzzle(RE::Actor* actor, std::uint32_t index)
        {
            if (t_context && t_context->shot && actor == t_context->player && index == 1)
                return validContext() ? t_context->muzzle : nullptr;
            return s_muzzle(actor, index);
        }

        bool modelInt(void* biped, std::uint32_t slot, const RE::BSFixedString* name, int value)
        {
            if (t_context && !validContext())
                return false;
            if (validContext() && slot == 0x29 && name &&
                (biped == native_hand_equipment::playerBiped(true) ||
                    biped == native_hand_equipment::playerBiped(false))) {
                slot = native<std::uint32_t (*)(RE::Actor*, RE::TESBoundObject*, std::uint32_t)>(
                    0x1CAFC0)(t_context->player, static_cast<RE::TESObjectWEAP*>(t_context->state->item.object), 1);
                if (slot >= 44)
                    return false;
                if (*name == RE::BSFixedString("iWeaponCharge"))
                    value = static_cast<int>(native<std::uint32_t (*)(void*, std::uint32_t)>(
                        0xEC48C0)(t_context->player->currentProcess, 1));
                t_context->state->graph->setInt(*name, value);
            } else if (s_installed && slot == 0x29 && name && *name == RE::BSFixedString("iWeaponCharge") &&
                native_hand_equipment::hasSecondaryGun() &&
                (biped == native_hand_equipment::playerBiped(true) ||
                    biped == native_hand_equipment::playerBiped(false))) {
                if (auto* player = f4vr::getPlayer(); player && player->currentProcess)
                    value = static_cast<int>(
                        native<std::uint32_t (*)(void*, std::uint32_t)>(0xEC48C0)(player->currentProcess, 0));
            }
            return s_modelInt(biped, slot, name, value);
        }

        // 1BA9BF0/1BA9D20 only queue a pulse per native controller index
        // (+0x50 records at 145BBCA08); another thread plays it later, so the
        // physical hand must be chosen here, not at the OpenVR call. Player
        // +0x8D0 holds the native offhand (left) index; native left-handed
        // mode is forced off.
        std::uint32_t pulseHand(std::uint32_t hand)
        {
            auto* player = s_installed ? f4vr::getPlayer() : nullptr;
            std::uint32_t left{};
            if (!player || !native_memory::tryReadField(player, 0x8D0, left) || left > 1)
                return hand;
            const std::uint32_t right = 1 - left;
            const bool secondaryLeft = s_handLeft.load(std::memory_order_relaxed);
            if (validContext() && t_context->shot)
                return secondaryLeft ? left : right;
            // The second weapon holds the right hand, so the primary fires
            // from the left: its pulses, queued for the native primary
            // (right) index, belong to the left hand. Input's OpenVR retarget
            // stands down in this layout.
            if (!secondaryLeft && hand == right && s_drawn.load(std::memory_order_relaxed) &&
                input_remap_runtime::publishedWeaponTriggerRouting().leftFiring)
                return left;
            return hand;
        }

        void pulse(std::uint32_t hand, float duration, float strength)
        {
            if (t_context && t_context->shot && !validContext())
                return;
            s_pulse(pulseHand(hand), duration, strength);
        }

        void pattern(std::uint32_t hand, float duration, float strength, std::uint32_t interval, std::uint32_t count)
        {
            if (t_context && t_context->shot && !validContext())
                return;
            s_pattern(pulseHand(hand), duration, strength, interval, count);
        }

        const RE::TESObjectWEAP::InstanceData* weaponData(const RE::BGSObjectInstance& item)
        {
            if (!item.object || !item.object->IsWeapon())
                return nullptr;
            const auto* data = item.instanceData
                ? static_cast<const RE::TESObjectWEAP::InstanceData*>(item.instanceData.get())
                : &static_cast<const RE::TESObjectWEAP*>(item.object)->weaponData;
            return data->type == RE::WEAPON_TYPE::kGun ? data : nullptr;
        }

        void setLoaded(void* process, std::uint32_t index, std::uint32_t amount)
        {
            auto* player = s_installed ? f4vr::getPlayer() : nullptr;
            if (player && process == player->currentProcess && index < 2) {
                RE::BGSObjectInstance item{ nullptr, nullptr }, other{ nullptr, nullptr };
                const auto read =
                    native<RE::BGSObjectInstance* (*)(RE::Actor*, RE::BGSObjectInstance*, std::uint32_t)>(0xE50DA0);
                read(player, &item, index);
                read(player, &other, 1 - index);
                const auto* data = weaponData(item);
                const auto* otherData = weaponData(other);
                // FO4's ordinary ammo inventory count includes loaded rounds.
                // Native EC4B90 is the single indexed loaded-count setter used
                // by equip, reload and shooting. A refill cannot allocate rounds
                // already owned by the other loaded magazine. Charged ammo has
                // native per-item health accounting and is not a round count.
                if (data && otherData && data->ammo && data->ammo == otherData->ammo && data->ammo->data.health == 0 &&
                    native<bool (*)(RE::Actor*, const RE::BGSObjectInstance*)>(0xE4EF20)(player, &item)) {
                    const auto current = native<std::uint32_t (*)(void*, std::uint32_t)>(0xEC48C0)(process, index);
                    if (amount > current) {
                        const auto reserved =
                            native<std::uint32_t (*)(void*, std::uint32_t)>(0xEC48C0)(process, 1 - index);
                        const auto total =
                            native<int (*)(RE::TESObjectREFR*, RE::TESBoundObject*)>(0x3E3750)(player, data->ammo);
                        const auto available = total > 0 && static_cast<std::uint32_t>(total) > reserved
                            ? static_cast<std::uint32_t>(total) - reserved
                            : 0;
                        amount = (std::min)(amount, available);
                    }
                }
            }
            s_setLoaded(process, index, amount);
        }

        struct Action
        {
            alignas(16) std::array<std::byte, 0x60> data{};

            explicit Action(RE::PlayerCharacter* player, RE::TESForm* form)
            {
                // 1715E0, E5AD50 and 1016D20 agree on this stack-owned native
                // ActionInput/TESActionData layout. Priority Try is synchronous.
                native<void* (*)(void*, int, RE::Actor*, RE::TESForm*, RE::TESObjectREFR*, std::uint32_t)>(
                    0x1715E0)(data.data(), 2, player, form, nullptr, 1);
                new (data.data() + 0x28) RE::BSFixedString();
                new (data.data() + 0x30) RE::BSFixedString();
                *reinterpret_cast<std::uintptr_t*>(data.data()) = REL::Offset(0x2C80B98).address();
            }

            ~Action()
            {
                reinterpret_cast<RE::BSFixedString*>(data.data() + 0x30)->~BSFixedString();
                reinterpret_cast<RE::BSFixedString*>(data.data() + 0x28)->~BSFixedString();
                native<void (*)(void*)>(0x1714D0)(data.data());
            }

            const RE::BSFixedString& event() const
            {
                return *reinterpret_cast<const RE::BSFixedString*>(data.data() + 0x28);
            }
        };

    }

    namespace detail
    {
        void releaseModelGraphs(State& s, bool restore)
        {
            for (auto& manager : s.modelManagers)
                if (manager) {
                    if (s.graph && s.graph->manager())
                        native<void (*)(RE::BSAnimationGraphManager*, ManagerRef*)>(
                            0x16906A0)(s.graph->manager(), &manager);
                    if (restore && s.originalParent)
                        native<void (*)(RE::BSAnimationGraphManager*, ManagerRef*, bool)>(
                            0x1690440)(s.originalParent.get(), &manager, true);
                    manager.reset();
                }
            s.originalParent.reset();
        }

        bool isolateModelGraphs(State& s)
        {
            auto* player = f4vr::getPlayer();
            ManagerRef parent;
            if (!s_getManager(static_cast<RE::IAnimationGraphManagerHolder*>(player), &parent) || !parent)
                return false;
            const auto slot = native<std::uint32_t (*)(RE::Actor*, RE::TESBoundObject*, std::uint32_t)>(
                0x1CAFC0)(player, static_cast<RE::TESObjectWEAP*>(s.item.object), 1);
            if (slot >= 44)
                return false;
            if (s.originalParent && s.originalParent != parent)
                releaseModelGraphs(s, false);
            s.originalParent = parent;
            for (std::size_t view = 0; view < 2; ++view) {
                const auto* biped = native_hand_equipment::playerBiped(view == 0);
                if (!biped)
                    continue;
                const auto* record = static_cast<const std::byte*>(biped) + slot * 0x58;
                RE::TESBoundObject* form{};
                RE::TBO_InstanceData* instance{};
                void* holder{};
                if (!native_memory::tryReadField(record, 0x10, form) || form != s.item.object ||
                    !native_memory::tryReadField(record, 0x18, instance) || instance != s.item.instanceData.get() ||
                    !native_memory::tryReadField(record, 0x50, holder))
                    return false;
                ManagerRef manager;
                if (holder) {
                    std::uintptr_t vtable{};
                    if (!native_memory::tryReadField(holder, 0, vtable) || vtable != REL::Offset(0x2D3A8D8).address())
                        return false;
                    native<bool (*)(void*, ManagerRef*)>(0x812EA0)(holder, &manager);
                }
                if (view == 1 && manager && manager == s.modelManagers[0])
                    continue;
                if (manager == s.modelManagers[view]) {
                    // Rebuilding the other hand can register this unchanged
                    // native model manager with the actor again. Identity is
                    // not proof of exclusive event ownership. The native
                    // detach lookup is allocation-free when it is absent.
                    if (manager &&
                        native<bool (*)(RE::BSAnimationGraphManager*, ManagerRef*)>(
                            0x16906A0)(parent.get(), &manager)) {
                        native<void (*)(RE::BSAnimationGraphManager*, ManagerRef*, bool)>(
                            0x1690440)(s.graph->manager(), &manager, true);
                        ROCK_LOG_SAMPLE_INFO(Animation, 1000,
                            "AKIMBO model graph reattachment isolated form={:08X} view={} manager={:#x}",
                            s.item.object->formID, view, reinterpret_cast<std::uintptr_t>(manager.get()));
                    }
                    continue;
                }
                if (s.modelManagers[view])
                    native<void (*)(RE::BSAnimationGraphManager*, ManagerRef*)>(
                        0x16906A0)(s.graph->manager(), &s.modelManagers[view]);
                s.modelManagers[view] = manager;
                if (!manager)
                    continue; // A native model graph is optional.
                native<void (*)(RE::BSAnimationGraphManager*, ManagerRef*)>(
                    0x16906A0)(parent.get(), &s.modelManagers[view]);
                native<void (*)(RE::BSAnimationGraphManager*, ManagerRef*, bool)>(
                    0x1690440)(s.graph->manager(), &s.modelManagers[view], true);
                ROCK_LOG_INFO(Animation,
                    "AKIMBO model graph isolated form={:08X} view={} manager={:#x} oldParent={:#x} newParent={:#x}",
                    s.item.object->formID, view, reinterpret_cast<std::uintptr_t>(manager.get()),
                    reinterpret_cast<std::uintptr_t>(parent.get()),
                    reinterpret_cast<std::uintptr_t>(s.graph->manager()));
            }
            return true;
        }

        bool validContext()
        {
            if (!s_installed || !t_context || t_context->player != f4vr::getPlayer() || !t_context->state->ready ||
                t_context->state->thread != GetCurrentThreadId())
                return false;
            // A scope spans one synchronous native action, shot, reload or
            // recoil call, and ROCK never equips inside it. Every hooked lookup
            // in that call (variable getters fire dozens of times) shares the
            // identity resolved at its first lookup instead of re-reading the
            // equipment and biped records through guarded page queries.
            if (!t_context->identityChecked) {
                t_context->identityMatched = same(*t_context->state, native_hand_equipment::equippedViews()[1]);
                t_context->identityChecked = true;
            }
            return t_context->identityMatched;
        }

        // EF96B0 and EFD1C0 share only these three scalar fields and bit 1.

        bool dispatch(State& s, RE::DEFAULT_OBJECT object, bool conditional)
        {
            auto* player = f4vr::getPlayer();
            auto* defaults = RE::BGSDefaultObjectManager::GetSingleton();
            auto* form = defaults ? defaults->GetDefaultObject(object) : nullptr;
            if (!player || !form || !same(s, native_hand_equipment::equippedViews()[1]))
                return false;
            Context context{ &s, player };
            Scope scope{ context };
            // Condition and idle-selection traces cover reloads and every
            // refused action (rate-limited below), so a rejected attack
            // reports the variable or idle that refused it.
            context.traceReload = true;
            Action action{ player, form };
            const bool accepted = native<bool (*)(void*)>(0xF9BEF0)(action.data.data());
            ++s.actions;
            if (accepted || trace(s, Trace::Action))
                ROCK_LOG_INFO(Weapon,
                    "AKIMBO native action form={:08X} hand={} action={} event='{}' accepted={} actualIndex=1 "
                    "managerReads={} idleQueries={} idleMatches={} cacheReads={} conditional={} attempt={}",
                    s.item.object->formID, handName(), std::to_underlying(object), action.event().c_str(), accepted,
                    context.managerReads, context.idleQueries, context.idleMatches, context.cacheReads, conditional,
                    s.actions);
            if ((object == RE::DEFAULT_OBJECT::kActionReload || !accepted) &&
                (accepted || trace(s, Trace::Refusal, 2))) {
                for (std::size_t i = 0; i < context.queryCount; ++i) {
                    const auto& query = context.queries[i];
                    ROCK_LOG_DEBUG(Animation,
                        "AKIMBO action condition form={:08X} action={} attempt={} name='{}' id={} readable={} "
                        "source={} value={}",
                        s.item.object->formID, std::to_underlying(object), s.actions, query.name.c_str(), query.id,
                        query.accepted, query.actorState ? "actor" : "weapon-graph", query.value);
                }
                for (std::size_t i = 0; i < context.idleCount; ++i) {
                    const auto& query = context.idles[i];
                    ROCK_LOG_DEBUG(Animation,
                        "AKIMBO action selection form={:08X} action={} attempt={} candidate={:08X} selected={:08X} "
                        "variableQueryRange=[{},{})",
                        s.item.object->formID, std::to_underlying(object), s.actions, query.candidate, query.selected,
                        query.queryBegin, query.queryEnd);
                }
            }
            return accepted;
        }

        void attackState(State& s, std::uint32_t value)
        {
            const auto view = native_hand_equipment::equippedViews()[1];
            if (value == 0 ? sameEquippedData(s, view) : same(s, view))
                native<void (*)(RE::Actor*, std::uint32_t, std::uint32_t)>(0xE51910)(f4vr::getPlayer(), 1, value);
        }


        void endAttack(State& s, const char* reason)
        {
            // An automatic shot leaves index 1 firing (0x10) with its attack
            // loop playing; E51910 stops that loop only on the way out of 0x10.
            // The graph's attackState Exit or attackStop normally does this, so
            // a teardown between trigger release and that event (drop,
            // promotion, menu) has to end the native attack itself, or the
            // loop outlives its weapon.
            const auto view = native_hand_equipment::equippedViews()[1];
            std::uint32_t value{};
            if (!sameEquippedData(s, view) || !view.data ||
                !native_memory::tryReadField(reinterpret_cast<void*>(view.data), 0x38, value) || value - 0xFu >= 3u)
                return;
            attackState(s, 0);
            ROCK_LOG_INFO(Weapon, "AKIMBO native attack ended form={:08X} reason={} state={:#x}", s.item.object->formID,
                reason, value);
        }

        bool emptyTrigger(State& s)
        {
            Context context{ &s, f4vr::getPlayer() };
            Scope scope(context);
            // Native FC0D18..FC0D99: an empty magazine with an available
            // indexed ammo selection requests reload. With no ammo, attempt
            // the optional FireEmpty action (e.g. a minigun shredder), then
            // play this exact instance's attack-fail sound independently.
            // An automatic-reload block makes the empty magazine dry-fire too:
            // this request is ROCK's own copy of the native one, which the
            // blocker's hooks on the game's call sites never see.
            auto* ammo = native<RE::TESAmmo* (*)(RE::Actor*, std::uint32_t)>(0xE05BA0)(context.player, 1);
            if (ammo && !provider::automaticReloadBlocked()) {
                const bool accepted = dispatch(s, RE::DEFAULT_OBJECT::kActionReload);
                if (accepted)
                    s.reloading = true;
                if (accepted || trace(s, Trace::Lifecycle))
                    ROCK_LOG_INFO(Weapon, "AKIMBO empty trigger form={:08X} response=native-reload accepted={}",
                        s.item.object->formID, accepted);
                return accepted;
            }
            const bool conditional = dispatch(s, RE::DEFAULT_OBJECT::kActionFireEmpty, true);
            const auto* data = weaponData(s.item);
            // Rounds remain, so this click stands in for the blocked reload. It is
            // Fallout4.esm WPNRifleFireDry on every weapon, as PAPER plays on slot 0.
            auto* sound = ammo ? RE::TESForm::GetFormByID<RE::BGSSoundDescriptorForm>(0x1DACD) :
                                 (data ? data->attackFailSound : nullptr);
            if (sound)
                native<void (*)(RE::BGSSoundDescriptorForm*, std::uint32_t, const RE::NiPoint3*, RE::NiAVObject*)>(
                    0x81FBF0)(sound, 0, nullptr, nullptr);
            if (trace(s, Trace::Lifecycle))
                ROCK_LOG_INFO(Weapon,
                    "AKIMBO empty trigger form={:08X} response=native-dry-fire conditionalAction={} sound={:08X}",
                    s.item.object->formID, conditional, sound ? sound->formID : 0);
            return true;
        }

        void drain(State& s, bool effects)
        {
            Graph::Events events;
            const auto count = s.graph->takeEvents(events);
            // Every event of an accelerated draw update arrives in one batch;
            // its sounds stay silent like the primary's accelerated draw.
            const bool acceleratedDraw = s.drawing;
            for (std::size_t i = 0; i < count; ++i) {
                if (!same(s, native_hand_equipment::equippedViews()[1]))
                    return;
                const auto& event = events[i];
                ++s.events;
                const bool lifecycle = event.tag == RE::BSFixedString("reloadComplete") ||
                    event.tag == RE::BSFixedString("reloadEnd") || event.tag == RE::BSFixedString("reloadStart") ||
                    event.tag == RE::BSFixedString("weaponDraw");
                if (trace(s, lifecycle ? Trace::Lifecycle : Trace::Event))
                    ROCK_LOG_DEBUG(Animation,
                        "AKIMBO private native event form={:08X} tag='{}' payload='{}' gameplay={} sequence={}",
                        s.item.object->formID, event.tag.c_str(), event.payload.c_str(), effects, s.events);
                // Graph lifecycle state follows every drained event, including
                // teardown drains; otherwise a discarded reloadEnd leaves this
                // hand permanently "reloading" and refusing fire and reload.
                if (event.tag == RE::BSFixedString("reloadStart")) {
                    // Native graphs can enter reload themselves after the last
                    // shot. Their lifecycle, not just our button dispatch,
                    // owns whether further attacks are admitted.
                    s.reloading = true;
                    (void)s.trigger.cancel();
                    endAttack(s, "reload-start");
                    continue;
                }
                // Every reload leaves the graph's reload state with
                // reloadStateExit; reloadEnd is not universal (Tactical Reload's
                // empty-magazine reloads exit without it, which left this hand
                // refusing every later attack).
                if (event.tag == RE::BSFixedString("reloadEnd") || event.tag == RE::BSFixedString("reloadStateExit")) {
                    if (s.reloading)
                        ROCK_LOG_INFO(Weapon,
                            "AKIMBO native reload ended form={:08X} tag='{}' loaded={} eventSequence={}",
                            s.item.object->formID, event.tag.c_str(), loaded(native_hand_equipment::equippedViews()[1]),
                            s.events);
                    s.reloading = false;
                    continue;
                }
                if (event.tag == RE::BSFixedString("attackStop")) {
                    attackState(s, 0);
                    continue;
                }
                // Native AttackStateChangeHandler (FF2D70): payload Enter sets
                // the indexed attack state to 15, Exit to 0. Automatic fire
                // ends with Exit alone and never sends attackStop, so without
                // this index 1 stays firing (0x10) and its attack loop plays
                // until the weapon is dropped. The handler's gun-state write
                // is actor-wide and belongs to the primary.
                if (event.tag == RE::BSFixedString("attackState")) {
                    if (event.payload == RE::BSFixedString("Enter"))
                        attackState(s, 15);
                    else if (event.payload == RE::BSFixedString("Exit"))
                        attackState(s, 0);
                    continue;
                }
                if (event.tag == RE::BSFixedString("weaponDraw") && s.drawing) {
                    s.drawing = false;
                    ROCK_LOG_INFO(Animation, "AKIMBO private draw complete form={:08X} seconds={:.3f}",
                        s.item.object->formID, s.drawSeconds);
                    continue;
                }
                if (!effects || acceleratedDraw)
                    continue;
                if (s.audio.event(f4vr::getPlayer(), s.model.get(), event.tag, event.payload, s.frame))
                    continue;
                if (event.tag == RE::BSFixedString("weaponFire")) {
                    const auto views = native_hand_equipment::equippedViews();
                    const auto before = loaded(views[1]), rightBefore = loaded(views[0]);
                    const auto* data = s.item.instanceData
                        ? static_cast<const RE::TESObjectWEAP::InstanceData*>(s.item.instanceData.get())
                        : &static_cast<RE::TESObjectWEAP*>(s.item.object)->weaponData;
                    if ((data->ammo && before == 0) || s.reloading)
                        continue;
                    if (data->ammo && data->ammo->data.health == 0 &&
                        native<bool (*)(RE::Actor*, const RE::BGSObjectInstance*)>(
                            0xE4EF20)(f4vr::getPlayer(), &s.item) &&
                        native<int (*)(RE::TESObjectREFR*, RE::TESBoundObject*)>(
                            0x3E3750)(f4vr::getPlayer(), data->ammo) <= 0)
                        continue;
                    Context context{ &s, f4vr::getPlayer(), true };
                    Scope scope{ context };
                    // Native 3331F0 searches the supplied attachment first. Both
                    // roots are this exact equipped model, so its fallback can
                    // never find a same-named muzzle on the other firearm.
                    context.muzzle =
                        native<RE::NiAVObject* (*)(RE::TESObjectWEAP*, RE::NiAVObject*, RE::NiAVObject*, bool)>(
                            0x3331F0)(static_cast<RE::TESObjectWEAP*>(s.item.object), views[1].root, views[1].root,
                            true);
                    if (!context.muzzle) {
                        ROCK_LOG_SAMPLE_WARN(Weapon, 1000,
                            "AKIMBO second weapon shot rejected: native model has no independent muzzle form={:08X}",
                            s.item.object->formID);
                        continue;
                    }
                    const RE::BSFixedString index{ "1" };
                    native<bool (*)(void*, RE::Actor*, const RE::BSFixedString*)>(
                        0xFF2A40)(nullptr, context.player, &index);
                    const auto after = native_hand_equipment::equippedViews();
                    ++s.shots;
                    if (trace(s, Trace::Fire) || loaded(after[1]) == 0 || loaded(after[0]) != rightBefore ||
                        !context.prepared)
                        ROCK_LOG_INFO(Weapon,
                            "AKIMBO native fire event form={:08X} hand={} prepared={} loaded={}->{} "
                            "primaryLoaded={}->{} index=1 sequence={}",
                            s.item.object->formID, handName(), context.prepared, before, loaded(after[1]), rightBefore,
                            loaded(after[0]), s.shots);
                } else if (event.tag == RE::BSFixedString("reloadComplete")) {
                    const auto before = native_hand_equipment::equippedViews();
                    const auto leftBefore = loaded(before[1]), rightBefore = loaded(before[0]);
                    Context context{ &s, f4vr::getPlayer() };
                    Scope scope{ context };
                    const RE::BSFixedString index{ "1" };
                    native<bool (*)(void*, RE::Actor*, const RE::BSFixedString*)>(
                        0xFF2C10)(nullptr, context.player, &index);
                    const auto after = native_hand_equipment::equippedViews();
                    if (loaded(after[1]) != leftBefore || loaded(after[0]) != rightBefore || trace(s, Trace::Lifecycle))
                        ROCK_LOG_INFO(Weapon,
                            "AKIMBO native reload complete form={:08X} loaded={}->{} rightLoaded={}->{} index=1",
                            s.item.object->formID, leftBefore, loaded(after[1]), rightBefore, loaded(after[0]));
                }
            }
        }

        void cancel(State& s, const char* reason)
        {
            if (s.trigger.cancel() && s.ready && s.graph)
                (void)s.graph->notify(RE::BSFixedString("attackRelease"));
            endAttack(s, reason);
            s.reload = false;
            s.audio.stop();
            if (s.graph)
                drain(s, false);
        }

        // Publishes current slot-1 routing and retires an obsolete or failed
        // graph. Returns false if retirement is still waiting on canDestroy().
        bool syncEquipmentAndRetire(State& s, const runtime_state::RuntimeFrameSnapshot& frame,
            const native_hand_equipment::EquippedView& view, const bool handLeft)
        {
            s_handLeft.store(handLeft, std::memory_order_relaxed);
            s_drawn.store(view.weapon && frame.weaponDrawn, std::memory_order_relaxed);
            input_remap_runtime::setSlotOneTrigger(view.weapon != nullptr, view.weapon && frame.weaponDrawn, handLeft);
            if (s.graph && !same(s, view)) {
                cancel(s, "weapon-changed");
                s.ready = false;
                s.retiring = true;
            }
            if (s.retiring) {
                if (s.graph && !s.graph->canDestroy())
                    return false;
                releaseModelGraphs(s, false);
                s.bindings.restore();
                s.graph.reset();
                s.model.reset();
                s.item = RE::BGSObjectInstance{ nullptr, nullptr };
                s.recoilNode.reset();
                s.kick = {};
                s.kickActive = false;
                s.recoilFrame = UINT64_MAX;
                s.retiring = false;
                s.failed = false;
                s.reloading = false;
                s.rootsTraced = false;
                s.drawing = false;
                s.drawSeconds = 0;
                s.driveOwner = 0;
                s.driveOwnerExpiresAfterFrame = 0;
            }
            return true;
        }
    }

    bool readAmmo(const std::uint32_t index, equipped_ammo::Facts& out) noexcept
    {
        out = {};
        auto* player = s_installed && index < 2 ? f4vr::getPlayer() : nullptr;
        if (!player || !player->currentProcess)
            return false;
        // The producer's helpers: indexed item (E50DA0), indexed ammo (E05BA0),
        // indexed loaded rounds (EC48C0, which its DDF690 forwards to),
        // inventory count (3E3750) and the special ammo forms (2F30E0).
        const auto itemAt =
            native<RE::BGSObjectInstance* (*)(RE::Actor*, RE::BGSObjectInstance*, std::uint32_t)>(0xE50DA0);
        const auto ammoAt = native<RE::TESAmmo* (*)(RE::Actor*, std::uint32_t)>(0xE05BA0);
        const auto loadedAt = native<std::uint32_t (*)(void*, std::uint32_t)>(0xEC48C0);
        const auto inventoryCount = native<int (*)(RE::TESObjectREFR*, RE::TESBoundObject*)>(0x3E3750);
        const auto countsAsLoaded = native<bool (*)(const RE::TESAmmo*)>(0x2F30E0);
        RE::BGSObjectInstance item{ nullptr, nullptr };
        itemAt(player, &item, index);
        if (!item.object || !item.object->IsWeapon())
            return true;
        // Type on the base form; flags and capacity on the instance.
        const auto* weapon = static_cast<const RE::TESObjectWEAP*>(item.object);
        if (static_cast<std::uint8_t>(weapon->weaponData.type.underlying()) < 7)
            return true;
        const auto* data = item.instanceData
            ? static_cast<const RE::TESObjectWEAP::InstanceData*>(item.instanceData.get())
            : &weapon->weaponData;
        out.weapon = true;
        out.notPlayable = data->flags.all(RE::WEAPON_FLAGS::kNotPlayable);
        auto* ammo = ammoAt(player, index);
        if (!ammo)
            return true;
        out.hasAmmo = true;
        out.loaded = loadedAt(player->currentProcess, index);
        out.charge = ammo->data.health;
        out.countAsLoaded = countsAsLoaded(ammo);
        out.nonPlayableAmmo = (ammo->data.flags & 0x2) != 0;
        out.capacity = data->ammoCapacity;
        if (!out.countAsLoaded && !out.nonPlayableAmmo)
            out.inventoryCount = inventoryCount(player, ammo);
        if (out.charge == 0 && ammoAt(player, 1 - index) == ammo)
            out.otherLoadedSameAmmo = loadedAt(player->currentProcess, 1 - index);
        return true;
    }

    RE::TESAmmo* equippedAmmo(const std::uint32_t index) noexcept
    {
        auto* player = s_installed && index < 2 ? f4vr::getPlayer() : nullptr;
        if (!player || !player->currentProcess)
            return nullptr;
        // E05BA0 returns the ammo of the process's equipped weapon data at the index.
        return native<RE::TESAmmo* (*)(RE::Actor*, std::uint32_t)>(0xE05BA0)(player, index);
    }

    bool install() noexcept
    {
        if (s_installed)
            return true;
        if (!Graph::validate() || !native_equipped_animation_audio::Channel::validate()) {
            ROCK_LOG_ERROR(Init, "AKIMBO native graph/audio dependency validation failed");
            return false;
        }
        // The getter slot holds the native getter or another plugin's; ROCK
        // forwards to whichever is there.
        const auto slot = REL::Offset(0x2D819E8).address();
        const auto getterSlot = RPS::Runtime::HookChain::resolveSlot(slot, REL::Offset(0xE14FD0).address());
        const std::uintptr_t getter = getterSlot.callee;
        if (getterSlot.foreign())
            ROCK_LOG_INFO(Init, "Player graph manager getter already replaced by {}; ROCK calls through it",
                getterSlot.owner);
        if (!getterSlot ||
            !entryIsNativeOrDetoured(0xE50DA0, std::to_array<std::uint8_t>({ 0x40, 0x53, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x8B, 0xDA })) ||
            !entryIsNativeOrDetoured(0xFF2A40, std::to_array<std::uint8_t>({ 0x48, 0x89, 0x5C, 0x24, 0x08 })) ||
            !entryIsNativeOrDetoured(0xFF2C10, std::to_array<std::uint8_t>({ 0x48, 0x89, 0x5C, 0x24, 0x08 })) ||
            !entryIsNativeOrDetoured(0x595760, std::to_array<std::uint8_t>({ 0x40, 0x56, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x8B, 0xF2 })) ||
            !entryIsNativeOrDetoured(0x2BB10,
                std::to_array<std::uint8_t>({ 0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x74, 0x24, 0x18, 0x57, 0x48,
                    0x83, 0xEC, 0x20, 0x48, 0x8B, 0xF9 })) ||
            !entryIsNativeOrDetoured(0xDE85F0, std::to_array<std::uint8_t>({ 0x48, 0x89, 0x5C, 0x24, 0x20, 0x89, 0x54, 0x24, 0x10 })) ||
            !entryIsNativeOrDetoured(0x3331F0,
                std::to_array<std::uint8_t>({ 0x48, 0x89, 0x5C, 0x24, 0x20, 0x57, 0x48, 0x83, 0xEC, 0x40 })) ||
            !entryIsNativeOrDetoured(0x64DE20,
                std::to_array<std::uint8_t>({ 0x48, 0x89, 0x5C, 0x24, 0x08, 0x57, 0x48, 0x83, 0xEC, 0x30 })) ||
            !entryIsNativeOrDetoured(0x113A6D0,
                std::to_array<std::uint8_t>({ 0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x74, 0x24, 0x10 })) ||
            !entryIsNativeOrDetoured(0x1715E0,
                std::to_array<std::uint8_t>({ 0x48, 0x8D, 0x05, 0xD1, 0xFC, 0xB1, 0x02, 0x48, 0x89, 0x01 })) ||
            !entryIsNativeOrDetoured(0x1714D0,
                std::to_array<std::uint8_t>({ 0x48, 0x89, 0x5C, 0x24, 0x08, 0x57, 0x48, 0x83, 0xEC, 0x20 })) ||
            !entryIsNativeOrDetoured(0xF9BEF0,
                std::to_array<std::uint8_t>(
                    { 0x48, 0x8B, 0xD1, 0x48, 0x8B, 0x0D, 0x76, 0x88, 0xB6, 0x04, 0xE9, 0x01, 0x93, 0xED, 0xFF })) ||
            !entryIsNativeOrDetoured(0x812EA0,
                std::to_array<std::uint8_t>({ 0x40, 0x53, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x8B, 0x41, 0x18 })) ||
            !entryIsNativeOrDetoured(0x1690440, std::to_array<std::uint8_t>({ 0x4C, 0x8D, 0x49, 0x10, 0xE9, 0x97, 0x10, 0, 0 })) ||
            !entryIsNativeOrDetoured(0x16906A0, std::to_array<std::uint8_t>({ 0x4C, 0x8D, 0x41, 0x10, 0xE9, 0xD7, 0x25, 0, 0 })) ||
            !entryIsNativeOrDetoured(0xEC48C0,
                std::to_array<std::uint8_t>({ 0x40, 0x53, 0x48, 0x83, 0xEC, 0x20, 0x4C, 0x8D, 0x44, 0x24, 0x48 })) ||
            !entryIsNativeOrDetoured(0x3E3750, std::to_array<std::uint8_t>({ 0x40, 0x53, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x8B, 0xDA })) ||
            !entryIsNativeOrDetoured(0xE4EF20,
                std::to_array<std::uint8_t>({ 0x48, 0x89, 0x5C, 0x24, 0x08, 0x57, 0x48, 0x83, 0xEC, 0x20 })) ||
            !entryIsNativeOrDetoured(0xE05BA0, std::to_array<std::uint8_t>({ 0x48, 0x83, 0xEC, 0x28, 0x48, 0x8B, 0x89, 0, 3, 0, 0 })) ||
            !entryIsNativeOrDetoured(0x2F30E0, std::to_array<std::uint8_t>({ 0x48, 0x85, 0xC9, 0x74, 0x15, 0x48, 0x3B, 0x0D })) ||
            !entryIsNativeOrDetoured(0x81FBF0,
                std::to_array<std::uint8_t>(
                    { 0x48, 0x83, 0xEC, 0x48, 0x4C, 0x89, 0x4C, 0x24, 0x20, 0x4D, 0x8B, 0xC8, 0x44, 0x8B, 0xC2 })) ||
            !entryIsNativeOrDetoured(0xE51910,
                std::to_array<std::uint8_t>({ 0x89, 0x54, 0x24, 0x10, 0x53, 0x55, 0x56, 0x57, 0x41, 0x56 })))
            return false;
        void* original{};
        constexpr auto rootsPrefix = std::to_array<std::uint8_t>(
            { 0x48, 0x8B, 0xC4, 0x53, 0x55, 0x57, 0x41, 0x57, 0x48, 0x83, 0xEC, 0x58, 0x48, 0x89, 0x70, 0x08 });
        if (!entry_trampoline_hook::install("Equipped secondary native idle roots", 0x595800, rootsPrefix.data(),
                rootsPrefix.size(), reinterpret_cast<void*>(&idleRoots), original))
            return false;
        s_idleRoots = reinterpret_cast<IdleRoots>(original);
        constexpr auto indexPrefix = std::to_array<std::uint8_t>(
            { 0x48, 0x89, 0x74, 0x24, 0x20, 0x57, 0x41, 0x56, 0x41, 0x57, 0x48, 0x83, 0xEC, 0x50 });
        if (!entry_trampoline_hook::install("Equipped secondary default action index", 0xE50E70, indexPrefix.data(),
                indexPrefix.size(), reinterpret_cast<void*>(&defaultWeapon), original))
            return false;
        s_defaultWeapon = reinterpret_cast<DefaultWeapon>(original);
        constexpr auto shotPrefix = std::to_array<std::uint8_t>(
            { 0x48, 0x8B, 0xC4, 0x55, 0x57, 0x41, 0x54, 0x41, 0x55, 0x48, 0x8D, 0xA8, 0x58, 0xFF, 0xFF, 0xFF });
        if (!entry_trampoline_hook::install("Equipped secondary native muzzle direction", 0x104F3A0, shotPrefix.data(),
                shotPrefix.size(), reinterpret_cast<void*>(&prepareShot), original))
            return false;
        s_prepareShot = reinterpret_cast<PrepareShot>(original);
        constexpr auto muzzlePrefix = std::to_array<std::uint8_t>(
            { 0x48, 0x89, 0x5C, 0x24, 0x20, 0x89, 0x54, 0x24, 0x10, 0x57, 0x48, 0x83, 0xEC, 0x50 });
        if (!entry_trampoline_hook::install("Equipped secondary native muzzle ownership", 0xDE85F0, muzzlePrefix.data(),
                muzzlePrefix.size(), reinterpret_cast<void*>(&muzzle), original))
            return false;
        s_muzzle = reinterpret_cast<Muzzle>(original);
        constexpr auto modelPrefix = std::to_array<std::uint8_t>(
            { 0x48, 0x63, 0xC2, 0x48, 0x83, 0xC1, 0x10, 0x4D, 0x8B, 0xD0, 0x48, 0x6B, 0xC0, 0x58 });
        if (!entry_trampoline_hook::install("Equipped secondary model variable ownership", 0x1C9A90, modelPrefix.data(),
                modelPrefix.size(), reinterpret_cast<void*>(&modelInt), original))
            return false;
        s_modelInt = reinterpret_cast<ModelInt>(original);
        constexpr auto pulsePrefix = std::to_array<std::uint8_t>(
            { 0x40, 0x57, 0x48, 0x83, 0xEC, 0x50, 0x0F, 0x29, 0x74, 0x24, 0x40, 0x0F, 0x57, 0xC0 });
        if (!entry_trampoline_hook::install("Equipped secondary firing haptics", 0x1BA9BF0, pulsePrefix.data(),
                pulsePrefix.size(), reinterpret_cast<void*>(&pulse), original))
            return false;
        s_pulse = reinterpret_cast<Pulse>(original);
        constexpr auto patternPrefix = std::to_array<std::uint8_t>(
            { 0x48, 0x8B, 0xC4, 0x55, 0x57, 0x48, 0x83, 0xEC, 0x78, 0x0F, 0x29, 0x70, 0xD8, 0x0F, 0x57, 0xC0 });
        if (!entry_trampoline_hook::install("Equipped secondary firing haptic patterns", 0x1BA9D20,
                patternPrefix.data(), patternPrefix.size(), reinterpret_cast<void*>(&pattern), original))
            return false;
        s_pattern = reinterpret_cast<Pattern>(original);
        constexpr auto ammoPrefix = std::to_array<std::uint8_t>(
            { 0x40, 0x53, 0x48, 0x83, 0xEC, 0x30, 0x41, 0x8B, 0xD8, 0x4C, 0x8D, 0x44, 0x24, 0x20 });
        if (!entry_trampoline_hook::install("Equipped magazines shared reserve", 0xEC4B90, ammoPrefix.data(),
                ammoPrefix.size(), reinterpret_cast<void*>(&setLoaded), original))
            return false;
        s_setLoaded = reinterpret_cast<SetLoaded>(original);
        constexpr auto idleTracePrefix = std::to_array<std::uint8_t>(
            { 0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x6C, 0x24, 0x10, 0x48, 0x89, 0x74, 0x24, 0x18 });
        if (!entry_trampoline_hook::install("Equipped reload native selection trace", 0x593D90, idleTracePrefix.data(),
                idleTracePrefix.size(), reinterpret_cast<void*>(&selectIdle), original))
            return false;
        s_selectIdle = reinterpret_cast<SelectIdle>(original);
        if (!entryIsNativeOrDetoured(0xEF96B0, std::to_array<std::uint8_t>({ 0x40, 0x53, 0x48, 0x83, 0xEC, 0x20 })) ||
            !entryIsNativeOrDetoured(0xEFD0B0, std::to_array<std::uint8_t>({ 0x40, 0x53, 0x48, 0x83, 0xEC, 0x50 })) ||
            !entryIsNativeOrDetoured(0xEFD1C0,
                std::to_array<std::uint8_t>({ 0x48, 0x89, 0x5C, 0x24, 0x08, 0x57, 0x48, 0x83, 0xEC, 0x20 })) ||
            !entryIsNativeOrDetoured(0xE526A0, std::to_array<std::uint8_t>({ 0x48, 0x83, 0xEC, 0x28, 0x48, 0x8B, 0x89, 0, 3, 0, 0 })) ||
            !installRecoilCalls()) {
            ROCK_LOG_ERROR(Init, "AKIMBO native recoil routing validation failed");
            return false;
        }
        if (!installVariableCacheCalls() || !installVariableQueryTrace()) {
            ROCK_LOG_ERROR(Init, "AKIMBO native variable cache routing validation failed");
            return false;
        }
        s_getManager = reinterpret_cast<GetManager>(getter);
        const auto replacement = reinterpret_cast<std::uintptr_t>(&getManager);
        REL::safe_write(slot, replacement);
        std::uintptr_t readback{};
        if (!native_memory::tryReadValue(reinterpret_cast<const std::uintptr_t*>(slot), readback) ||
            readback != replacement) {
            REL::safe_write(slot, getter);
            return false;
        }
        s_installed = true;
        ROCK_LOG_INFO(Init,
            "Native secondary equipped actions installed: independent behavior, native item index, scoped player "
            "graph, native muzzle, per-item recoil");
        return true;
    }

    bool ownsPlayerGraphManagerSlot(std::uintptr_t function) noexcept
    {
        return s_installed && function == reinterpret_cast<std::uintptr_t>(&getManager);
    }

}
