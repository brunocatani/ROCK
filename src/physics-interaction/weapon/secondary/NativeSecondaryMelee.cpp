// Native VR melee for the second equipped weapon: attaches the native melee
// collision to its presented model and routes its impacts and hits.
#include "physics-interaction/weapon/secondary/NativeSecondaryMelee.h"
#include <REL/Relocation.h>
#include <Windows.h>
#include <array>
#include <atomic>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <vector>
#include "RE/Bethesda/PlayerCharacter.h"
#include "RE/NetImmerse/NiNode.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/collision/CollisionSuppressionRegistry.h"
#include "physics-interaction/native/NativeCodeBytes.h"
#include "physics-interaction/native/NativeMemory.h"
#include "physics-interaction/native/havok/BodyCollisionControl.h"
#include "physics-interaction/native/havok/HavokRuntime.h"
#include "rock_support/Fo4VrRuntime.h"
#include <RPS/Runtime/HookChain.h>

namespace rock::native_secondary_melee
{
    namespace
    {
        // FO4VR 1.2.72, verified in ghidra_fo4vr and checked live at install.
        constexpr std::uintptr_t kAttach =
            0xF0AC60; // (actor, node): add the subtree's bodies, keyframed, with the melee callback
        constexpr std::uintptr_t kDetach = 0xF0AD90; // (actor, node, bhkWorld or null): unregister and remove them
        constexpr std::uintptr_t kWorldOfCell = 0x39B070; // (cell) -> its bhkWorld
        constexpr std::uintptr_t kBodyId = 0x1E07EE0; // (collision object, out) -> body id, 7FFFFFFF when none
        constexpr std::ptrdiff_t kParentCell = 0xB8;
        constexpr std::ptrdiff_t kCollisionObject = 0x100;
        constexpr std::ptrdiff_t kAsNpCollisionSlot = 0xD8; // the attach visitor's own collision-object test
        // PlayerCharacter byte; bit 2 is the weapon-collision switch the swing
        // gate 140EFE880 writes (EFEC56/EFEC6B) and 140F0AE70 applies every
        // frame to the index-0 melee nodes (F075BD..F075FA) as filter bit 14.
        constexpr std::ptrdiff_t kMeleeCollisionFlags = 0x12A4;
        constexpr std::uint8_t kWeaponCollisionLive = 1u << 2;
        constexpr std::uint32_t kInvalidBody = 0x7FFFFFFF;

        // 140EFF000's indexed calls: weapon (twice), object impact, actor hit.
        // Each receives 1459444C8 loaded just before it; only the call is relayed.
        struct Relay
        {
            std::uintptr_t site;
            std::uintptr_t target;
        };

        constexpr std::array<Relay, 4> kRelays{ {
            { 0xEFF043, 0xE50DA0 },
            { 0xEFF063, 0xE50DA0 },
            { 0xEFF8E2, 0xE56FA0 },
            { 0xEFF8F3, 0xE56B10 },
        } };
        // PlayerCharacter vtable 142D80F80: slot 172 moves the player's havok
        // to another world (detaching its melee nodes in the old one first),
        // slot 282 detaches all of them.
        constexpr std::uintptr_t kWorldChangeEntry = 0x2D814E0, kWorldChangeFunction = 0xF0A800;
        constexpr std::uintptr_t kDetachAllEntry = 0x2D81850, kDetachAllFunction = 0xF29720;

        using Attach = void (*)(RE::PlayerCharacter*, RE::NiAVObject*);
        using Detach = void (*)(RE::PlayerCharacter*, RE::NiAVObject*, void*);
        using WorldOfCell = void* (*)(const void*);
        using BodyId = std::uint32_t* (*)(const void*, std::uint32_t*);
        using AsNpCollision = const void* (*)(const void*);
        using ReadItem = void* (*)(void*, void*, std::uint32_t);
        using ObjectImpact = void (*)(void*, std::uint32_t, void*, void*, void*, void*, void*);
        using ActorHit = void (*)(void*, std::uint32_t, void*, void*);
        using WorldChange = void (*)(RE::PlayerCharacter*);
        using DetachAll = void (*)(RE::PlayerCharacter*, void*, std::uint32_t, std::uint8_t, std::uint8_t);

        bool s_installed = false; // Load owner; immutable after install.
        // What each relay call reached: the native function or another plugin's
        // detour. Written before the calls are patched, then read-only.
        std::array<std::uintptr_t, 4> s_relayCallees{};
        WorldChange s_worldChange = nullptr;
        DetachAll s_detachAll = nullptr;

        // Set only by ImpactRoute on the thread running the native callback.
        thread_local bool t_routed = false;

        /*
         * Frame owner (s_owner): the attached model, retained so a detach never
         * reaches a freed node, and the world it was attached in. The body ids
         * are published to the contact-callback threads; they are cleared
         * before every detach, so a reused id is never routed afterwards.
         */
        std::atomic<DWORD> s_owner{ 0 }; // Claimed by the first present().
        // Never destroyed: an engine object released in DLL detach raises R6025 during ExitProcess.
        RE::NiPointer<RE::NiAVObject>& s_model = *new RE::NiPointer<RE::NiAVObject>;
        // Published mirror of s_model.get() for off-thread retirement checks.
        std::atomic<std::uintptr_t> s_modelAddress{ 0 };
        // Off-thread retirement requests the owner thread to detach on its next tick
        // without clearing s_bodies early (which would misroute live hits to slot 0).
        std::atomic<std::uintptr_t> s_pendingDetachModel{ 0 };
        void* s_world = nullptr;
        std::array<std::atomic<std::uint32_t>, 64> s_bodies{};
        std::atomic<std::uint32_t> s_bodyCount{ 0 };
        // Weapon-collision switch last applied to the bodies; owner thread only.
        std::optional<bool> s_appliedLive;

        template <std::size_t Relay>
        void* readItem(void* actor, void* out, std::uint32_t index)
        {
            return reinterpret_cast<ReadItem>(s_relayCallees[Relay])(actor, out, t_routed ? 1u : index);
        }

        void objectImpact(void* actor, std::uint32_t index, void* a, void* b, void* c, void* d, void* e)
        {
            reinterpret_cast<ObjectImpact>(s_relayCallees[2])(actor, t_routed ? 1u : index, a, b, c, d, e);
        }

        void actorHit(void* actor, std::uint32_t index, void* target, void* d)
        {
            reinterpret_cast<ActorHit>(s_relayCallees[3])(actor, t_routed ? 1u : index, target, d);
        }

        bool onOwner() noexcept
        {
            const auto owner = s_owner.load(std::memory_order_acquire);
            return owner && owner == GetCurrentThreadId();
        }

        void* worldOf(const RE::PlayerCharacter* player) noexcept
        {
            const void* cell = nullptr;
            if (!player || !native_memory::tryReadField(player, kParentCell, cell) || !cell)
                return nullptr;
            return reinterpret_cast<WorldOfCell>(REL::Offset(kWorldOfCell).address())(cell);
        }

        void clearBodies() noexcept
        {
            s_bodyCount.store(0, std::memory_order_release);
            s_appliedLive.reset();
            for (auto& body : s_bodies)
                body.store(kInvalidBody, std::memory_order_relaxed);
        }

        // Why a subtree registered no body: nodes walked, collision objects,
        // native-physics ones, ones with a body id.
        struct BodyCensus
        {
            std::uint32_t nodes = 0, collisionObjects = 0, nativePhysics = 0, withBody = 0;
            bool nodesTruncated = false;
            bool bodiesTruncated = false;
        };

        // The ids the attach registered: every native collision object in the
        // model subtree, tested the way the attach visitor tests it.
        std::uint32_t collectBodies(RE::NiAVObject* root, BodyCensus& census) noexcept
        {
            constexpr std::size_t kMaxNodes = 8192;
            std::uint32_t count = 0;
            try {
                std::vector<RE::NiAVObject*> pending;
                pending.reserve(256);
                pending.push_back(root);
                for (std::size_t i = 0; i < pending.size(); ++i) {
                    auto* object = pending[i];
                    ++census.nodes;
                    const void* collision = nullptr;
                    const void* vtable = nullptr;
                    AsNpCollision asNp = nullptr;
                    if (native_memory::tryReadField(object, kCollisionObject, collision) && collision) {
                        ++census.collisionObjects;
                        if (native_memory::tryReadField(collision, 0, vtable) && vtable &&
                            native_memory::tryReadField(vtable, kAsNpCollisionSlot, asNp) && asNp && asNp(collision)) {
                            ++census.nativePhysics;
                            std::uint32_t id = kInvalidBody;
                            reinterpret_cast<BodyId>(REL::Offset(kBodyId).address())(collision, &id);
                            if (id != kInvalidBody) {
                                ++census.withBody;
                                if (count < s_bodies.size()) {
                                    s_bodies[count++].store(id, std::memory_order_relaxed);
                                } else {
                                    census.bodiesTruncated = true;
                                }
                            }
                        }
                    }
                    if (auto* node = object->IsNode()) {
                        for (const auto& child : node->GetRuntimeData().children) {
                            if (!child)
                                continue;
                            if (pending.size() < kMaxNodes) {
                                pending.push_back(child.get());
                            } else {
                                census.nodesTruncated = true;
                            }
                        }
                    }
                }
            } catch (...) {
                census.nodesTruncated = true;
            }
            if (census.nodesTruncated || census.bodiesTruncated) {
                ROCK_LOG_WARN(Weapon,
                    "AKIMBO second melee body scan truncated model={:#x} nodes={} bodies={}/{} nodesCap={} bodiesCap={}",
                    reinterpret_cast<std::uintptr_t>(root), census.nodes, count, census.withBody,
                    census.nodesTruncated ? "hit" : "ok", census.bodiesTruncated ? "hit" : "ok");
            }
            s_bodyCount.store(count, std::memory_order_release);
            return count;
        }

        /*
         * The native keeps melee bodies no-collide (filter bit 14) except while
         * a swing is live: they raise melee events without colliding with
         * character controllers, shell casings or the player's own projectiles.
         * It applies the player's weapon-collision switch only to the index-0
         * nodes, so the index-1 bodies collided with all of those (walking into
         * an NPC was a hit, pistol bullets stopped in the gun's own hull). The
         * same switch is applied to index 1 when it changes or after an attach;
         * nothing else writes bit 14 on these bodies.
         */
        void applyWeaponCollisionSwitch(RE::PlayerCharacter* player, void* world) noexcept
        {
            std::uint8_t flags = 0;
            if (!native_memory::tryReadField(player, kMeleeCollisionFlags, flags))
                return;
            const bool live = (flags & kWeaponCollisionLive) != 0;
            if (s_appliedLive == live)
                return;
            const auto count = s_bodyCount.load(std::memory_order_acquire);
            auto* hknp = world ? havok_runtime::getHknpWorldFromBhk(static_cast<RE::bhkWorld*>(world)) : nullptr;
            if (!count || !hknp)
                return;
            constexpr auto noCollide = collision_suppression_registry::kSuppressionNoCollideBit;
            for (std::uint32_t i = 0; i < count && i < s_bodies.size(); ++i) {
                const auto id = s_bodies[i].load(std::memory_order_relaxed);
                std::uint32_t filter = 0;
                if (id == kInvalidBody || !body_collision::tryReadFilterInfo(hknp, RE::hknpBodyId{ id }, filter))
                    continue;
                const auto applied = live ? (filter & ~noCollide) : (filter | noCollide);
                if (applied != filter)
                    body_collision::setFilterInfo(hknp, RE::hknpBodyId{ id }, applied);
            }
            s_appliedLive = live;
        }

        void detachCurrent(RE::PlayerCharacter* player, const char* reason) noexcept
        {
            if (!s_model)
                return;
            clearBodies();
            if (player && s_world)
                reinterpret_cast<Detach>(REL::Offset(kDetach).address())(player, s_model.get(), s_world);
            ROCK_LOG_INFO(Weapon, "AKIMBO second melee native collision detached model={:#x} reason={}",
                reinterpret_cast<std::uintptr_t>(s_model.get()), reason);
            s_modelAddress.store(0, std::memory_order_release);
            s_pendingDetachModel.store(0, std::memory_order_release);
            s_model.reset();
            s_world = nullptr;
        }

        void worldChange(RE::PlayerCharacter* player)
        {
            // As the native does for its own melee nodes: detach in the old
            // world before the move; present() attaches in the new one.
            if (s_model && player == f4vr::getPlayer() && onOwner() && worldOf(player) != s_world)
                detachCurrent(player, "world-change");
            s_worldChange(player);
        }

        void detachAll(RE::PlayerCharacter* player, void* a, std::uint32_t b, std::uint8_t c, std::uint8_t d)
        {
            if (s_model && player == f4vr::getPlayer() && onOwner())
                detachCurrent(player, "player-detach");
            s_detachAll(player, a, b, c, d);
        }

        // The native function, or another plugin's detour, which the hook calls through.
        RPS::Runtime::HookChain::Resolved callAt(std::uintptr_t site, std::uintptr_t target) noexcept
        {
            const auto resolved =
                RPS::Runtime::HookChain::resolveCall(REL::Offset(site).address(), REL::Offset(target).address());
            if (resolved.foreign())
                ROCK_LOG_INFO(Init, "Second melee call at {:#x} already hooked by {}; ROCK calls through it", site,
                    resolved.owner);
            return resolved;
        }

        RPS::Runtime::HookChain::Resolved slotAt(std::uintptr_t entry, std::uintptr_t function) noexcept
        {
            const auto resolved =
                RPS::Runtime::HookChain::resolveSlot(REL::Offset(entry).address(), REL::Offset(function).address());
            if (resolved.foreign())
                ROCK_LOG_INFO(Init, "Player vtable slot {:#x} already replaced by {}; ROCK calls through it", entry,
                    resolved.owner);
            return resolved;
        }
    }

    bool install() noexcept
    {
        if (s_installed)
            return true;
        if (!REL::Module::IsVR() || REL::Module::get().version() != F4SE::RUNTIME_VR_1_2_72)
            return false;
        // The four functions this file calls by address: their FO4VR 1.2.72
        // entries, or another plugin's detour there.
        if (!native_code::entryIsNativeOrDetoured(kAttach,
                std::array<std::uint8_t, 16>{ 0x48, 0x85, 0xD2, 0x0F, 0x84, 0x14, 0x01, 0x00, 0x00, 0x55, 0x41, 0x56,
                    0x48, 0x83, 0xEC, 0x58 }) ||
            !native_code::entryIsNativeOrDetoured(kDetach,
                std::array<std::uint8_t, 19>{ 0x48, 0x85, 0xD2, 0x0F, 0x84, 0xC9, 0x00, 0x00, 0x00, 0x48, 0x89, 0x6C,
                    0x24, 0x18, 0x48, 0x89, 0x7C, 0x24, 0x20 }) ||
            !native_code::entryIsNativeOrDetoured(kWorldOfCell,
                std::array<std::uint8_t, 15>{ 0xF6, 0x41, 0x40, 0x01, 0x74, 0x09, 0x48, 0x8B, 0x49, 0x48, 0xE9, 0x11,
                    0xAB, 0xCF, 0xFF }) ||
            !native_code::entryIsNativeOrDetoured(kBodyId,
                std::array<std::uint8_t, 16>{ 0x40, 0x53, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x8B, 0x41, 0x20, 0x48, 0x8B,
                    0xDA, 0x48, 0x85, 0xC0 })) {
            ROCK_LOG_ERROR(Init,
                "Second melee routing refused: attach, detach, cell world or body id entry differs from FO4VR 1.2.72");
            return false;
        }
        std::array<std::uintptr_t, kRelays.size()> callees{};
        for (std::size_t i = 0; i < kRelays.size(); ++i) {
            const auto resolved = callAt(kRelays[i].site, kRelays[i].target);
            if (!resolved) {
                ROCK_LOG_ERROR(Init, "Second melee routing refused: call at {:#x} is not to {:#x}", kRelays[i].site,
                    kRelays[i].target);
                return false;
            }
            callees[i] = resolved.callee;
        }
        const auto worldSlot = slotAt(kWorldChangeEntry, kWorldChangeFunction);
        const auto detachSlot = slotAt(kDetachAllEntry, kDetachAllFunction);
        if (!worldSlot || !detachSlot) {
            ROCK_LOG_ERROR(Init, "Second melee routing refused: PlayerCharacter world/detach vtable entries differ");
            return false;
        }
        std::array<std::array<std::uint8_t, 5>, kRelays.size()> originals{};
        for (std::size_t i = 0; i < kRelays.size(); ++i) {
            (void)native_memory::guardedCopyFromMemory(
                reinterpret_cast<const void*>(REL::Offset(kRelays[i].site).address()), originals[i].data(),
                originals[i].size());
        }
        const std::array<std::uintptr_t, kRelays.size()> hooks{ reinterpret_cast<std::uintptr_t>(&readItem<0>),
            reinterpret_cast<std::uintptr_t>(&readItem<1>), reinterpret_cast<std::uintptr_t>(&objectImpact),
            reinterpret_cast<std::uintptr_t>(&actorHit) };
        try {
            auto& trampoline = F4SE::GetTrampoline();
            if (trampoline.free_size() < kRelays.size() * 14)
                throw std::runtime_error("trampoline space");
            s_relayCallees = callees;
            for (std::size_t i = 0; i < kRelays.size(); ++i)
                (void)trampoline.write_call<5>(REL::Offset(kRelays[i].site).address(), hooks[i]);
            if (!FlushInstructionCache(GetCurrentProcess(), nullptr, 0))
                throw std::runtime_error("instruction cache");
        } catch (...) {
            for (std::size_t i = 0; i < kRelays.size(); ++i)
                REL::safe_write(REL::Offset(kRelays[i].site).address(), originals[i].data(), originals[i].size());
            FlushInstructionCache(GetCurrentProcess(), nullptr, 0);
            ROCK_LOG_ERROR(Init, "Second melee routing install failed; original calls restored");
            return false;
        }
        s_worldChange = reinterpret_cast<WorldChange>(worldSlot.callee);
        s_detachAll = reinterpret_cast<DetachAll>(detachSlot.callee);
        const auto worldHook = reinterpret_cast<std::uintptr_t>(&worldChange);
        const auto detachHook = reinterpret_cast<std::uintptr_t>(&detachAll);
        REL::safe_write(REL::Offset(kWorldChangeEntry).address(), &worldHook, sizeof(worldHook));
        REL::safe_write(REL::Offset(kDetachAllEntry).address(), &detachHook, sizeof(detachHook));
        clearBodies();
        s_installed = true;
        ROCK_LOG_INFO(Init,
            "Second melee native routing installed: four indexed melee calls, player world-change and detach");
        return true;
    }

    void present(RE::NiAVObject* model) noexcept
    {
        if (!s_installed)
            return;
        DWORD absent = 0;
        (void)s_owner.compare_exchange_strong(absent, GetCurrentThreadId(), std::memory_order_acq_rel);
        if (!onOwner())
            return;
        auto* player = f4vr::getPlayer();
        void* world = worldOf(player);
        if (s_model && s_world != world) {
            // The world-change hook detaches before every move it makes. Never
            // reach a previous world that may already be gone.
            ROCK_LOG_WARN(Weapon, "AKIMBO second melee native collision lost its world without a detach model={:#x}",
                reinterpret_cast<std::uintptr_t>(s_model.get()));
            clearBodies();
            s_modelAddress.store(0, std::memory_order_release);
            s_pendingDetachModel.store(0, std::memory_order_release);
            s_model.reset();
            s_world = nullptr;
        }
        const auto pendingDetach = s_pendingDetachModel.exchange(0, std::memory_order_acq_rel);
        if (pendingDetach != 0) {
            if (s_model && reinterpret_cast<std::uintptr_t>(s_model.get()) == pendingDetach) {
                detachCurrent(player, "deferred-model-retired");
            }
            if (model && reinterpret_cast<std::uintptr_t>(model) == pendingDetach) {
                return;
            }
        }
        if (s_model && s_model.get() == model && s_world == world) {
            applyWeaponCollisionSwitch(player, world);
            return;
        }
        detachCurrent(player, model ? "model-changed" : "not-presented");
        if (!model || !player || !world)
            return;
        reinterpret_cast<Attach>(REL::Offset(kAttach).address())(player, model);
        s_model.reset(model);
        s_modelAddress.store(reinterpret_cast<std::uintptr_t>(model), std::memory_order_release);
        s_world = world;
        BodyCensus census{};
        const auto bodies = collectBodies(model, census);
        if (bodies) {
            ROCK_LOG_INFO(Weapon, "AKIMBO second melee native collision attached model={:#x} bodies={}",
                reinterpret_cast<std::uintptr_t>(model), bodies);
            applyWeaponCollisionSwitch(player, world);
        } else {
            ROCK_LOG_WARN(Weapon,
                "AKIMBO second melee has no native collision bodies model={:#x} name='{}' nodes={} collisionObjects={} "
                "nativePhysics={} withBody={}; native hits unavailable",
                reinterpret_cast<std::uintptr_t>(model), model->name.c_str() ? model->name.c_str() : "", census.nodes,
                census.collisionObjects, census.nativePhysics, census.withBody);
        }
    }

    void beforeModelRetired(const RE::NiAVObject* root) noexcept
    {
        if (!s_installed || !root)
            return;
        const auto rootAddress = reinterpret_cast<std::uintptr_t>(root);
        if (s_modelAddress.load(std::memory_order_acquire) != rootAddress)
            return;
        if (!onOwner()) {
            // Never touch physics bodies or owner-thread state off the frame
            // thread, and keep body routing active until the owner detaches so
            // contacts in the gap do not misroute to slot 0.
            s_pendingDetachModel.store(rootAddress, std::memory_order_release);
            ROCK_LOG_WARN(Weapon,
                "AKIMBO second melee model retired off the frame thread; detach queued for owner model={:#x}",
                rootAddress);
            return;
        }
        detachCurrent(f4vr::getPlayer(), "model-retired");
    }

    ImpactRoute::ImpactRoute(const void* contactEvent, const void* collisionEvent) noexcept : _previous(t_routed)
    {
        const auto count = s_bodyCount.load(std::memory_order_acquire);
        if (!count || !contactEvent || !collisionEvent)
            return;
        // Same event layout the existing partner decode reads: the callback's
        // own body index at +20, the pair's body ids at +08.
        std::uint32_t ownIndex = 0;
        std::uint32_t ownBody = kInvalidBody;
        if (!native_memory::guardedCopyFromMemory(static_cast<const char*>(contactEvent) + 0x20, &ownIndex,
                sizeof(ownIndex)) ||
            ownIndex > 1 ||
            !native_memory::guardedCopyFromMemory(static_cast<const char*>(collisionEvent) + 0x08 +
                    ownIndex * sizeof(ownBody),
                &ownBody, sizeof(ownBody)))
            return;
        for (std::uint32_t i = 0; i < count && i < s_bodies.size(); ++i) {
            if (s_bodies[i].load(std::memory_order_relaxed) == ownBody) {
                _routed = true;
                break;
            }
        }
        t_routed = _routed;
    }

    ImpactRoute::~ImpactRoute() { t_routed = _previous; }

    bool routedContact() noexcept { return t_routed; }
}
