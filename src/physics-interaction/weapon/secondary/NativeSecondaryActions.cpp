// Native actions for the second equipped weapon (equipment index 1): frame
// update, presentation, provider part drives, and recoil.
#include "physics-interaction/weapon/secondary/NativeSecondaryActionsInternal.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "RockConfig.h"
#include "api/ProviderRuntime.h"
#include "physics-interaction/input/InputRemapPolicy.h"
#include "physics-interaction/input/InputRemapRuntime.h"
#include "physics-interaction/native/scene/NativeNiNodeFactory.h"
#include "physics-interaction/weapon/authored/HoldingGripAdapter.h"
#include "physics-interaction/weapon/classification/WeaponInstanceClassification.h"
#include "rock_support/Fo4VrRuntime.h"

namespace rock::native_secondary_actions
{
    namespace detail
    {
        bool s_installed{};
        std::atomic<bool> s_handLeft{ true };
        std::atomic<bool> s_drawn{ false };
        thread_local Context* t_context{};
    }

    using namespace detail;

    void update(RE::NiNode* attachment, float dt) noexcept
    {
        if (!s_installed)
            return;
        auto& s = state();
        if (!s.thread)
            s.thread = GetCurrentThreadId();
        if (s.thread != GetCurrentThreadId())
            return;
        try {
            const auto& frame = runtime_state::currentFrame();
            if (s.frame == frame.frameIndex)
                return;
            s.frame = frame.frameIndex;
            const auto view = native_hand_equipment::equippedViews()[1];
            const bool handLeft = native_hand_equipment::secondaryHandIsLeft();
            if (!syncEquipmentAndRetire(s, frame, view, handLeft))
                return;
            // A melee second weapon has no fire, reload or recoil, so no
            // private firearm graph: its attack is the hand's own swing.
            if (view.weapon && !view.firearm)
                return;
            if (!attachment || !view.weapon || !view.root || frame.localMenuBlocking || !frame.weaponDrawn ||
                !frame.visualAuthorityAvailable) {
                cancel(s, frame.localMenuBlocking ? "menu" : !frame.weaponDrawn ? "holstered" : "unpresented");
                // A failed graph starts fresh on the next draw instead of leaving
                // this gun dead until it is re-equipped.
                if (s.failed && s.graph) {
                    s.ready = false;
                    s.retiring = true;
                }
                return;
            }
            const auto trigger =
                input_remap_runtime::peekRawButtonState(handLeft, input_remap_policy::kOpenVrSteamVrTriggerButtonId);
            const bool providerSuppressed = input_remap_runtime::isProviderOpenVrGameInputSuppressedForHand(handLeft);
            const bool menu = input_remap_runtime::isMenuInputActive();
            // A sample older than one normal input period (a frame hitch)
            // neither starts nor ends a press: the held state is kept. Only a
            // sample too old to describe the controller releases the trigger.
            constexpr std::uint64_t kFreshInputMs = 100, kLostInputMs = 500;
            const bool fresh = trigger.sampleAgeMilliseconds <= kFreshInputMs;
            const bool lost = trigger.sampleAgeMilliseconds > kLostInputMs;
            const bool allowed = trigger.available && !lost && !providerSuppressed && !menu;
            if ((fresh || !allowed) && s.trigger.observe(trigger.held, allowed) && s.ready && s.graph) {
                (void)s.graph->notify(RE::BSFixedString("attackRelease"));
                if (!allowed)
                    endAttack(s, "input-unavailable");
            }
            if (!s.graph) {
                s.item = RE::BGSObjectInstance(view.weapon, view.instance);
                s.model.reset(view.root);
                s.data = view.data;
                s.graph = std::make_unique<Graph>();
                s.actions = s.events = s.shots = s.inputTraces = 0;
                s.inputMask = UINT32_MAX;
                s.tracedStage = nullptr;
                s.recoilShots = s.recoilSamples = 0;
                s.traces = {};
                const auto* slot = view.weapon->GetEquipSlot(view.instance);
                const auto classification = weapon_instance_classification::classifyEquippedWeapon(view.weapon,
                    view.instance, slot ? slot->formID : 0);
                s.recoilFamily =
                    weapon_recoil_policy::classifyFamily({ view.weapon->formID, classification.keywordFlags,
                        classification.sizeClass, classification.source, classification.resolved });
                if (!s.graph->start(f4vr::getPlayer(), s.item)) {
                    s.failed = true;
                    ROCK_LOG_ERROR(Animation, "AKIMBO secondary native graph start failed form={:08X} stage={}",
                        view.weapon->formID, s.graph->stage());
                }
            }
            if (s.failed)
                return;
            if (!s.ready) {
                const auto loading = s.graph->advance();
                if (s.tracedStage != s.graph->stage()) {
                    s.tracedStage = s.graph->stage();
                    ROCK_LOG_INFO(Animation, "AKIMBO secondary initialization form={:08X} stage={} result={}",
                        view.weapon->formID, s.tracedStage, static_cast<int>(loading));
                }
                if (loading == Graph::Load::Pending)
                    return;
                if (loading == Graph::Load::Failed) {
                    s.failed = true;
                    ROCK_LOG_ERROR(Animation,
                        "AKIMBO secondary native graph preparation failed form={:08X} stage={}; left actions rejected",
                        view.weapon->formID, s.graph->stage());
                    return;
                }
                s.ready = true;
                s.recoilNode = native_scene::createEngineNiNode(0);
                if (!s.recoilNode) {
                    s.failed = true;
                    s.ready = false;
                    ROCK_LOG_ERROR(Animation, "AKIMBO private recoil node creation failed form={:08X}",
                        view.weapon->formID);
                    return;
                }
                if (!dispatch(s, RE::DEFAULT_OBJECT::kActionForceEquip)) {
                    // Sneaking selects the sneak equip idle ('weapSneakEquip'),
                    // which this private graph has no state for (15:33 runtime:
                    // refused, then every action until a re-equip). It takes
                    // the standing equip event the same action sends upright.
                    static const RE::BSFixedString standingEquip{ "WeapEquip" };
                    const bool standing = s.graph->notify(standingEquip);
                    ROCK_LOG_INFO(Animation,
                        "AKIMBO private graph force-equip refused form={:08X}; standing equip event accepted={}",
                        view.weapon->formID, standing);
                    if (!standing) {
                        s.failed = true;
                        s.ready = false;
                        ROCK_LOG_ERROR(Animation, "AKIMBO private graph rejected native force-equip form={:08X}",
                            view.weapon->formID);
                        return;
                    }
                }
                s.drawing = true;
                s.drawSeconds = 0;
                s.graph->update(0.0f);
                drain(s, false);
                const bool placed = s.graph->place(attachment->world);
                const bool bound = placed && s.bindings.bind(s.model.get(), *s.graph);
                const bool isolated = bound && isolateModelGraphs(s);
                if (!isolated) {
                    s.bindings.restore();
                    releaseModelGraphs(s, true);
                    s.failed = true;
                    s.ready = false;
                    ROCK_LOG_ERROR(Animation,
                        "AKIMBO private pose/graph ownership failed form={:08X} placed={} bound={} isolated={}; "
                        "actions rejected",
                        view.weapon->formID, placed, bound, isolated);
                    return;
                }
                ROCK_LOG_INFO(Weapon,
                    "AKIMBO secondary firearm ready form={:08X} instance={:#x} loaded={} graph={:#x} "
                    "authority=equipped-index-1",
                    view.weapon->formID, reinterpret_cast<std::uintptr_t>(view.instance), loaded(view),
                    reinterpret_cast<std::uintptr_t>(s.graph->manager()));
            }
            if (!isolateModelGraphs(s)) {
                cancel(s, "graph-isolation");
                return;
            }
            const auto* data = s.item.instanceData
                ? static_cast<const RE::TESObjectWEAP::InstanceData*>(s.item.instanceData.get())
                : &view.weapon->weaponData;
            const float speed = native<float (*)(RE::Actor*, RE::BGSObjectInstance*, std::uint32_t)>(
                0x64DE20)(f4vr::getPlayer(), &s.item, 1);
            if (!std::isfinite(speed) || speed <= 0) {
                cancel(s, "invalid-speed");
                return;
            }
            s.graph->setFloat(RE::BSFixedString("weaponSpeedMult"), speed);
            s.graph->setFloat(RE::BSFixedString("ReloadSpeedMult"), data->reloadSpeed);
            const std::uint32_t inputMask = static_cast<std::uint32_t>(trigger.available) |
                (static_cast<std::uint32_t>(fresh) << 1) | (static_cast<std::uint32_t>(providerSuppressed) << 2) |
                (static_cast<std::uint32_t>(menu) << 3) | (static_cast<std::uint32_t>(trigger.held) << 4) |
                (static_cast<std::uint32_t>(s.trigger.armed()) << 5) | (static_cast<std::uint32_t>(s.reloading) << 6) |
                (static_cast<std::uint32_t>(lost) << 7);
            if (inputMask != s.inputMask) {
                s.inputMask = inputMask;
                ++s.inputTraces;
                if (trace(s, Trace::Input))
                    ROCK_LOG_DEBUG(Weapon,
                        "AKIMBO secondary input form={:08X} available={} ageMs={} lost={} providerSuppressed={} "
                        "menu={} held={} armed={} reloading={} allowed={}",
                        view.weapon->formID, trigger.available, trigger.sampleAgeMilliseconds, lost, providerSuppressed,
                        menu, trigger.held, s.trigger.armed(), s.reloading, allowed);
            }
            // Input admission gates only NEW actions. The graph, its part
            // presentation and its events keep running every drawn frame, so
            // a suppressed or stale trigger never freezes a reload, drops its
            // reloadComplete/reloadEnd, or cuts its sounds.
            if (s.reload) {
                if (menu || s.reloading) {
                    s.reload = false;
                } else if (!s.drawing) {
                    s.reload = false;
                    if (dispatch(s, RE::DEFAULT_OBJECT::kActionReload)) {
                        s.reloading = true;
                        (void)s.trigger.cancel();
                    }
                }
            }
            if (allowed && fresh && s.trigger.wantsStart() && !s.reloading && !s.drawing) {
                if (data->ammo && !loaded(view) && !data->flags.any(RE::WEAPON_FLAGS::kChargingReload)) {
                    if (emptyTrigger(s))
                        s.trigger.accepted(false);
                } else {
                    auto action = RE::DEFAULT_OBJECT::kActionFireSingle;
                    if (data->flags.any(RE::WEAPON_FLAGS::kChargingAttack))
                        action = RE::DEFAULT_OBJECT::kActionFireCharge;
                    else if (data->flags.any(RE::WEAPON_FLAGS::kAutomatic))
                        action = RE::DEFAULT_OBJECT::kActionFireAuto;
                    if (dispatch(s, action)) {
                        attackState(s, 15);
                        s.trigger.accepted(true);
                    }
                }
            }
            if (s.drawing) {
                s.drawSeconds += dt;
                if (s.drawSeconds > kDrawBackstopSeconds) {
                    s.drawing = false;
                    ROCK_LOG_WARN(Animation,
                        "AKIMBO private draw ended by its {:.1f}s backstop without weaponDraw form={:08X}",
                        kDrawBackstopSeconds, view.weapon->formID);
                }
            }
            s.graph->update(s.drawing ? dt * kDrawAcceleration : dt);
            s.bindings.applyDrives(s.frame);
            if (!s.graph->place(attachment->world) || s.graph->eventOverflow()) {
                cancel(s, "graph-stopped");
                s.bindings.restore();
                releaseModelGraphs(s, true);
                s.failed = true;
                s.ready = false;
                ROCK_LOG_ERROR(Animation, "AKIMBO secondary graph stopped: invalid pose or event overflow form={:08X}",
                    view.weapon->formID);
                return;
            }
            // A frame without part transport still owns this graph's gameplay
            // events (shots, magazine refill, reload end).
            if (!s.bindings.present(s.frame))
                ROCK_LOG_SAMPLE_WARN(Animation, 1000, "AKIMBO secondary part transport unavailable form={:08X}",
                    view.weapon->formID);
            drain(s, true);
        } catch (...) {
            s.audio.stop();
            s.bindings.restore();
            releaseModelGraphs(s, true);
            s.failed = true;
            s.ready = false;
            (void)s.trigger.cancel();
            try {
                endAttack(s, "exception");
            } catch (...) {}
            OutputDebugStringA("ROCK: independent equipped secondary action failed\n");
        }
    }

    void carryPresentation(const RE::NiTransform& previous, const RE::NiTransform& target) noexcept
    {
        if (!s_installed)
            return;
        auto& s = state();
        if (s.thread != GetCurrentThreadId() || !s.ready || !same(s, native_hand_equipment::equippedViews()[1]))
            return;
        s.bindings.carryPublished(weapon_visual_authority_math::makePresentationWorldDelta(previous, target));
    }

    void present(RE::NiNode* attachment) noexcept
    {
        auto& s = state();
        if (s.thread != GetCurrentThreadId() || !s.ready || !s.graph || !attachment ||
            !same(s, native_hand_equipment::equippedViews()[1]))
            return;
        if (s.graph->place(attachment->world) && !s.bindings.present(runtime_state::currentFrame().frameIndex))
            ROCK_LOG_SAMPLE_WARN(Animation, 1000, "AKIMBO secondary late part transport unavailable form={:08X}",
                s.item.object->formID);
    }

    void suspend() noexcept
    {
        if (!s_installed)
            return;
        auto& s = state();
        if (!s.thread)
            s.thread = GetCurrentThreadId();
        if (s.thread == GetCurrentThreadId()) {
            try {
                cancel(s, "suspend");
                const auto& frame = runtime_state::currentFrame();
                const auto view = native_hand_equipment::equippedViews()[1];
                const bool handLeft = native_hand_equipment::secondaryHandIsLeft();
                if (syncEquipmentAndRetire(s, frame, view, handLeft) && s.failed && s.graph) {
                    s.ready = false;
                    s.retiring = true;
                    (void)syncEquipmentAndRetire(s, frame, view, handLeft);
                }
            } catch (...) {
                (void)s.trigger.cancel();
            }
        }
    }

    void handOffModelPose() noexcept
    {
        if (!s_installed)
            return;
        auto& s = state();
        if (s.thread != GetCurrentThreadId() || !s.graph)
            return;
        try {
            cancel(s, "promotion");
            const bool kept = s.bindings.releaseKeepingPose();
            s.ready = false;
            s.retiring = true;
            ROCK_LOG_INFO(Animation, "AKIMBO private skeleton handed off form={:08X} poseKept={}",
                s.item.object ? s.item.object->formID : 0, kept);
        } catch (...) {
            s.bindings.restore();
            (void)s.trigger.cancel();
            s.ready = false;
            s.retiring = true;
        }
    }

    bool requestReload() noexcept
    {
        if (!s_installed)
            return false;
        auto& s = state();
        if (s.thread != GetCurrentThreadId() || !s.ready || !same(s, native_hand_equipment::equippedViews()[1]))
            return false;
        s.reload = true;
        return true;
    }

    bool reloading() noexcept
    {
        if (!s_installed)
            return false;
        const auto& s = state();
        return s.ready && s.reloading;
    }

    namespace
    {
        // Validates the caller's thread and the live binding for part access.
        [[nodiscard]] State* partState() noexcept
        {
            if (!s_installed)
                return nullptr;
            auto& s = state();
            return s.thread == GetCurrentThreadId() && s.ready && same(s, native_hand_equipment::equippedViews()[1])
                ? &s
                : nullptr;
        }
    }

    std::uint32_t partSourceCount() noexcept
    {
        const auto* s = partState();
        return s ? s->bindings.partSourceCount() : 0;
    }

    bool partSource(std::uint32_t index, std::uint64_t& key, std::uint64_t& parentKey, RE::NiTransform& local,
        const char*& name) noexcept
    {
        const auto* s = partState();
        if (!s || index >= s->bindings.partSourceCount())
            return false;
        const auto source = s->bindings.partSource(index);
        key = source.key;
        parentKey = source.parentKey;
        local = source.local;
        name = source.name;
        return true;
    }

    std::uint64_t partSourceKey(std::uintptr_t node) noexcept
    {
        const auto* s = partState();
        return s ? s->bindings.partSourceKey(reinterpret_cast<const RE::NiAVObject*>(node)) : 0;
    }

    bool queryPartPose(std::uint64_t key, RE::NiTransform& parentLocal, RE::NiTransform& rootLocal,
        RE::NiTransform& world) noexcept
    {
        const auto* s = partState();
        return s && s->bindings.partPose(key, parentLocal, rootLocal, world);
    }

    api::Status setPartDrives(std::uint64_t owner, std::span<const PartDriveRequest> drives) noexcept
    {
        auto* s = partState();
        if (!s)
            return api::Status::TargetUnavailable;
        const auto frame = runtime_state::currentFrame().frameIndex;
        if (s->driveOwner && s->driveOwner != owner && frame <= s->driveOwnerExpiresAfterFrame)
            return api::Status::OwnerConflict;
        for (const auto& drive : drives)
            if (!s->bindings.partIsAnimated(drive.key))
                return api::Status::TargetInvalid;
        std::uint64_t expires = 0;
        try {
            s->bindings.endDrives();
            for (const auto& drive : drives) {
                const auto expiresAfterFrame = frame + drive.leaseFrames;
                expires = (std::max)(expires, expiresAfterFrame);
                s->bindings.addDrive(drive.key, *drive.local, expiresAfterFrame);
            }
        } catch (...) {
            s->bindings.endDrives();
            return api::Status::InternalError;
        }
        s->driveOwner = drives.empty() ? 0 : owner;
        s->driveOwnerExpiresAfterFrame = expires;
        return api::Status::Ok;
    }

    void clearPartDrives(std::uint64_t owner) noexcept
    {
        auto* s = partState();
        if (s && s->driveOwner == owner) {
            s->driveOwner = 0;
            s->driveOwnerExpiresAfterFrame = 0;
            s->bindings.endDrives();
        }
    }

    void applyRecoil(RE::NiTransform& weapon, RE::NiTransform& hand, const RE::NiTransform& controller) noexcept
    {
        if (!s_installed)
            return;
        auto& s = state();
        if (s.thread != GetCurrentThreadId() || !s.ready || !s.recoilNode ||
            !same(s, native_hand_equipment::equippedViews()[1]))
            return;
        const auto& frame = runtime_state::currentFrame();
        if (frame.localMenuBlocking || !frame.weaponDrawn)
            return;
        const auto* nodes = f4vr::getPlayerNodes();
        const auto* kick = nodes ? nodes->primaryWeaponKickbackRecoilNode : nullptr;
        const auto* parent = kick ? kick->parent : nullptr;
        if (!parent || !nodes->primaryWandNode)
            return;
        try {
            if (s.recoilFrame != frame.frameIndex) {
                s.recoilFrame = frame.frameIndex;
                s.recoilNode->local.MakeIdentity();
                Context context{ &s, f4vr::getPlayer() };
                context.recoil = true;
                Scope scope(context);
                RecoilScope record(s, context.player);
                if (!record) {
                    ROCK_LOG_SAMPLE_WARN(Weapon, 1000, "AKIMBO secondary native recoil evaluation unavailable");
                    return;
                }
                // Native callers EF616D/EF618F pass a separate owned reference
                // into each function; the callee consumes that reference.
                for (const auto entry : { 0xEFD0B0, 0xEFD1C0 }) {
                    auto* node = s.recoilNode.get();
                    node->IncRefCount();
                    native<void (*)(RE::PlayerCharacter*, RE::NiNode**)>(entry)(context.player, &node);
                }
            }
            if (g_rockConfig.rockEmergencyDisableRecoil)
                return;
            using namespace weapon_recoil_policy;
            float percent = 100.0f;
            switch (s.recoilFamily) {
            case Family::Laser:
                percent = g_rockConfig.rockLaserRecoilPercent;
                break;
            case Family::Pistol:
                percent = g_rockConfig.rockPistolOneHandRecoilPercent;
                break;
            case Family::Rifle:
                percent = g_rockConfig.rockRifleOneHandRecoilPercent;
                break;
            case Family::Shotgun:
                percent = g_rockConfig.rockShotgunOneHandRecoilPercent;
                break;
            case Family::Heavy:
                percent = g_rockConfig.rockHeavyOneHandRecoilPercent;
                break;
            default:
                percent = g_rockConfig.rockDefaultOneHandRecoilPercent;
                break;
            }
            const auto profile = selectProfile(f4vr::isInPowerArmor(), false, false);
            const auto gains = g_rockConfig.rockImmersiveRecoil ? effectiveGains(s.recoilFamily, profile, percent)
                                                                : ProfileGains{ 1, 1 };
            RE::NiTransform controlled{};
            if (!weapon_recoil_authority_math::tryBuildControlledKick(s.recoilNode->local, gains, controlled)) {
                ROCK_LOG_SAMPLE_WARN(Weapon, 1000, "AKIMBO secondary native recoil pose invalid");
                return;
            }
            const auto* handed = f4vr::leftHandedModeSetting();
            if (!handed)
                return;
            const auto carrier = weapon_recoil_authority_math::resolveCarrierLocalDelta(controlled, parent->world,
                nodes->primaryWandNode->world, !handed->GetBinary());
            const auto delta = weapon_recoil_authority_math::resolveCarrierWorldDelta(carrier, controller);
            if (!holding_grip_math::valid(holding_grip_math::fromNative(delta)))
                return;
            weapon_recoil_authority_math::applyOneHandKick(delta, weapon, hand, weapon, hand);
            if (weapon_recoil_authority_math::hasKick(controlled) && (++s.recoilSamples, trace(s, Trace::Recoil)))
                ROCK_LOG_INFO(Weapon,
                    "AKIMBO recoil delivered form={:08X} physicalHand={} profile={} family={} "
                    "nativeT=({:.4f},{:.4f},{:.4f}) primaryRecord=restored",
                    s.item.object->formID, handName(), name(profile), name(s.recoilFamily),
                    s.recoilNode->local.translate.x, s.recoilNode->local.translate.y, s.recoilNode->local.translate.z);
        } catch (...) {
            ROCK_LOG_SAMPLE_WARN(Weapon, 1000, "AKIMBO secondary recoil delivery failed");
        }
    }
}
