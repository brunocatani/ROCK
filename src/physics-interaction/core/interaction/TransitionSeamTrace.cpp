// Equip/drop seamlessness diagnostic. For a bounded window after each weapon
// transition it records, once per rendered frame, which model is visible in
// each hand (equip bridge, incoming second-weapon bridge, index-0 or index-1
// native model) and how many are visible there.
//
// Model roots of different sources are not registered to each other, so the
// visible gun is measured by its geometry: the mean of its shapes' centres (C;
// a skinned shape by its bones, others by world transform and model bound) and
// the shape centre farthest from it (F, the tip, along the gun). Per frame it
// logs how far C and F moved in the world and in the hand's frame, and where
// they sit in the hand against the last frame before the transition. A gap is a
// frame with no visible weapon; a duplicate is a count above one; a visible pop
// is a geometry step. Every rendered frame is observed so the baseline is the
// frame before. The observation walks weapon geometry and skin bones each frame,
// so it runs only while debug logging is on, like the equip-readiness trace.
#include "physics-interaction/VectorMath.h"
#include "RockUtils.h"
#include "physics-interaction/core/interaction/PhysicsInteractionObservers.h"
#include "physics-interaction/core/interaction/PhysicsInteractionObserverAccess.h"
#include "physics-interaction/core/RockRuntimeState.h"
#include "physics-interaction/native/NativeMemory.h"
#include "physics-interaction/visual/FrikVisualAuthorityBridge.h"
#include "physics-interaction/weapon/collision/DynamicWeaponCollisionPolicy.h"
#include "physics-interaction/weapon/native/NativeEquippedModelLifetime.h"
#include "physics-interaction/weapon/native/NativeHandEquipment.h"
#include "physics-interaction/weapon/secondary/NativeSecondaryPresentation.h"

#include <array>
#include <cmath>
#include <cstddef>

namespace rock
{
    namespace
    {
        enum class SeamSource : std::uint8_t
        {
            None,
            EquipBridge,
            IncomingBridge,
            Slot0,
            Slot1
        };

        const char* seamSourceName(SeamSource source)
        {
            switch (source) {
            case SeamSource::EquipBridge:
                return "equip-bridge";
            case SeamSource::IncomingBridge:
                return "incoming-bridge";
            case SeamSource::Slot0:
                return "slot0";
            case SeamSource::Slot1:
                return "slot1";
            case SeamSource::None:
            default:
                return "none";
            }
        }

        struct SeamHand
        {
            const RE::NiAVObject* weapon = nullptr;
            RE::NiTransform handWorld{};
            RE::NiPoint3 center{}, tip{};
            SeamSource source = SeamSource::None;
            std::uint32_t visibleCount = 0;
            bool handValid = false, geometry = false;
        };

        struct SeamTrace
        {
            const char* event = nullptr;
            std::array<SeamHand, 2> hands{}; // right, left; last rendered frame
            std::array<SeamHand, 2> baseline{};
            // Rendered hand in its own controller's frame, last frame: a step
            // here is an IK/claim change, not hand or player motion.
            std::array<RE::NiTransform, 2> handInWand{};
            std::array<bool, 2> handInWandValid{};
            std::uint32_t framesLeft = 0, frame = 0;
            float elapsedMs = 0.0f;
        };

        const char* solveName(frik_visual_authority::HandSolveState state)
        {
            switch (state) {
            case frik_visual_authority::HandSolveState::NoClaim:
                return "tracked";
            case frik_visual_authority::HandSolveState::Consumed:
                return "claim";
            case frik_visual_authority::HandSolveState::Unreachable:
                return "unreachable";
            default:
                return "not-ready";
            }
        }

        SeamTrace s_seam{};
        constexpr std::uint32_t kSeamFrames = 40;

        bool renderedPath(const RE::NiAVObject* node)
        {
            for (std::uint32_t depth = 0; node && depth < 48; ++depth, node = node->parent) {
                if (node->GetAppCulled())
                    return false;
            }
            return node == nullptr;
        }

        // Diagnostic: the nearest culled node at or above `node`, with its
        // depth above it; "none" when the whole path renders.
        struct CulledAt
        {
            const char* name = "none";
            int depth = -1;
        };

        CulledAt firstCulled(const RE::NiAVObject* node)
        {
            for (int depth = 0; node && depth < 48; ++depth, node = node->parent) {
                if (node->GetAppCulled())
                    return { node->name.c_str() ? node->name.c_str() : "<unnamed>", depth };
            }
            return {};
        }

        using vector_math::distance;

        // Rendered shapes' world bound centres, bounded walk.
        bool measureGeometry(const RE::NiAVObject* root, RE::NiPoint3& center, RE::NiPoint3& tip)
        {
            std::array<const RE::NiAVObject*, 96> pending{ root };
            std::array<RE::NiPoint3, 32> centers{};
            std::size_t count = 1, shapes = 0;
            for (std::size_t i = 0; i < count && shapes < centers.size(); ++i) {
                const auto* object = pending[i];
                if (object->GetAppCulled())
                    continue;
                if (const auto* node = const_cast<RE::NiAVObject*>(object)->IsNode()) {
                    for (const auto& child : node->children) {
                        if (child && count < pending.size())
                            pending[count++] = child.get();
                    }
                    continue;
                }
                // A skinned shape is drawn from its skin's bone worlds, which
                // can belong to another skeleton; its world bound need not
                // follow them. Use the mean of those bones.
                auto* geometry = const_cast<RE::NiAVObject*>(object)->IsGeometry();
                if (!geometry)
                    geometry = const_cast<RE::NiAVObject*>(object)->IsTriShape();
                const auto* skin = geometry ? geometry->GetRuntimeData().skinInstance.get() : nullptr;
                const RE::NiTransform** boneWorlds = nullptr;
                std::uint32_t boneCount = 0;
                if (skin && native_memory::tryReadField(skin, 0x28, boneWorlds) && boneWorlds &&
                    native_memory::tryReadField(skin, 0x38, boneCount) && boneCount > 0 && boneCount <= 768) {
                    RE::NiPoint3 sum{};
                    std::uint32_t used = 0;
                    for (std::uint32_t b = 0; b < boneCount; ++b) {
                        const RE::NiTransform* world = nullptr;
                        if (!native_memory::tryReadField(boneWorlds, static_cast<std::ptrdiff_t>(b * sizeof(void*)),
                                world) ||
                            !world)
                            continue;
                        RE::NiPoint3 point{};
                        if (!native_memory::tryReadField(world, offsetof(RE::NiTransform, translate), point) ||
                            !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
                            continue;
                        sum += point;
                        ++used;
                    }
                    if (used)
                        centers[shapes++] = sum * (1.0f / static_cast<float>(used));
                    continue;
                }
                // A rigid shape is drawn at its world transform; its world
                // bound is refreshed later in the frame and can lag.
                if (geometry) {
                    const auto point =
                        transform_math::localPointToWorld(object->world, geometry->GetRuntimeData().modelBound.center);
                    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z))
                        centers[shapes++] = point;
                }
            }
            if (!shapes)
                return false;
            center = {};
            for (std::size_t i = 0; i < shapes; ++i)
                center += centers[i];
            center = center * (1.0f / static_cast<float>(shapes));
            tip = center;
            float best = -1.0f;
            for (std::size_t i = 0; i < shapes; ++i) {
                const float d = distance(centers[i], center);
                if (d > best) {
                    best = d;
                    tip = centers[i];
                }
            }
            return true;
        }

        std::array<SeamHand, 2> observeSeamHands(const EquipVisualBridge& bridge, bool slot0Left)
        {
            std::array<SeamHand, 2> hands{};
            const auto views = native_hand_equipment::equippedViews();
            bool incomingLeft = false;
            const auto* incoming = native_secondary_presentation::incomingModelForTrace(incomingLeft);
            const bool slot1Left = views[1].weapon && native_hand_equipment::secondaryHandIsLeft();

            struct Candidate
            {
                const RE::NiAVObject* node;
                bool left;
                SeamSource source;
            };

            const std::array<Candidate, 4> candidates{ {
                { bridge.isModelPresented() ? bridge.traceModel() : nullptr, bridge.isLeftHandForTrace(),
                    SeamSource::EquipBridge },
                { incoming, incomingLeft, SeamSource::IncomingBridge },
                { views[0].root, slot0Left, SeamSource::Slot0 },
                { views[1].root, slot1Left, SeamSource::Slot1 },
            } };
            for (std::size_t h = 0; h < hands.size(); ++h) {
                const bool left = h == 1;
                auto& hand = hands[h];
                hand.handValid = frik_visual_authority::tryGetPresentedHandWorldTransform(left, hand.handWorld);
                for (const auto& candidate : candidates) {
                    if (!candidate.node || candidate.left != left || !renderedPath(candidate.node))
                        continue;
                    if (++hand.visibleCount == 1) {
                        hand.weapon = candidate.node;
                        hand.source = candidate.source;
                        hand.geometry = measureGeometry(candidate.node, hand.center, hand.tip);
                    }
                }
            }
            return hands;
        }

        // Geometry point in the hand's frame.
        RE::NiPoint3 inHand(const SeamHand& hand, const RE::NiPoint3& world)
        {
            return transform_math::worldPointToLocal(hand.handWorld, world);
        }

        bool comparable(const SeamHand& a, const SeamHand& b)
        {
            return a.weapon && a.geometry && a.handValid && b.weapon && b.geometry && b.handValid;
        }
    }

    void interaction_observers::armTransitionSeamTrace(const char* event) noexcept
    {
        if (!logger::isDebugEnabled())
            return;
        try {
            // A transition inside an open window keeps its baseline.
            if (!s_seam.framesLeft) {
                s_seam.baseline = s_seam.hands;
                s_seam.frame = 0;
                s_seam.elapsedMs = 0.0f;
            }
            s_seam.event = event;
            s_seam.framesLeft = kSeamFrames;
            ROCK_LOG_INFO(Weapon, "SEAM begin event={} right={} left={}", event,
                seamSourceName(s_seam.baseline[0].source), seamSourceName(s_seam.baseline[1].source));
        } catch (...) {
            s_seam = {};
        }
    }

    void interaction_observers::sampleTransitionSeam(const PhysicsInteraction& interaction) noexcept
    {
        if (!logger::isDebugEnabled()) {
            // Drop the window and baseline so re-enabling starts clean.
            if (s_seam.framesLeft || s_seam.hands[0].weapon || s_seam.hands[1].weapon)
                s_seam = {};
            return;
        }
        try {
            const auto& transition = interaction_observers::Access::transition(interaction);
            const auto& twoHandedGrip = interaction_observers::Access::twoHandedGrip(interaction);
            const auto hands =
                observeSeamHands(transition.bridgeForTrace(), twoHandedGrip.isFiringHandLeft());
            std::array<RE::NiTransform, 2> handInWand{};
            std::array<bool, 2> handInWandValid{};
            for (std::size_t h = 0; h < hands.size(); ++h) {
                RE::NiTransform wand{};
                handInWandValid[h] = hands[h].handValid &&
                    frik_visual_authority::tryGetTrackedHandTransform(frik_visual_authority::handFromBool(h == 1),
                        frik_visual_authority::TrackedHandKind::Wand, wand);
                if (handInWandValid[h])
                    handInWand[h] =
                        transform_math::composeTransforms(transform_math::invertTransform(wand), hands[h].handWorld);
            }
            if (!s_seam.framesLeft) {
                s_seam.hands = hands;
                s_seam.handInWand = handInWand;
                s_seam.handInWandValid = handInWandValid;
                return;
            }
            // Off-hand IK twitch on a primary attach: each hand's rendered
            // pose against its own controller, how FRIK solved it, and the
            // grip/bridge state that could own it this frame.
            {
                const auto& pending = transition.pendingGrip();
                const auto& bridge = transition.bridgeForTrace();
                for (std::size_t h = 0; h < hands.size(); ++h) {
                    const bool left = h == 1;
                    float move = -1.0f, turn = -1.0f;
                    if (handInWandValid[h] && s_seam.handInWandValid[h]) {
                        move = dynamic_weapon_collision_policy::translationDeltaGameUnits(s_seam.handInWand[h],
                            handInWand[h]);
                        turn =
                            dynamic_weapon_collision_policy::rotationDeltaDegrees(s_seam.handInWand[h], handInWand[h]);
                    }
                    RE::NiTransform wrist{}, published{};
                    const auto solve =
                        frik_visual_authority::getHandSolveResult(frik_visual_authority::handFromBool(left), wrist);
                    const bool claimed = frik_visual_authority::tryGetPublishedHandWorld(
                        frik_visual_authority::handFromBool(left), published);
                    const auto& p = handInWand[h].translate;
                    hand_world_claim_registry_policy::Claim claim{};
                    const bool hasClaim = frik_hand_world_authority::tryGetPublishedHandClaim(left, claim);
                    const auto& part = twoHandedGrip.partGripVisualTrace(left);
                    const bool partCurrent = part.frameIndex == runtime_state::currentFrame().frameIndex;
                    ROCK_LOG_INFO(Weapon,
                        "SEAM ik-owner frame={} hand={} claim={} priority={} partGrip={} seq={} branch={} "
                        "lerpStarted={} lerpAlpha={:.2f} "
                        "appliedVsSeat={:.2f}gu/{:.2f}deg seatLocalStep={:.2f}gu/{:.2f}deg",
                        s_seam.frame + 1, left ? "left" : "right",
                        hasClaim ? hand_world_claim_registry_policy::tagView(claim) : std::string_view{},
                        hasClaim ? claim.priority : 0, partCurrent, part.gripSequence, part.branch, part.lerpStarted,
                        part.lerpAlpha, part.appliedVsSeatGameUnits, part.appliedVsSeatDegrees,
                        part.seatLocalStepGameUnits, part.seatLocalStepDegrees);
                    ROCK_LOG_INFO(Weapon,
                        "SEAM ik frame={} hand={} inWandStep={:.2f}gu/{:.2f}deg inWand=({:.2f},{:.2f},{:.2f}) solve={} "
                        "published={} "
                        "firingLeft={} manual={} gripping={} primaryOnly={} partCarry={} firingOccupied={} "
                        "pending={}/{} handoff={}/{} paired={} supportOnly={}",
                        s_seam.frame + 1, left ? "left" : "right", move, turn, p.x, p.y, p.z, solveName(solve), claimed,
                        twoHandedGrip.isFiringHandLeft(), twoHandedGrip.isManualOwnershipActive(),
                        twoHandedGrip.isGripping(), twoHandedGrip.isPrimaryOnlyActive(),
                        twoHandedGrip.isPartCarryActive(), twoHandedGrip.isFiringGripOccupied(), pending.pending,
                        pending.pending ? (pending.isLeft ? "left" : "right") : "-", bridge.isHandPoseHandoffActive(),
                        bridge.isHandPoseHandoffActive()
                            ? (transition.handPoseHandoffIsLeft() ? "left" : "right")
                            : "-",
                        bridge.hasPairedHandPoseHandoff(), bridge.hasSupportOnlyHandPoseHandoff());
                }
            }
            s_seam.handInWand = handInWand;
            s_seam.handInWandValid = handInWandValid;
            --s_seam.framesLeft;
            ++s_seam.frame;
            s_seam.elapsedMs += runtime_state::currentFrame().deltaSeconds * 1000.0f;

            struct Metrics
            {
                float worldC = -1, worldF = -1, handC = -1, handF = -1, baseC = -1, baseF = -1, handMove = -1,
                      handTurn = -1;
                bool switched = false;
            };

            std::array<Metrics, 2> m{};
            for (std::size_t h = 0; h < hands.size(); ++h) {
                const auto& previous = s_seam.hands[h];
                const auto& base = s_seam.baseline[h];
                const auto& now = hands[h];
                auto& out = m[h];
                out.switched = previous.source != now.source || previous.weapon != now.weapon;
                if (previous.weapon && previous.geometry && now.weapon && now.geometry) {
                    out.worldC = distance(previous.center, now.center);
                    out.worldF = distance(previous.tip, now.tip);
                }
                if (comparable(previous, now)) {
                    out.handC = distance(inHand(previous, previous.center), inHand(now, now.center));
                    out.handF = distance(inHand(previous, previous.tip), inHand(now, now.tip));
                }
                if (comparable(base, now)) {
                    out.baseC = distance(inHand(base, base.center), inHand(now, now.center));
                    out.baseF = distance(inHand(base, base.tip), inHand(now, now.tip));
                }
                if (previous.handValid && now.handValid) {
                    out.handMove =
                        dynamic_weapon_collision_policy::translationDeltaGameUnits(previous.handWorld, now.handWorld);
                    out.handTurn =
                        dynamic_weapon_collision_policy::rotationDeltaDegrees(previous.handWorld, now.handWorld);
                }
            }
            ROCK_LOG_INFO(Weapon,
                "SEAM frame={} event={} ms={:.1f} "
                "R[{} n={} switch={} geomWorldStep={:.2f}/{:.2f}gu geomInHandStep={:.2f}/{:.2f}gu "
                "geomInHandVsBefore={:.2f}/{:.2f}gu hand={:.2f}gu/{:.2f}deg] "
                "L[{} n={} switch={} geomWorldStep={:.2f}/{:.2f}gu geomInHandStep={:.2f}/{:.2f}gu "
                "geomInHandVsBefore={:.2f}/{:.2f}gu hand={:.2f}gu/{:.2f}deg] nativeState={}",
                s_seam.frame, s_seam.event ? s_seam.event : "?", s_seam.elapsedMs, seamSourceName(hands[0].source),
                hands[0].visibleCount, m[0].switched, m[0].worldC, m[0].worldF, m[0].handC, m[0].handF, m[0].baseC,
                m[0].baseF, m[0].handMove, m[0].handTurn, seamSourceName(hands[1].source), hands[1].visibleCount,
                m[1].switched, m[1].worldC, m[1].worldF, m[1].handC, m[1].handF, m[1].baseC, m[1].baseF, m[1].handMove,
                m[1].handTurn, f4vr::getNativeWeaponState(f4vr::getPlayer()));
            for (std::size_t h = 0; h < hands.size(); ++h) {
                const auto& base = s_seam.baseline[h];
                if (!m[h].switched || !comparable(base, hands[h]))
                    continue;
                const auto bc = inHand(base, base.center), bt = inHand(base, base.tip);
                const auto nc = inHand(hands[h], hands[h].center), nt = inHand(hands[h], hands[h].tip);
                ROCK_LOG_INFO(Weapon,
                    "SEAM switch frame={} hand={} {}->{} inHand before C=({:.2f},{:.2f},{:.2f}) "
                    "F=({:.2f},{:.2f},{:.2f}) now C=({:.2f},{:.2f},{:.2f}) F=({:.2f},{:.2f},{:.2f})",
                    s_seam.frame, h ? "left" : "right", seamSourceName(base.source), seamSourceName(hands[h].source),
                    bc.x, bc.y, bc.z, bt.x, bt.y, bt.z, nc.x, nc.y, nc.z, nt.x, nt.y, nt.z);
            }
            // Who hides a weapon this frame: the first culled node above each
            // slot's root, FRIK's Weapon node, ROCK's pending native cull,
            // the held-transfer phase and the native hide-owner flags.
            {
                const auto views = native_hand_equipment::equippedViews();
                const auto c0 = firstCulled(views[0].root);
                const auto c1 = firstCulled(views[1].root);
                const auto* weaponNode = f4vr::getWeaponNode();
                const auto* pending = transition.pendingNativeCullForTrace();
                ROCK_LOG_INFO(Weapon,
                    "SEAM cull frame={} slot0Root={:#x} slot0Culled='{}'@{} slot1Root={:#x} slot1Culled='{}'@{} "
                    "frikWeaponNodeCulled={} rockPendingCull={:#x} pendingIsSlot0={} heldPhase={} "
                    "nativeCullFlags={:#x}",
                    s_seam.frame, reinterpret_cast<std::uintptr_t>(views[0].root), c0.name, c0.depth,
                    reinterpret_cast<std::uintptr_t>(views[1].root), c1.name, c1.depth,
                    weaponNode ? (weaponNode->GetAppCulled() ? "yes" : "no") : "missing",
                    reinterpret_cast<std::uintptr_t>(pending), pending && pending == views[0].root,
                    transition.heldTransferPhaseForTrace(),
                    native_equipped_model_lifetime::playerWeaponHideOwnerFlags());
            }
            s_seam.hands = hands;
        } catch (...) {
            s_seam = {};
        }
    }
}
