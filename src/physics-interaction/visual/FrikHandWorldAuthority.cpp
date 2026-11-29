#include "physics-interaction/visual/FrikHandWorldAuthority.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <string_view>

#include "RockConfig.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/TransformMath.h"
#include "physics-interaction/core/RockRuntimeState.h"
#include "physics-interaction/hand/HandFrame.h"
#include "physics-interaction/hand/TrackedHandIsolationPolicy.h"
#include "physics-interaction/visual/FrikVisualAuthorityBridge.h"
#include "physics-interaction/visual/ScopeHandInputContinuityPolicy.h"
#include "physics-interaction/weapon/handling/WeaponInputFilter.h"

namespace rock::frik_hand_world_authority
{
    namespace
    {
        namespace registry_policy = hand_world_claim_registry_policy;

        // Scoped filtering: heavier, speed-adaptive smoothing while looking
        // through a scope, on top of or without the general preset.
        [[nodiscard]] bool scopedFilteringNow()
        {
            return (g_rockConfig.rockScopedFilterRotationSeconds > 0.0f ||
                       g_rockConfig.rockScopedFilterTranslationSeconds > 0.0f) &&
                frik_visual_authority::isLookingThroughScope();
        }

        [[nodiscard]] bool filteringConfigured()
        {
            return g_rockConfig.rockWeaponFilteringPreset > 0 || scopedFilteringNow();
        }

        [[nodiscard]] weapon_input_filter::Tuning activeFilterTuning()
        {
            if (!scopedFilteringNow())
                return weapon_input_filter::tuning(g_rockConfig.rockWeaponFilteringPreset);
            return { g_rockConfig.rockScopedFilterRotationSeconds, g_rockConfig.rockScopedFilterTranslationSeconds,
                g_rockConfig.rockScopedFilterReleaseDegreesPerSecond };
        }
        namespace isolation_policy = tracked_hand_isolation_policy;
        namespace scope_policy = scope_hand_input_continuity_policy;

        using frik_visual_authority::HandSolveState;
        using frik_visual_authority::TrackedHandKind;
        using registry_policy::DriverFrame;
        using registry_policy::DriverSample;
        using registry_policy::handIndex;

        constexpr const char* kScopeRecoveryTag = "ROCK_ScopeInputRecovery";
        // The API rejects negative priorities. Zero is the lowest accepted
        // priority; actual grip/collision owners retain their higher priority.
        constexpr int kScopeRecoveryPriority = 0;
        static_assert(kScopeRecoveryPriority >= 0);

        struct IsolationState
        {
            isolation_policy::RelationState relation{};
            isolation_policy::FrameResult result{};
            // The body hand node FRIK's solver wrote this frame.
            RE::NiTransform renderedHandNodeWorld{};
            bool renderedHandNodeValid = false;
            RE::NiTransform sampledArrayWorld{};
            bool sampledArrayValid = false;
        };

        /*
         * What AfterWorldFinal latched for a hand: the rendered flattened
         * bone, its node, the palm blend between them (flattened in node
         * space) and FRIK's verdict on the claim it solved that frame.
         */
        struct RenderedHand
        {
            RE::NiTransform flattenedWorld{};
            bool flattenedValid = false;
            RE::NiTransform nodeWorld{};
            bool nodeValid = false;
            RE::NiTransform palmBlend{};
            bool palmBlendValid = false;
            HandSolveState solveState = HandSolveState::SkeletonNotReady;
            RE::NiTransform solvedWrist{};
            std::uint64_t frameIndex = 0;
        };

        // The grip pivot a filter history started with, to report once how far
        // the measured pivot has moved since.
        struct FilterPivotTrace
        {
            std::uint64_t startSequence = 0;
            RE::NiPoint3 startPivot{};
            bool reported = false;
        };

        struct Service
        {
            std::array<weapon_input_filter::State, 2> weaponFilters{};
            std::array<FilterPivotTrace, 2> weaponFilterPivots{};
            std::array<DriverSample, 2> weaponWands{};
            std::array<DriverSample, 2> weaponFilteredWands{};
            std::uint64_t weaponPreparedFrame = 0;
            bool weaponFilteringEnabled = false;
            const char* weaponRoomSource = nullptr;
            registry_policy::Registry registry{};
            // This frame's controller driver per hand (FRIK's dampened weapon offset node).
            DriverFrame driverFrame{};
            // This frame's first-person hand per hand (FRIK's tracked target).
            std::array<DriverSample, 2> firstPersonInput{};
            scope_policy::Damping scopeDamping{};
            std::array<scope_policy::State, 2> scopeInputs{};
            std::array<scope_policy::Result, 2> scopeResults{};
            std::array<DriverSample, 2> scopeRecoveryWrists{};
            bool nativeRecoilControlled = false;
            std::array<RenderedHand, 2> rendered{};
            // The winner per hand at the end of the previous ROCK frame, for the trace.
            std::array<registry_policy::ConsumedTarget, 2> lastFrameTargets{};
            std::uint64_t rockFrameSequence = 0;
            std::uint64_t rockFrameIndex = 0;
            std::uint64_t observedFrameIndex = 0;
            // Latched by the first resolve of a frame; later resolves in the
            // same frame see no new kick and must not calibrate on it.
            bool recoilKickThisFrame = false;
            std::array<bool, 2> claimConsumedThisFrame{};
            // The winner per hand when FRIK's arm solve ran: what it solved to.
            std::array<registry_policy::ConsumedTarget, 2> consumedTargets{};
            std::array<IsolationState, 2> isolation{};
            // Frames left in the scope-edge guard (see noteScopeEdge).
            std::uint32_t scopeEdgeFramesRemaining = 0;
            // ROCK's own scope state last frame, for edges FRIK does not broadcast
            // (ROCK's manual/immersive activation).
            bool lastScopeMenuOpen = false;
            bool scopeStateKnown = false;
        };

        constexpr std::uint32_t kScopeEdgeGuardFrames = 2;

        Service g_service{};

        [[nodiscard]] const char* handName(const bool isLeft) { return isLeft ? "left" : "right"; }

        [[nodiscard]] DriverSample sampleTrackedHand(const bool isLeft, const TrackedHandKind kind,
            const char** failure = nullptr)
        {
            DriverSample sample{};
            RE::NiTransform world{};
            if (!frik_visual_authority::tryGetTrackedHandTransform(frik_visual_authority::handFromBool(isLeft), kind,
                    world, failure)) {
                return sample;
            }
            if (!transform_math::isNonCollapsedTransform(world)) {
                if (failure)
                    *failure = "driver-sample-invalid-transform";
                return sample;
            }
            sample.world = world;
            sample.valid = true;
            return sample;
        }

        // Recompose the controller chain without editing any engine node.
        // FRIK damps world only; its local chain remains current. Match its
        // recoil neutralizer instead of sampling the restored animated world.
        [[nodiscard]] DriverSample sampleRawDriver(const bool isLeft)
        {
            const auto* nodes = f4vr::getPlayerNodes();
            const auto* mode = f4vr::leftHandedModeSetting();
            if (!nodes || !mode)
                return {};
            const bool offhand = mode->GetBinary() != isLeft;
            const RE::NiAVObject* wand = offhand ? nodes->SecondaryWandNode : nodes->primaryWandNode;
            const RE::NiAVObject* node =
                offhand ? nodes->SecondaryMeleeWeaponOffsetNode2 : nodes->primaryWeaponOffsetNOde;
            const auto trackedWand = sampleTrackedHand(isLeft, TrackedHandKind::Wand);
            if (!wand || !node || !trackedWand.valid)
                return {};
            std::array<RE::NiTransform, 16> locals{};
            std::size_t depth = 0;
            while (node && node != wand && depth < locals.size()) {
                locals[depth++] = g_service.nativeRecoilControlled && node == nodes->primaryWeaponKickbackRecoilNode
                    ? transform_math::makeIdentityTransform<RE::NiTransform>()
                    : node->local;
                if (!scope_policy::usable(locals[depth - 1]))
                    return {};
                node = node->parent;
            }
            if (node != wand)
                return {};
            auto world = transform_math::orthonormalizedTransform(trackedWand.world);
            while (depth > 0)
                world = transform_math::composeTransforms(world, locals[--depth]);
            return { world, scope_policy::usable(world) };
        }

        // Accept ordinary tracked inputs directly. Scope recovery alone keeps
        // native first-person presentation separate from controller intent.
        void sampleTrackedInputs(const std::uint64_t sequence)
        {
            DriverFrame frame{};
            frame.sequence = sequence;
            const bool scoped = frik_visual_authority::isLookingThroughScope();
            const auto* camera = f4vr::getPlayerCamera();
            const auto* cameraRoot = camera ? camera->cameraRoot.get() : nullptr;
            const auto cameraPosition = cameraRoot ? cameraRoot->world.translate : RE::NiPoint3{};
            const bool cameraValid = cameraRoot && std::isfinite(cameraPosition.x) && std::isfinite(cameraPosition.y) &&
                std::isfinite(cameraPosition.z);
            for (std::size_t hand = 0; hand < 2; ++hand) {
                const bool isLeft = hand == handIndex(true);
                const char* driverFailure = "none";
                const char* handFailure = "none";
                const auto nativeDriver = sampleTrackedHand(isLeft, TrackedHandKind::WeaponOffset, &driverFailure);
                const auto nativeHand = sampleTrackedHand(isLeft, TrackedHandKind::FirstPersonHand, &handFailure);
                g_service.weaponFilteredWands[hand] = {};
                g_service.weaponWands[hand] =
                    filteringConfigured() ? sampleTrackedHand(isLeft, TrackedHandKind::Wand) : DriverSample{};
                // Compare the live (restored) graph with the neutral driver
                // only for diagnostics. It must never select filtered input.
                const auto* nodes = f4vr::getPlayerNodes();
                const auto* kick = nodes ? nodes->primaryWeaponKickbackRecoilNode : nullptr;
                if (logger::isInfoEnabled() && kick && scope_policy::usable(kick->local) &&
                    registry_policy::rotationDeltaDegrees(kick->local,
                        transform_math::makeIdentityTransform<RE::NiTransform>()) > 0.1f &&
                    logger::internal::shouldEmitSample(
                        isLeft ? "filter-recoil-input-left" : "filter-recoil-input-right", 100)) {
                    const auto neutralDriver = sampleRawDriver(isLeft);
                    ROCK_LOG_INFO(Weapon,
                        "FILTER_RECOIL_INPUT seq={} preset={} hand={} controlled={} immersive={} scoped={} "
                        "kick={:.4f}deg restoredVsNeutral={:.4f}gu/{:.4f}deg valid={}/{}",
                        sequence, g_rockConfig.rockWeaponFilteringPreset, handName(isLeft),
                        g_service.nativeRecoilControlled, g_rockConfig.rockImmersiveRecoil, scoped,
                        registry_policy::rotationDeltaDegrees(kick->local,
                            transform_math::makeIdentityTransform<RE::NiTransform>()),
                        neutralDriver.valid && nativeDriver.valid
                            ? registry_policy::translationDeltaGameUnits(nativeDriver.world, neutralDriver.world)
                            : -1.0f,
                        neutralDriver.valid && nativeDriver.valid
                            ? registry_policy::rotationDeltaDegrees(nativeDriver.world, neutralDriver.world)
                            : -1.0f,
                        nativeDriver.valid, neutralDriver.valid);
                }
                auto& state = g_service.scopeInputs[hand];
                const bool wasRecovering = state.recovering;
                const bool needsRaw = (scoped && g_service.scopeDamping.valid && g_service.scopeDamping.enabled &&
                                          !g_service.scopeDamping.inScope) ||
                    state.suspended || state.recovering;
                const auto raw = needsRaw ? sampleRawDriver(isLeft) : DriverSample{};
                auto& result = g_service.scopeResults[hand];
                result = scope_policy::resolve(state, g_service.scopeDamping, scoped, sequence, raw, nativeDriver,
                    nativeHand, cameraPosition, cameraValid);
                frame.hands[hand] = result.driver;
                g_service.firstPersonInput[hand] = result.hand;
                if ((!nativeDriver.valid || !nativeHand.valid) && logger::isWarnEnabled() &&
                    logger::internal::shouldEmitSample(isLeft ? "hand-input-native-left" : "hand-input-native-right",
                        2000)) {
                    ROCK_LOG_WARN(Hand,
                        "HAND_INPUT_NATIVE seq={} hand={} driver={} firstPerson={} resolvedDriver={} resolvedHand={} "
                        "scoped={} corrected={} recovering={}",
                        sequence, handName(isLeft), driverFailure, handFailure, result.driver.valid, result.hand.valid,
                        scoped, result.corrected, state.recovering);
                }
                g_service.scopeRecoveryWrists[hand] = {};
                if (wasRecovering != state.recovering) {
                    ROCK_LOG_INFO(Hand,
                        "Scope input recovery hand={} state={} sequence={} valid={} residual={:.3f}gu/{:.3f}deg "
                        "native=({:.2f},{:.2f},{:.2f}) input=({:.2f},{:.2f},{:.2f})",
                        handName(isLeft), state.recovering ? "started" : "finished", sequence, result.hand.valid,
                        result.residualGameUnits, result.residualDegrees, nativeHand.world.translate.x,
                        nativeHand.world.translate.y, nativeHand.world.translate.z, result.hand.world.translate.x,
                        result.hand.world.translate.y, result.hand.world.translate.z);
                }
                if (result.corrected && !result.hand.valid) {
                    ROCK_LOG_SAMPLE_WARN(Hand, 2000,
                        "Scope input recovery unavailable hand={} raw={} nativeHand={} relation={} camera={}; "
                        "interaction input disabled",
                        handName(isLeft), raw.valid, nativeHand.valid, state.relationValid, cameraValid);
                }
            }
            g_service.driverFrame = frame;
        }

        /*
         * FRIK's verdict on the claim it solved in the frame just rendered
         * replaces the old rendered-wrist heuristic: an Unreachable verdict
         * marks the winning claim so its owner's publishes report failure
         * until FRIK follows the claim again.
         */
        void applySolveResults()
        {
            for (std::size_t hand = 0; hand < 2; ++hand) {
                const bool isLeft = hand == handIndex(true);
                const RenderedHand& rendered = g_service.rendered[hand];
                registry_policy::Claim* top = nullptr;
                for (auto& claim : g_service.registry.claims) {
                    if (claim.valid && claim.isLeft == isLeft &&
                        (!top || claim.priority > top->priority ||
                            (claim.priority == top->priority && claim.publishOrder > top->publishOrder))) {
                        top = &claim;
                    }
                }
                if (!top) {
                    continue;
                }
                switch (rendered.solveState) {
                case HandSolveState::Consumed:
                    top->fallbackReported = false;
                    break;
                case HandSolveState::Unreachable:
                    if (!top->fallbackReported) {
                        top->fallbackReported = true;
                        ROCK_LOG_SAMPLE_WARN(Hand, 2000,
                            "FRIK solved the tracked {} hand instead of ROCK claim '{}' (priority {}): the target is "
                            "unreachable for this arm; the owner's publishes report failure until FRIK follows the "
                            "claim again.",
                            handName(isLeft), top->tag.data(), top->priority);
                    }
                    break;
                default:
                    break;
                }
            }
        }

        [[nodiscard]] bool frikClearHandWorld(const char* tag, const bool isLeft)
        {
            const auto* frikApi = frik_visual_authority::api();
            return frikApi && frikApi->clearHandWorldTransform &&
                frikApi->clearHandWorldTransform(tag, frik_visual_authority::handFromBool(isLeft));
        }

    }

    void loadScopeDampingConfig()
    {
        scope_policy::Damping config{};
        const auto* api = frik_visual_authority::api();
        if (api && api->getConfigValue) {
            const auto readFlag = [api](const char* key, bool& value) {
                std::array<char, 16> text{};
                api->getConfigValue("Fallout4VRBody", key, text.data(), static_cast<int>(text.size()), "true");
                value = _stricmp(text.data(), "true") == 0 || std::strcmp(text.data(), "1") == 0;
                return value || _stricmp(text.data(), "false") == 0 || std::strcmp(text.data(), "0") == 0;
            };
            const auto readFactor = [api](const char* key, float& value) {
                std::array<char, 32> text{};
                api->getConfigValue("Fallout4VRBody", key, text.data(), static_cast<int>(text.size()), "0.7");
                char* end = nullptr;
                value = std::strtof(text.data(), &end);
                return end != text.data() && *end == '\0' && std::isfinite(value) && value >= 0.0f && value < 1.0f;
            };
            config.valid = readFlag("DampenHands", config.enabled) &&
                readFlag("DampenHandsInVanillaScope", config.inScope) &&
                readFactor("DampenHandsTranslation", config.translation) &&
                readFactor("DampenHandsRotation", config.rotation);
        }
        g_service.scopeDamping = config;
        ROCK_LOG_INFO(Hand, "Scope input continuity: FRIK damping valid={} enabled={} scoped={} factors={:.3f}/{:.3f}",
            config.valid, config.enabled, config.inScope, config.translation, config.rotation);
    }

    void noteNativeRecoilControlled(const bool controlled) noexcept { g_service.nativeRecoilControlled = controlled; }

    std::uint8_t scopeInputRecoveryMask() noexcept
    {
        return static_cast<std::uint8_t>(
            (g_service.scopeResults[0].corrected ? 1 : 0) | (g_service.scopeResults[1].corrected ? 2 : 0));
    }

    void captureRenderedFrame(const FrameHandSamples& samples)
    {
        for (std::size_t hand = 0; hand < 2; ++hand) {
            const bool isLeft = hand == handIndex(true);
            const RawHandSample& sample = isLeft ? samples.left : samples.right;
            RenderedHand& rendered = g_service.rendered[hand];
            rendered.flattenedWorld = sample.flattenedHandWorld;
            rendered.flattenedValid =
                sample.flattenedHandValid && transform_math::isNonCollapsedTransform(sample.flattenedHandWorld);
            rendered.nodeWorld = sample.bodyHandNodeWorld;
            rendered.nodeValid =
                sample.bodyHandNodeValid && transform_math::isNonCollapsedTransform(sample.bodyHandNodeWorld);
            // Keep finite local calibration across an invalid arm solve. The
            // skeleton-release path clears it with the rest of the service.
            if (rendered.flattenedValid && rendered.nodeValid) {
                const RE::NiTransform blend = transform_math::composeTransforms(
                    transform_math::invertTransform(transform_math::orthonormalizedTransform(rendered.nodeWorld)),
                    rendered.flattenedWorld);
                if (transform_math::isNonCollapsedTransform(blend)) {
                    rendered.palmBlend = blend;
                    rendered.palmBlendValid = true;
                }
            }
            rendered.solveState = frik_visual_authority::getHandSolveResult(frik_visual_authority::handFromBool(isLeft),
                rendered.solvedWrist);
            rendered.frameIndex = g_service.rockFrameIndex;
        }
    }

    void beginRockFrame(const std::uint64_t sequence)
    {
        g_service.rockFrameSequence = sequence;
        ++g_service.rockFrameIndex;
        const bool scopeOpen = runtime_state::isScopeMenuOpenNow();
        if (g_service.scopeStateKnown && scopeOpen != g_service.lastScopeMenuOpen) {
            noteScopeEdge();
        }
        g_service.lastScopeMenuOpen = scopeOpen;
        g_service.scopeStateKnown = true;
        sampleTrackedInputs(sequence);
        applySolveResults();
        for (std::size_t hand = 0; hand < 2; ++hand) {
            const bool isLeft = hand == handIndex(true);
            g_service.claimConsumedThisFrame[hand] = registry_policy::hasClaim(g_service.registry, isLeft);
            g_service.consumedTargets[hand] = registry_policy::snapshotConsumedTarget(g_service.registry, isLeft);
            auto& state = g_service.isolation[hand];
            state.result = {};
            state.renderedHandNodeValid = false;
            state.sampledArrayValid = false;
        }
    }

    void noteScopeEdge() { g_service.scopeEdgeFramesRemaining = kScopeEdgeGuardFrames; }

    bool tryGetInputDriverWorld(const bool isLeft, RE::NiTransform& outWorld)
    {
        outWorld = {};
        const auto& frame = g_service.driverFrame;
        const auto& sample = frame.hands[handIndex(isLeft)];
        if (frame.sequence == 0 || frame.sequence != g_service.rockFrameSequence || !sample.valid) {
            return false;
        }
        outWorld = sample.world;
        return true;
    }

    bool tryGetTrackedWandWorld(const bool isLeft, RE::NiTransform& outWorld)
    {
        const auto wand = sampleTrackedHand(isLeft, TrackedHandKind::Wand);
        outWorld = wand.world;
        return wand.valid;
    }

    void prepareWeaponInputs(std::uint64_t ownership, std::uint64_t generation, bool enabled)
    {
        const auto& frame = runtime_state::currentFrame();
        enabled = enabled && ownership && generation && filteringConfigured() && frame.weaponDrawn &&
            frame.localSkeletonReady && !frame.localMenuBlocking && !frame.compatibilityConfigBlocking &&
            frame.playerSpace.valid;
        // Controller history belongs to the physical hand. Native equipment
        // ownership changes must not discard the incoming loose-hand filter.
        g_service.weaponFilteringEnabled = enabled;
        g_service.weaponPreparedFrame = frame.frameIndex;
    }

    bool weaponFilteringActive()
    {
        return filteringConfigured() && g_service.weaponFilteringEnabled &&
            g_service.weaponPreparedFrame == runtime_state::currentFrame().frameIndex;
    }

    bool tryGetWeaponWandWorld(bool isLeft, RE::NiTransform& outWorld)
    {
        outWorld = {};
        if (!weaponFilteringActive()) {
            const auto wand = sampleTrackedHand(isLeft, TrackedHandKind::Wand);
            outWorld = wand.world;
            return wand.valid;
        }
        return tryGetHandlingWandWorld(isLeft, outWorld);
    }

    bool tryGetHandlingWandWorld(bool isLeft, RE::NiTransform& outWorld)
    {
        outWorld = {};
        const auto& frame = runtime_state::currentFrame();
        const bool enabled = filteringConfigured() && frame.localSkeletonReady && !frame.localMenuBlocking &&
            !frame.compatibilityConfigBlocking && frame.playerSpace.valid;
        if (!enabled || frame.playerSpace.source != g_service.weaponRoomSource) {
            g_service.weaponFilters = {};
            g_service.weaponFilteredWands = {};
        }
        g_service.weaponRoomSource = frame.playerSpace.source;
        if (!enabled) {
            const auto wand = sampleTrackedHand(isLeft, TrackedHandKind::Wand);
            outWorld = wand.world;
            return wand.valid;
        }
        const auto index = handIndex(isLeft);
        auto& cached = g_service.weaponFilteredWands[index];
        if (cached.valid) {
            outWorld = cached.world;
            return true;
        }
        const auto& wand = g_service.weaponWands[index];
        RE::NiTransform hand{};
        if (!wand.valid || !hasCalibratedRawHandFrame(isLeft) || !tryGetRawHandWorld(isLeft, hand) ||
            !weapon_input_filter::usable(hand)) {
            g_service.weaponFilters[index] = {};
            ROCK_LOG_SAMPLE_WARN(Weapon, 2000, "Weapon filtering input unavailable hand={}", handName(isLeft));
            return false;
        }
        // Keep Off's isolated hand as the baseline. Controller history contains
        // only the wand, never an animated offset or an inverse native kick.
        const auto palmWorld = computeGrabPalmPointWorldFromHandBasis(hand, isLeft);
        const auto pivot = transform_math::worldPointToLocal(wand.world, palmWorld);
        auto& filter = g_service.weaponFilters[index];
        cached.valid = weapon_input_filter::update(filter, wand.world, frame.playerSpace.world, pivot,
            frame.frameIndex, frame.deltaSeconds, frame.timing.discontinuity, activeFilterTuning(), cached.world);
        /*
         * The palm should hold one place in the controller frame. A pivot far
         * from the one the history started with means one of the two frames had
         * the hand away from its controller; the frame count tells which (the
         * first frame after a load moves within a frame or two).
         */
        constexpr float kPivotTraceGameUnits = 5.0f;
        auto& trace = g_service.weaponFilterPivots[index];
        if (!filter.valid) {
            trace = {};
        } else if (trace.startSequence != filter.startSequence) {
            trace = { filter.startSequence, pivot, false };
        } else if (!trace.reported && vector_math::distance(pivot, trace.startPivot) > kPivotTraceGameUnits) {
            trace.reported = true;
            ROCK_LOG_INFO(Weapon,
                "Weapon filtering grip pivot hand={} moved {:.2f}gu {} frames after the filter started: "
                "start=({:.2f},{:.2f},{:.2f}) now=({:.2f},{:.2f},{:.2f})",
                handName(isLeft), vector_math::distance(pivot, trace.startPivot),
                frame.frameIndex - filter.startSequence, trace.startPivot.x, trace.startPivot.y, trace.startPivot.z,
                pivot.x, pivot.y, pivot.z);
        }
        outWorld = cached.world;
        return cached.valid;
    }

    bool filterHeldProxyWorld(bool isLeft, RE::NiTransform& proxyWorld)
    {
        if (!filteringConfigured())
            return true;
        // Filtering is optional smoothing. A frame without filter input (lost
        // controller tracking, uncalibrated hand) holds the unfiltered target;
        // failing here released the held object.
        RE::NiTransform filteredWand{};
        const auto& tracked = g_service.weaponWands[handIndex(isLeft)];
        if (!tryGetHandlingWandWorld(isLeft, filteredWand) || !tracked.valid) {
            return weapon_input_filter::usable(proxyWorld);
        }
        proxyWorld = weapon_input_filter::applyProxyTrackingCorrection(proxyWorld, tracked.world, filteredWand);
        if (logger::isDebugEnabled() &&
            logger::internal::shouldEmitSample(isLeft ? "held-input-filter-left" : "held-input-filter-right", 1000)) {
            ROCK_LOG_DEBUG(Hand, "Held input filtering hand={} preset={} frame={} correction={:.4f}gu/{:.3f}deg",
                handName(isLeft), g_rockConfig.rockWeaponFilteringPreset, runtime_state::currentFrame().frameIndex,
                registry_policy::translationDeltaGameUnits(tracked.world, filteredWand),
                registry_policy::rotationDeltaDegrees(tracked.world, filteredWand));
        }
        return weapon_input_filter::usable(proxyWorld);
    }

    bool tryGetWeaponDriverWorld(bool isLeft, RE::NiTransform& outWorld)
    {
        if (!weaponFilteringActive())
            return tryGetInputDriverWorld(isLeft, outWorld);
        RE::NiTransform filteredWand{};
        outWorld = {};
        if (!tryGetWeaponWandWorld(isLeft, filteredWand))
            return false;
        RE::NiTransform driver{};
        if (!tryGetInputDriverWorld(isLeft, driver))
            return false;
        outWorld = weapon_input_filter::applyTrackingCorrection(driver, g_service.weaponWands[handIndex(isLeft)].world,
            filteredWand);
        return weapon_input_filter::usable(outWorld);
    }

    bool tryGetWeaponHandWorld(bool isLeft, RE::NiTransform& outWorld)
    {
        if (!weaponFilteringActive())
            return tryGetRawHandWorld(isLeft, outWorld);
        RE::NiTransform filteredWand{}, hand{};
        outWorld = {};
        if (!tryGetWeaponWandWorld(isLeft, filteredWand) || !tryGetRawHandWorld(isLeft, hand))
            return false;
        outWorld = weapon_input_filter::applyTrackingCorrection(hand, g_service.weaponWands[handIndex(isLeft)].world,
            filteredWand);
        return weapon_input_filter::usable(outWorld);
    }

    bool publish(const char* tag, const bool isLeft, const RE::NiTransform& requestedTarget, const int priority)
    {
        if (!tag) {
            return false;
        }
        /*
         * FRIK copies the target rotation into the arm, so a basis that is
         * not a rotation would stretch the rendered hand and come back as
         * this frame's bone input. Small drift is renormalized; anything
         * larger is a broken owner and fails closed.
         */
        if (!registry_policy::isUsableTargetRotation(requestedTarget)) {
            ROCK_LOG_SAMPLE_WARN(Hand, 2000,
                "HandWorldAuthority refused claim '{}' hand={}: target rotation is not a rotation (orthonormality "
                "error {:.4f}); the owner runs its failure path",
                tag, handName(isLeft), transform_math::storedRotationOrthonormalityError(requestedTarget.rotate));
            return false;
        }
        const RE::NiTransform worldTarget = transform_math::orthonormalizedTransform(requestedTarget);

        const std::string_view tagView(tag);
        const auto* frikApi = frik_visual_authority::api();
        if (!frikApi || !frikApi->setHandWorldTransform ||
            !frikApi->setHandWorldTransform(tag, frik_visual_authority::handFromBool(isLeft), worldTarget, priority)) {
            return false;
        }

        const auto result = registry_policy::commit(g_service.registry, tagView, isLeft, priority, worldTarget);
        switch (result) {
        case registry_policy::CommitResult::Inserted:
            return true;
        case registry_policy::CommitResult::Updated: {
            /*
             * FRIK holds the new target, but while it reports the target
             * unreachable the owner is told the claim is not held. Publishing
             * keeps FRIK current so a reachable target ends the episode.
             */
            const registry_policy::Claim* claim = registry_policy::find(g_service.registry, tagView, isLeft);
            return claim && !claim->fallbackReported;
        }
        case registry_policy::CommitResult::Full:
            // FRIK holds the claim but ROCK cannot follow it: undo so ROCK's
            // readers never disagree with FRIK about who owns the hand.
            (void)frikClearHandWorld(tag, isLeft);
            ROCK_LOG_ERROR(Hand, "HandWorldAuthority registry is full ({} claims); claim '{}' hand={} was withdrawn",
                registry_policy::kMaxClaims, tag, handName(isLeft));
            return false;
        default:
            (void)frikClearHandWorld(tag, isLeft);
            return false;
        }
    }

    bool clear(const char* tag, const bool isLeft)
    {
        if (!tag) {
            return false;
        }
        const bool removed = registry_policy::remove(g_service.registry, std::string_view(tag), isLeft);
        const bool cleared = frikClearHandWorld(tag, isLeft);
        return removed || cleared;
    }

    bool hasActiveClaim(const bool isLeft) { return registry_policy::hasClaim(g_service.registry, isLeft); }

    bool wasClaimConsumedThisFrame(const bool isLeft) { return g_service.claimConsumedThisFrame[handIndex(isLeft)]; }

    bool tryGetPublishedHandWorld(const bool isLeft, RE::NiTransform& outWorld, const char* excludedTag,
        const int maximumPriority)
    {
        outWorld = {};
        const std::string_view excluded = excludedTag ? std::string_view(excludedTag) : std::string_view{};
        const auto* best = registry_policy::winner(g_service.registry, isLeft, excluded, maximumPriority);
        if (!best) {
            return false;
        }
        outWorld = best->target;
        return true;
    }

    bool tryGetPublishedHandClaim(const bool isLeft, registry_policy::Claim& outClaim)
    {
        outClaim = {};
        const auto* best = registry_policy::winner(g_service.registry, isLeft);
        if (!best)
            return false;
        outClaim = *best;
        return true;
    }

    void resolveRawHands(const FrameHandSamples& samples)
    {
        // Called once from the frame entry (before the scope sync and provider
        // callbacks) and again from the physics update; only the first call of
        // a frame advances the probe counters.
        const bool firstResolveThisFrame = g_service.observedFrameIndex != g_service.rockFrameIndex;
        g_service.observedFrameIndex = g_service.rockFrameIndex;
        if (firstResolveThisFrame) {
            g_service.recoilKickThisFrame = samples.recoilKickThisFrame;
        }
        const bool recoilKickThisFrame = g_service.recoilKickThisFrame || samples.recoilKickThisFrame;

        for (std::size_t hand = 0; hand < 2; ++hand) {
            const bool isLeft = hand == handIndex(true);
            const RawHandSample& sample = isLeft ? samples.left : samples.right;
            const RenderedHand& rendered = g_service.rendered[hand];
            auto& state = g_service.isolation[hand];

            /*
             * The rendered hand is the last final frame's flattened bone: at
             * AfterArmSolve the live bone array may have been rebuilt before
             * IK and is not that final render. The body hand node is live. The
             * isolation policy measures the palm blend as flattened versus
             * node in the same frame, so the node is carried through the palm
             * blend latched at the last world final to make a matching pair.
             */
            if (firstResolveThisFrame) {
                state.renderedHandNodeWorld = sample.bodyHandNodeWorld;
                state.renderedHandNodeValid = sample.bodyHandNodeValid;
                state.sampledArrayWorld = sample.flattenedHandWorld;
                state.sampledArrayValid = sample.flattenedHandValid;
            }
            // Before the first final capture there is no palm blend yet. Use
            // the current solved node, never the unfinished array as input.
            RE::NiTransform flattenedNow = sample.bodyHandNodeWorld;
            bool flattenedNowValid = sample.bodyHandNodeValid;
            if (sample.bodyHandNodeValid && rendered.palmBlendValid) {
                const RE::NiTransform synthesized =
                    transform_math::composeTransforms(sample.bodyHandNodeWorld, rendered.palmBlend);
                if (transform_math::isNonCollapsedTransform(synthesized)) {
                    flattenedNow = synthesized;
                    flattenedNowValid = true;
                }
            }

            isolation_policy::FrameInput input{};
            input.firstPersonHandValid = g_service.firstPersonInput[hand].valid;
            input.firstPersonHandWorld = g_service.firstPersonInput[hand].world;
            // Around a scope edge the first-person tree carries the native
            // scope reset: reconstruct through the last sound relation and
            // never calibrate on it.
            input.firstPersonInputCorrected =
                g_service.scopeEdgeFramesRemaining > 0 || g_service.scopeResults[hand].corrected;
            input.bodyHandNodeWorld = sample.bodyHandNodeWorld;
            input.bodyHandNodeValid = sample.bodyHandNodeValid;
            input.flattenedHandWorld = flattenedNow;
            input.flattenedHandValid = flattenedNowValid;
            input.retainedPalmBlend = rendered.palmBlend;
            input.retainedPalmBlendValid = rendered.palmBlendValid;
            input.claimConsumed = g_service.claimConsumedThisFrame[hand];
            input.calibrationAllowed = !recoilKickThisFrame && !input.firstPersonInputCorrected;
            state.result = isolation_policy::resolveFrame(state.relation, input);
            if (state.result.valid &&
                (!input.bodyHandNodeValid || !transform_math::isNonCollapsedTransform(input.bodyHandNodeWorld))) {
                ROCK_LOG_SAMPLE_WARN(Hand, 2000,
                    "HAND_INPUT_RECOVERY frame={} hand={} source=current-input-retained-palm bodyValid={} "
                    "bodyFinite={} claimConsumed={}",
                    g_service.rockFrameSequence, handName(isLeft), input.bodyHandNodeValid,
                    transform_math::isNonCollapsedTransform(input.bodyHandNodeWorld), input.claimConsumed);
            }
            // Include later resolves: the body tree can fail after the first
            // sample of the frame, before the weapon consumes this result.
            if (!state.result.valid && logger::isWarnEnabled() &&
                logger::internal::shouldEmitSample(isLeft ? "hand-input-isolation-left" : "hand-input-isolation-right",
                    2000)) {
                ROCK_LOG_WARN(Hand,
                    "HAND_INPUT_ISOLATION seq={} hand={} firstResolve={} source={} driverSeq={} driverValid={} "
                    "firstPerson(valid/finite/scale)={}/{}/{:.8f} body(valid/finite/scale)={}/{}/{:.8f} "
                    "flattened(valid/finite/scale)={}/{}/{:.8f} sampledArrayValid={} palmBlendValid={} "
                    "relation(valid/accepted/rejected)={}/{}/{} claimConsumed={} calibrationAllowed={} corrected={} "
                    "recoil={}",
                    g_service.rockFrameSequence, handName(isLeft), firstResolveThisFrame, rawHandSourceName(isLeft),
                    g_service.driverFrame.sequence, g_service.driverFrame.hands[hand].valid, input.firstPersonHandValid,
                    transform_math::isNonCollapsedTransform(input.firstPersonHandWorld), input.firstPersonHandWorld.scale,
                    input.bodyHandNodeValid, transform_math::isNonCollapsedTransform(input.bodyHandNodeWorld),
                    input.bodyHandNodeWorld.scale, input.flattenedHandValid,
                    transform_math::isNonCollapsedTransform(input.flattenedHandWorld), input.flattenedHandWorld.scale,
                    sample.flattenedHandValid, rendered.palmBlendValid, state.relation.valid,
                    state.relation.acceptedSamples, state.relation.rejectedSamples, input.claimConsumed,
                    input.calibrationAllowed, input.firstPersonInputCorrected, recoilKickThisFrame);
            }
            g_service.scopeRecoveryWrists[hand] = {};
            if (g_service.scopeResults[hand].corrected && state.result.valid && state.relation.valid) {
                const auto wrist =
                    transform_math::composeTransforms(input.firstPersonHandWorld, state.relation.firstPersonToBodyHand);
                g_service.scopeRecoveryWrists[hand] = { wrist, scope_policy::usable(wrist) };
            }
            if (!firstResolveThisFrame) {
                continue;
            }
            // The scope-edge guard (noteScopeEdge) is a backstop for the native
            // tree reset; say when it engaged so a guard that hides a real
            // input fault stays visible.
            if (input.firstPersonInputCorrected && !input.claimConsumed &&
                state.result.source == isolation_policy::RawHandSource::Reconstructed &&
                g_service.scopeEdgeFramesRemaining == kScopeEdgeGuardFrames) {
                ROCK_LOG_DEBUG(Hand, "HandWorldAuthority scope-edge guard reconstructed the {} hand for {} frames",
                    handName(isLeft), kScopeEdgeGuardFrames);
            }
        }
    }

    bool tryGetRawHandWorld(const bool isLeft, RE::NiTransform& outWorld)
    {
        const auto& state = g_service.isolation[handIndex(isLeft)];
        if (!state.result.valid) {
            outWorld = {};
            return false;
        }
        outWorld = state.result.rawHandWorld;
        return true;
    }

    bool hasCalibratedRawHandFrame(const bool isLeft)
    {
        const auto& state = g_service.isolation[handIndex(isLeft)];
        return isolation_policy::canDriveExternalPose(state.relation, state.result);
    }

    bool tryGetPresentedHandWorld(const bool isLeft, RE::NiTransform& outWorld)
    {
        const auto& rendered = g_service.rendered[handIndex(isLeft)];
        if (!rendered.flattenedValid) {
            outWorld = {};
            return false;
        }
        outWorld = rendered.flattenedWorld;
        return true;
    }

    const char* rawHandSourceName(const bool isLeft)
    {
        switch (g_service.isolation[handIndex(isLeft)].result.source) {
        case isolation_policy::RawHandSource::Flattened:
            return "flattened";
        case isolation_policy::RawHandSource::Reconstructed:
            return "reconstructed";
        case isolation_policy::RawHandSource::FlattenedContaminated:
            return "contaminated";
        default:
            return "none";
        }
    }

    void endRockFrame()
    {
        for (std::size_t hand = 0; hand < 2; ++hand) {
            const bool isLeft = hand == handIndex(true);
            const auto& wrist = g_service.scopeRecoveryWrists[hand];
            const auto* otherClaim = registry_policy::winner(g_service.registry, isLeft, kScopeRecoveryTag);
            RE::NiTransform solved{};
            const bool externalClaim = !g_service.claimConsumedThisFrame[hand] &&
                frik_visual_authority::getHandSolveResult(frik_visual_authority::handFromBool(isLeft), solved) !=
                    HandSolveState::NoClaim;
            if (g_service.scopeResults[hand].corrected && wrist.valid && !otherClaim && !externalClaim) {
                // A free hand needs the same correction as the weapon inputs.
                // End-of-ROCK publication is still inside AfterArmSolve; FRIK
                // re-solves it this frame. Grip/collision claims remain owners.
                if (!publish(kScopeRecoveryTag, isLeft, wrist.world, kScopeRecoveryPriority)) {
                    ROCK_LOG_SAMPLE_WARN(Hand, 2000,
                        "Scope input recovery hand={} could not publish the corrected wrist", handName(isLeft));
                }
            } else if (registry_policy::find(g_service.registry, kScopeRecoveryTag, isLeft)) {
                (void)clear(kScopeRecoveryTag, isLeft);
            }
            g_service.lastFrameTargets[hand] = registry_policy::snapshotConsumedTarget(g_service.registry, isLeft);
        }
        if (g_service.scopeEdgeFramesRemaining > 0) {
            --g_service.scopeEdgeFramesRemaining;
        }
    }

    void clearAllClaims()
    {
        g_service.weaponFilters = {};
        g_service.weaponFilteredWands = {};
        g_service.weaponFilteringEnabled = false;
        for (const auto& claim : g_service.registry.claims) {
            if (claim.valid) {
                (void)frikClearHandWorld(claim.tag.data(), claim.isLeft);
            }
        }
        registry_policy::clearAll(g_service.registry);
        g_service.claimConsumedThisFrame = {};
        g_service.consumedTargets = {};
        g_service.lastFrameTargets = {};
        g_service.scopeInputs = {};
        g_service.scopeResults = {};
        g_service.scopeRecoveryWrists = {};
    }

    void resetForSkeletonRelease()
    {
        g_service.weaponFilters = {};
        g_service.weaponFilteredWands = {};
        g_service.weaponFilteringEnabled = false;
        // A guard armed on an edge that coincides with the rebuild still covers
        // the new skeleton's first calibration frames.
        g_service.scopeStateKnown = false;
        g_service.driverFrame = {};
        g_service.firstPersonInput = {};
        g_service.scopeInputs = {};
        g_service.scopeResults = {};
        g_service.scopeRecoveryWrists = {};
        g_service.nativeRecoilControlled = false;
        g_service.rendered = {};
        registry_policy::clearAll(g_service.registry);
        g_service.claimConsumedThisFrame = {};
        g_service.consumedTargets = {};
        g_service.lastFrameTargets = {};
        for (auto& state : g_service.isolation) {
            state = {};
        }
    }
}
