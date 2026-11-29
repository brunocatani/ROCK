// Smooths the controller input that drives the equipped weapon, with
// speed-adaptive time constants.
#pragma once

#include "physics-interaction/TransformMath.h"
#include "physics-interaction/hand/HandVisual.h"
#include "physics-interaction/visual/HandWorldClaimRegistryPolicy.h"

namespace rock::weapon_input_filter
{
    // releaseDegreesPerSecond > 0 makes the smoothing speed-adaptive: each
    // time constant scales by release / (release + controller rotation speed),
    // full while the hand holds still and fading as it swings.
    struct Tuning
    {
        float rotationSeconds;
        float translationSeconds;
        float releaseDegreesPerSecond = 0.0f;
    };

    [[nodiscard]] inline Tuning tuning(int preset)
    {
        switch (preset) {
        case 1:
            return { 0.012f, 0.006f };
        case 2:
            return { 0.025f, 0.012f };
        case 3:
            return { 0.045f, 0.022f };
        case 4:
            return { 0.070f, 0.035f };
        default:
            return {};
        }
    }

    [[nodiscard]] inline bool usable(const RE::NiTransform& value)
    {
        return transform_math::isNonCollapsedTransform(value) && value.scale > 0.000001f &&
            hand_world_claim_registry_policy::isUsableTargetRotation(value);
    }

    struct State
    {
        RE::NiTransform filteredLocal{};
        RE::NiTransform output{};
        RE::NiTransform lastLocal{};
        std::uint64_t sequence = 0;
        // The frame this history started on.
        std::uint64_t startSequence = 0;
        bool valid = false;
    };

    // Reframe the existing input by controller motion only. An animated offset
    // node is not a controller frame: FRIK may restore native recoil there after
    // solving the neutral hand, so its inverse would subtract recoil from input.
    [[nodiscard]] inline RE::NiTransform applyTrackingCorrection(const RE::NiTransform& input,
        const RE::NiTransform& trackedWand, const RE::NiTransform& filteredWand)
    {
        return transform_math::composeTransforms(filteredWand,
            transform_math::composeTransforms(transform_math::invertTransform(trackedWand), input));
    }

    // Generated grab proxies store column axes; TransformMath uses row axes.
    // Correct the row view, then restore proxy storage before driving Havok.
    [[nodiscard]] inline RE::NiTransform applyProxyTrackingCorrection(RE::NiTransform proxy,
        const RE::NiTransform& trackedWand, const RE::NiTransform& filteredWand)
    {
        proxy.rotate = transform_math::transposeRotation(proxy.rotate);
        proxy = applyTrackingCorrection(proxy, trackedWand, filteredWand);
        proxy.rotate = transform_math::transposeRotation(proxy.rotate);
        return proxy;
    }

    /*
     * State is in room space: locomotion and artificial turning transport it
     * without filtering. The caller resets on ownership/tracking discontinuity.
     *
     * Rotation lags more than translation, and the lag turns the output about
     * pivotInTarget, the grip in the controller frame, so the grip stays in the
     * hand while the weapon's angle catches up. The pivot is read every frame
     * and never kept: the state is the filtered pose alone, and the pivot only
     * names the point of it that follows the translation filter. A pivot kept
     * from the first frame stays wrong until the next reset when that frame
     * has the hand away from its controller, as the first frame after a load
     * can, and every rotation then swings the weapon about that far point.
     * Moving the pivot never steps the output, so recoil or animation in the
     * measured grip cannot enter the tracking history through it.
     */
    [[nodiscard]] inline bool update(State& state, const RE::NiTransform& target, const RE::NiTransform& room,
        const RE::NiPoint3& pivotInTarget, std::uint64_t sequence, float dt, bool discontinuity, Tuning config,
        RE::NiTransform& output)
    {
        output = {};
        if (!sequence || !usable(target) || !usable(room) || !std::isfinite(pivotInTarget.x) ||
            !std::isfinite(pivotInTarget.y) || !std::isfinite(pivotInTarget.z)) {
            state = {};
            return false;
        }
        if (config.rotationSeconds <= 0.0f && config.translationSeconds <= 0.0f) {
            state = {};
            output = target;
            return true;
        }
        if (state.valid && sequence == state.sequence) {
            output = state.output;
            return true;
        }
        const auto local = transform_math::composeTransforms(transform_math::invertTransform(room), target);
        const bool seed = !state.valid || discontinuity || sequence != state.sequence + 1;
        if (seed) {
            state.filteredLocal = local;
            state.startSequence = sequence;
        } else if (std::isfinite(dt) && dt > 0.0f) {
            float scale = 1.0f;
            if (config.releaseDegreesPerSecond > 0.0f) {
                const float speed = hand_world_claim_registry_policy::rotationDeltaDegrees(state.lastLocal, local) / dt;
                if (std::isfinite(speed))
                    scale = config.releaseDegreesPerSecond / (config.releaseDegreesPerSecond + speed);
            }
            const auto alpha = [dt, scale](float tau) { return tau > 0.0f ? -std::expm1(-dt / (tau * scale)) : 1.0f; };
            auto filteredPivot = transform_math::localPointToWorld(state.filteredLocal, pivotInTarget);
            filteredPivot += (transform_math::localPointToWorld(local, pivotInTarget) - filteredPivot) *
                alpha(config.translationSeconds);
            state.filteredLocal.rotate = hand_visual_lerp_math::quaternionToMatrix<RE::NiMatrix3>(
                hand_visual_lerp_math::slerp(hand_visual_lerp_math::matrixToQuaternion(state.filteredLocal.rotate),
                    hand_visual_lerp_math::matrixToQuaternion(local.rotate), alpha(config.rotationSeconds)));
            state.filteredLocal.scale = local.scale;
            state.filteredLocal.translate = {};
            state.filteredLocal.translate =
                filteredPivot - transform_math::localPointToWorld(state.filteredLocal, pivotInTarget);
        }
        state.output = transform_math::composeTransforms(room, state.filteredLocal);
        state.lastLocal = local;
        state.sequence = sequence;
        state.valid = usable(state.output);
        output = state.output;
        return state.valid;
    }
}
