#pragma once

#include "physics-interaction/hand/HandLifecycle.h"

#include <cstdint>

namespace rock
{
    /*
     * Hand state transitions are kept as a pure policy layer so grab, pull,
     * and selection legality stays in one place while Hand owns runtime side
     * effects.
     */
    enum class HandInteractionEvent : std::uint8_t
    {
        SelectionFoundClose,
        SelectionFoundFar,
        SelectionLost,
        ClearSelection,
        LockFarSelection,
        UnlockFarSelection,
        BeginPull,
        PullArrivedClose,
        GrabCommitSucceeded,
        HeldFadeComplete,
        BeginStashCandidate,
        BeginConsumeCandidate,
        CancelGameplayCandidate,
        CommitStash,
        ReleaseRequested,
    };

    struct HandTransitionRequest
    {
        HandState current = HandState::Idle;
        HandInteractionEvent event = HandInteractionEvent::SelectionFoundClose;
    };

    struct HandTransitionResult
    {
        bool accepted = false;
        HandState next = HandState::Idle;
        const char* reason = "";
    };

    [[nodiscard]] HandTransitionResult evaluateHandTransition(const HandTransitionRequest& request);

    [[nodiscard]] constexpr bool isHoldingState(HandState state)
    {
        return state == HandState::HeldInit || state == HandState::HeldBody || state == HandState::StashCandidate ||
            state == HandState::ConsumeCandidate;
    }

    [[nodiscard]] constexpr bool canUpdateSelectionFromState(HandState state)
    {
        return state == HandState::Idle || state == HandState::SelectedClose || state == HandState::SelectedFar;
    }

    [[nodiscard]] constexpr bool canProcessSelectedState(HandState state)
    {
        return state == HandState::SelectedClose || state == HandState::SelectedFar;
    }

    [[nodiscard]] constexpr bool hasExclusiveObjectSelection(HandState state)
    {
        return state == HandState::SelectionLocked || state == HandState::Pulled || isHoldingState(state);
    }

    [[nodiscard]] constexpr bool suppressesGeneratedHandContactEvidence(HandState state)
    {
        /*
         * ROCK disables generated hand contact while a locked, pulled, or held
         * grab owns the hand. SelectedClose/SelectedFar stay open because fresh
         * pre-grab contact is useful evidence.
         */
        return hasExclusiveObjectSelection(state);
    }
}
