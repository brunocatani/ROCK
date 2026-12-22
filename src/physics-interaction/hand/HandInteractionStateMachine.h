#pragma once

#include "physics-interaction/hand/HandLifecycle.h"

#include <cstdint>

namespace rock
{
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
        return hasExclusiveObjectSelection(state);
    }
}
