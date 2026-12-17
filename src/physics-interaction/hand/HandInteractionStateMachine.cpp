#include "physics-interaction/hand/HandInteractionStateMachine.h"

namespace rock
{
    namespace
    {
        [[nodiscard]] constexpr bool isSelectionUpdateState(HandState state)
        {
            return canUpdateSelectionFromState(state);
        }

        [[nodiscard]] constexpr bool isCommitCandidateState(HandState state)
        {
            return state == HandState::SelectedClose || state == HandState::SelectedFar ||
                state == HandState::SelectionLocked;
        }

        [[nodiscard]] constexpr bool isHeldGameplayCandidateState(HandState state)
        {
            return state == HandState::StashCandidate || state == HandState::ConsumeCandidate;
        }

        [[nodiscard]] constexpr HandTransitionResult accept(HandState next, const char* reason)
        {
            return HandTransitionResult{ .accepted = true, .next = next, .reason = reason };
        }

        [[nodiscard]] constexpr HandTransitionResult reject(HandState current, const char* reason)
        {
            return HandTransitionResult{ .accepted = false, .next = current, .reason = reason };
        }
    }

    HandTransitionResult evaluateHandTransition(const HandTransitionRequest& request)
    {
        const auto current = request.current;

        switch (request.event) {
        case HandInteractionEvent::SelectionFoundClose:
            if (isSelectionUpdateState(current)) {
                return accept(HandState::SelectedClose, "selectionFoundClose");
            }
            break;

        case HandInteractionEvent::SelectionFoundFar:
            if (isSelectionUpdateState(current)) {
                return accept(HandState::SelectedFar, "selectionFoundFar");
            }
            break;

        case HandInteractionEvent::SelectionLost:
            if (current == HandState::SelectedClose || current == HandState::SelectedFar) {
                return accept(HandState::Idle, "selectionLost");
            }
            break;

        case HandInteractionEvent::ClearSelection:
            // Selection cleanup cannot release native grab ownership. Keep a
            // held hand eligible for releaseGrabbedObject until that cleanup runs.
            if (!isHoldingState(current)) {
                return accept(HandState::Idle, "clearSelection");
            }
            break;

        case HandInteractionEvent::LockFarSelection:
            if (current == HandState::SelectedFar) {
                return accept(HandState::SelectionLocked, "lockFarSelection");
            }
            break;

        case HandInteractionEvent::UnlockFarSelection:
            if (current == HandState::SelectionLocked) {
                return accept(HandState::SelectedFar, "unlockFarSelection");
            }
            break;

        case HandInteractionEvent::BeginPull:
            if (current == HandState::SelectionLocked) {
                return accept(HandState::Pulled, "beginPull");
            }
            break;

        case HandInteractionEvent::PullArrivedClose:
            if (current == HandState::Pulled) {
                return accept(HandState::SelectedClose, "pullArrivedClose");
            }
            break;

        case HandInteractionEvent::GrabCommitSucceeded:
            if (isCommitCandidateState(current)) {
                return accept(HandState::HeldInit, "grabCommitSucceeded");
            }
            break;

        case HandInteractionEvent::HeldFadeComplete:
            if (current == HandState::HeldInit) {
                return accept(HandState::HeldBody, "heldFadeComplete");
            }
            break;

        case HandInteractionEvent::BeginStashCandidate:
            if (current == HandState::HeldBody) {
                return accept(HandState::StashCandidate, "beginStashCandidate");
            }
            break;

        case HandInteractionEvent::BeginConsumeCandidate:
            if (current == HandState::HeldBody) {
                return accept(HandState::ConsumeCandidate, "beginConsumeCandidate");
            }
            break;

        case HandInteractionEvent::CancelGameplayCandidate:
            if (isHeldGameplayCandidateState(current)) {
                return accept(HandState::HeldBody, "cancelHeldGameplayCandidate");
            }
            break;

        case HandInteractionEvent::CommitStash:
            if (current == HandState::StashCandidate) {
                return accept(HandState::Idle, "commitStash");
            }
            break;

        case HandInteractionEvent::ReleaseRequested:
            if (current != HandState::Idle) {
                return accept(HandState::Idle, "releaseRequested");
            }
            break;
        }

        return reject(current, "transitionRejected");
    }
}
