#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include "physics-interaction/VectorMath.h"
#include "physics-interaction/hand/HandColliderTypes.h"

namespace rock::hand_lifecycle_policy
{
    inline constexpr bool requiresHavokCleanupBeforeReset(bool activeConstraintValid, bool handCollisionSuppressed,
        std::size_t heldBodyCount, bool savedObjectStateValid, bool handCollisionBodyValid)
    {
        return activeConstraintValid || handCollisionSuppressed || heldBodyCount > 0 || savedObjectStateValid ||
            handCollisionBodyValid;
    }
}

namespace rock
{
    enum class HandState : std::uint8_t
    {
        Idle,
        SelectedClose,
        SelectedFar,
        SelectionLocked,
        HeldInit,
        HeldBody,
        Pulled,
        StashCandidate,
        ConsumeCandidate,
    };

    [[nodiscard]] inline constexpr const char* handStateName(HandState state) noexcept
    {
        switch (state) {
        case HandState::Idle:
            return "Idle";
        case HandState::SelectedClose:
            return "SelectedClose";
        case HandState::SelectedFar:
            return "SelectedFar";
        case HandState::SelectionLocked:
            return "SelectionLocked";
        case HandState::HeldInit:
            return "HeldInit";
        case HandState::HeldBody:
            return "HeldBody";
        case HandState::Pulled:
            return "Pulled";
        case HandState::StashCandidate:
            return "StashCandidate";
        case HandState::ConsumeCandidate:
            return "ConsumeCandidate";
        }
        return "Unknown";
    }
}

namespace rock::hand_semantic_contact_state
{
    inline constexpr std::uint32_t kInvalidBodyId = hand_collider_semantics::kInvalidBodyId;

    struct SemanticContactVector
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    inline constexpr float kSemanticContactNeverSeconds = 1.0e9f;

    struct SemanticContactRecord
    {
        bool valid = false;
        bool isLeft = false;
        hand_collider_semantics::HandColliderRole role = hand_collider_semantics::HandColliderRole::PalmAnchor;
        hand_collider_semantics::HandFinger finger = hand_collider_semantics::HandFinger::None;
        hand_collider_semantics::HandFingerSegment segment = hand_collider_semantics::HandFingerSegment::None;
        std::uint32_t handBodyId = kInvalidBodyId;
        std::uint32_t otherBodyId = kInvalidBodyId;
        std::uint32_t sequence = 0;
        std::uint32_t contactFrame = 0xFFFF'FFFFu;
        std::uint32_t contactRunStartFrame = 0xFFFF'FFFFu;
        std::uint32_t framesSinceContact = 0xFFFF'FFFFu;
        float secondsSinceContact = kSemanticContactNeverSeconds;
        bool hasContactPointGame = false;
        bool hasContactNormalGame = false;
        SemanticContactVector contactPointGame{};
        SemanticContactVector contactNormalGame{};
    };

    inline constexpr std::size_t kMaxSemanticContactRecords = hand_collider_semantics::kHandColliderBodyCountPerHand;

    struct SemanticContactCollection
    {
        std::array<SemanticContactRecord, kMaxSemanticContactRecords> records{};
        std::size_t count = 0;

        bool add(const SemanticContactRecord& record)
        {
            if (count >= records.size()) {
                return false;
            }
            records[count++] = record;
            return true;
        }
    };

    struct ThumbOppositionContactPair
    {
        bool valid = false;
        SemanticContactRecord thumb{};
        SemanticContactRecord opposing{};
        const char* reason = "noOpposition";
    };

    inline constexpr std::size_t semanticContactSlotForRole(hand_collider_semantics::HandColliderRole role)
    {
        return static_cast<std::size_t>(role) < kMaxSemanticContactRecords ? static_cast<std::size_t>(role) : 0;
    }

    inline constexpr bool semanticContactSequenceSnapshotStable(std::uint32_t before, std::uint32_t after)
    {
        return before == after && (before & 1u) == 0;
    }

    inline constexpr std::uint32_t semanticFramesSinceContact(std::uint32_t currentFrame, std::uint32_t contactFrame)
    {
        if (contactFrame == 0xFFFF'FFFFu) {
            return 0xFFFF'FFFFu;
        }
        return currentFrame - contactFrame;
    }

    inline constexpr bool semanticContactContinuesRun(const bool previousValid, const std::uint32_t previousOtherBodyId,
        const std::uint32_t currentOtherBodyId, const std::uint32_t currentFrame,
        const std::uint32_t previousContactFrame)
    {
        return previousValid && previousOtherBodyId == currentOtherBodyId && currentFrame - previousContactFrame <= 1;
    }

    inline bool isFiniteVector(const SemanticContactVector& value) { return vector_math::hasFiniteComponents(value); }

    inline bool hasUsableContactPoint(const SemanticContactRecord& record)
    {
        return record.valid && record.hasContactPointGame && isFiniteVector(record.contactPointGame);
    }

    inline bool hasUsableContactNormal(const SemanticContactRecord& record)
    {
        if (!record.valid || !record.hasContactNormalGame || !isFiniteVector(record.contactNormalGame)) {
            return false;
        }
        const float lengthSquared = vector_math::lengthSquared(record.contactNormalGame);
        return std::isfinite(lengthSquared) && lengthSquared > 1.0e-6f;
    }

    inline constexpr bool isThumbContactRole(hand_collider_semantics::HandColliderRole role)
    {
        return hand_collider_semantics::fingerForRole(role) == hand_collider_semantics::HandFinger::Thumb;
    }

    inline constexpr bool isOpposingFingerContactRole(hand_collider_semantics::HandColliderRole role)
    {
        return role == hand_collider_semantics::HandColliderRole::IndexTip ||
            role == hand_collider_semantics::HandColliderRole::MiddleTip ||
            role == hand_collider_semantics::HandColliderRole::IndexMiddle ||
            role == hand_collider_semantics::HandColliderRole::MiddleMiddle;
    }

    inline constexpr int oppositionRolePriority(hand_collider_semantics::HandColliderRole role)
    {
        switch (role) {
        case hand_collider_semantics::HandColliderRole::ThumbTip:
        case hand_collider_semantics::HandColliderRole::IndexTip:
            return 0;
        case hand_collider_semantics::HandColliderRole::ThumbPad:
        case hand_collider_semantics::HandColliderRole::MiddleTip:
            return 1;
        case hand_collider_semantics::HandColliderRole::ThumbMiddle:
        case hand_collider_semantics::HandColliderRole::IndexMiddle:
            return 2;
        case hand_collider_semantics::HandColliderRole::ThumbBase:
        case hand_collider_semantics::HandColliderRole::MiddleMiddle:
            return 3;
        default:
            return 10;
        }
    }

    inline bool isBetterOppositionCandidate(const SemanticContactRecord& candidate,
        const SemanticContactRecord* current)
    {
        if (!candidate.valid) {
            return false;
        }
        if (!current || !current->valid) {
            return true;
        }
        const int candidatePriority = oppositionRolePriority(candidate.role);
        const int currentPriority = oppositionRolePriority(current->role);
        if (candidatePriority != currentPriority) {
            return candidatePriority < currentPriority;
        }
        return candidate.framesSinceContact < current->framesSinceContact;
    }

    inline ThumbOppositionContactPair selectThumbOppositionContacts(const SemanticContactCollection& contacts)
    {
        ThumbOppositionContactPair result{};
        const SemanticContactRecord* thumb = nullptr;
        const SemanticContactRecord* opposing = nullptr;
        for (std::size_t i = 0; i < contacts.count && i < contacts.records.size(); ++i) {
            const auto& contact = contacts.records[i];
            if (!contact.valid) {
                continue;
            }
            if (isThumbContactRole(contact.role) && isBetterOppositionCandidate(contact, thumb)) {
                thumb = &contact;
            }
            if (isOpposingFingerContactRole(contact.role) && isBetterOppositionCandidate(contact, opposing)) {
                opposing = &contact;
            }
        }

        if (!thumb) {
            result.reason = "missingThumb";
            return result;
        }
        if (!opposing) {
            result.reason = "missingOpposingFinger";
            return result;
        }

        result.valid = true;
        result.thumb = *thumb;
        result.opposing = *opposing;
        result.reason = "thumbOpposition";
        return result;
    }

    struct SemanticPivotCandidateDecision
    {
        bool accept = false;
        const char* reason = "disabled";
    };

    inline SemanticPivotCandidateDecision evaluateSemanticPivotCandidate(bool enabled,
        const SemanticContactRecord& record, std::uint32_t targetBodyId, float maxAgeSeconds)
    {
        if (!enabled) {
            return { false, "disabled" };
        }
        if (!record.valid || record.handBodyId == kInvalidBodyId || record.otherBodyId == kInvalidBodyId) {
            return { false, "noSemanticContact" };
        }
        if (targetBodyId == kInvalidBodyId || record.otherBodyId != targetBodyId) {
            return { false, "targetMismatch" };
        }
        if (!(record.secondsSinceContact <= maxAgeSeconds)) {
            return { false, "staleContact" };
        }
        if (record.role == hand_collider_semantics::HandColliderRole::PalmAnchor) {
            return { false, "anchorOnly" };
        }
        return { true, "semanticContact" };
    }
}

namespace rock::hand_collision_suppression_math
{
    inline float sanitizeDelaySeconds(float seconds)
    {
        return std::isfinite(seconds) && seconds > 0.0f ? seconds : 0.0f;
    }
}
