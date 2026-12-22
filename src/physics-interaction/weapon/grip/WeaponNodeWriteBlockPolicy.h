#pragma once

#include <cstdint>
#include <limits>

// FRIK resets weapon reposition on engage and reapplies offsets on release, so writes hold a tail.
namespace rock::weapon_node_write_block_policy
{
    inline constexpr std::uint32_t kHoldFramesAfterWrite = 4;
    inline constexpr float kHoldSecondsAfterRecoilWrite = 30.0f / 90.0f;
    inline constexpr std::uint32_t kNeverWritten = 0xFFFFFFFFu;
    inline constexpr float kNeverWrittenSeconds = std::numeric_limits<float>::infinity();

    [[nodiscard]] constexpr float advanceSecondsSinceWrite(const float secondsSinceWrite, const bool wroteThisFrame,
        const float deltaSeconds) noexcept
    {
        if (wroteThisFrame) {
            return 0.0f;
        }
        return deltaSeconds > 0.0f && deltaSeconds < kNeverWrittenSeconds ? secondsSinceWrite + deltaSeconds
                                                                           : secondsSinceWrite;
    }

    [[nodiscard]] constexpr std::uint32_t advanceFramesSinceWrite(const std::uint32_t framesSinceWrite,
        const bool wroteThisFrame) noexcept
    {
        if (wroteThisFrame) {
            return 0;
        }
        return framesSinceWrite == kNeverWritten ? kNeverWritten : framesSinceWrite + 1;
    }

    struct OwnershipInput
    {
        std::uint32_t framesSinceWrite = kNeverWritten;
        float secondsSinceRecoilWrite = kNeverWrittenSeconds;
        bool ownsWeaponTransform = false;
        bool weaponReturnActive = false;
        bool leftCarryActive = false;
        bool oneHandRecoilActive = false;
        bool authoredPrimaryAlignmentActive = false;
    };

    enum class HoldReason : std::uint8_t
    {
        None,
        Predicate,
        WriteTail,
        RecoilTail,
    };

    [[nodiscard]] constexpr const char* holdReasonName(const HoldReason reason) noexcept
    {
        switch (reason) {
        case HoldReason::Predicate:
            return "predicate";
        case HoldReason::WriteTail:
            return "write";
        case HoldReason::RecoilTail:
            return "recoil";
        case HoldReason::None:
        default:
            return "none";
        }
    }

    [[nodiscard]] constexpr HoldReason holdReason(const OwnershipInput& input) noexcept
    {
        if (input.ownsWeaponTransform || input.weaponReturnActive || input.leftCarryActive ||
            input.oneHandRecoilActive || input.authoredPrimaryAlignmentActive) {
            return HoldReason::Predicate;
        }
        if (input.secondsSinceRecoilWrite < kHoldSecondsAfterRecoilWrite) {
            return HoldReason::RecoilTail;
        }
        if (input.framesSinceWrite < kHoldFramesAfterWrite) {
            return HoldReason::WriteTail;
        }
        return HoldReason::None;
    }
}
