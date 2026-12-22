#pragma once

#include "physics-interaction/grab/SavedGrabOffsetFormat.h"

#include <cstdint>
#include <span>
#include <string_view>

namespace rock::saved_grab_offset::built_in
{
    inline constexpr std::int32_t kNone = -1;

    enum HandPoseFlag : std::uint8_t
    {
        kFingerValues = 1,
        kFingerJointValues = 2,
    };

    struct ExactFingerRotations
    {
        float rotations[15][9];
    };

    struct HandPose
    {
        float translateGame[3];
        float rotate[9];
        float fingerValues[5];
        float fingerJointValues[15];
        std::uint8_t flags;
        std::int32_t exactFingerRotations;
    };

    // Sorted by (plugin, localFormId, variant); plugin names are lowercase.
    struct Offset
    {
        std::string_view plugin;
        std::uint32_t localFormId;
        std::string_view variant;
        std::int32_t right;
        std::int32_t left;
    };

    struct Alias
    {
        std::string_view plugin;
        std::uint32_t localFormId;
        std::uint32_t offset;
    };

    struct NamedOffset
    {
        std::string_view name;
        std::uint32_t offset;
    };

    inline constexpr std::string_view kGrenadePose = "grenade";
    inline constexpr std::string_view kMolotovPose = "molotov";

    [[nodiscard]] std::span<const HandPose> handPoses() noexcept;
    [[nodiscard]] std::span<const ExactFingerRotations> exactFingerRotations() noexcept;
    [[nodiscard]] std::span<const Offset> offsets() noexcept;
    [[nodiscard]] std::span<const Alias> aliases() noexcept;
    [[nodiscard]] std::span<const NamedOffset> namedOffsets() noexcept;

    [[nodiscard]] bool find(const FormRef& object, bool left, HandOffset& out);

    [[nodiscard]] bool findNamed(std::string_view name, bool left, HandOffset& out);
}
