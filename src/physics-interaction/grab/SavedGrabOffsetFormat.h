#pragma once

#include <cstdint>
#include <string>
#include <string_view>

namespace rock::saved_grab_offset
{
    inline constexpr std::uint32_t kFormatVersion = 4;
    inline constexpr std::string_view kExactFingerRig = "frik-normal-authored-v1";

    struct FormRef
    {
        std::string plugin;
        std::uint32_t localFormId{ 0 };
        std::string variant;

        [[nodiscard]] bool empty() const { return plugin.empty() && localFormId == 0; }
    };

    struct HandOffset
    {
        bool present{ false };
        float translateGame[3]{ 0.0f, 0.0f, 0.0f };
        // Row-major 3x3: rotate[row * 3 + col].
        float rotate[9]{ 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f };
        std::string bodyNode;

        bool hasFingerPose{ false };
        float fingerValues[5]{ 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
        bool hasFingerJointValues{ false };
        float fingerJointValues[15]{};
        bool hasExactFingerRotations{ false };
        float exactFingerRotations[15][9]{};
    };

    struct SavedGrabOffsetFile
    {
        std::uint32_t formatVersion{ kFormatVersion };
        FormRef object;
        std::string objectName;
        HandOffset right;
        HandOffset left;
    };

    [[nodiscard]] std::string serialize(const SavedGrabOffsetFile& file);

    [[nodiscard]] bool parse(std::string_view jsonText, SavedGrabOffsetFile& out, std::string* outError);
}
