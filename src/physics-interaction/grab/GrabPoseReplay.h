#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rock::grab_pose_replay
{
    inline constexpr std::uint32_t kFormatVersion = 3;
    inline constexpr std::size_t kFingerCount = 5;
    inline constexpr std::size_t kFingerBoneCount = 15;

    using Vec3 = std::array<float, 3>;

    struct Transform
    {
        std::array<float, 9> rotate{ 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f };
        Vec3 translate{};
        float scale = 1.0f;
    };

    struct FingerChain
    {
        std::array<Vec3, 3> points{};
        Vec3 tipSegmentCenter{};
        Vec3 tipDirection{};
        bool tipGeometryValid = false;
        bool valid = false;
    };

    struct FingerSkeleton
    {
        std::array<FingerChain, kFingerCount> fingers{};
        Vec3 palmNormal{ 0.0f, 0.0f, -1.0f };
        bool palmNormalValid = false;
        bool inPowerArmor = false;
        bool valid = false;
    };

    struct CapsuleOptions
    {
        float minValue = 0.0f;
        float step = 0.0f;
    };

    struct Record
    {
        std::uint32_t formatVersion = kFormatVersion;
        std::string object;
        std::string objectName;
        bool isLeft = false;
        std::string acquisition;
        std::string gripSource;
        std::string capturedLocal;

        std::vector<float> trianglesObjectLocal;

        Transform solveObjectWorld;
        Transform solveHandWorld;
        Transform liveHandWorld;
        Vec3 grabAnchorWorld{};
        FingerSkeleton solveSkeleton;
        CapsuleOptions options;

        std::array<float, kFingerCount> solvedValues{};
        std::array<std::uint8_t, kFingerCount> solvedContact{};
        std::array<std::uint8_t, kFingerCount> solvedClosedPastIntersection{};
        std::array<std::uint8_t, kFingerCount> solvedBlocked{};
        std::array<float, kFingerCount> finalValues{};
        std::array<float, kFingerBoneCount> finalJointValues{};

        std::array<Transform, kFingerBoneCount> frikClosedLocal{};
        std::array<Transform, kFingerBoneCount> frikOpenLocal{};
        bool frikRigValid = false;

        std::array<float, kFingerBoneCount> publishedJointValues{};

        Transform renderedObjectWorld;
        Transform renderedVisualHandWorld;
        FingerSkeleton rendered;
        Transform presentedHandWorld;
        bool presentedHandValid = false;
    };

    [[nodiscard]] std::string serialize(const Record& record);
    [[nodiscard]] std::optional<Record> parse(std::string_view text, std::string* outError = nullptr);
}
