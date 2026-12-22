#pragma once

#include <cmath>
#include <cstddef>
#include <span>

namespace rock::hand_finger_mirror_math
{
    // Skeleton mirrors left/right finger locals by Z-reflection diag(1,1,-1).
    template <class Transform>
    [[nodiscard]] inline Transform mirrorFingerLocalAcrossHands(const Transform& local)
    {
        Transform mirrored = local;
        mirrored.rotate.entry[0][2] = -local.rotate.entry[0][2];
        mirrored.rotate.entry[1][2] = -local.rotate.entry[1][2];
        mirrored.rotate.entry[2][0] = -local.rotate.entry[2][0];
        mirrored.rotate.entry[2][1] = -local.rotate.entry[2][1];
        mirrored.translate.z = -local.translate.z;
        return mirrored;
    }

    template <class Transform>
    [[nodiscard]] inline bool finiteFingerLocal(const Transform& local)
    {
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                if (!std::isfinite(local.rotate.entry[row][column])) {
                    return false;
                }
            }
        }
        return std::isfinite(local.translate.x) && std::isfinite(local.translate.y) &&
            std::isfinite(local.translate.z) && std::isfinite(local.scale) && std::abs(local.scale) > 0.0001f;
    }

    template <class Transform>
    [[nodiscard]] inline bool mirrorFingerLocalsAcrossHands(std::span<const Transform> source,
        std::span<Transform> target)
    {
        if (source.size() != target.size()) {
            return false;
        }
        for (std::size_t index = 0; index < source.size(); ++index) {
            if (!finiteFingerLocal(source[index])) {
                for (auto& local : target) {
                    local = Transform{};
                }
                return false;
            }
            target[index] = mirrorFingerLocalAcrossHands(source[index]);
        }
        return true;
    }
}
