#pragma once

#include "physics-interaction/weapon/authored/HoldingGripMath.h"

#include <cmath>
#include <optional>
#include <string>
#include <string_view>

namespace rock::frik_weapon_offset_policy
{
    using holding_grip_math::Pose;


    [[nodiscard]] inline bool namedByStock(const std::string_view name)
    {
        return name == "Plasma" || name == "Pipe" || name == "Pipe Bolt-Action" || name == "Laser" ||
            name == "Institute";
    }

    [[nodiscard]] inline std::string weaponKey(const std::string_view name, const std::string_view gripStockName)
    {
        std::string key{ name };
        bool rifle = false;
        if (name == "Plasma") {
            rifle = gripStockName.starts_with("RiotGrip") || gripStockName.starts_with("Sniper") ||
                gripStockName.find("Rifle") != std::string_view::npos;
        } else if (name == "Pipe" || name == "Pipe Bolt-Action") {
            rifle = gripStockName.starts_with("HandmadePaddedStock") || gripStockName.starts_with("SpringStock") ||
                gripStockName.starts_with("PipeStock");
        } else if (name == "Laser" || name == "Institute") {
            rifle = gripStockName.find("Rifle") != std::string_view::npos;
        }
        if (rifle) {
            key += " Rifle";
        }
        return key;
    }

    [[nodiscard]] inline std::optional<Pose> orthonormalized(Pose pose)
    {
        auto column = [&](int c) { return holding_grip_math::V{ pose.r[c], pose.r[3 + c], pose.r[6 + c] }; };
        auto dot = [](const holding_grip_math::V& a, const holding_grip_math::V& b) {
            return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        };
        auto normalized = [&](holding_grip_math::V v) -> std::optional<holding_grip_math::V> {
            const float length = std::sqrt(dot(v, v));
            if (!std::isfinite(length) || length < 0.5f) {
                return std::nullopt;
            }
            for (auto& x : v) {
                x /= length;
            }
            return v;
        };
        const auto x = normalized(column(0));
        if (!x) {
            return std::nullopt;
        }
        auto yRaw = column(1);
        const float xy = dot(*x, yRaw);
        for (int i = 0; i < 3; ++i) {
            yRaw[i] -= xy * (*x)[i];
        }
        const auto y = normalized(yRaw);
        if (!y) {
            return std::nullopt;
        }
        const holding_grip_math::V z{ (*x)[1] * (*y)[2] - (*x)[2] * (*y)[1], (*x)[2] * (*y)[0] - (*x)[0] * (*y)[2],
            (*x)[0] * (*y)[1] - (*x)[1] * (*y)[0] };
        if (dot(z, column(2)) <= 0.0f) {
            return std::nullopt;
        }
        for (int row = 0; row < 3; ++row) {
            pose.r[row * 3 + 0] = (*x)[row];
            pose.r[row * 3 + 1] = (*y)[row];
            pose.r[row * 3 + 2] = z[row];
        }
        return holding_grip_math::valid(pose) ? std::optional<Pose>{ pose } : std::nullopt;
    }

    [[nodiscard]] inline std::optional<Pose> validated(const Pose& pose)
    {
        if (!std::isfinite(pose.s) || pose.s < 0.05f || pose.s > 20.0f) {
            return std::nullopt;
        }
        for (const float t : pose.t) {
            if (!std::isfinite(t) || std::abs(t) > 1000.0f) {
                return std::nullopt;
            }
        }
        return orthonormalized(pose);
    }

    struct Override
    {
        Pose weaponInHand{};
        Pose primaryHandRotation{};
        bool hasWeaponOffset{ false };
        bool hasPrimaryHandRotation{ false };
        bool keepsHandPose{ false };

        [[nodiscard]] float weaponScale() const noexcept { return hasWeaponOffset ? weaponInHand.s : 1.0f; }

        [[nodiscard]] bool replacesSeat() const noexcept { return hasWeaponOffset && !keepsHandPose; }

        [[nodiscard]] bool replacesHandPose() const noexcept { return !keepsHandPose; }
    };

    [[nodiscard]] inline std::optional<Override> resolveKeepingHandPose(const std::optional<Pose>& weaponInHand)
    {
        if (!weaponInHand) {
            return std::nullopt;
        }
        Override result{};
        result.weaponInHand = *weaponInHand;
        result.hasWeaponOffset = true;
        result.keepsHandPose = true;
        return result;
    }

    [[nodiscard]] inline std::optional<Override> resolve(const std::optional<Pose>& weaponInHand,
        const std::optional<Pose>& primaryHandRotation)
    {
        if (!weaponInHand && !primaryHandRotation) {
            return std::nullopt;
        }
        Override result{};
        if (weaponInHand) {
            result.weaponInHand = *weaponInHand;
            result.hasWeaponOffset = true;
        }
        if (primaryHandRotation) {
            result.primaryHandRotation = *primaryHandRotation;
            result.hasPrimaryHandRotation = true;
        }
        return result;
    }

    [[nodiscard]] inline Pose frikSeat(const Override& override)
    {
        return holding_grip_math::inverse(override.weaponInHand);
    }

    [[nodiscard]] inline Pose anchoredAtPalm(Pose rockSeat, const Pose& holdSeat, const holding_grip_math::V& palmInHand)
    {
        rockSeat.s *= holdSeat.s;
        rockSeat.t = {};
        rockSeat.t = holding_grip_math::sub(holding_grip_math::point(holdSeat, palmInHand),
            holding_grip_math::point(rockSeat, palmInHand));
        return rockSeat;
    }

    [[nodiscard]] inline Pose seat(const Override& override, const Pose& nativeHandInWeapon,
        const holding_grip_math::V& rightPalmInHand)
    {
        if (override.keepsHandPose) {
            return anchoredAtPalm(nativeHandInWeapon, frikSeat(override), rightPalmInHand);
        }
        Pose result = override.hasWeaponOffset ? holding_grip_math::inverse(override.weaponInHand) : nativeHandInWeapon;
        if (override.hasPrimaryHandRotation) {
            Pose rotation{};
            rotation.r = override.primaryHandRotation.r;
            result = holding_grip_math::compose(result, rotation);
        }
        return result;
    }
}
