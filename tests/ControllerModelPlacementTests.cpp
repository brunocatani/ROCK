// A point on the physical controller, placed through the wand node with the
// controller-model debug view's math, lands where the raw OpenVR pose the game
// received puts it. Replays recorded bench frames.
#include <cmath>
#include <iostream>

#include "ControllerModelCapturedFrames.h"
#include "physics-interaction/debug/ControllerModelPolicy.h"

using namespace rock;
using controller_model_fixture::Pose;

namespace
{
    RE::NiTransform node(const Pose& pose)
    {
        RE::NiTransform t{};
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                t.rotate.entry[r][c] = pose.rotation[r * 3 + c];
        t.translate = { pose.position[0], pose.position[1], pose.position[2] };
        t.scale = 1.0f;
        return t;
    }

    RE::NiPoint3 position(const Pose& pose) { return { pose.position[0], pose.position[1], pose.position[2] }; }

    // Column j of the raw device-to-tracking rotation: the device's axis j.
    RE::NiPoint3 deviceAxis(const Pose& raw, int j)
    {
        return { raw.rotation[0 * 3 + j], raw.rotation[1 * 3 + j], raw.rotation[2 * 3 + j] };
    }

    RE::NiPoint3 devicePoint(const Pose& raw, const RE::NiPoint3& v)
    {
        return position(raw) + deviceAxis(raw, 0) * v.x + deviceAxis(raw, 1) * v.y + deviceAxis(raw, 2) * v.z;
    }
}

int main()
{
    // Placement error over all 5,257 recorded frames: median 0.10, maximum
    // 1.2 game units. A wrong axis remap or scale misses by several units.
    constexpr float kTolerance = 1.25f;
    bool ok = true;
    for (const auto& frame : controller_model_fixture::kFrames) {
        const auto hmd = node(frame.hmdNode);
        const float scale = controller_model_policy::trackingScale(
            { hmd.translate, position(frame.leftWand), position(frame.rightWand) },
            { position(frame.rawHead), position(frame.rawLeft), position(frame.rawRight) });
        if (!(scale > 60.0f && scale < 90.0f)) {
            std::cerr << "Implausible tracking scale " << scale << "\n";
            ok = false;
            continue;
        }
        // Tracking to world, from the head: its node axes against its raw
        // device axes, remapped the same way as a controller's.
        std::array<RE::NiPoint3, 3> nodeAxes{}, rawAxes{};
        for (int k = 0; k < 3; ++k) {
            RE::NiPoint3 unit{};
            (&unit.x)[k] = 1.0f;
            nodeAxes[k] = transform_math::rotateLocalVectorToWorld(hmd.rotate, unit);
        }
        rawAxes[0] = deviceAxis(frame.rawHead, 0);
        rawAxes[1] = deviceAxis(frame.rawHead, 2) * -1.0f;
        rawAxes[2] = deviceAxis(frame.rawHead, 1);
        const auto trackingToWorld = [&](const RE::NiPoint3& u) {
            RE::NiPoint3 world{};
            for (int k = 0; k < 3; ++k)
                world += nodeAxes[k] * vector_math::dot(rawAxes[k], u);
            return world;
        };
        for (const bool left : { true, false }) {
            const auto& wandPose = left ? frame.leftWand : frame.rightWand;
            const auto& raw = left ? frame.rawLeft : frame.rawRight;
            const auto matrix = controller_model_policy::instanceMatrix(node(wandPose), scale);
            for (const RE::NiPoint3 v : { RE::NiPoint3{ 0.02f, -0.03f, 0.05f }, RE::NiPoint3{ -0.04f, 0.01f, -0.06f } }) {
                const auto expected =
                    hmd.translate + trackingToWorld(devicePoint(raw, v) - position(frame.rawHead)) * scale;
                const auto placed =
                    controller_model_policy::applyInstance(matrix, controller_model_policy::deviceToWandAxes(v.x, v.y, v.z));
                const float error = vector_math::distance(expected, placed);
                if (!(error < kTolerance)) {
                    std::cerr << (left ? "Left" : "Right") << " controller point off by " << error << " game units\n";
                    ok = false;
                }
            }
        }
    }
    std::cout << (ok ? "Controller model placement matches the raw controller poses.\n"
                     : "Controller model placement check failed.\n");
    return ok ? 0 : 1;
}
