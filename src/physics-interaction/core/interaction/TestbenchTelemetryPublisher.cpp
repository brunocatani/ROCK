// Testbench telemetry capture and per-frame publication (standalone non-owning observer).
#include "physics-interaction/core/interaction/PhysicsInteractionObservers.h"
#include "physics-interaction/core/interaction/PhysicsInteractionObserverAccess.h"

#include "RockConfig.h"
#include "physics-interaction/core/RockRuntimeState.h"
#include "physics-interaction/feedback/FeedbackHaptics.h"
#include "rock_support/Fo4VrRuntime.h"
#include "rock_support/TestbenchTelemetry.h"
#include "rock_support/VRControllers.h"

#include <array>
#include <vector>

#include <openvr.h>

namespace rock::interaction_observers
{
    namespace
    {
        // Frame-thread-only physics fields captured during update() and combined at FrameEnd.
        testbench_telemetry::FrameSample s_testbenchPhysicsSample{};
    }

    void resetTestbenchFrameCapture() noexcept { s_testbenchPhysicsSample = {}; }

    void publishTestbenchSkeleton(const PhysicsInteraction& interaction)
    {
        // The presented skeleton captured this frame by captureProviderPresentedHandPoses().
        const auto& skeleton = Access::finalPoseBoneSnapshot(interaction);
        if (!testbench_telemetry::enabled() || !skeleton.valid || skeleton.bones.empty()) {
            return;
        }
        static std::vector<testbench_telemetry::SkeletonBone> bones; // frame thread only; capacity reused
        bones.clear();
        for (const auto& entry : skeleton.bones) {
            testbench_telemetry::SkeletonBone bone{};
            bone.name = entry.name;
            bone.position[0] = entry.world.translate.x;
            bone.position[1] = entry.world.translate.y;
            bone.position[2] = entry.world.translate.z;
            for (int row = 0; row < 3; ++row) {
                bone.rotation[row * 3 + 0] = entry.world.rotate.entry[row].x;
                bone.rotation[row * 3 + 1] = entry.world.rotate.entry[row].y;
                bone.rotation[row * 3 + 2] = entry.world.rotate.entry[row].z;
            }
            bones.push_back(bone);
        }
        testbench_telemetry::publishSkeleton(runtime_state::currentFrame().timing.sequence, skeleton.topologyRevision,
            bones);
    }

    void captureTestbenchFrame(const PhysicsInteraction& interaction, const PhysicsFrameContext& frame)
    {
        if (!g_rockConfig.rockDebugTestbenchTelemetry && !testbench_telemetry::captureActive() &&
            !testbench_telemetry::enabled()) {
            return;
        }
        // Physics fields only; publishTestbenchFrame() adds the per-frame state at FrameEnd.
        auto& sample = s_testbenchPhysicsSample;
        sample = {};
        sample.physicsFrame = true;
        sample.frameIndex = frame.timing.sequence;
        sample.deltaSeconds = frame.deltaSeconds;
        sample.worldReady = frame.worldReady;
        sample.hasHmd = frame.hasHmdFrame;
        sample.hmdPosition[0] = frame.hmdPositionWorld.x;
        sample.hmdPosition[1] = frame.hmdPositionWorld.y;
        sample.hmdPosition[2] = frame.hmdPositionWorld.z;
        sample.hmdForward[0] = frame.hmdForwardWorld.x;
        sample.hmdForward[1] = frame.hmdForwardWorld.y;
        sample.hmdForward[2] = frame.hmdForwardWorld.z;
        for (const auto* input : { &frame.left, &frame.right }) {
            auto& out = sample.hand[input->isLeft ? 0 : 1];
            const auto& world = input->rawHandWorld;
            out.position[0] = world.translate.x;
            out.position[1] = world.translate.y;
            out.position[2] = world.translate.z;
            for (int row = 0; row < 3; ++row) {
                out.rotation[row * 3 + 0] = world.rotate.entry[row].x;
                out.rotation[row * 3 + 1] = world.rotate.entry[row].y;
                out.rotation[row * 3 + 2] = world.rotate.entry[row].z;
            }
            out.velocity[0] = input->gestureVelocityMetersPerSecond.x;
            out.velocity[1] = input->gestureVelocityMetersPerSecond.y;
            out.velocity[2] = input->gestureVelocityMetersPerSecond.z;
            out.hasVelocity = input->hasGestureVelocity;
            out.disabled = input->disabled;
        }
        // Held state after every hand owner finished this frame (the bench checks it against the picture).
        const auto roster = Access::equippedWeaponRoster(interaction);
        for (const bool isLeft : { true, false }) {
            const Hand& hand = isLeft ? Access::leftHand(interaction) : Access::rightHand(interaction);
            auto& out = sample.hand[isLeft ? 0 : 1];
            const auto grips = roster.slotZeroGrips(isLeft);
            if (hand.isHolding()) {
                out.held = hand.isHoldingLooseWeapon() ? testbench_telemetry::HeldKind::LooseWeapon
                                                       : testbench_telemetry::HeldKind::Object;
                if (const auto* ref = hand.getHeldRef()) {
                    out.heldFormId = ref->GetFormID();
                }
                RE::NiTransform root;
                if (hand.readHeldObjectRoot(frame.hknpWorld, root)) {
                    out.heldRoot.position[0] = root.translate.x;
                    out.heldRoot.position[1] = root.translate.y;
                    out.heldRoot.position[2] = root.translate.z;
                    for (int row = 0; row < 3; ++row) {
                        out.heldRoot.rotation[row * 3 + 0] = root.rotate.entry[row].x;
                        out.heldRoot.rotation[row * 3 + 1] = root.rotate.entry[row].y;
                        out.heldRoot.rotation[row * 3 + 2] = root.rotate.entry[row].z;
                    }
                    out.heldRoot.scale = root.scale;
                    out.heldRoot.valid = true;
                }
            } else if (grips.firingGripActive || roster.slotOneHolds(isLeft)) {
                out.held = testbench_telemetry::HeldKind::EquippedWeapon;
            } else if (grips.partGripActive) {
                out.held = testbench_telemetry::HeldKind::EquippedWeaponPart;
            }
        }
    }

    void publishTestbenchFrame(const PhysicsInteraction& interaction)
    {
        if (const auto capture = testbench_telemetry::takeCaptureToggle()) {
            // Felt confirmation of the wheel press: a short pulse starts, a long one stops.
            const float seconds = *capture ? 0.08f : 0.4f;
            vrcf::VRControllers.triggerHaptic(vrcf::Hand::Left, seconds, 0.6f);
            vrcf::VRControllers.triggerHaptic(vrcf::Hand::Right, seconds, 0.6f);
        }
        // A wheel capture keeps the section open whatever the developer setting says.
        const bool settingOn = g_rockConfig.rockDebugTestbenchTelemetry || testbench_telemetry::captureActive();
        if (!settingOn && !testbench_telemetry::enabled()) {
            return;
        }
        const auto& runtime = runtime_state::currentFrame();
        // A menu frame keeps the empty physics fields; a stale capture from an earlier frame is
        // never republished.
        testbench_telemetry::FrameSample sample{};
        if (s_testbenchPhysicsSample.physicsFrame && s_testbenchPhysicsSample.frameIndex == runtime.timing.sequence) {
            sample = s_testbenchPhysicsSample;
        } else {
            sample.frameIndex = runtime.timing.sequence;
            sample.deltaSeconds = runtime.timing.deltaSeconds;
        }
        sample.playerAvailable = runtime.playerAvailable;
        sample.weaponDrawn = runtime.weaponDrawn;
        sample.menuBlocking = runtime.localMenuBlocking;
        sample.loadingMenuOpen = runtime.localLoadingMenuOpen;
        sample.gameStopped = runtime.localGameStopped;
        sample.inputMenuBlocking = runtime.inputMenuBlocking;
        if (const auto* player = f4vr::getPlayer()) {
            sample.playerPoseValid = true;
            sample.playerHeading = player->data.angle.z;
            sample.playerPosition[0] = player->data.location.x;
            sample.playerPosition[1] = player->data.location.y;
            sample.playerPosition[2] = player->data.location.z;
        }
        if (const auto* nodes = f4vr::getPlayerNodes()) {
            const auto copyNode = [](const RE::NiNode* node, testbench_telemetry::NodeSample& out) {
                if (!node) {
                    return;
                }
                const auto& world = node->world;
                out.position[0] = world.translate.x;
                out.position[1] = world.translate.y;
                out.position[2] = world.translate.z;
                for (int row = 0; row < 3; ++row) {
                    out.rotation[row * 3 + 0] = world.rotate.entry[row].x;
                    out.rotation[row * 3 + 1] = world.rotate.entry[row].y;
                    out.rotation[row * 3 + 2] = world.rotate.entry[row].z;
                }
                out.scale = world.scale;
                out.valid = true;
            };
            copyNode(nodes->roomnode, sample.room);
            copyNode(nodes->HmdNode, sample.hmdNode);
            copyNode(nodes->SecondaryWandNode, sample.wand[0]);
            copyNode(nodes->primaryWandNode, sample.wand[1]);
            // The held reference as drawn: its scene root after this frame's skeleton and
            // held-scene writer, for the bench's drawn-hand-to-drawn-object comparison.
            if (sample.physicsFrame) {
                for (const bool isLeft : { true, false }) {
                    const Hand& hand = isLeft ? Access::leftHand(interaction) : Access::rightHand(interaction);
                    auto* ref = hand.isHolding() ? hand.getHeldRef() : nullptr;
                    auto* root = ref ? ref->Get3D() : nullptr;
                    copyNode(root ? root->IsNode() : nullptr, sample.hand[isLeft ? 0 : 1].heldNode);
                }
            }
        }
        // Tracking space as the game received it, before its room and heading transforms; the
        // test bench replays these poses through its driver.
        auto* system = vr::VRSystem();
        auto* compositor = vr::VRCompositor();
        std::array<vr::TrackedDevicePose_t, vr::k_unMaxTrackedDeviceCount> poses{};
        if (system && compositor &&
            compositor->GetLastPoses(poses.data(), static_cast<std::uint32_t>(poses.size()), nullptr, 0) ==
                vr::VRCompositorError_None) {
            const std::array<vr::TrackedDeviceIndex_t, 3> devices{
                vr::k_unTrackedDeviceIndex_Hmd,
                system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_LeftHand),
                system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_RightHand),
            };
            for (std::size_t i = 0; i < devices.size(); ++i) {
                if (devices[i] >= poses.size() || !poses[devices[i]].bPoseIsValid) {
                    continue;
                }
                const auto& m = poses[devices[i]].mDeviceToAbsoluteTracking.m;
                auto& out = sample.rawPose[i];
                for (int row = 0; row < 3; ++row) {
                    out.position[row] = m[row][3];
                    out.rotation[row * 3 + 0] = m[row][0];
                    out.rotation[row * 3 + 1] = m[row][1];
                    out.rotation[row * 3 + 2] = m[row][2];
                }
                out.valid = true;
            }
        }
        testbench_telemetry::publishFrame(settingOn, sample);
    }
}
