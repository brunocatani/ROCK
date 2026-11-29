#include "physics-interaction/debug/ControllerModelOverlay.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>

#include <openvr.h>

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/debug/ControllerModelPolicy.h"
#include "physics-interaction/visual/WorldDrawClient.h"
#include "rock_support/Fo4VrRuntime.h"

namespace rock::debug::controller_model
{
    namespace
    {
        namespace world_draw = rpsui::api::world_draw;

        // Distinct from the debug overlay's shape and proxy mesh ids.
        constexpr std::uint64_t kMeshIdBase = 0x524F434B'43544C00ull; // "ROCKCTL"
        constexpr float kColor[4]{ 0.1f, 0.95f, 1.0f, 0.55f };

        // A render model converted to wand-node axes, in metres.
        struct Mesh
        {
            std::vector<float> positions;
            std::vector<std::uint32_t> indices;
        };

        struct Placed
        {
            std::shared_ptr<const Mesh> mesh;
            std::array<float, 16> matrix{};
        };

        struct Snapshot
        {
            std::array<Placed, 2> hands{}; // left, right; empty mesh = not drawn
        };

        std::atomic<std::shared_ptr<const Snapshot>> s_snapshot{};

        // Frame thread: one loading slot per physical hand.
        struct Slot
        {
            std::string name;
            std::shared_ptr<const Mesh> mesh;
            bool failed{};
        };
        std::array<Slot, 2> s_slots{};
        bool s_unavailableReported{};

        std::shared_ptr<const Mesh> convert(const vr::RenderModel_t& model)
        {
            const std::uint32_t indexCount = model.unTriangleCount * 3;
            if (!model.rVertexData || !model.rIndexData || model.unVertexCount == 0 ||
                model.unVertexCount > world_draw::kMaxMeshVertices || indexCount == 0 ||
                indexCount > world_draw::kMaxMeshIndices)
                return {};
            auto mesh = std::make_shared<Mesh>();
            mesh->positions.reserve(std::size_t{ model.unVertexCount } * 3);
            for (std::uint32_t i = 0; i < model.unVertexCount; ++i) {
                const auto& v = model.rVertexData[i].vPosition.v;
                const auto p = controller_model_policy::deviceToWandAxes(v[0], v[1], v[2]);
                mesh->positions.insert(mesh->positions.end(), { p.x, p.y, p.z });
            }
            mesh->indices.reserve(indexCount);
            for (std::uint32_t i = 0; i < indexCount; ++i) {
                if (model.rIndexData[i] >= model.unVertexCount)
                    return {};
                mesh->indices.push_back(model.rIndexData[i]);
            }
            return mesh;
        }

        // Polls the non-blocking load of the device's current render model.
        void load(Slot& slot, vr::IVRSystem& system, vr::IVRRenderModels& models, vr::TrackedDeviceIndex_t device)
        {
            char name[vr::k_unMaxPropertyStringSize]{};
            vr::ETrackedPropertyError error = vr::TrackedProp_Success;
            system.GetStringTrackedDeviceProperty(device, vr::Prop_RenderModelName_String, name, sizeof(name), &error);
            if (error != vr::TrackedProp_Success || !name[0])
                return;
            if (slot.name != name)
                slot = Slot{ name };
            if (slot.mesh || slot.failed)
                return;
            vr::RenderModel_t* model = nullptr;
            const auto result = models.LoadRenderModel_Async(name, &model);
            if (result == vr::VRRenderModelError_Loading)
                return;
            if (result == vr::VRRenderModelError_None && model) {
                slot.mesh = convert(*model);
                models.FreeRenderModel(model);
            }
            if (slot.mesh) {
                ROCK_LOG_INFO(Weapon, "Controller model debug view: loaded '{}' ({} vertices)", slot.name,
                    slot.mesh->positions.size() / 3);
            } else {
                slot.failed = true;
                ROCK_LOG_WARN(Weapon, "Controller model debug view: render model '{}' unusable (error {})", slot.name,
                    static_cast<int>(result));
            }
        }

        bool rawPose(const vr::TrackedDevicePose_t* poses, vr::TrackedDeviceIndex_t device, RE::NiPoint3& metres)
        {
            if (device >= vr::k_unMaxTrackedDeviceCount || !poses[device].bPoseIsValid)
                return false;
            const auto& m = poses[device].mDeviceToAbsoluteTracking.m;
            metres = { m[0][3], m[1][3], m[2][3] };
            return true;
        }

        std::shared_ptr<const Snapshot> place()
        {
            auto* system = vr::VRSystem();
            auto* models = vr::VRRenderModels();
            auto* compositor = vr::VRCompositor();
            auto* nodes = f4vr::getPlayerNodes();
            const auto* handedness = f4vr::leftHandedModeSetting();
            if (!system || !models || !compositor) {
                if (!s_unavailableReported) {
                    s_unavailableReported = true;
                    ROCK_LOG_WARN(Weapon, "Controller model debug view: OpenVR render models unavailable");
                }
                return {};
            }
            if (!nodes || !nodes->HmdNode || !nodes->primaryWandNode || !nodes->SecondaryWandNode || !handedness)
                return {};
            std::array<vr::TrackedDevicePose_t, vr::k_unMaxTrackedDeviceCount> poses{};
            if (compositor->GetLastPoses(poses.data(), static_cast<std::uint32_t>(poses.size()), nullptr, 0) !=
                vr::VRCompositorError_None)
                return {};
            const bool leftHanded = handedness->GetBinary();
            const std::array<RE::NiNode*, 2> wands{ leftHanded ? nodes->primaryWandNode : nodes->SecondaryWandNode,
                leftHanded ? nodes->SecondaryWandNode : nodes->primaryWandNode };
            const std::array<vr::TrackedDeviceIndex_t, 2> devices{
                system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_LeftHand),
                system->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_RightHand)
            };
            std::array<RE::NiPoint3, 3> raw{};
            if (!rawPose(poses.data(), vr::k_unTrackedDeviceIndex_Hmd, raw[0]) ||
                !rawPose(poses.data(), devices[0], raw[1]) || !rawPose(poses.data(), devices[1], raw[2]))
                return {};
            const float scale = controller_model_policy::trackingScale(
                { nodes->HmdNode->world.translate, wands[0]->world.translate, wands[1]->world.translate }, raw);
            if (scale <= 0.0f)
                return {};
            auto snapshot = std::make_shared<Snapshot>();
            for (std::size_t hand = 0; hand < 2; ++hand) {
                auto& slot = s_slots[hand];
                load(slot, *system, *models, devices[hand]);
                if (!slot.mesh || !transform_math::isFiniteTransform(wands[hand]->world))
                    continue;
                snapshot->hands[hand] = { slot.mesh, controller_model_policy::instanceMatrix(wands[hand]->world, scale) };
            }
            return snapshot;
        }
    }

    void update(const bool enabled) noexcept
    {
        try {
            s_snapshot.store(enabled ? place() : nullptr, std::memory_order_release);
        } catch (...) {
            s_snapshot.store(nullptr, std::memory_order_release);
            ROCK_LOG_SAMPLE_WARN(Weapon, 5000, "Controller model debug view: update failed");
        }
    }

    void appendInstances(std::vector<world_draw::MeshInstance>& out) noexcept
    {
        // Frame-callback thread only: the meshes RPS UI currently holds.
        static std::array<std::shared_ptr<const Mesh>, 2> registered{};
        const auto snapshot = s_snapshot.load(std::memory_order_acquire);
        try {
            for (std::size_t hand = 0; hand < 2; ++hand) {
                const auto meshId = kMeshIdBase + hand;
                const auto* placed = snapshot ? &snapshot->hands[hand] : nullptr;
                if (!placed || !placed->mesh) {
                    if (registered[hand]) {
                        world_draw_client::releaseMesh(meshId);
                        registered[hand].reset();
                    }
                    continue;
                }
                if (registered[hand] != placed->mesh) {
                    const auto& mesh = *placed->mesh;
                    if (!world_draw_client::registerMesh(meshId, mesh.positions.data(),
                            static_cast<std::uint32_t>(mesh.positions.size() / 3), mesh.indices.data(),
                            static_cast<std::uint32_t>(mesh.indices.size())))
                        continue;
                    registered[hand] = placed->mesh;
                }
                if (out.size() >= world_draw::kMaxMeshInstances)
                    continue;
                world_draw::MeshInstance instance{};
                instance.meshId = meshId;
                std::memcpy(instance.transform, placed->matrix.data(), sizeof(instance.transform));
                std::memcpy(instance.color, kColor, sizeof(instance.color));
                instance.fill = world_draw::Fill::Wire;
                out.push_back(instance);
            }
        } catch (...) {
            // push_back could not allocate: the controllers skip this frame.
        }
    }
}
