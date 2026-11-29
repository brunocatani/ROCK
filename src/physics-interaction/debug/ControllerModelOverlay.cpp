#include "physics-interaction/debug/ControllerModelOverlay.h"

#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>

#include <ShlObj.h>
#include <nlohmann/json.hpp>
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

        struct Loaded
        {
            std::shared_ptr<const Mesh> mesh;
            std::string detail; // the file read, or why nothing was
        };

        /*
         * Frame thread: one slot per physical hand. The model file is read on a
         * std::async worker that only parses its copied name into a new Mesh;
         * the frame thread polls the future without waiting. A name change
         * during a read waits for that read to finish, then reads again.
         */
        struct Slot
        {
            std::string name;    // the device's current render model name
            std::string loading; // the name the pending read is for
            std::future<Loaded> pending;
            std::shared_ptr<const Mesh> mesh;
            bool done{};
        };
        std::array<Slot, 2> s_slots{};
        bool s_unavailableReported{};

        // The OpenVR runtime folders registered on this PC, in their listed order.
        std::vector<std::filesystem::path> runtimeFolders()
        {
            wchar_t localAppData[MAX_PATH]{};
            if (FAILED(SHGetFolderPathW(nullptr, CSIDL_LOCAL_APPDATA, nullptr, 0, localAppData)))
                return {};
            std::ifstream file(std::filesystem::path(localAppData) / "openvr" / "openvrpaths.vrpath");
            if (!file)
                return {};
            const auto json = nlohmann::json::parse(file, nullptr, false);
            std::vector<std::filesystem::path> folders;
            if (json.is_object() && json.contains("runtime") && json["runtime"].is_array())
                for (const auto& entry : json["runtime"])
                    if (entry.is_string())
                        folders.emplace_back(entry.get<std::string>());
            return folders;
        }

        // The 1-based (or negative, relative) vertex index of an OBJ face corner.
        bool cornerIndex(std::string_view corner, const std::size_t vertexCount, std::uint32_t& index)
        {
            corner = corner.substr(0, corner.find('/'));
            long long value = 0;
            if (std::from_chars(corner.data(), corner.data() + corner.size(), value).ec != std::errc{} || value == 0)
                return false;
            const long long resolved = value > 0 ? value - 1 : static_cast<long long>(vertexCount) + value;
            if (resolved < 0 || resolved >= static_cast<long long>(vertexCount))
                return false;
            index = static_cast<std::uint32_t>(resolved);
            return true;
        }

        // Positions and triangles (faces fanned) of a render model OBJ. Its
        // coordinates are the device frame in metres, as SteamVR loads them.
        std::shared_ptr<const Mesh> parseObj(std::istream& input)
        {
            auto mesh = std::make_shared<Mesh>();
            std::string line;
            std::vector<std::uint32_t> face;
            while (std::getline(input, line)) {
                std::istringstream fields(line);
                std::string tag;
                fields >> tag;
                if (tag == "v") {
                    float x = 0, y = 0, z = 0;
                    if (!(fields >> x >> y >> z))
                        return {};
                    const auto p = controller_model_policy::deviceToWandAxes(x, y, z);
                    mesh->positions.insert(mesh->positions.end(), { p.x, p.y, p.z });
                } else if (tag == "f") {
                    face.clear();
                    std::string corner;
                    std::uint32_t index = 0;
                    while (fields >> corner) {
                        if (!cornerIndex(corner, mesh->positions.size() / 3, index))
                            return {};
                        face.push_back(index);
                    }
                    for (std::size_t i = 2; i < face.size(); ++i)
                        mesh->indices.insert(mesh->indices.end(), { face[0], face[i - 1], face[i] });
                }
            }
            const auto vertices = mesh->positions.size() / 3;
            if (vertices == 0 || vertices > world_draw::kMaxMeshVertices || mesh->indices.empty() ||
                mesh->indices.size() > world_draw::kMaxMeshIndices)
                return {};
            return mesh;
        }

        // Worker thread: the controller's model from the first runtime folder
        // that has it. OpenComposite answers OpenVR's render model request
        // with a hand, so the file SteamVR loads for that name is read instead.
        Loaded read(const std::string name)
        {
            try {
                for (const auto& folder : runtimeFolders()) {
                    const auto path = folder / "resources" / "rendermodels" / name / (name + ".obj");
                    std::ifstream file(path);
                    if (!file)
                        continue;
                    if (auto mesh = parseObj(file))
                        return { std::move(mesh), path.string() };
                    return { {}, path.string() + " could not be read as a model" };
                }
                return { {}, "no OpenVR runtime folder has " + name + ".obj" };
            } catch (...) {
                return { {}, "reading the model failed" };
            }
        }

        void load(Slot& slot, vr::IVRSystem& system, const vr::TrackedDeviceIndex_t device)
        {
            char name[vr::k_unMaxPropertyStringSize]{};
            vr::ETrackedPropertyError error = vr::TrackedProp_Success;
            system.GetStringTrackedDeviceProperty(device, vr::Prop_RenderModelName_String, name, sizeof(name), &error);
            if (error == vr::TrackedProp_Success && name[0] && slot.name != name) {
                slot.name = name;
                slot.mesh.reset();
                slot.done = false;
            }
            if (slot.pending.valid()) {
                if (slot.pending.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
                    return;
                auto loaded = slot.pending.get();
                if (slot.loading == slot.name) {
                    slot.mesh = std::move(loaded.mesh);
                    slot.done = true;
                    if (slot.mesh)
                        ROCK_LOG_INFO(Weapon, "Controller model debug view: '{}' from {} ({} vertices)", slot.name,
                            loaded.detail, slot.mesh->positions.size() / 3);
                    else
                        ROCK_LOG_WARN(Weapon, "Controller model debug view: '{}' not drawn: {}", slot.name,
                            loaded.detail);
                }
            }
            if (!slot.done && !slot.pending.valid() && !slot.name.empty()) {
                slot.loading = slot.name;
                slot.pending = std::async(std::launch::async, read, slot.name);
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
            auto* compositor = vr::VRCompositor();
            auto* nodes = f4vr::getPlayerNodes();
            const auto* handedness = f4vr::leftHandedModeSetting();
            if (!system || !compositor) {
                if (!s_unavailableReported) {
                    s_unavailableReported = true;
                    ROCK_LOG_WARN(Weapon, "Controller model debug view: OpenVR system or compositor unavailable");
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
                load(slot, *system, devices[hand]);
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
