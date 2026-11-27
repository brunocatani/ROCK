#include "physics-interaction/native/player/CharacterControllerShape.h"

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/native/NativeCodeBytes.h"
#include "physics-interaction/native/NativeMemory.h"
#include "physics-interaction/native/havok/HavokCompoundShapeBuilder.h"
#include "physics-interaction/native/player/CharacterControllerRuntime.h"

#include <REL/Relocation.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <memory>

#include <windows.h>

namespace rock::character_controller_shape
{
    namespace
    {
        /*
         * Fallout4VR.exe 1.2.72, raw disassembly.
         *
         * Controller: the active shape index at +0x354 selects one of two
         * shape references at +0x360 (GetActiveShape 14081C940: MOVSXD
         * RAX,[RCX+0x354]; MOV R8,[RCX+RAX*8+0x360]; the cinfo copy at
         * 141E25220..141E252D9 writes the same fields). Index 1, the pencil,
         * is the default of an upright actor (141E1EAD4).
         *
         * Proxy (hknpCharacterProxy at controller +0x470): shape +0x20, body id
         * +0x30, world +0x38, position +0x70. SetShapeImpl 141E4DDF0 compares
         * its argument with [[this+0x470]+0x20] and forwards to the proxy's
         * setShape 141AF0A40, which sets the body's shape in the world
         * ([RCX+0x38], [RCX+0x30]), stores it at +0x20, recomputes the cached
         * bounds at +0x80 and drops the cached manifold.
         *
         * Hull: CreatePencilShape 141E2BA30(manager, upper, lower, radius,
         * step, inset) builds an hknpConvexPolytopeShape of 20 vertex slots at
         * +0x50 (count +0x30, offset +0x32): the lower tip, eight lower ring
         * vertices, eight upper ring vertices and the apex. The manager
         * argument is not read. Its scale and margin come from the globals
         * below, which the same function initializes.
         *
         * Bumper: the engine's switch 141E219F0(controller, on) acts only
         * while [controller+0x441] is set, records the wanted state at
         * [controller+0x440], and finds the bumper among the compound's
         * children as the one whose shape carries the bumper material: the
         * dword at shape+0x18 (141E14A60 with -1: MOV EAX,[RCX+0x18]) equal
         * to the global at 1465A4F44 (141E21AD0).
         */
        constexpr std::uintptr_t kFunc_CreatePencilShape = 0x1E2BA30;
        constexpr std::uintptr_t kFunc_CharacterProxy_SetShape = 0x1AF0A40;
        constexpr std::uintptr_t kFunc_ProxyController_SetShapeImpl = 0x1E4DDF0;
        constexpr std::uintptr_t kSite_ActiveShapeIndexRead = 0x81C950;
        constexpr std::uintptr_t kSite_ActiveShapeRead = 0x81C963;
        constexpr std::uintptr_t kGlobal_ShapeGameToHavok = 0x65A4F54;
        constexpr std::uintptr_t kGlobal_ShapeMargin = 0x65A4FC0;
        constexpr std::uintptr_t kGlobal_ShapeMarginGame = 0x65A4FC8;
        constexpr std::uintptr_t kFunc_SetBumper = 0x1E219F0;
        constexpr std::uintptr_t kSite_BumperChildTest = 0x1E21AD0;
        constexpr std::uintptr_t kFunc_ShapeMaterial = 0x1E14A60;
        constexpr std::uintptr_t kGlobal_BumperMaterial = 0x65A4F44;

        constexpr std::ptrdiff_t kController_ActiveShapeIndex = 0x354;
        constexpr std::ptrdiff_t kController_Shapes = 0x360;
        constexpr std::ptrdiff_t kController_BumperWanted = 0x440;
        constexpr std::ptrdiff_t kShape_Material = 0x18;
        constexpr std::ptrdiff_t kController_Proxy = 0x470;
        constexpr std::ptrdiff_t kProxy_Shape = 0x20;
        constexpr std::ptrdiff_t kProxy_BodyId = 0x30;
        constexpr std::ptrdiff_t kProxy_World = 0x38;
        constexpr std::ptrdiff_t kProxy_Position = 0x70;
        constexpr std::ptrdiff_t kShape_VtableGetType = 0x20;
        constexpr int kShapeType_Compound = 8;
        constexpr std::ptrdiff_t kConvex_VertexCount = 0x30;
        constexpr std::ptrdiff_t kConvex_VertexOffset = 0x32;
        constexpr std::uint16_t kPencilVertexSlots = 20;
        constexpr std::uint16_t kPencilVertexOffset = 0x20;
        constexpr std::size_t kPencilVertices = 18;
        constexpr std::uint32_t kInvalidBodyId = 0x7FFF'FFFFu;
        // The lower ring sits this far above the tip plus the step argument (141E2BBE9).
        constexpr float kLowerRingLift = 0.1f;

        struct Vertex
        {
            float x = 0.0f;
            float y = 0.0f;
            float z = 0.0f;
            float w = 0.0f;
        };

        struct BuilderGlobals
        {
            float gameToHavok = 0.0f;
            float margin = 0.0f;
            float marginGame = 0.0f;
        };

        using CreatePencilShape_t = RE::hknpShape* (*)(void*, const float*, const float*, float, float, char);
        using ProxySetShape_t = void (*)(void*, RE::hknpShape*);
        using ShapeType_t = int (*)(void*);

        [[nodiscard]] bool plausiblePointer(const std::uintptr_t address) noexcept
        {
            return address >= 0x1'0000 && (address & 0x7u) == 0;
        }

        [[nodiscard]] bool nearly(const float a, const float b, const float tolerance) noexcept
        {
            return std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= tolerance;
        }

        [[nodiscard]] int callShapeType(const std::uintptr_t function, void* shape) noexcept
        {
            int type = -1;
            __try {
                type = reinterpret_cast<ShapeType_t>(function)(shape);
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                type = -1;
            }
            return type;
        }

        // hknpShape::getType through the slot the engine itself calls on a
        // controller shape (CALL [vtable+0x20]; CMP EAX,8 at 141E2537F).
        [[nodiscard]] int shapeType(RE::hknpShape* shape) noexcept
        {
            std::uintptr_t vtable = 0;
            std::uintptr_t function = 0;
            if (!native_memory::tryReadField(shape, 0, vtable) || !plausiblePointer(vtable) ||
                !native_memory::tryReadField(reinterpret_cast<const void*>(vtable), kShape_VtableGetType, function) ||
                !native_code::isInGameText(function)) {
                return -1;
            }
            return callShapeType(function, shape);
        }

        [[nodiscard]] bool readBuilderGlobals(BuilderGlobals& out) noexcept
        {
            const auto base = REL::Module::get().base();
            return native_memory::tryReadValue(reinterpret_cast<const float*>(base + kGlobal_ShapeGameToHavok),
                       out.gameToHavok) &&
                native_memory::tryReadValue(reinterpret_cast<const float*>(base + kGlobal_ShapeMargin), out.margin) &&
                native_memory::tryReadValue(reinterpret_cast<const float*>(base + kGlobal_ShapeMarginGame),
                    out.marginGame) &&
                std::isfinite(out.gameToHavok) && out.gameToHavok > 0.0001f && out.gameToHavok < 1.0f &&
                std::isfinite(out.margin) && out.margin > 0.001f && out.margin < 0.2f &&
                std::isfinite(out.marginGame) && out.marginGame > 0.0f && out.marginGame < 20.0f;
        }

        [[nodiscard]] bool isUnitAxis(const havok_compound_shape_builder::Vector4& value, const float x, const float y,
            const float z) noexcept
        {
            constexpr float kTolerance = 0.0001f;
            return nearly(value.x, x, kTolerance) && nearly(value.y, y, kTolerance) && nearly(value.z, z, kTolerance);
        }
    }

    bool nativeReady() noexcept
    {
        static const bool ready = []() noexcept {
            if (!REL::Module::IsVR() || REL::Module::get().version() != F4SE::RUNTIME_VR_1_2_72) {
                ROCK_LOG_ERROR(PlayerController, "Controller hull access unavailable: unsupported runtime");
                return false;
            }
            const bool matches = native_code::bytesMatch(kFunc_CreatePencilShape,
                                     std::array<std::uint8_t, 16>{ 0x48, 0x8B, 0xC4, 0x48, 0x89, 0x58, 0x08, 0x55, 0x56,
                                         0x57, 0x41, 0x54, 0x41, 0x55, 0x41, 0x56 }) &&
                native_code::bytesMatch(kFunc_CharacterProxy_SetShape,
                    std::array<std::uint8_t, 25>{ 0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x6C, 0x24,
                        0x10, 0x48, 0x89, 0x74, 0x24, 0x18, 0x57, 0x48, 0x83, 0xEC, 0x20, 0x66, 0x83, 0x7A, 0x0A, 0x00 }) &&
                native_code::bytesMatch(kFunc_ProxyController_SetShapeImpl,
                    std::array<std::uint8_t, 20>{ 0x48, 0x83, 0xEC, 0x28, 0x48, 0x8B, 0x89, 0x70, 0x04, 0x00,
                        0x00, 0x48, 0x85, 0xC9, 0x74, 0x22, 0x48, 0x3B, 0x51, 0x20 }) &&
                native_code::bytesMatch(kSite_ActiveShapeIndexRead,
                    std::array<std::uint8_t, 10>{ 0x48, 0x63, 0x81, 0x54, 0x03, 0x00, 0x00, 0x83, 0xF8, 0x02 }) &&
                native_code::bytesMatch(kSite_ActiveShapeRead,
                    std::array<std::uint8_t, 7>{ 0x4D, 0x8B, 0x81, 0x60, 0x03, 0x00, 0x00 }) &&
                // The bumper switch: its two controller flags, the material
                // global and the child's shape at +0x50, and the material read.
                native_code::bytesMatch(kFunc_SetBumper,
                    std::array<std::uint8_t, 37>{ 0x40, 0x53, 0x41, 0x57, 0x48, 0x81, 0xEC, 0xB8, 0x00, 0x00, 0x00, 0x80,
                        0xB9, 0x41, 0x04, 0x00, 0x00, 0x00, 0x44, 0x0F, 0xB6, 0xFA, 0x48, 0x8B, 0xD9, 0x0F, 0x84, 0xED,
                        0x01, 0x00, 0x00, 0x38, 0x91, 0x40, 0x04, 0x00, 0x00 }) &&
                native_code::bytesMatch(kSite_BumperChildTest,
                    std::array<std::uint8_t, 31>{ 0x8B, 0x3D, 0x6E, 0x34, 0x78, 0x04, 0x48, 0x0F, 0xBF, 0xEE, 0x83, 0xCA,
                        0xFF, 0x48, 0xC1, 0xE5, 0x07, 0x48, 0x03, 0xE9, 0x48, 0x8B, 0x4D, 0x50, 0xE8, 0x73, 0x2F, 0xFF,
                        0xFF, 0x3B, 0xC7 }) &&
                native_code::bytesMatch(kFunc_ShapeMaterial + 35,
                    std::array<std::uint8_t, 8>{ 0x83, 0xFA, 0xFF, 0x75, 0x08, 0x8B, 0x41, 0x18 });
            if (!matches) {
                ROCK_LOG_ERROR(PlayerController, "Controller hull access unavailable: native code does not match");
            }
            return matches;
        }();
        return ready;
    }

    bool readPencilGeometry(const RE::hknpShape* shape, PencilGeometry& out) noexcept
    {
        out = {};
        std::uint16_t slots = 0;
        std::uint16_t offset = 0;
        std::array<Vertex, kPencilVertices> vertices{};
        if (!shape || !native_memory::tryReadField(shape, kConvex_VertexCount, slots) ||
            !native_memory::tryReadField(shape, kConvex_VertexOffset, offset) || slots != kPencilVertexSlots ||
            offset != kPencilVertexOffset ||
            !native_memory::guardedCopyFromMemory(
                reinterpret_cast<const char*>(shape) + kConvex_VertexCount + kPencilVertexOffset, vertices.data(),
                sizeof(vertices))) {
            return false;
        }

        constexpr float kAxisTolerance = 0.0001f;
        constexpr float kHeightTolerance = 0.0001f;
        const Vertex& tip = vertices[0];
        const Vertex& apex = vertices[17];
        if (!nearly(tip.x, 0.0f, kAxisTolerance) || !nearly(tip.y, 0.0f, kAxisTolerance) ||
            !nearly(apex.x, 0.0f, kAxisTolerance) || !nearly(apex.y, 0.0f, kAxisTolerance) || !std::isfinite(tip.z) ||
            !std::isfinite(apex.z)) {
            return false;
        }

        const float ringRadius = std::hypot(vertices[1].x, vertices[1].y);
        if (!std::isfinite(ringRadius) || ringRadius < 0.01f || ringRadius > 5.0f) {
            return false;
        }
        // The engine's diagonal factor is 0.7071, so ring radii agree to five digits.
        const float radiusTolerance = ringRadius * 0.002f;
        for (std::size_t i = 1; i <= 16; ++i) {
            const float ringZ = i <= 8 ? vertices[1].z : vertices[9].z;
            if (!nearly(vertices[i].z, ringZ, kHeightTolerance) ||
                !nearly(std::hypot(vertices[i].x, vertices[i].y), ringRadius, radiusTolerance)) {
                return false;
            }
        }

        out.bottomZ = tip.z;
        out.lowerRingZ = vertices[1].z;
        out.upperRingZ = vertices[9].z;
        out.topZ = apex.z;
        out.ringRadius = ringRadius;
        out.radius = 2.0f * out.apex();
        const float inset = out.radius - ringRadius;
        out.inset = inset > 0.0125f;
        return out.taper() > 0.0f && out.upperRingZ >= out.lowerRingZ && out.apex() > 0.0f && inset > -0.002f &&
            inset < 0.05f;
    }

    RE::hknpShape* createPencil(const PencilGeometry& geometry) noexcept
    {
        BuilderGlobals globals{};
        if (!nativeReady() || !readBuilderGlobals(globals) || !std::isfinite(geometry.bottomZ) ||
            !std::isfinite(geometry.upperRingZ) || !(geometry.radius > 0.0f) || !(geometry.ringRadius > 0.0f) ||
            !(geometry.taper() > 0.001f) || !(geometry.upperRingZ > geometry.lowerRingZ) ||
            !nearly(geometry.apex(), geometry.radius * 0.5f, 0.0001f)) {
            return nullptr;
        }

        // Inverse of the builder's own vertex arithmetic (141E2BB4E..141E2BE1A).
        const float insetGame = geometry.inset ? globals.marginGame : 0.0f;
        alignas(16) const std::array<float, 4> upper{ 0.0f, 0.0f,
            (geometry.upperRingZ - geometry.radius * 0.5f) / globals.gameToHavok + insetGame, 0.0f };
        alignas(16) const std::array<float, 4> lower{ 0.0f, 0.0f,
            (geometry.bottomZ + geometry.ringRadius) / globals.gameToHavok - insetGame, 0.0f };
        const auto create =
            reinterpret_cast<CreatePencilShape_t>(REL::Offset(kFunc_CreatePencilShape).address());
        return create(nullptr, upper.data(), lower.data(), geometry.radius / globals.gameToHavok,
            geometry.taper() - kLowerRingLift, geometry.inset ? 1 : 0);
    }

    bool resolvePlayerPencil(PlayerPencil& out) noexcept
    {
        out = {};
        character_controller_runtime::PlayerControllerState state{};
        if (!nativeReady() || !character_controller_runtime::tryGetPlayerControllerState(state) ||
            state.implementation != character_controller_runtime::PlayerControllerImplementation::Proxy) {
            return false;
        }

        const auto* controller = reinterpret_cast<const void*>(state.controllerIdentity);
        std::int32_t activeIndex = -1;
        std::uintptr_t proxy = 0;
        if (!native_memory::tryReadField(controller, kController_ActiveShapeIndex, activeIndex) || activeIndex < 0 ||
            activeIndex > 1 || !native_memory::tryReadField(controller, kController_Proxy, proxy) ||
            !plausiblePointer(proxy)) {
            return false;
        }

        std::uintptr_t activeShape = 0;
        std::uintptr_t proxyShape = 0;
        std::uintptr_t world = 0;
        std::uint32_t bodyId = kInvalidBodyId;
        std::array<float, 3> position{};
        const auto* proxyBase = reinterpret_cast<const void*>(proxy);
        if (!native_memory::tryReadField(controller, kController_Shapes + activeIndex * 8, activeShape) ||
            !native_memory::tryReadField(proxyBase, kProxy_Shape, proxyShape) || !plausiblePointer(activeShape) ||
            activeShape != proxyShape || !native_memory::tryReadField(proxyBase, kProxy_BodyId, bodyId) ||
            bodyId == kInvalidBodyId || !native_memory::tryReadField(proxyBase, kProxy_World, world) ||
            !plausiblePointer(world) || !native_memory::tryReadField(proxyBase, kProxy_Position, position) ||
            !std::isfinite(position[0]) || !std::isfinite(position[1]) || !std::isfinite(position[2])) {
            return false;
        }

        auto* compound = reinterpret_cast<RE::hknpShape*>(activeShape);
        if (shapeType(compound) != kShapeType_Compound) {
            return false;
        }

        std::array<havok_compound_shape_builder::NativeCompoundChild, 8> children{};
        const std::size_t childCount = havok_compound_shape_builder::readDynamicCompoundChildren(compound, children);
        std::uint32_t bumperMaterial = 0;
        (void)native_memory::tryReadValue(
            reinterpret_cast<const std::uint32_t*>(REL::Module::get().base() + kGlobal_BumperMaterial), bumperMaterial);
        const havok_compound_shape_builder::NativeCompoundChild* hull = nullptr;
        const havok_compound_shape_builder::NativeCompoundChild* bumper = nullptr;
        for (std::size_t i = 0; i < childCount; ++i) {
            PencilGeometry geometry{};
            if (!readPencilGeometry(children[i].shape, geometry)) {
                std::uint32_t material = 0;
                if (!bumper && bumperMaterial != 0 &&
                    native_memory::tryReadField(children[i].shape, kShape_Material, material) &&
                    material == bumperMaterial) {
                    bumper = std::addressof(children[i]);
                }
                continue;
            }
            if (hull) {
                return false;
            }
            hull = std::addressof(children[i]);
        }
        if (!hull || !isUnitAxis(hull->transform.column0, 1.0f, 0.0f, 0.0f) ||
            !isUnitAxis(hull->transform.column1, 0.0f, 1.0f, 0.0f) ||
            !isUnitAxis(hull->transform.column2, 0.0f, 0.0f, 1.0f) ||
            !isUnitAxis(hull->transform.scale, 1.0f, 1.0f, 1.0f) || !std::isfinite(hull->transform.translation.x) ||
            !std::isfinite(hull->transform.translation.y) || !std::isfinite(hull->transform.translation.z)) {
            return false;
        }

        out.controller = state.controllerIdentity;
        out.proxy = reinterpret_cast<void*>(proxy);
        out.compound = compound;
        out.instanceIndex = hull->instanceIndex;
        out.pencil = const_cast<RE::hknpShape*>(hull->shape);
        out.originX = position[0] + hull->transform.translation.x;
        out.originY = position[1] + hull->transform.translation.y;
        out.originZ = position[2] + hull->transform.translation.z;
        out.bodyId = bodyId;
        out.world = reinterpret_cast<RE::hknpWorld*>(world);
        std::uint8_t bumperWanted = 0;
        if (bumper && native_memory::tryReadField(controller, kController_BumperWanted, bumperWanted)) {
            out.bumperInstanceIndex = bumper->instanceIndex;
            out.bumperCollides = bumper->enabled;
            out.bumperWanted = bumperWanted != 0;
        }
        return true;
    }

    bool setBumperCollides(const PlayerPencil& target, const bool collides) noexcept
    {
        return nativeReady() && target.compound && target.bumperInstanceIndex >= 0 &&
            havok_compound_shape_builder::setDynamicCompoundChildEnabled(target.compound, target.bumperInstanceIndex,
                collides);
    }

    bool applyPencil(const PlayerPencil& target, RE::hknpShape* pencil) noexcept
    {
        if (!nativeReady() || !target.compound || !target.proxy || !pencil ||
            !havok_compound_shape_builder::replaceDynamicCompoundChildShape(target.compound, target.instanceIndex,
                pencil)) {
            return false;
        }
        const auto setShape =
            reinterpret_cast<ProxySetShape_t>(REL::Offset(kFunc_CharacterProxy_SetShape).address());
        setShape(target.proxy, target.compound);
        return true;
    }
}
