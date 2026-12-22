#pragma once

#include <cstdint>
#include <string_view>

namespace RE
{
    class hknpWorld;
    class NiAVObject;
    class TESObjectREFR;
}

// FO4VR TESAmmo 3D setup (0x1402F2F00) tests TESAmmo+0x16C (AMMO_DATA flag 0x04) and detaches AmmoSingle or AmmoMultiple.
// The NIF has an unlinked root body (~1 gu cube) plus a branch body: root drives reference position, branch owns visible geometry.
namespace rock::count_based_ammo
{
    enum class Variant : std::uint8_t
    {
        None,
        Single,
        Multiple,
    };

    inline constexpr std::uint8_t kCountBased3DFlag = 0x04;

    [[nodiscard]] constexpr std::string_view variantKey(Variant variant) noexcept
    {
        switch (variant) {
        case Variant::Single:
            return "single";
        case Variant::Multiple:
            return "multiple";
        case Variant::None:
        default:
            return {};
        }
    }

    struct Assembly
    {
        Variant variant = Variant::None;
        RE::NiAVObject* root = nullptr;
        RE::NiAVObject* variantNode = nullptr;

        [[nodiscard]] bool valid() const noexcept
        {
            return variant != Variant::None && root && variantNode && root != variantNode;
        }
    };

    struct AssemblyBodies
    {
        std::uint32_t root = kNoBody;
        std::uint32_t branch = kNoBody;

        static constexpr std::uint32_t kNoBody = 0x7FFF'FFFF;

        [[nodiscard]] bool valid() const noexcept { return root != kNoBody && branch != kNoBody && root != branch; }
    };

    [[nodiscard]] Assembly resolve(RE::TESObjectREFR* refr);

    [[nodiscard]] bool isCountBasedAmmo(RE::TESObjectREFR* refr);

    [[nodiscard]] AssemblyBodies resolveBodies(RE::hknpWorld* world, const Assembly& assembly);

    [[nodiscard]] bool isRootBodyNode(RE::TESObjectREFR* refr, const RE::NiAVObject* hitNode);
}
