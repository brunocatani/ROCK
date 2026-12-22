#include "physics-interaction/weapon/native/NativeWeaponFadeSuppression.h"

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/native/NativeCodeBytes.h"
#include "physics-interaction/native/NativeMemory.h"

#include <REL/Relocation.h>
#include <Windows.h>
#include <array>
#include <cstdint>

namespace rock::native_weapon_fade_suppression
{
    namespace
    {
        bool s_installed = false;
        constexpr std::uintptr_t kAlphaCommit = 0xEF7EAA;
        constexpr std::uintptr_t kWriteGeometryAlpha = 0xF4B270;
        using WriteGeometryAlpha = std::uint32_t (*)(RE::NiAVObject*, const float*);
        constexpr std::array<std::uint8_t, 13> kOriginal{
            0x0F, 0x2E, 0xB7, 0x10, 0x09, 0x00, 0x00, // ucomiss xmm6,[rdi+910]
            0x0F, 0x84, 0x7D, 0x00, 0x00, 0x00, // je 140EF7F34
        };
        constexpr std::array<std::uint8_t, 13> kOpaque{
            0x41,
            0x0F,
            0x28,
            0xF0, // movaps xmm6,xmm8 (1.0f)
            0x90,
            0x90,
            0x90,
            0x90,
            0x90,
            0x90,
            0x90,
            0x90,
            0x90,
        };

        using native_code::bytesMatch;
    }

    bool installed() noexcept { return s_installed; }

    void presentSecondary(RE::NiAVObject* attachment) noexcept
    {
        if (!s_installed || !attachment)
            return;
        static constexpr float kOpaqueAlpha = 1.0f;
        (void)reinterpret_cast<WriteGeometryAlpha>(
            REL::Offset(kWriteGeometryAlpha).address())(attachment, &kOpaqueAlpha);
    }

    bool install() noexcept
    {
        if (s_installed)
            return true;
        if (!REL::Module::IsVR() || REL::Module::get().version() != F4SE::RUNTIME_VR_1_2_72)
            return false;

        // FO4VR 140EF7B00: XMM8 is 1.0f from 140EF7DE7; force XMM6=1.0f and drop unchanged-alpha skip.
        if (!bytesMatch(kAlphaCommit, kOriginal) ||
            !bytesMatch(0xEF7DE7,
                std::array<std::uint8_t, 9>{ 0xF3, 0x44, 0x0F, 0x10, 0x05, 0x50, 0x78, 0xD8, 0x01 }) ||
            !bytesMatch(0x2C7F640, std::array<std::uint8_t, 4>{ 0x00, 0x00, 0x80, 0x3F }) ||
            !bytesMatch(0xEF7EB7,
                std::array<std::uint8_t, 16>{ 0xF3, 0x0F, 0x11, 0xB7, 0x10, 0x09, 0x00, 0x00, 0xF3, 0x0F, 0x11, 0xB5,
                    0x00, 0x01, 0x00, 0x00 }) ||
            !bytesMatch(0xEF7EE4, std::array<std::uint8_t, 5>{ 0xE8, 0x87, 0x33, 0x05, 0x00 }) ||
            !bytesMatch(kWriteGeometryAlpha,
                std::array<std::uint8_t, 10>{ 0x40, 0x53, 0x55, 0x57, 0x48, 0x83, 0xEC, 0x20, 0x33, 0xDB })) {
            ROCK_LOG_ERROR(Init,
                "Native weapon fade suppression rejected: player alpha instructions differ from verified FO4VR");
            return false;
        }
        try {
            const auto address = REL::Offset(kAlphaCommit).address();
            REL::safe_write(address, kOpaque.data(), kOpaque.size());
            if (!FlushInstructionCache(GetCurrentProcess(), reinterpret_cast<const void*>(address), kOpaque.size()) ||
                !bytesMatch(kAlphaCommit, kOpaque)) {
                REL::safe_write(address, kOriginal.data(), kOriginal.size());
                FlushInstructionCache(GetCurrentProcess(), reinterpret_cast<const void*>(address), kOriginal.size());
                ROCK_LOG_ERROR(Init,
                    "Native weapon fade suppression could not verify the installed alpha patch; native bytes restored");
                return false;
            }
            s_installed = true;
            ROCK_LOG_INFO(Init,
                "Native weapon fade suppression installed: player weapon alpha=1, refresh every update; all equip "
                "sources and melee/bash; combat timers unchanged");
            return true;
        } catch (...) {
            ROCK_LOG_ERROR(Init, "Native weapon fade suppression installation failed");
            return false;
        }
    }
}
