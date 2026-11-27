#include "physics-interaction/native/player/VrRoomOrigin.h"

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/native/NativeCodeBytes.h"
#include "physics-interaction/native/NativeMemory.h"

#include <REL/Relocation.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace rock::vr_room_origin
{
    namespace
    {
        /*
         * Fallout4VR.exe 1.2.72, raw disassembly of the offset update at
         * 141BA7A80, which the main loop calls once a frame before the player's
         * VR update (140D83EBC):
         *
         *   scale  = [this+0x272] != 0 ? [1438821D0] : 1.0
         *   d      = (headset - [this+0x158..0x160]) * scale
         *   offset = d.x * row0 + d.y * row1 + d.z * row2      -> [this+0x14C..0x154]
         *
         * with row0 at +0x210, row1 at +0x220 and row2 at +0x230, each three
         * floats in a 16-byte slot. The rows are the room's rotation, so they
         * are orthonormal and the origin change for a wanted offset change is
         * its projection on each row, divided by the scale.
         */
        constexpr std::uintptr_t kFunc_UpdateHeadsetOffset = 0x1BA7A80;
        constexpr std::uintptr_t kGlobal_TrackingScale = 0x38821D0;
        constexpr std::ptrdiff_t kRoom_HeadsetOffset = 0x14C;
        constexpr std::ptrdiff_t kRoom_TrackingOrigin = 0x158;
        constexpr std::ptrdiff_t kRoom_Rotation = 0x210;
        constexpr std::ptrdiff_t kRoom_UsesTrackingScale = 0x272;

        struct Row
        {
            float x = 0.0f;
            float y = 0.0f;
            float z = 0.0f;
            float pad = 0.0f;
        };

        [[nodiscard]] float dot(const Row& a, const Row& b) noexcept { return a.x * b.x + a.y * b.y + a.z * b.z; }

        [[nodiscard]] bool orthonormal(const std::array<Row, 3>& rows) noexcept
        {
            constexpr float kTolerance = 0.01f;
            for (std::size_t i = 0; i < rows.size(); ++i) {
                for (std::size_t j = i; j < rows.size(); ++j) {
                    const float expected = i == j ? 1.0f : 0.0f;
                    const float value = dot(rows[i], rows[j]);
                    if (!std::isfinite(value) || std::abs(value - expected) > kTolerance) {
                        return false;
                    }
                }
            }
            return true;
        }
    }

    bool nativeReady() noexcept
    {
        static const bool ready = []() noexcept {
            const bool matches = REL::Module::IsVR() && REL::Module::get().version() == F4SE::RUNTIME_VR_1_2_72 &&
                // Entry, the scale flag at +0x272 and both scale operands.
                native_code::bytesMatch(kFunc_UpdateHeadsetOffset,
                    std::array<std::uint8_t, 46>{ 0x40, 0x53, 0x48, 0x83, 0xEC, 0x50, 0x80, 0xB9, 0x72, 0x02, 0x00, 0x00,
                        0x00, 0x0F, 0x29, 0x74, 0x24, 0x40, 0x48, 0x8B, 0xD9, 0x0F, 0x29, 0x7C, 0x24, 0x30, 0x74, 0x0A,
                        0xF3, 0x0F, 0x10, 0x3D, 0x2C, 0xA7, 0xCD, 0x01, 0xEB, 0x08, 0xF3, 0x0F, 0x10, 0x3D, 0x92, 0x7B,
                        0x0D, 0x01 }) &&
                // The origin at +0x158..+0x160 subtracted from the headset position.
                native_code::bytesMatch(kFunc_UpdateHeadsetOffset + 0x46,
                    std::array<std::uint8_t, 24>{ 0xF3, 0x0F, 0x5C, 0xB3, 0x5C, 0x01, 0x00, 0x00, 0xF3, 0x0F, 0x5C, 0xAB,
                        0x58, 0x01, 0x00, 0x00, 0xF3, 0x0F, 0x5C, 0xA3, 0x60, 0x01, 0x00, 0x00 }) &&
                // The first rotation operands: d.x * [+0x210], d.y * [+0x228], d.y * [+0x220].
                native_code::bytesMatch(kFunc_UpdateHeadsetOffset + 0x78,
                    std::array<std::uint8_t, 24>{ 0xF3, 0x0F, 0x59, 0x83, 0x10, 0x02, 0x00, 0x00, 0xF3, 0x0F, 0x59, 0xB3,
                        0x28, 0x02, 0x00, 0x00, 0xF3, 0x0F, 0x59, 0x9B, 0x20, 0x02, 0x00, 0x00 });
            if (!matches) {
                ROCK_LOG_ERROR(PlayerController, "Roomscale tracking origin unavailable: native code does not match");
            }
            return matches;
        }();
        return ready;
    }

    bool tryReadHeadsetOffset(const void* roomTracking, float& outX, float& outY) noexcept
    {
        std::array<float, 2> offset{};
        if (!nativeReady() || !native_memory::tryReadField(roomTracking, kRoom_HeadsetOffset, offset) ||
            !std::isfinite(offset[0]) || !std::isfinite(offset[1])) {
            return false;
        }
        outX = offset[0];
        outY = offset[1];
        return true;
    }

    bool shortenHeadsetOffset(void* roomTracking, const float x, const float y, const bool alsoComputedOffset) noexcept
    {
        if (!nativeReady() || !roomTracking || !std::isfinite(x) || !std::isfinite(y)) {
            return false;
        }

        std::array<Row, 3> rows{};
        std::array<float, 3> origin{};
        std::uint8_t usesTrackingScale = 0;
        float scale = 1.0f;
        if (!native_memory::tryReadField(roomTracking, kRoom_Rotation, rows) ||
            !native_memory::tryReadField(roomTracking, kRoom_TrackingOrigin, origin) ||
            !native_memory::tryReadField(roomTracking, kRoom_UsesTrackingScale, usesTrackingScale) ||
            (usesTrackingScale != 0 &&
                !native_memory::tryReadValue(
                    reinterpret_cast<const float*>(REL::Module::get().base() + kGlobal_TrackingScale), scale)) ||
            !orthonormal(rows) || !std::isfinite(scale) || scale < 0.01f || scale > 100.0f) {
            return false;
        }

        const Row change{ x, y, 0.0f, 0.0f };
        for (std::size_t i = 0; i < rows.size(); ++i) {
            origin[i] += dot(rows[i], change) / scale;
            if (!std::isfinite(origin[i])) {
                return false;
            }
        }

        auto* bytes = reinterpret_cast<char*>(roomTracking);
        if (!native_memory::tryWriteValue(reinterpret_cast<std::array<float, 3>*>(bytes + kRoom_TrackingOrigin), origin)) {
            return false;
        }
        if (alsoComputedOffset) {
            std::array<float, 2> offset{};
            if (!native_memory::tryReadField(roomTracking, kRoom_HeadsetOffset, offset)) {
                return false;
            }
            offset[0] -= x;
            offset[1] -= y;
            return native_memory::tryWriteValue(
                reinterpret_cast<std::array<float, 2>*>(bytes + kRoom_HeadsetOffset), offset);
        }
        return true;
    }
}
