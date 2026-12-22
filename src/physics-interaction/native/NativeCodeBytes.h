#pragma once

#include <REL/Relocation.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <source_location>
#include <span>

#include "physics-interaction/native/NativeMemory.h"

namespace rock::native_code
{
    template <std::size_t N>
    [[nodiscard]] inline bool bytesMatch(const std::uintptr_t moduleOffset, const std::array<std::uint8_t, N>& expected,
        const std::source_location& site = std::source_location::current()) noexcept
    {
        std::array<std::uint8_t, N> actual{};
        return native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(REL::Offset(moduleOffset).address()),
                   actual.data(), actual.size(), site) &&
            actual == expected;
    }

    [[nodiscard]] bool entryIsNativeOrDetoured(std::uintptr_t moduleOffset,
        std::span<const std::uint8_t> nativePrologue) noexcept;

    [[nodiscard]] inline bool isInGameText(const std::uintptr_t address) noexcept
    {
        const auto text = REL::Module::get().segment(REL::Segment::text);
        return address >= text.address() && address < text.address() + text.size();
    }

    [[nodiscard]] inline bool verifyTrampolineRedirect(const std::uintptr_t moduleOffset,
        const std::uintptr_t destination, const std::uint8_t opcode = 0xE8, const std::size_t patchLength = 5,
        std::uintptr_t* outRelayAddress = nullptr,
        const std::source_location& site = std::source_location::current()) noexcept
    {
        if (patchLength < 5 || patchLength > 8) {
            return false;
        }
        const auto address = REL::Offset(moduleOffset).address();
        std::array<std::uint8_t, 8> call{};
        if (!native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(address), call.data(), patchLength,
                site) ||
            call[0] != opcode) {
            return false;
        }
        for (std::size_t i = 5; i < patchLength; ++i) {
            if (call[i] != 0x90) {
                return false;
            }
        }
        std::int32_t displacement = 0;
        std::memcpy(&displacement, call.data() + 1, sizeof(displacement));
        const auto relayAddress = address + 5 + displacement;
        std::array<std::uint8_t, 14> relay{};
        if (!native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(relayAddress), relay.data(),
                relay.size(), site)) {
            return false;
        }
        constexpr std::array<std::uint8_t, 6> indirectJump{ 0xFF, 0x25, 0, 0, 0, 0 };
        std::uintptr_t target = 0;
        std::memcpy(&target, relay.data() + indirectJump.size(), sizeof(target));
        if (std::memcmp(relay.data(), indirectJump.data(), indirectJump.size()) != 0 || target != destination) {
            return false;
        }
        if (outRelayAddress) {
            *outRelayAddress = relayAddress;
        }
        return true;
    }
}
