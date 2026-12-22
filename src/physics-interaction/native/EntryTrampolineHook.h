#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace rock::entry_trampoline_hook
{
    using PublishOriginalFn = void (*)(void* context, void* value) noexcept;

    [[nodiscard]] bool installWithPublisher(const char* label, std::uintptr_t targetModuleOffset,
        const std::uint8_t* expectedPrefix, std::size_t stolenBytes, void* hook, PublishOriginalFn publish,
        void* publishContext);

    [[nodiscard]] bool install(const char* label, std::uintptr_t targetModuleOffset, const std::uint8_t* expectedPrefix,
        std::size_t stolenBytes, void* hook, void*& original);

    template <typename Fn>
        requires std::is_pointer_v<Fn>
    [[nodiscard]] bool install(const char* label, std::uintptr_t targetModuleOffset, const std::uint8_t* expectedPrefix,
        std::size_t stolenBytes, void* hook, std::atomic<Fn>& original)
    {
        auto publish = [](void* context, void* value) noexcept {
            static_cast<std::atomic<Fn>*>(context)->store(reinterpret_cast<Fn>(value), std::memory_order_release);
        };
        return installWithPublisher(label, targetModuleOffset, expectedPrefix, stolenBytes, hook, publish, &original);
    }
}
