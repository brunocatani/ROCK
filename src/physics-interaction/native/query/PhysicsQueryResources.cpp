#include "physics-interaction/native/query/PhysicsQueryResources.h"

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/native/NativeCodeBytes.h"
#include "physics-interaction/native/NativeMemory.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace rock::physics_query_resources
{
    namespace
    {
        using DestroyCollector = void* (*)(RE::hknpAllHitsCollector*, std::uint32_t);

        static_assert(offsetof(RE::bhkPickData, world) == 0xC0);

        using native_code::bytesMatch;

        DestroyCollector collectorDestructor() noexcept
        {
            static const auto destroy = []() -> DestroyCollector {
                if (!REL::Module::IsVR() || REL::Module::get().version() != F4SE::RUNTIME_VR_1_2_72) {
                    ROCK_LOG_ERROR(PhysicsSafety, "Native query cleanup rejected: unsupported runtime");
                    return nullptr;
                }
                // Collector dtor 0x066E80 frees positive-capacity heap storage via Havok allocator; flag 0 = non-deleting.
                const auto destructor = REL::Offset(0x066E80).address();
                std::uintptr_t vtableEntry = 0;
                if (!bytesMatch(0x1DF8E76,
                        std::array<std::uint8_t, 16>{ 0x66, 0x39, 0x5E, 0x0A, 0x74, 0x18, 0x0F, 0x0D, 0x4E, 0x08, 0x8B,
                            0x46, 0x08, 0x8D, 0x48, 0x01 }) ||
                    !bytesMatch(0x1DF8ED6, std::array<std::uint8_t, 7>{ 0x49, 0x89, 0xB6, 0xC0, 0x00, 0x00, 0x00 }) ||
                    !bytesMatch(0x066E80,
                        std::array<std::uint8_t, 10>{ 0x48, 0x89, 0x5C, 0x24, 0x08, 0x57, 0x48, 0x83, 0xEC, 0x20 }) ||
                    !native_memory::tryReadValue(
                        reinterpret_cast<const std::uintptr_t*>(REL::Offset(0x2C838C8).address()), vtableEntry) ||
                    vtableEntry != destructor) {
                    ROCK_LOG_ERROR(PhysicsSafety, "Native query cleanup rejected: ownership validation failed");
                    return nullptr;
                }
                ROCK_LOG_INFO(PhysicsSafety,
                    "Native query cleanup ready: scoped world references and collector overflow storage");
                return reinterpret_cast<DestroyCollector>(destructor);
            }();
            return destroy;
        }
    }

    bool nativeCleanupReady() noexcept { return collectorDestructor() != nullptr; }

    AllHitsCollector::~AllHitsCollector() noexcept
    {
        if (_native.hits._capacityAndFlags < 0) {
            return;
        }
        const auto destroy = collectorDestructor();
        if (!destroy) {
            return;
        }
        const auto capacity = static_cast<std::uint32_t>(_native.hits._capacityAndFlags) & 0x3FFF'FFFFu;
        destroy(&_native, 0);
        ROCK_LOG_SAMPLE_DEBUG(PhysicsSafety, 5000, "Query collector overflow cleanup: capacity={} bytes={}", capacity,
            static_cast<std::uint64_t>(capacity) * sizeof(RE::hknpCollisionResult));
    }
}
