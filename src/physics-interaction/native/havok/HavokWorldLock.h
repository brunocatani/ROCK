#pragma once

#include "physics-interaction/native/havok/HavokOffsets.h"
#include "physics-interaction/performance/PerformanceProfiler.h"

#include "RE/Havok/hknpWorld.h"

#include <cstdint>
#include <intrin.h>

namespace rock::havok_world_lock
{
    // hknpWorld RW lock (+0x6D8); skipped when TLS in-physics-step flag is set (thread already owns world).
    namespace detail
    {
        using BSReadWriteLockFn_t = void (*)(void*);

        [[nodiscard]] inline bool currentThreadInsidePhysicsStep()
        {
            static REL::Relocation<const std::uint32_t*> exeTlsIndex{ REL::Offset(offsets::kGlobal_ExeTlsIndex) };
            const auto* tlsArray = reinterpret_cast<const std::uintptr_t*>(__readgsqword(0x58));
            if (!tlsArray) {
                return false;
            }

            const std::uintptr_t tlsBase = tlsArray[*exeTlsIndex];
            if (!tlsBase) {
                return false;
            }

            return *reinterpret_cast<const std::uint8_t*>(tlsBase + offsets::kTlsSlot_InPhysicsStepFlag) != 0;
        }
    }

    class ScopedWorldReadLock
    {
    public:
        explicit ScopedWorldReadLock(RE::hknpWorld* world)
        {
            if (!world || detail::currentThreadInsidePhysicsStep()) {
                return;
            }

            static REL::Relocation<detail::BSReadWriteLockFn_t> lockForRead{ REL::Offset(
                offsets::kFunc_BSReadWriteLock_LockForRead) };
            _lock = reinterpret_cast<void*>(reinterpret_cast<std::uintptr_t>(world) + offsets::kHknpWorld_AccessLock);
            performance_profiler::ScopedTimer waitTimer(performance_profiler::Scope::NativeWorldReadWait);
            lockForRead(_lock);
        }

        ~ScopedWorldReadLock()
        {
            if (!_lock) {
                return;
            }

            static REL::Relocation<detail::BSReadWriteLockFn_t> unlockForRead{ REL::Offset(
                offsets::kFunc_BSReadWriteLock_UnlockForRead) };
            unlockForRead(_lock);
        }

        ScopedWorldReadLock(const ScopedWorldReadLock&) = delete;
        ScopedWorldReadLock& operator=(const ScopedWorldReadLock&) = delete;
        ScopedWorldReadLock(ScopedWorldReadLock&&) = delete;
        ScopedWorldReadLock& operator=(ScopedWorldReadLock&&) = delete;

        [[nodiscard]] bool held() const { return _lock != nullptr; }

    private:
        void* _lock = nullptr;
    };
}
