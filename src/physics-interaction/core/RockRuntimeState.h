#pragma once

#include "physics-interaction/timing/GameFrameTimingPolicy.h"

#include "RE/NetImmerse/NiPoint.h"
#include "RE/NetImmerse/NiTransform.h"

#include <cstdint>

namespace rock::runtime_state
{
    struct PlayerSpaceFrame
    {
        bool valid = false;
        bool moving = false;
        const char* source = "none";
        RE::NiTransform world{};
        RE::NiPoint3 deltaGameUnits{};
    };

    struct RuntimeFrameInput
    {
        bool visualAuthorityAvailable = false;
        bool visualSkeletonReadyHint = false;
        bool compatibilityConfigBlocking = false;
        bool wristPipboyOpen = false;
        bool frikWeaponAdjustmentOpen = false;
    };

    struct RuntimeFrameSnapshot
    {
        std::uint64_t frameIndex = 0;
        game_frame_timing_policy::GameFrameTiming timing{};
        float deltaSeconds = 0.0f;
        bool playerAvailable = false;
        bool weaponDrawn = false;
        bool localMenuBlocking = false;
        bool localScopeMenuOpen = false;
        bool localLoadingMenuOpen = false;
        bool localGameStopped = false;
        bool localGamePaused = false;
        bool localMenuExitSettling = false;
        bool inputMenuBlocking = false;
        bool compatibilityConfigBlocking = false;
        bool wristPipboyOpen = false;
        bool frikWeaponAdjustmentOpen = false;
        bool visualAuthorityAvailable = false;
        bool visualSkeletonReadyHint = false;
        bool localSkeletonReady = false;
        bool localSkeletonRootAttached = false;
        bool localSkeletonRequiredHandBonesReady = false;
        PlayerSpaceFrame playerSpace{};

        [[nodiscard]] bool menuHoldsWeapons() const noexcept { return localMenuBlocking || localMenuExitSettling; }
    };

    void initialize();
    void resetTransientState();

    const game_frame_timing_policy::GameFrameTiming& beginFrameTiming(bool menuInputBlocking);

    void updateFrame(const RuntimeFrameInput& input);

    [[nodiscard]] const RuntimeFrameSnapshot& currentFrame();
    [[nodiscard]] bool isScopeMenuOpenNow();
    [[nodiscard]] bool isLocalSkeletonReady();
    [[nodiscard]] bool isPhysicsMenuBlocked();
    [[nodiscard]] bool isCompatibilityConfigBlocked();
    [[nodiscard]] bool menuHoldsWeaponsAnyThread() noexcept;
}
