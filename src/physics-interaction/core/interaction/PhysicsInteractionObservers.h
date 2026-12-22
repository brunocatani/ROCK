#pragma once

#include <nlohmann/json_fwd.hpp>

namespace rock
{
    class PhysicsInteraction;
    struct PhysicsFrameContext;

    namespace devbench
    {
        struct RockState;
    }

    namespace interaction_observers
    {
        void captureDevBenchState(const PhysicsInteraction& interaction, devbench::RockState& state);
        nlohmann::json describeHandForDevBench(PhysicsInteraction& interaction, bool isLeft);
        nlohmann::json describeWeaponsForDevBench(const PhysicsInteraction& interaction);
        nlohmann::json describeWeaponModelForDevBench(const PhysicsInteraction& interaction);

        void publishTestbenchSkeleton(const PhysicsInteraction& interaction);
        void captureTestbenchFrame(const PhysicsInteraction& interaction, const PhysicsFrameContext& frame);
        void publishTestbenchFrame(const PhysicsInteraction& interaction);
        void resetTestbenchFrameCapture() noexcept;

        void armTransitionSeamTrace(const char* event) noexcept;
        void sampleTransitionSeam(const PhysicsInteraction& interaction) noexcept;
        void sampleWeaponVisibility(const PhysicsInteraction& interaction) noexcept;

        void publishDebugBodyOverlay(PhysicsInteraction& interaction, const PhysicsFrameContext& context);
        void resetDebugBodyOverlayState() noexcept;
    }
}
