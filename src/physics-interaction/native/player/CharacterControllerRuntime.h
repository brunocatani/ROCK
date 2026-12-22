#pragma once

#include "RE/NetImmerse/NiPoint.h"

#include <cstdint>

namespace RE
{
    class Actor;
    class bhkCharacterController;
}

namespace rock::character_controller_runtime
{
    enum class PlayerControllerImplementation : std::uint8_t
    {
        Unknown,
        Proxy,
        RigidBody,
    };

    enum class PlayerSupportState : std::uint8_t
    {
        Unsupported = 0,
        Sliding = 1,
        Supported = 2,
    };

    struct PlayerControllerState
    {
        bool valid{ false };
        bool positionValid{ false };
        bool velocityValid{ false };
        bool shapeValid{ false };
        bool supportNormalValid{ false };
        PlayerControllerImplementation implementation{ PlayerControllerImplementation::Unknown };
        PlayerSupportState supportState{ PlayerSupportState::Unsupported };
        std::uintptr_t controllerIdentity{ 0 };
        RE::NiPoint3 positionGame{};
        RE::NiPoint3 velocityGame{};
        RE::NiPoint3 supportNormal{};
        float radiusGame{ 0.0f };
        float heightGame{ 0.0f };
    };

    RE::bhkCharacterController* tryGetActorCharacterController(RE::Actor* actor) noexcept;
    RE::bhkCharacterController* tryGetPlayerCharacterController() noexcept;

    bool tryGetPlayerControllerState(PlayerControllerState& outState) noexcept;
    bool requestPlayerJump(float heightGameUnits) noexcept;

    bool tryGetPlayerLocomotionVelocityRawGameUnits(RE::NiPoint3& outVelocityGameUnits) noexcept;

    bool tryGetPlayerRoomAnchorPositionGameUnits(RE::NiPoint3& outPositionGameUnits) noexcept;

    bool tryGetPlayerActorPositionGameUnits(RE::NiPoint3& outPositionGameUnits) noexcept;
}
