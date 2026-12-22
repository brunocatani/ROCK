#pragma once
#include "Abi.h"

// See docs/api/PlayerController.md.
#pragma pack(push, 8)
namespace rock::api::playercontroller {
    inline constexpr InterfaceId kInterfaceId = InterfaceId::PlayerController;
    inline constexpr std::uint32_t kMajor = 2;
    inline constexpr std::uint32_t kMinor = 0;
    inline constexpr float kMaxNativeJumpHeightGame = 256.0f;

    enum class PlayerControllerImplementation : std::uint32_t
    {
        Unknown = 0,
        Proxy = 1,
        RigidBody = 2,
    };

    enum class PlayerSupportState : std::uint32_t
    {
        Unsupported = 0,
        Sliding = 1,
        Supported = 2,
    };

    // Bits 7 and 8 retired; never reuse.
    enum class PlayerControllerStateFlag : std::uint32_t
    {
        None = 0,
        Valid = 1u << 0,
        PositionValid = 1u << 1,
        VelocityValid = 1u << 2,
        ShapeValid = 1u << 3,
        SupportNormalValid = 1u << 4,
        Supported = 1u << 5,
        Sliding = 1u << 6,
        Proxy = 1u << 9,
        RigidBody = 1u << 10,
    };

    struct PlayerControllerJumpRequest
    {
        std::uint32_t size{ sizeof(PlayerControllerJumpRequest) };
        std::uint32_t version{ 1 };
        float heightGameUnits{ 0.0f };
        std::uint32_t worldGeneration{ 0 };
        std::uint32_t skeletonGeneration{ 0 };
        std::uint32_t providerGeneration{ 0 };
    };

    struct PlayerControllerState
    {
        std::uint32_t size{ sizeof(PlayerControllerState) };
        std::uint32_t version{ 1 };
        Sample sample{};
        std::uint32_t flags{ 0 };
        PlayerControllerImplementation implementation{ PlayerControllerImplementation::Unknown };
        PlayerSupportState supportState{ PlayerSupportState::Unsupported };
        Point3 positionGame{};
        Point3 velocityGame{};
        Point3 supportNormalGame{};
        float radiusGame{ 0.0f };
        float heightGame{ 0.0f };
    };

    enum class Permission : std::uint32_t { Read = 1, Write = 2 };
    inline constexpr std::uint32_t kSupportedPermissions = 3;

    // Game thread unless noted.
    struct Api
    {
        static constexpr InterfaceId interfaceId = kInterfaceId;
        static constexpr std::uint32_t majorVersion = kMajor;
        static constexpr std::uint32_t minorVersion = kMinor;
        Status(ROCK_CALL* getPlayerControllerState)(OwnerToken owner, PlayerControllerState* outState) noexcept;
        Status(ROCK_CALL* requestPlayerControllerJump)(OwnerToken owner, const PlayerControllerJumpRequest* request) noexcept;
        // Any thread.
        Status(ROCK_CALL* getSample)(OwnerToken owner, Sample* outSample) noexcept;
    };
}

#pragma pack(pop)
