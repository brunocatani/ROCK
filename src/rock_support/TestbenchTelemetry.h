#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace rock::testbench_telemetry
{
    enum BlankReason : std::uint32_t
    {
        kBlankPhysicalReload = 1u << 0,
        kBlankSupportTrigger = 1u << 1,
        kBlankSecondaryOwnsTrigger = 1u << 2,
        kBlankProviderSuppressed = 1u << 3,
        kLeftFireRemapApplied = 1u << 4,
        kInputBlockingMenu = 1u << 5,
        kBlankStickClickReserved = 1u << 6,
    };

    enum class HapticCaller : std::uint8_t
    {
        Game = 0,
        Rock = 1,
        Frik = 2,
        Other = 3,
    };

    enum class HeldKind : std::uint8_t
    {
        None = 0,
        Object = 1,
        LooseWeapon = 2,
        EquippedWeapon = 3,
        EquippedWeaponPart = 4,
    };

    struct NodeSample
    {
        float position[3]{};
        float rotation[9]{};
        float scale = 1.0f;
        bool valid = false;
    };

    struct HandFrameSample
    {
        float position[3]{};
        float rotation[9]{};
        float velocity[3]{};
        bool hasVelocity = false;
        bool disabled = false;
        HeldKind held = HeldKind::None;
        std::uint32_t heldFormId = 0;
        NodeSample heldRoot{};
        NodeSample heldNode{};
    };

    struct FrameSample
    {
        std::uint64_t frameIndex = 0;
        float deltaSeconds = 0.0f;
        bool playerAvailable = false;
        bool weaponDrawn = false;
        bool menuBlocking = false;
        bool loadingMenuOpen = false;
        bool gameStopped = false;
        bool inputMenuBlocking = false;
        bool worldReady = false;
        bool hasHmd = false;
        bool physicsFrame = false;
        float hmdPosition[3]{};
        float hmdForward[3]{};
        HandFrameSample hand[2]{}; // [0] left, [1] right
        NodeSample room{};
        NodeSample hmdNode{};
        NodeSample wand[2]{};
        bool playerPoseValid = false;
        float playerHeading = 0.0f;
        float playerPosition[3]{};
        NodeSample rawPose[3]{}; // head, left, right
    };

    [[nodiscard]] bool enabled() noexcept;

    struct RawControllerState
    {
        std::uint64_t pressed = 0;
        std::uint64_t touched = 0;
        float axes[10]{};
    };

    void observeControllerState(bool isLeft, const RawControllerState& raw, std::uint64_t gamePressed,
        float gameTrigger, std::uint32_t blankReasons, bool bypassed) noexcept;

    enum class UnobservedRead : std::uint8_t
    {
        Failed,
        NoHandRole,
    };
    void observeUnobservedRead(UnobservedRead kind) noexcept;

    void recordHaptic(bool isLeft, std::uint16_t durationMicroseconds, HapticCaller caller, bool retargeted) noexcept;

    // gate must be a string literal (stored by pointer until the next frame).
    void recordInputGate(const char* gate, bool sourceIsLeft, bool justPressed, bool suppressed,
        bool providerSuppressed) noexcept;

    struct SkeletonBone
    {
        std::string_view name;
        float position[3]{};
        float rotation[9]{};
    };

    void publishSkeleton(std::uint64_t frameIndex, std::uint64_t topologyRevision,
        std::span<const SkeletonBone> bones) noexcept;

    void requestCaptureToggle() noexcept;
    [[nodiscard]] std::optional<bool> takeCaptureToggle() noexcept;
    [[nodiscard]] bool captureActive() noexcept;

    void publishFrame(bool settingOn, const FrameSample& frame) noexcept;
}
