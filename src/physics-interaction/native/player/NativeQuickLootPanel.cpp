#include "physics-interaction/native/player/NativeQuickLootPanel.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/TransformMath.h"
#include "physics-interaction/native/NativeMemory.h"
#include "physics-interaction/native/player/NativeWorldUiAnchor.h"
#include "rock_support/Fo4VrRuntime.h"
#include <RPS/Runtime/HookChain.h>

namespace rock::native_quick_loot_panel
{
    namespace
    {
        using native_world_ui_anchor::attachCarrier;
        using native_world_ui_anchor::moveTo;

        // HUDQuickContainerDataModel update (0xA92290): picks at +0x364 (right) / +0x368 (left); lock at +0x268 (call 0xA92417).
        constexpr std::uintptr_t kPicksCopiedLockCall = 0xA92417;
        constexpr std::uintptr_t kSpinLockAcquire = 0x24E10;
        constexpr std::ptrdiff_t kModelLockOffset = 0x268;
        constexpr std::ptrdiff_t kRightPickOffset = 0x364;
        constexpr std::ptrdiff_t kLeftPickOffset = 0x368;
        constexpr std::uintptr_t kIsLootableTarget = 0xA94EA0;
        constexpr std::uintptr_t kInvalidHandle = 0x392E884;

        struct ExpectedBytes
        {
            std::uintptr_t address;
            std::array<std::uint8_t, 14> bytes;
            std::size_t size;
        };

        bool matches(const ExpectedBytes& expected)
        {
            std::array<std::uint8_t, 14> live{};
            return native_memory::guardedCopyFromMemory(
                       reinterpret_cast<const void*>(REL::Offset(expected.address).address()), live.data(),
                       expected.size) &&
                std::memcmp(live.data(), expected.bytes.data(), expected.size) == 0;
        }

        constexpr std::array<ExpectedBytes, 4> kExpectedPickCopy{ {
            { 0xA923E4, { 0x89, 0x86, 0x64, 0x03, 0x00, 0x00 }, 6 }, // mov [rsi+0x364], eax
            { 0xA923F7, { 0x89, 0x86, 0x68, 0x03, 0x00, 0x00 }, 6 }, // mov [rsi+0x368], eax
            { 0xA923FD, { 0x48, 0x8D, 0x9E, 0x68, 0x02, 0x00, 0x00 }, 7 }, // lea rbx, [rsi+0x268]
            { 0xA9240D, { 0x48, 0x8B, 0xCB }, 3 }, // mov rcx, rbx
        } };

        // HUDRolloverModel vtable slot 16 (+0x80): whether a wand's Search prompt hosts the quick container.
        struct RolloverHostSlot
        {
            std::uintptr_t vtable;
            std::uintptr_t native;
            std::array<std::uint8_t, 3> nativeBytes;
        };

        constexpr std::size_t kHostsQuickContainerSlot = 16;
        constexpr RolloverHostSlot kPrimaryRolloverHost{ 0x2D4ED78, 0xADDD60, { 0xB0, 0x01, 0xC3 } };
        constexpr RolloverHostSlot kSecondaryRolloverHost{ 0x2D4EF98, 0xADDD80, { 0x32, 0xC0, 0xC3 } };

        constexpr std::uintptr_t kLootModel = 0x5ACBC98;
        constexpr std::ptrdiff_t kModelRootOffset = 0x10;

        constexpr std::uintptr_t kHintModel = 0x5ACBCB8;

        constexpr std::array<ExpectedBytes, 3> kExpectedHintModel{ {
            // mov [rip -> 0x5ACBCB8], rax
            { 0xC8CADE, { 0x48, 0x89, 0x05, 0xD3, 0xF1, 0xE3, 0x04 }, 7 },
            // mov rdx, [r14+0x6F8]; mov rcx, [rip -> 0x5ACBCB8]
            { 0xEF51D9, { 0x49, 0x8B, 0x96, 0xF8, 0x06, 0x00, 0x00, 0x48, 0x8B, 0x0D, 0xD1, 0x6A, 0xBD, 0x04 }, 14 },
            // mov rbx, [rcx+0x10]
            { 0xC8CBF2, { 0x48, 0x8B, 0x59, 0x10 }, 4 },
        } };

        constexpr native_world_ui_anchor::FaceFrame kLootFace{ { 1.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 1.0f },
            { 0.0f, -1.0f, 0.0f } };

        constexpr float kOwnerSwitchMargin = 5.0f;
        constexpr float kNoPick = (std::numeric_limits<float>::max)();

        using SpinLockAcquire = void* (*)(void*, std::uintptr_t);
        using IsLootableTarget = bool (*)(void*, std::uint32_t*);

        enum ListedFlags : std::uint8_t
        {
            kListed = 1 << 0,
            kRightHostsListed = 1 << 1,
            kLeftHostsListed = 1 << 2,
            kLeftOwnsListed = 1 << 3,
        };

        SpinLockAcquire g_lockAcquire{ nullptr };
        bool g_attempted{ false };
        std::atomic<Placement> g_placement{ Placement::AtContainer };
        std::atomic<bool> g_preferLeft{ false };
        std::atomic<std::uint8_t> g_listedFlags{ 0 };
        std::atomic<std::uint32_t> g_listedPick{ 0 };
        std::atomic<std::uint32_t> g_rightPick{ 0 };
        std::atomic<std::uint32_t> g_leftPick{ 0 };
        std::atomic<std::uint32_t> g_inputTarget{ 0 };
        // Intentionally leaked: releasing engine NiPointers in DLL detach raises R6025 during ExitProcess.
        RE::NiPointer<RE::NiNode>& g_containerCarrier = *new RE::NiPointer<RE::NiNode>;
        RE::NiPointer<RE::NiNode>& g_leftCarrier = *new RE::NiPointer<RE::NiNode>;
        // Must live under room node, not left wand: FRIK zeroes the first "Point002" under left wand every frame.
        RE::NiPointer<RE::NiNode>& g_hintCarrier = *new RE::NiPointer<RE::NiNode>;
        bool g_containerCarrierFailed{ false };
        bool g_leftCarrierFailed{ false };
        bool g_hintCarrierFailed{ false };
        bool g_hintsFollow{ false };
        std::optional<Placement> g_appliedPlacement;

        const char* placementName(const Placement placement)
        {
            switch (placement) {
            case Placement::RightHand:
                return "on the right hand (game default)";
            case Placement::CloserHand:
                return "on the hand closer to its container";
            case Placement::AtContainer:
                return "at its container";
            }
            return "unknown";
        }

        void chooseListedPick(std::byte* model)
        {
            static REL::Relocation<IsLootableTarget> isLootable{ REL::Offset(kIsLootableTarget) };
            const std::uint32_t invalid = *REL::Relocation<const std::uint32_t*>{ REL::Offset(kInvalidHandle) };
            auto* const rightSlot = reinterpret_cast<std::uint32_t*>(model + kRightPickOffset);
            auto* const leftSlot = reinterpret_cast<std::uint32_t*>(model + kLeftPickOffset);
            const std::uint32_t right = *rightSlot;
            const std::uint32_t left = *leftSlot;

            // 0xA94EA0 takes handle by address.
            std::uint32_t candidate = right;
            const bool rightLootable = right != invalid && isLootable(model, &candidate);
            candidate = left;
            const bool leftLootable = left != invalid && isLootable(model, &candidate);

            const Placement placement = g_placement.load(std::memory_order_relaxed);
            if (placement == Placement::RightHand) {
                g_inputTarget.store(rightLootable ? right : (leftLootable ? left : 0), std::memory_order_release);
                g_listedFlags.store(0, std::memory_order_relaxed);
                g_rightPick.store(0, std::memory_order_relaxed);
                g_leftPick.store(0, std::memory_order_relaxed);
                g_listedPick.store(0, std::memory_order_release);
                return;
            }

            g_rightPick.store(rightLootable ? right : 0, std::memory_order_relaxed);
            g_leftPick.store(leftLootable ? left : 0, std::memory_order_relaxed);
            if (!rightLootable && !leftLootable) {
                g_inputTarget.store(0, std::memory_order_release);
                g_listedFlags.store(0, std::memory_order_relaxed);
                g_listedPick.store(0, std::memory_order_release);
                return;
            }

            const bool leftOwns = leftLootable &&
                (!rightLootable ||
                    (placement == Placement::CloserHand && g_preferLeft.load(std::memory_order_relaxed)));
            const std::uint32_t listed = leftOwns ? left : right;
            if (leftOwns && left != right) {
                *rightSlot = left;
                *leftSlot = right;
            }
            std::uint8_t flags = kListed | (leftOwns ? kLeftOwnsListed : 0);
            if (placement == Placement::CloserHand) {
                flags |= leftOwns ? kLeftHostsListed : kRightHostsListed;
            } else {
                flags |= (right == listed ? kRightHostsListed : 0) | (left == listed ? kLeftHostsListed : 0);
            }
            g_listedFlags.store(flags, std::memory_order_relaxed);
            g_listedPick.store(listed, std::memory_order_release);
            g_inputTarget.store(listed, std::memory_order_release);
        }

        void* afterPicksCopied(void* lock, const std::uintptr_t argument)
        {
            chooseListedPick(static_cast<std::byte*>(lock) - kModelLockOffset);
            return g_lockAcquire(lock, argument);
        }

        bool primaryRolloverHostsPanel(void*)
        {
            const auto flags = g_listedFlags.load(std::memory_order_relaxed);
            return !(flags & kListed) || (flags & kRightHostsListed);
        }

        bool secondaryRolloverHostsPanel(void*)
        {
            const auto flags = g_listedFlags.load(std::memory_order_relaxed);
            return (flags & kListed) && (flags & kLeftHostsListed);
        }

        std::uintptr_t rolloverHostSlotAddress(const RolloverHostSlot& host)
        {
            return REL::Offset(host.vtable).address() + sizeof(std::uintptr_t) * kHostsQuickContainerSlot;
        }

        bool rolloverHostSlotMatches(const RolloverHostSlot& host)
        {
            std::uintptr_t current{};
            std::array<std::uint8_t, 3> bytes{};
            const auto native = REL::Offset(host.native).address();
            return native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(rolloverHostSlotAddress(host)),
                       &current, sizeof(current)) &&
                current == native &&
                native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(native), bytes.data(),
                    bytes.size()) &&
                bytes == host.nativeBytes;
        }

        void installRolloverHosts()
        {
            if (!rolloverHostSlotMatches(kPrimaryRolloverHost) || !rolloverHostSlotMatches(kSecondaryRolloverHost)) {
                ROCK_LOG_WARN(Init,
                    "Quick loot panel: the rollover host slots do not match; "
                    "the left wand's Search prompt stays visible while the panel lists its container");
                return;
            }
            REL::safe_write(rolloverHostSlotAddress(kPrimaryRolloverHost),
                reinterpret_cast<std::uintptr_t>(&primaryRolloverHostsPanel));
            REL::safe_write(rolloverHostSlotAddress(kSecondaryRolloverHost),
                reinterpret_cast<std::uintptr_t>(&secondaryRolloverHostsPanel));
        }

        float pickDistance(const std::uint32_t handleValue, const RE::NiNode* wand)
        {
            return native_world_ui_anchor::distanceToReference(handleValue, wand).value_or(kNoPick);
        }

        void updatePreference(const float right, const float left)
        {
            const bool onLeft = (g_listedFlags.load(std::memory_order_relaxed) & kLeftOwnsListed) != 0;
            if (right == kNoPick || left == kNoPick) {
                g_preferLeft.store(onLeft, std::memory_order_relaxed);
                return;
            }
            const float otherCloserBy = onLeft ? left - right : right - left;
            bool preferLeft = onLeft;
            if (otherCloserBy > kOwnerSwitchMargin) {
                preferLeft = !onLeft;
            } else if (otherCloserBy > 0.0f) {
                ROCK_LOG_SAMPLE_DEBUG(Hand, 1000,
                    "Quick loot panel held on the {} hand: the other hand is {:.1f} units closer, under the {:.1f}-unit "
                    "switch margin",
                    onLeft ? "left" : "right", otherCloserBy, kOwnerSwitchMargin);
            }
            g_preferLeft.store(preferLeft, std::memory_order_relaxed);
        }

        RE::NiTransform mirroredAcrossX(RE::NiTransform transform)
        {
            transform.translate.x = -transform.translate.x;
            transform.rotate.entry[0][1] = -transform.rotate.entry[0][1];
            transform.rotate.entry[0][2] = -transform.rotate.entry[0][2];
            transform.rotate.entry[1][0] = -transform.rotate.entry[1][0];
            transform.rotate.entry[2][0] = -transform.rotate.entry[2][0];
            return transform;
        }

        RE::NiAVObject* modelRoot(const std::uintptr_t modelGlobal)
        {
            auto* const model = *REL::Relocation<std::byte**>{ REL::Offset(modelGlobal) };
            return model ? *reinterpret_cast<RE::NiAVObject**>(model + kModelRootOffset) : nullptr;
        }

        RE::NiTransform mirroredOnLeftLocal(const RE::NiTransform& onRightWand, const RE::NiTransform& rootLocal)
        {
            return transform_math::composeTransforms(mirroredAcrossX(onRightWand), transform_math::invertTransform(rootLocal));
        }

        void placeOnHand(RE::NiAVObject* root, RE::NiNode* handAttach, RE::NiNode* leftWand)
        {
            const std::uint32_t listed = g_listedPick.load(std::memory_order_acquire);
            const auto flags = g_listedFlags.load(std::memory_order_relaxed);
            const bool onContainer = g_containerCarrier && root->parent == g_containerCarrier.get();
            if (!listed) {
                if (onContainer) {
                    moveTo(root, handAttach);
                }
                return;
            }
            if (!(flags & kLeftOwnsListed) || !leftWand ||
                !attachCarrier(g_leftCarrier, g_leftCarrierFailed, leftWand, "left-hand")) {
                moveTo(root, handAttach);
                return;
            }
            g_leftCarrier->local =
                mirroredOnLeftLocal(transform_math::composeTransforms(handAttach->local, root->local), root->local);
            moveTo(root, g_leftCarrier.get());
        }

        void placeAtContainer(RE::NiAVObject* root, RE::NiNode* handAttach, RE::NiNode* room, const RE::NiNode* eye)
        {
            const std::uint32_t listed = g_listedPick.load(std::memory_order_acquire);
            const bool onLeft = g_leftCarrier && root->parent == g_leftCarrier.get();
            if (!listed) {
                if (onLeft) {
                    moveTo(root, handAttach);
                }
                return;
            }
            const RE::NiPoint3 eyeRight{ eye->world.rotate.entry[0][0], eye->world.rotate.entry[0][1],
                eye->world.rotate.entry[0][2] };
            const auto pose = native_world_ui_anchor::uprightPoseAt(listed, eye->world.translate, eyeRight, kLootFace,
                handAttach->world.scale * root->local.scale, native_world_ui_anchor::boundCenterInRootSpace(*root));
            if (!pose) {
                moveTo(root, handAttach);
                ROCK_LOG_SAMPLE_DEBUG(Hand, 1000,
                    "Quick loot panel: the listed container has no reference; the panel is on the right hand");
                return;
            }
            if (!attachCarrier(g_containerCarrier, g_containerCarrierFailed, room, "container")) {
                moveTo(root, handAttach);
                return;
            }
            g_containerCarrier->local = native_world_ui_anchor::carrierLocalFor(*pose, root->local, room->world);
            moveTo(root, g_containerCarrier.get());
        }

        bool isUnder(const RE::NiAVObject* root, const RE::NiPointer<RE::NiNode>& carrier)
        {
            return carrier && root->parent == carrier.get();
        }

        void placeHints(const f4vr::PlayerNodes& nodes, const RE::NiAVObject* panel)
        {
            auto* const hints = modelRoot(kHintModel);
            auto* const touchpad = nodes.primaryWandandTouchPad;
            auto* const room = nodes.roomnode;
            if (!hints || !touchpad || !room ||
                !(hints->parent == touchpad || isUnder(hints, g_hintCarrier))) {
                return;
            }
            const bool listed = g_listedPick.load(std::memory_order_acquire) != 0;
            const auto* leftWand = nodes.SecondaryWandNode;
            std::optional<RE::NiTransform> carrierLocal;
            if (listed && isUnder(panel, g_leftCarrier) && leftWand && leftWand->parent == room) {
                carrierLocal = transform_math::composeTransforms(leftWand->local,
                    mirroredOnLeftLocal(transform_math::composeTransforms(touchpad->local, hints->local), hints->local));
            } else if (listed && isUnder(panel, g_containerCarrier) && g_containerCarrier->parent == room) {
                carrierLocal = transform_math::composeTransforms(
                    transform_math::composeTransforms(g_containerCarrier->local,
                        transform_math::invertTransform(nodes.primaryUIAttachNode->local)),
                    touchpad->local);
            }
            if (!carrierLocal || !attachCarrier(g_hintCarrier, g_hintCarrierFailed, room, "hints")) {
                moveTo(hints, touchpad);
                return;
            }
            g_hintCarrier->local = *carrierLocal;
            moveTo(hints, g_hintCarrier.get());
        }

        void placePanel(RE::NiAVObject* root, const f4vr::PlayerNodes& nodes, const Placement placement)
        {
            auto* const handAttach = nodes.primaryUIAttachNode;
            switch (placement) {
            case Placement::RightHand:
                moveTo(root, handAttach);
                return;
            case Placement::CloserHand:
                placeOnHand(root, handAttach, nodes.SecondaryWandNode);
                return;
            case Placement::AtContainer:
                if (!nodes.roomnode || !nodes.HmdNode) {
                    moveTo(root, handAttach);
                    return;
                }
                placeAtContainer(root, handAttach, nodes.roomnode, nodes.HmdNode);
                return;
            }
        }

        void place(const f4vr::PlayerNodes& nodes, const Placement placement)
        {
            auto* const handAttach = nodes.primaryUIAttachNode;
            if (!handAttach) {
                return;
            }
            auto* const panel = modelRoot(kLootModel);
            if (!panel ||
                !(panel->parent == handAttach || isUnder(panel, g_containerCarrier) || isUnder(panel, g_leftCarrier))) {
                return;
            }
            placePanel(panel, nodes, placement);
            if (g_hintsFollow) {
                placeHints(nodes, panel);
            }
        }
    }


    bool install() noexcept
    {
        if (g_lockAcquire) {
            return true;
        }
        if (g_attempted) {
            return false;
        }
        g_attempted = true;

        for (const auto& expected : kExpectedPickCopy) {
            if (!matches(expected)) {
                ROCK_LOG_WARN(Init,
                    "Quick loot panel: the quick container pick copy at 0x{:X} does not match; "
                    "the panel stays on the right hand",
                    expected.address);
                return false;
            }
        }
        const auto callAddress = REL::Offset(kPicksCopiedLockCall).address();
        std::array<std::uint8_t, 5> call{};
        if (!native_memory::guardedCopyFromMemory(reinterpret_cast<const void*>(callAddress), call.data(),
                call.size()) ||
            call[0] != 0xE8) {
            ROCK_LOG_WARN(Init, "Quick loot panel: 0x{:X} is not a call; the panel stays on the right hand",
                kPicksCopiedLockCall);
            return false;
        }
        const auto lock = RPS::Runtime::HookChain::resolveCall(callAddress, REL::Offset(kSpinLockAcquire).address());
        if (!lock) {
            ROCK_LOG_WARN(Init,
                "Quick loot panel: call 0x{:X} reaches neither the model lock nor another plugin's detour; "
                "the panel stays on the right hand",
                kPicksCopiedLockCall);
            return false;
        }
        if (lock.foreign())
            ROCK_LOG_INFO(Init, "Quick loot model lock call already hooked by {}; ROCK calls through it", lock.owner);

        try {
            g_lockAcquire =
                reinterpret_cast<SpinLockAcquire>(F4SE::GetTrampoline().write_call<5>(callAddress, &afterPicksCopied));
        } catch (...) {
            REL::safe_write(callAddress, call.data(), call.size());
            g_lockAcquire = nullptr;
            ROCK_LOG_ERROR(Init, "Quick loot panel installation failed; the panel stays on the right hand");
            return false;
        }
        installRolloverHosts();
        g_hintsFollow = true;
        for (const auto& expected : kExpectedHintModel) {
            if (!matches(expected)) {
                g_hintsFollow = false;
                ROCK_LOG_WARN(Init,
                    "Quick loot panel: the button hint model code at 0x{:X} does not match; "
                    "the TAKE and TRANSFER hints stay on the right hand",
                    expected.address);
                break;
            }
        }
        ROCK_LOG_INFO(Init, "Quick loot panel installed; Prompts.QuickLootPanelPlacement chooses where it appears");
        return true;
    }

    void update(const Placement placement) noexcept
    {
        if (!g_lockAcquire) {
            return;
        }
        if (g_appliedPlacement != placement) {
            g_appliedPlacement = placement;
            ROCK_LOG_INFO(Hand, "Quick loot panel placement: {}", placementName(placement));
        }
        g_placement.store(placement, std::memory_order_relaxed);
        const auto* nodes = f4vr::getPlayerNodes();
        if (!nodes) {
            return;
        }
        if (placement == Placement::CloserHand) {
            updatePreference(pickDistance(g_rightPick.load(std::memory_order_relaxed), nodes->primaryWandNode),
                pickDistance(g_leftPick.load(std::memory_order_relaxed), nodes->SecondaryWandNode));
        }
        place(*nodes, placement);
    }

    std::optional<std::uint32_t> inputTarget() noexcept
    {
        if (!g_lockAcquire) {
            return std::nullopt;
        }
        return g_inputTarget.load(std::memory_order_acquire);
    }
}
