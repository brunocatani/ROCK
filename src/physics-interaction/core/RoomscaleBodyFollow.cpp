#include "physics-interaction/core/RoomscaleBodyFollow.h"

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/core/PlayerControllerObstacle.h"
#include "physics-interaction/native/NativeCodeBytes.h"
#include "physics-interaction/native/havok/HavokRuntime.h"
#include "physics-interaction/native/havok/PhysicsScale.h"
#include "physics-interaction/native/player/CharacterControllerShape.h"
#include "physics-interaction/native/player/VrRoomOrigin.h"
#include "physics-interaction/native/query/PhysicsQueryResources.h"
#include "physics-interaction/native/query/PhysicsShapeCast.h"
#include "rock_support/Fo4VrRuntime.h"

#include <F4SE/F4SE.h>
#include <REL/Relocation.h>
#include <RPS/Runtime/HookChain.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>

#include <windows.h>

namespace rock::roomscale_body_follow
{
    namespace
    {
        /*
         * Fallout4VR.exe 1.2.72, raw disassembly.
         *
         * Player VR update 140F0FC60, the branch taken without snap walking
         * once the room has an origin (140F10BAC..140F10C12). R14 is the
         * player, R15 the room tracking object, [RSP+0x50] the actor position
         * plus the headset offset:
         *
         *   140F10BAC  test bl,bl / jnz C12     the player is in a state that pins it
         *   140F10BB0  offset.x^2 + offset.y^2 against fVrHMDMovementThreshold^2
         *   140F10BC3  jbe C12                  headset still within the threshold
         *   140F10BC5  cmp [menus+0x1E0],0 / ja C12
         *   140F10BD5  player->SetPosition(&[rsp+0x50], true)      the teleport
         *   140F10BE9  player->vtable[+0x280](0)
         *   140F10BF7  recentre the room on the headset (141BA8920), or flag it
         *   140F10C12  the room position is set from [RSP+0x50]
         *
         * The patch drops the threshold branch, so the game's own two gates
         * decide when the body may follow, and replaces the teleport and the
         * recentre with one call.
         *
         * Offset update call 140D83EBC -> 141BA7A80 in the main loop, before
         * the player's VR update of the same frame.
         *
         * bhkCharProxyController::IntegrateStepImpl 141E4E5D0, vtable slot
         * +0x1F0 (142E89518), the last call of the controller's step, on a
         * physics job thread: it sets the proxy's velocity from [this+0x160]
         * (141E4E5EA..F4, SetLinearVelocityImpl stores it at proxy+0xA0),
         * skips unless the step time [this+0x158] is positive, and moves the
         * proxy [this+0x470] through 141E504C0 with the step info at
         * [this+0x150]. [this+0x8A4] records whether that velocity was
         * non-zero. The proxy's position is at +0x70, Havok units.
         */
        constexpr std::uintptr_t kSite_ThresholdBranch = 0xF10BAC;
        constexpr std::uintptr_t kSite_ThresholdJump = 0xF10BC3;
        constexpr std::uintptr_t kSite_Teleport = 0xF10BD5;
        constexpr std::uintptr_t kSite_TeleportCall = kSite_Teleport + 11;
        constexpr std::uintptr_t kCall_UpdateHeadsetOffset = 0xD83EBC;
        constexpr std::uintptr_t kFunc_UpdateHeadsetOffset = 0x1BA7A80;
        constexpr std::uintptr_t kSlot_IntegrateStep = 0x2E89518;
        constexpr std::uintptr_t kFunc_IntegrateStep = 0x1E4E5D0;
        constexpr std::uintptr_t kFunc_SetProxyVelocity = 0x1E4E5B0;

        constexpr std::ptrdiff_t kController_StepSeconds = 0x158;
        constexpr std::ptrdiff_t kController_Velocity = 0x160;
        constexpr std::ptrdiff_t kController_Proxy = 0x470;
        constexpr std::ptrdiff_t kController_VelocityNonZero = 0x8A4;
        constexpr std::ptrdiff_t kProxy_Position = 0x70;
        constexpr std::ptrdiff_t kProxy_Velocity = 0xA0;

        constexpr std::array<std::uint8_t, 102> kExpectedThresholdBranch{ 0x84, 0xDB, 0x75, 0x62, 0xF3, 0x0F, 0x59, 0xF6,
            0xF3, 0x0F, 0x59, 0xFF, 0xF3, 0x0F, 0x59, 0xC0, 0xF3, 0x0F, 0x58, 0xF7, 0x0F, 0x2F, 0xF0, 0x76, 0x4D, 0x48,
            0x8B, 0x05, 0x54, 0x17, 0xA2, 0x04, 0x44, 0x39, 0xA0, 0xE0, 0x01, 0x00, 0x00, 0x77, 0x3D, 0x49, 0x8B, 0x06,
            0x48, 0x8D, 0x54, 0x24, 0x50, 0x41, 0xB0, 0x01, 0x49, 0x8B, 0xCE, 0xFF, 0x90, 0x50, 0x06, 0x00, 0x00, 0x49,
            0x8B, 0x06, 0x33, 0xD2, 0x49, 0x8B, 0xCE, 0xFF, 0x90, 0x80, 0x02, 0x00, 0x00, 0x44, 0x38, 0x25, 0xF6, 0x36,
            0xBF, 0x04, 0x74, 0x0A, 0x41, 0xC6, 0x86, 0xC2, 0x08, 0x00, 0x00, 0x01, 0xEB, 0x08, 0x49, 0x8B, 0xCF, 0xE8,
            0x0E, 0x7D, 0xC9, 0x00 };

        // mov rcx,r14 / mov rdx,r15 / lea r8,[rsp+0x50] / call rel32 / jmp 140F10C12 / int3 fill.
        constexpr std::array<std::uint8_t, 61> kFollowCall = []() constexpr {
            std::array<std::uint8_t, 61> bytes{};
            bytes.fill(0xCC);
            constexpr std::array<std::uint8_t, 18> code{ 0x49, 0x8B, 0xCE, 0x49, 0x8B, 0xD7, 0x4C, 0x8D, 0x44, 0x24, 0x50,
                0xE8, 0x00, 0x00, 0x00, 0x00, 0xEB, 0x2B };
            for (std::size_t i = 0; i < code.size(); ++i) {
                bytes[i] = code[i];
            }
            return bytes;
        }();
        constexpr std::array<std::uint8_t, 2> kNoThresholdJump{ 0x90, 0x90 };

        // Game units. The head may lead a blocked body by this much: a full
        // lean from the waist. Past it the player has walked away from the body.
        constexpr float kMaxHeadLead = 60.0f;
        // The head as a sphere, and the gap it keeps from a wall it meets.
        constexpr float kHeadRadius = 10.0f;
        constexpr float kHeadWallGap = 0.5f;
        // A hit this early in the head sweep means the sweep started inside
        // something, which says nothing about the way ahead.
        constexpr float kHeadSweepStartFraction = 0.001f;
        // The head sphere is narrower than the body's hull, so within this
        // lead it is still inside the space the hull keeps clear.
        constexpr float kHeadSweepMinLead = 4.0f;
        // The body waits until the headset is this far from it, so a head held
        // still costs no second controller move.
        constexpr float kFollowDeadband = 0.5f;
        // Havok units per second. A body freed after being blocked walks to
        // the head at this speed at most.
        constexpr float kMaxFollowSpeed = 6.0f;

        using IntegrateStep = bool (*)(void* controller, void* deferredReleases);
        using UpdateHeadsetOffset = void (*)(void* roomTracking);

        IntegrateStep s_originalIntegrateStep = nullptr;
        UpdateHeadsetOffset s_originalUpdateHeadsetOffset = nullptr;

        // Main thread to physics thread: the controller to move and the
        // distance to go, game units. Zero means nothing asked; the physics
        // thread takes the request by exchanging it for zero.
        std::atomic<std::uintptr_t> s_requestedController{ 0 };
        std::atomic<float> s_requestedX{ 0.0f };
        std::atomic<float> s_requestedY{ 0.0f };
        // Physics thread to main thread: the distance the controller went and
        // the origin has not followed yet, game units.
        std::atomic<float> s_movedX{ 0.0f };
        std::atomic<float> s_movedY{ 0.0f };

        void addTo(std::atomic<float>& total, const float value) noexcept
        {
            float current = total.load(std::memory_order_relaxed);
            while (!total.compare_exchange_weak(current, current + value, std::memory_order_acq_rel,
                std::memory_order_relaxed)) {
            }
        }

        // Physics job thread, inside the player's controller step.
        void followHeadset(std::uint8_t* controller, void* deferredReleases, const float requestX,
            const float requestY) noexcept
        {
            auto* proxy = *reinterpret_cast<std::uint8_t**>(controller + kController_Proxy);
            const float stepSeconds = *reinterpret_cast<const float*>(controller + kController_StepSeconds);
            const float gameToHavok = physics_scale::gameToHavok();
            if (!proxy || !(stepSeconds > 0.0f) || !std::isfinite(stepSeconds) || !(gameToHavok > 0.0f)) {
                return;
            }

            float velocityX = requestX * gameToHavok / stepSeconds;
            float velocityY = requestY * gameToHavok / stepSeconds;
            const float speed = std::hypot(velocityX, velocityY);
            if (!std::isfinite(speed) || speed <= 0.0f) {
                return;
            }
            if (speed > kMaxFollowSpeed) {
                velocityX *= kMaxFollowSpeed / speed;
                velocityY *= kMaxFollowSpeed / speed;
            }

            // The controller's own velocity is what the game carries into the
            // next step (a fall keeps its speed), so the move borrows the
            // fields and puts them back.
            alignas(16) std::array<float, 4> controllerVelocity{};
            alignas(16) std::array<float, 4> proxyVelocity{};
            std::array<float, 2> before{};
            std::array<float, 2> after{};
            std::memcpy(controllerVelocity.data(), controller + kController_Velocity, sizeof(controllerVelocity));
            std::memcpy(proxyVelocity.data(), proxy + kProxy_Velocity, sizeof(proxyVelocity));
            const std::uint8_t velocityNonZero = controller[kController_VelocityNonZero];
            std::memcpy(before.data(), proxy + kProxy_Position, sizeof(before));

            alignas(16) const std::array<float, 4> followVelocity{ velocityX, velocityY, 0.0f, 0.0f };
            std::memcpy(controller + kController_Velocity, followVelocity.data(), sizeof(followVelocity));
            (void)s_originalIntegrateStep(controller, deferredReleases);

            std::memcpy(after.data(), proxy + kProxy_Position, sizeof(after));
            std::memcpy(controller + kController_Velocity, controllerVelocity.data(), sizeof(controllerVelocity));
            std::memcpy(proxy + kProxy_Velocity, proxyVelocity.data(), sizeof(proxyVelocity));
            controller[kController_VelocityNonZero] = velocityNonZero;

            const float havokToGame = physics_scale::havokToGame();
            const float movedX = (after[0] - before[0]) * havokToGame;
            const float movedY = (after[1] - before[1]) * havokToGame;
            if (std::isfinite(movedX) && std::isfinite(movedY)) {
                addTo(s_movedX, movedX);
                addTo(s_movedY, movedY);
            }
        }

        bool hookedIntegrateStep(void* controller, void* deferredReleases)
        {
            const bool result = s_originalIntegrateStep(controller, deferredReleases);
            const auto identity = reinterpret_cast<std::uintptr_t>(controller);
            if (s_requestedController.load(std::memory_order_relaxed) == identity &&
                s_requestedController.exchange(0, std::memory_order_acq_rel) == identity) {
                followHeadset(reinterpret_cast<std::uint8_t*>(controller), deferredReleases,
                    s_requestedX.load(std::memory_order_relaxed), s_requestedY.load(std::memory_order_relaxed));
            }
            return result;
        }

        // Main thread, main loop: the origin follows the controller before the
        // game measures the headset offset for this frame.
        void hookedUpdateHeadsetOffset(void* roomTracking)
        {
            // A request is for the physics step of the frame that made it; one
            // no step took (a menu opened, a cell loaded) ends here.
            s_requestedController.store(0, std::memory_order_release);
            const float movedX = s_movedX.exchange(0.0f, std::memory_order_acq_rel);
            const float movedY = s_movedY.exchange(0.0f, std::memory_order_acq_rel);
            if ((movedX != 0.0f || movedY != 0.0f) &&
                !vr_room_origin::shortenHeadsetOffset(roomTracking, movedX, movedY, false)) {
                ROCK_LOG_SAMPLE_WARN(PlayerController, 5000,
                    "Roomscale origin could not follow the body ({:.2f}, {:.2f}).", movedX, movedY);
            }
            s_originalUpdateHeadsetOffset(roomTracking);
        }

        // How far the head can stand from the body along (directionX,
        // directionY) before it meets something the player's controller stops
        // against within leadGame; kMaxHeadLead when it meets nothing.
        [[nodiscard]] float clearHeadLead(const character_controller_shape::PlayerProxy& hull, const float bodyX,
            const float bodyY, const float headZ, const float directionX, const float directionY,
            const float leadGame) noexcept
        {
            std::uint32_t filterInfo = 0;
            if (!havok_runtime::tryReadFilterInfo(hull.world, RE::hknpBodyId{ hull.bodyId }, filterInfo)) {
                return kMaxHeadLead;
            }
            physics_query_resources::AllHitsCollector ownedCollector;
            auto& collector = ownedCollector.get();
            if (!physics_shape_cast::castSelectionSphere(hull.world,
                    physics_shape_cast::SphereCastInput{ .startGame = { bodyX, bodyY, headZ },
                        .directionGame = { directionX, directionY, 0.0f },
                        .distanceGame = leadGame,
                        .radiusGame = kHeadRadius,
                        .collisionFilterInfo = filterInfo },
                    collector)) {
                return kMaxHeadLead;
            }

            float fraction = 1.0f;
            for (int i = 0; i < collector.hits._size; ++i) {
                const auto& hit = collector.hits._data[i];
                // Only a surface that faces the head's way out stops it: a
                // floor or ceiling the head slides along does not.
                if (hit.hitBodyInfo.m_bodyId.value == hull.bodyId || !std::isfinite(hit.fraction.storage) ||
                    hit.fraction.storage < kHeadSweepStartFraction ||
                    hit.normal.x * directionX + hit.normal.y * directionY > -0.3f ||
                    !player_controller_obstacle::blocksController(hull.world, hit.hitBodyInfo.m_bodyId)) {
                    continue;
                }
                fraction = (std::min)(fraction, hit.fraction.storage);
            }
            return fraction >= 1.0f ? kMaxHeadLead : (std::max)(0.0f, fraction * leadGame - kHeadWallGap);
        }

        // Main thread, the player's VR update, in place of the game's teleport.
        // headGround is the actor position plus the headset offset; the game
        // sets the room position from it next.
        void onHeadsetAwayFromBody(void* /*player*/, void* roomTracking, float* headGround)
        {
            float offsetX = 0.0f;
            float offsetY = 0.0f;
            character_controller_shape::PlayerProxy hull{};
            if (!headGround || !vr_room_origin::tryReadHeadsetOffset(roomTracking, offsetX, offsetY) ||
                !character_controller_shape::resolvePlayerProxy(hull)) {
                return;
            }

            float lead = std::hypot(offsetX, offsetY);
            if (!std::isfinite(lead) || lead <= 0.0f) {
                return;
            }
            const float bodyX = headGround[0] - offsetX;
            const float bodyY = headGround[1] - offsetY;

            float allowed = kMaxHeadLead;
            if (const auto* nodes = f4vr::getPlayerNodes(); lead > kHeadSweepMinLead && nodes && nodes->HmdNode) {
                const float headZ = nodes->HmdNode->world.translate.z;
                if (std::isfinite(headZ)) {
                    allowed = clearHeadLead(hull, bodyX, bodyY, headZ, offsetX / lead, offsetY / lead,
                        (std::min)(lead, kMaxHeadLead));
                }
            }
            if (lead > allowed) {
                const float excess = 1.0f - allowed / lead;
                const float heldX = offsetX * excess;
                const float heldY = offsetY * excess;
                if (vr_room_origin::shortenHeadsetOffset(roomTracking, heldX, heldY, true)) {
                    headGround[0] -= heldX;
                    headGround[1] -= heldY;
                    offsetX -= heldX;
                    offsetY -= heldY;
                    lead = allowed;
                }
            }

            const float havokToGame = physics_scale::havokToGame();
            ROCK_LOG_SAMPLE_DEBUG(PlayerController, 1000,
                "Roomscale body follow: head leads the body by {:.1f} of {:.1f} allowed; controller is ({:.2f}, {:.2f}) "
                "from the actor.",
                lead, allowed, hull.positionX * havokToGame - bodyX, hull.positionY * havokToGame - bodyY);

            if (lead > kFollowDeadband) {
                s_requestedX.store(offsetX, std::memory_order_relaxed);
                s_requestedY.store(offsetY, std::memory_order_relaxed);
                s_requestedController.store(hull.controller, std::memory_order_release);
            }
        }

        [[nodiscard]] bool nativeSitesMatch() noexcept
        {
            using native_code::bytesMatch;
            return bytesMatch(kSite_ThresholdBranch, kExpectedThresholdBranch) &&
                // IntegrateStepImpl: the velocity at +0x160 set through vtable
                // +0x1E0, the proxy at +0x470, the step time at +0x158 and the
                // flag at +0x8A4, the step info at +0x150 into 141E504C0.
                bytesMatch(kFunc_IntegrateStep + 26,
                    std::array<std::uint8_t, 22>{ 0x48, 0x8D, 0x91, 0x60, 0x01, 0x00, 0x00, 0x48, 0x8B, 0xF9, 0xFF,
                        0x90, 0xE0, 0x01, 0x00, 0x00, 0x48, 0x8B, 0xAF, 0x70, 0x04, 0x00 }) &&
                bytesMatch(kFunc_IntegrateStep + 0x60,
                    std::array<std::uint8_t, 13>{ 0x0F, 0x2F, 0x87, 0x58, 0x01, 0x00, 0x00, 0x88, 0x87, 0xA4, 0x08,
                        0x00, 0x00 }) &&
                bytesMatch(kFunc_IntegrateStep + 0x18D,
                    std::array<std::uint8_t, 18>{ 0x48, 0x8D, 0x97, 0x50, 0x01, 0x00, 0x00, 0x48, 0x8D, 0x8F, 0x60,
                        0x04, 0x00, 0x00, 0x4C, 0x8B, 0xC3, 0xE8 }) &&
                // SetLinearVelocityImpl: the proxy's velocity at +0xA0.
                bytesMatch(kFunc_SetProxyVelocity,
                    std::array<std::uint8_t, 22>{ 0x48, 0x8B, 0x81, 0x70, 0x04, 0x00, 0x00, 0x48, 0x85, 0xC0, 0x74,
                        0x0A, 0x0F, 0x28, 0x02, 0x0F, 0x29, 0x80, 0xA0, 0x00, 0x00, 0x00 });
        }
    }

    bool install() noexcept
    {
        static bool installed = false;
        if (installed) {
            return true;
        }
        if (!REL::Module::IsVR() || REL::Module::get().version() != F4SE::RUNTIME_VR_1_2_72 ||
            !vr_room_origin::nativeReady() || !character_controller_shape::nativeReady() || !nativeSitesMatch()) {
            ROCK_LOG_ERROR(Init, "Roomscale body follow unavailable: native code does not match");
            return false;
        }

        const auto offsetCall = REL::Offset(kCall_UpdateHeadsetOffset).address();
        const auto integrateSlot = REL::Offset(kSlot_IntegrateStep).address();
        const auto resolvedOffsetCall =
            RPS::Runtime::HookChain::resolveCall(offsetCall, REL::Offset(kFunc_UpdateHeadsetOffset).address());
        const auto resolvedIntegrate =
            RPS::Runtime::HookChain::resolveSlot(integrateSlot, REL::Offset(kFunc_IntegrateStep).address());
        auto& trampoline = F4SE::GetTrampoline();
        if (!resolvedOffsetCall || !resolvedIntegrate || trampoline.free_size() < 28) {
            ROCK_LOG_ERROR(Init, "Roomscale body follow unavailable: call, vtable slot or trampoline capacity");
            return false;
        }
        if (resolvedOffsetCall.foreign()) {
            ROCK_LOG_INFO(Init, "Headset offset update call already hooked by {}; ROCK calls through it",
                resolvedOffsetCall.owner);
        }
        if (resolvedIntegrate.foreign()) {
            ROCK_LOG_INFO(Init, "Character proxy step slot already replaced by {}; ROCK calls through it",
                resolvedIntegrate.owner);
        }

        // Plugin load: neither the main loop nor a physics step runs yet.
        s_originalUpdateHeadsetOffset = reinterpret_cast<UpdateHeadsetOffset>(resolvedOffsetCall.callee);
        s_originalIntegrateStep = reinterpret_cast<IntegrateStep>(resolvedIntegrate.callee);
        std::array<std::uint8_t, 5> offsetCallBefore{};
        std::memcpy(offsetCallBefore.data(), reinterpret_cast<const void*>(offsetCall), offsetCallBefore.size());
        try {
            (void)trampoline.write_call<5>(offsetCall, &hookedUpdateHeadsetOffset);
            REL::safe_write(integrateSlot, reinterpret_cast<std::uintptr_t>(&hookedIntegrateStep));
            REL::safe_write(REL::Offset(kSite_Teleport).address(), kFollowCall.data(), kFollowCall.size());
            (void)trampoline.write_call<5>(REL::Offset(kSite_TeleportCall).address(), &onHeadsetAwayFromBody);
            // Last: until this, the game still asks for its threshold first.
            REL::safe_write(REL::Offset(kSite_ThresholdJump).address(), kNoThresholdJump.data(),
                kNoThresholdJump.size());
        } catch (...) {
            REL::safe_write(REL::Offset(kSite_ThresholdBranch).address(), kExpectedThresholdBranch.data(),
                kExpectedThresholdBranch.size());
            REL::safe_write(integrateSlot, resolvedIntegrate.callee);
            REL::safe_write(offsetCall, offsetCallBefore.data(), offsetCallBefore.size());
            FlushInstructionCache(GetCurrentProcess(), nullptr, 0);
            ROCK_LOG_ERROR(Init, "Roomscale body follow unavailable: patching failed; native code restored");
            return false;
        }
        FlushInstructionCache(GetCurrentProcess(), nullptr, 0);
        installed = true;
        ROCK_LOG_INFO(Init,
            "Roomscale body follow installed: the body walks to the headset through the character controller; the "
            "game's threshold teleport is off");
        return true;
    }
}
