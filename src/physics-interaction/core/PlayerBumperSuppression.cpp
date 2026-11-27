#include "physics-interaction/core/PlayerBumperSuppression.h"

#include "physics-interaction/PhysicsLog.h"

#include <cstdint>

namespace rock::player_bumper_suppression
{
    namespace
    {
        // The compound last reported in the log, so each new controller is
        // reported once.
        std::uintptr_t s_reportedCompound = 0;
    }

    void update(const character_controller_shape::PlayerPencil* hull) noexcept
    {
        // The engine builds the bumper switched off and switches it on later,
        // and may do so again at any time.
        if (!hull || hull->bumperInstanceIndex < 0 || !hull->bumperCollides) {
            return;
        }
        if (!character_controller_shape::setBumperCollides(*hull, false)) {
            ROCK_LOG_SAMPLE_WARN(PlayerController, 5000, "Player character bumper could not be switched off.");
            return;
        }
        const auto compound = reinterpret_cast<std::uintptr_t>(hull->compound);
        if (s_reportedCompound != compound) {
            s_reportedCompound = compound;
            ROCK_LOG_INFO(PlayerController, "Player character bumper switched off; the hull still stops at characters.");
        }
    }

    void restore() noexcept
    {
        character_controller_shape::PlayerPencil hull{};
        if (!character_controller_shape::resolvePlayerPencil(hull) || hull.bumperInstanceIndex < 0 ||
            hull.bumperCollides == hull.bumperWanted) {
            return;
        }
        if (character_controller_shape::setBumperCollides(hull, hull.bumperWanted)) {
            s_reportedCompound = 0;
            ROCK_LOG_INFO(PlayerController, "Player character bumper returned to the engine's setting.");
        }
    }
}
