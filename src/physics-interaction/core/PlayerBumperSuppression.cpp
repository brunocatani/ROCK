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
        // The compound whose bumper state on first sight is in the log.
        std::uintptr_t s_describedCompound = 0;
    }

    void update(const character_controller_shape::PlayerPencil* hull) noexcept
    {
        if (hull && s_describedCompound != reinterpret_cast<std::uintptr_t>(hull->compound)) {
            s_describedCompound = reinterpret_cast<std::uintptr_t>(hull->compound);
            ROCK_LOG_INFO(PlayerController, "Player character bumper on first sight: {}, engine switch {}.",
                hull->bumperInstanceIndex < 0 ? "none in the hull" : hull->bumperCollides ? "colliding" : "not colliding",
                hull->bumperWanted ? "on" : "off");
        }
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
