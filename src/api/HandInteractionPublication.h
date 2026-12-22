#pragma once

#include <ROCK/Grab.h>
#include <cstdint>

namespace rock::provider
{
    struct HandInteractionPublication : api::grab::HandInteractionState
    {
        std::uint32_t effectiveInputSuppressionFlags{ 0 };
        std::uint32_t collisionAvailabilityFlags{ 0 };
    };
}
