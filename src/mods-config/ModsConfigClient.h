#pragma once

#include <cstdint>

namespace rock::mods_config_client
{
    enum class PointedPreview : std::uint8_t
    {
        None,
        GripZoneMarkerSize,
        FiringGripReach,
    };

    void connect() noexcept;

    void update() noexcept;

    [[nodiscard]] PointedPreview pointedPreview() noexcept;
}
