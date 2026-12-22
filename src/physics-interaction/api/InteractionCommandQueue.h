#pragma once

#include <ROCK/Grab.h>

namespace rock::provider
{
    inline constexpr std::uint32_t kForceGrabFromPlayerInventory = 1u << 1;
    inline constexpr std::uint32_t kForceGrabInventoryItem = 1u << 2;

    struct QueuedInteractionCommand
    {
        std::uint64_t ownerToken{ 0 };
        std::uint64_t commandId{ 0 };
        api::grab::InteractionCommandKind kind{ api::grab::InteractionCommandKind::Unknown };
        api::grab::ForceGrabRequest forceGrab{};
        api::PowerArmorPoint powerArmorPoint{};
        std::uint32_t powerArmorReferenceNativeHandle = 0;
        std::uint16_t inventoryUniqueId = 0;
        api::grab::ForceReleaseRequest forceRelease{};
        bool releaseToInventory = false;
        api::grab::ThrownDropRequest thrownDrop{};
    };

    [[nodiscard]] bool dequeueInteractionCommand(QueuedInteractionCommand& outCommand);
    [[nodiscard]] bool isInteractionCommandActive(std::uint64_t ownerToken, std::uint64_t commandId);
    bool completeInteractionCommand(const api::grab::InteractionCommandResult& result);
    void clearInteractionCommandsForProviderLoss(api::grab::InteractionFailure failure);
}
