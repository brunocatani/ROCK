#pragma once
#include <ROCK/Storage.h>

namespace rock
{
    class PhysicsInteraction;
    struct PhysicsFrameContext;
}

namespace rock::storage_highlight
{
    api::Status setHighlight(api::OwnerToken owner, const api::storage::Highlight* request) noexcept;
    api::Status clearHighlight(api::OwnerToken owner, std::uint64_t highlightId) noexcept;
    void update(PhysicsInteraction&, const PhysicsFrameContext&);
    void shutdown();
}
