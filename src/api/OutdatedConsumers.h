#pragma once

#include <ROCK/Abi.h>

#include <cstdint>

namespace rock::api::discovery
{
    void noteRefusal(Status status, InterfaceId id, std::uint32_t requestedMajor, const void* callerAddress) noexcept;

    void noteRpsUiWithoutDiscovery() noexcept;
}
