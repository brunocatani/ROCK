#pragma once
#include <RE/NetImmerse/NiPoint.h>
#include <span>
#include "AuthoredInteractionLease.h"

namespace rock::authored_interaction
{
    api::Status set(api::OwnerToken, const Request&);
    api::Status clear(api::OwnerToken, api::Hand);
    bool reserves(bool isLeft);
    bool isAttached(bool isLeft);
    std::uint32_t appendIndicators(std::span<RE::NiPoint3>);
    void reset() noexcept;
}
