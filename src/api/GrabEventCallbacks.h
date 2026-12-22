#pragma once
#include <ROCK/Grab.h>
#include "physics-interaction/grab/GrabEvent.h"

namespace rock::provider::grab_callbacks
{
    api::Status set(api::OwnerToken, api::grab::EventCallback, void*);
    void clear(api::OwnerToken);
    void deliver(const rock::GrabEventData&, const api::Sample&);
}
