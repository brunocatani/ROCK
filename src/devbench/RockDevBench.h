#pragma once

#include <concepts>
#include <string_view>
#include <utility>

#include <nlohmann/json.hpp>

#include "devbench/RockDevBenchState.h"

namespace rock
{
    class PhysicsInteraction;
}

namespace rock::devbench
{
    void registerTool();

    void onFrameBegin();

    void onFrameEnd(PhysicsInteraction* interaction);

    void publishState(RockState&& state);

    [[nodiscard]] bool isArmed() noexcept;

    namespace internal
    {
        [[nodiscard]] bool canEmit() noexcept;

        void emit(std::string_view topic, const nlohmann::json& payload);
    }

    template <std::invocable MakePayload>
    void emit(std::string_view topic, MakePayload&& makePayload)
    {
        if (internal::canEmit())
            internal::emit(topic, std::forward<MakePayload>(makePayload)());
    }

    inline void emit(std::string_view topic)
    {
        emit(topic, [] { return nlohmann::json::object(); });
    }
}
