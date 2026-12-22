#pragma once

#include <expected>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "physics-interaction/input/FunctionBindingPolicy.h"

namespace rock::function_binding_text
{
    namespace fb = function_binding_policy;

    struct ConfiguredBinding
    {
        fb::Binding binding{};
        float seconds{ 0.0f };
        bool operator==(const ConfiguredBinding&) const = default;
    };

    struct ParsedBinding
    {
        ConfiguredBinding value;
        std::vector<std::string> warnings;
    };

    struct LegacyTimes
    {
        float hold{ fb::kDefaultHoldSeconds };
        float scopeHold{ fb::defaultHoldSeconds(fb::Function::Scope) };
        float pauseHold{ fb::defaultHoldSeconds(fb::Function::Pause) };
        float doubleTap{ 0.30f };
    };

    [[nodiscard]] ConfiguredBinding defaultBinding(fb::Function function);
    [[nodiscard]] float holdSeconds(fb::Function function, const ConfiguredBinding& binding);

    [[nodiscard]] std::expected<ParsedBinding, std::string> parseBindingTable(fb::Function function, std::string_view text);
    [[nodiscard]] std::string formatBindingTable(fb::Function function, const ConfiguredBinding& binding);

    [[nodiscard]] ParsedBinding fromLegacyBinding(fb::Function function, std::optional<std::string_view> text,
        const LegacyTimes& times);
}
