#pragma once

#include <cstdint>
#include <optional>
#include <span>

namespace rock::inventory_drop_stack_policy
{
    struct StackFacts
    {
        std::uint32_t count{ 0 };
        std::uint32_t wornCopies{ 0 };
        std::uint16_t uniqueId{ 0 };
    };

    [[nodiscard]] constexpr std::optional<std::uint32_t> choose(std::span<const StackFacts> stacks,
        const std::uint16_t uniqueId) noexcept
    {
        std::optional<std::uint32_t> spareOfWorn{};
        for (std::uint32_t index = 0; index < stacks.size(); ++index) {
            const auto& stack = stacks[index];
            if (stack.count <= stack.wornCopies) {
                continue;
            }
            if (uniqueId != 0) {
                if (stack.uniqueId == uniqueId) {
                    return index;
                }
            } else if (stack.wornCopies == 0) {
                return index;
            } else if (!spareOfWorn) {
                spareOfWorn = index;
            }
        }
        return spareOfWorn;
    }
}
