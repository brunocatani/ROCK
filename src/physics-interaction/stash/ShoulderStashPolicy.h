#pragma once

#include "physics-interaction/feedback/HapticPolicy.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>

namespace RE
{
    class TESBoundObject;
    class TESObjectREFR;
}

namespace rock
{
    struct SavedObjectState;
}

namespace rock::shoulder_stash
{
    enum class EligibilityReason : std::uint8_t
    {
        Eligible = 0,
        DisabledByConfig,
        MissingHeldRef,
        DeletedOrDisabled,
        PlayerRef,
        SharedHeldObject,
        MissingSavedState,
        NonLooseRockTarget,
        MissingBaseForm,
        ActorBaseForm,
        NonPlayableBase,
        UntakeableBook,
        ActivatorBaseForm,
    };

    struct EligibilityInput
    {
        bool enabled = true;
        bool peerHoldingSameObject = false;
        RE::TESObjectREFR* heldRef = nullptr;
        const SavedObjectState* savedState = nullptr;
        const char* lootActivatorScript = nullptr;
    };

    struct EligibilityResult
    {
        bool eligible = false;
        EligibilityReason reason = EligibilityReason::MissingHeldRef;
        RE::TESBoundObject* baseForm = nullptr;
        const char* lootActivatorScript = nullptr;
    };

    struct LootActivatorMemo
    {
        std::uint64_t grabIdentity = 0;
        std::uint32_t formID = 0;
        const char* script = nullptr;
    };

    [[nodiscard]] const char* resolveLootActivatorScript(LootActivatorMemo& memo, std::uint64_t grabIdentity,
        RE::TESObjectREFR* heldRef);

    [[nodiscard]] const char* eligibilityReasonName(EligibilityReason reason) noexcept;
    [[nodiscard]] bool isUntakeableBook(RE::TESBoundObject* baseForm) noexcept;
    [[nodiscard]] EligibilityResult evaluateEligibility(const EligibilityInput& input) noexcept;
}

namespace rock::shoulder_stash_notification_policy
{
    [[nodiscard]] inline std::string fallbackItemName(std::uint32_t formID)
    {
        if (formID == 0) {
            return "item";
        }

        char buffer[16]{};
        std::snprintf(buffer, sizeof(buffer), "%08X", formID);
        std::string name = "item ";
        name += buffer;
        return name;
    }

    [[nodiscard]] inline std::string formatCollectedNotification(std::string_view itemName, int count,
        std::uint32_t formID)
    {
        std::string message = "Collected ";
        message += itemName.empty() ? fallbackItemName(formID) : std::string(itemName);

        const int safeCount = (std::max)(1, count);
        if (safeCount > 1) {
            message += " x";
            message += std::to_string(safeCount);
        }

        return message;
    }

    [[nodiscard]] inline std::string formatStashedNotification(std::string_view itemName, std::uint32_t formID)
    {
        std::string message = "Stashed ";
        message += itemName.empty() ? fallbackItemName(formID) : std::string(itemName);
        return message;
    }
}
