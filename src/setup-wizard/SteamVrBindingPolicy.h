#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

// SteamVR legacy binding key: "<controller>_250820_CurrentURL_legacy" (250820 = SteamVR app ID); empty = default.
namespace rock::steamvr_binding_policy
{
    enum class Controller : std::uint8_t
    {
        Index,
        ViveWand,
    };

    enum class Status : std::uint8_t
    {
        NotApplicable,
        Offer,
        RockActive,
        PlayersOwn,
    };

    struct ControllerInfo
    {
        Controller controller;
        std::string_view controllerType;
        std::string_view fileName;
        std::string_view displayName;
    };

    [[nodiscard]] constexpr std::optional<ControllerInfo> controllerFor(std::string_view controllerType) noexcept
    {
        if (controllerType == "knuckles")
            return ControllerInfo{ Controller::Index, "knuckles", "legacy_bindings_knuckles_rock.json", "Index controllers" };
        if (controllerType == "vive_controller")
            return ControllerInfo{ Controller::ViveWand, "vive_controller", "legacy_bindings_vive_controller_rock.json",
                "Vive wands" };
        return std::nullopt;
    }

    [[nodiscard]] inline std::string settingKey(std::string_view controllerType)
    {
        std::string key{ controllerType };
        key += "_250820_CurrentURL_legacy";
        return key;
    }

    [[nodiscard]] constexpr char lower(char c) noexcept { return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c; }

    [[nodiscard]] constexpr bool namesFile(std::string_view url, std::string_view fileName) noexcept
    {
        if (fileName.empty() || url.size() <= fileName.size()) return false;
        const auto separator = url[url.size() - fileName.size() - 1];
        if (separator != '/' && separator != '\\') return false;
        const auto tail = url.substr(url.size() - fileName.size());
        for (std::size_t i = 0; i < tail.size(); ++i)
            if (lower(tail[i]) != lower(fileName[i])) return false;
        return true;
    }

    [[nodiscard]] constexpr Status classify(bool steamVr, const std::optional<ControllerInfo>& controller,
        std::string_view currentUrl) noexcept
    {
        if (!steamVr || !controller) return Status::NotApplicable;
        if (currentUrl.empty()) return Status::Offer;
        if (namesFile(currentUrl, controller->fileName)) return Status::RockActive;
        return Status::PlayersOwn;
    }

    enum class Headset : std::uint8_t
    {
        Index,
        ViveWands,
        NoBindingNeeded,
        Other,
    };

    [[nodiscard]] constexpr std::optional<Controller> controllerOf(Headset headset) noexcept
    {
        if (headset == Headset::Index) return Controller::Index;
        if (headset == Headset::ViveWands) return Controller::ViveWand;
        return std::nullopt;
    }

    [[nodiscard]] constexpr std::optional<Headset> detectHeadset(bool steamVr, std::string_view reportedType, Status index,
        Status vive) noexcept
    {
        if (!steamVr || reportedType.empty()) return std::nullopt;
        if (reportedType == "knuckles") return Headset::Index;
        if (reportedType == "vive_controller") return Headset::ViveWands;
        if (reportedType == "oculus_touch") {
            if (index == Status::RockActive) return Headset::Index;
            if (vive == Status::RockActive) return Headset::ViveWands;
            return Headset::NoBindingNeeded;
        }
        if (reportedType == "frame_controller") return Headset::NoBindingNeeded;
        return Headset::Other;
    }

    [[nodiscard]] inline std::string fileUrl(std::string_view windowsPath)
    {
        std::string url{ "file:///" };
        for (const char c : windowsPath) url += c == '\\' ? '/' : c;
        return url;
    }
}
