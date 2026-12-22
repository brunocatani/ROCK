#pragma once

#include <string>

#include "setup-wizard/SteamVrBindingPolicy.h"

namespace rock::steamvr_binding
{
    struct Inspection
    {
        steamvr_binding_policy::Status status{ steamvr_binding_policy::Status::NotApplicable };
        std::optional<steamvr_binding_policy::ControllerInfo> controller;
        std::string appKey;
        std::string currentUrl;
    };

    struct State
    {
        bool steamVr{ false };
        std::string reportedType;
        Inspection index;
        Inspection vive;

        [[nodiscard]] const Inspection& of(steamvr_binding_policy::Controller controller) const noexcept
        {
            return controller == steamvr_binding_policy::Controller::Index ? index : vive;
        }

        [[nodiscard]] std::optional<steamvr_binding_policy::Headset> detected() const noexcept
        {
            return steamvr_binding_policy::detectHeadset(steamVr, reportedType, index.status, vive.status);
        }
    };

    [[nodiscard]] State read() noexcept;

    [[nodiscard]] Inspection inspect() noexcept;

    [[nodiscard]] bool apply(const Inspection& inspection, std::string& error) noexcept;
}
