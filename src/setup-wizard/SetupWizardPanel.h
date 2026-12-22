#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <RPS_UI_Framework/Framework.h>

#include "config/RockSettings.h"
#include "physics-interaction/input/FunctionBindingPolicy.h"
#include "setup-wizard/SetupWizardPolicy.h"
#include "setup-wizard/SteamVrBinding.h"

namespace rock::setup_wizard
{
    namespace fb = function_binding_policy;
    namespace wp = setup_wizard_policy;

    inline constexpr float kLayoutWidth = 1280.0f;
    inline constexpr float kLayoutHeight = 820.0f;

    struct OptionState
    {
        const wp::Option* option{ nullptr };
        std::string value;
        std::string original;
        std::string defaultValue;
    };

    struct SessionStart
    {
        fb::Bindings bindings{ fb::homeBindings() };
        std::vector<OptionState> options;
        bool offeringBinding{ true };
        steamvr_binding::State steamVr;
    };

    void collectSettings(const config::Setting& setting, void* start) noexcept;

    struct SettingWrite
    {
        std::string section;
        std::string key;
        std::string value;
    };

    struct Requests
    {
        std::optional<wp::Finish> finish;
        std::vector<SettingWrite> writes;
        wp::ControllerPlan binding;
        steamvr_binding::Inspection inspection;
        bool close{ false };
    };

    struct FinishResult
    {
        std::vector<SettingWrite> written;
        std::vector<std::string> errors;
        bool bindingInstalled{ false };
        std::string bindingError;
    };

    class WizardPanel
    {
    public:
        WizardPanel();
        ~WizardPanel();
        WizardPanel(const WizardPanel&) = delete;
        WizardPanel& operator=(const WizardPanel&) = delete;

        struct Guarded;

        void begin(SessionStart start);

        void setOpen(bool open) noexcept { _open.store(open, std::memory_order_release); }
        [[nodiscard]] bool isOpen() const noexcept { return _open.load(std::memory_order_acquire); }

        void clearRequests();

        [[nodiscard]] Requests takeRequests();

        [[nodiscard]] bool finished(wp::Finish finish, const FinishResult& result);

        static void RPSUI_CALL setupCallback(const ::rpsui::api::framework::PanelSetup* setup, void* userData) noexcept;
        static void RPSUI_CALL drawCallback(const ::rpsui::api::framework::PanelDrawFrame* frame, void* userData) noexcept;

        [[nodiscard]] std::string pageName();

    private:
        void setup(const ::rpsui::api::framework::PanelSetup& setup);
        void draw(const ::rpsui::api::framework::PanelDrawFrame& frame);

        std::atomic<bool> _open{ false };
        std::mutex _mutex;
        std::unique_ptr<Guarded> _guarded;
    };
}
