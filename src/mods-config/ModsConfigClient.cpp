#include "mods-config/ModsConfigClient.h"

#include "RockConfig.h"
#include "mods-config/ModsConfigFO4Api.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/input/InputRemapRuntime.h"
#include "rock_support/TestbenchTelemetry.h"
#include "setup-wizard/SetupWizard.h"

#include <format>
#include <string>
#include <variant>

namespace rock::mods_config_client
{
    namespace
    {
        using ::mods_config::api::Change;
        using ::mods_config::api::FunctionResult;
        using ::mods_config::api::MenuEventType;
        using ::mods_config::api::MenuState;
        using ::mods_config::api::ModsConfigFO4Client;
        using ::mods_config::api::Params;
        using ::mods_config::api::Saved;
        using ::mods_config::api::Value;

        constexpr const char* kModName = "ROCK";
        constexpr const char* kOpenSetupWizard = "openSetupWizard";
        constexpr const char* kToggleTestbenchCapture = "toggleTestbenchCapture";

        constexpr const char* kGripZoneMarkerSizeId = "gripZoneMarkerSize";
        constexpr const char* kFiringGripReachId = "firingGripReach";

        bool g_restorePending = false;
        PointedPreview g_pointedPreview = PointedPreview::None;

        FunctionResult toggleTestbenchCapture(const Params&)
        {
            testbench_telemetry::requestCaptureToggle();
            return { .done = true };
        }

        FunctionResult openSetupWizard(const Params&)
        {
            if (!setup_wizard::isActive() && !setup_wizard::requestOpen())
                return { .done = false, .message = "The setup wizard needs RPS UI Framework." };
            ModsConfigFO4Client::get().minimizeMenu();
            g_restorePending = true;
            ROCK_LOG_INFO(Config, "Setup wizard requested from Mods Config");
            return { .done = true };
        }

        std::string valueText(const Value& value)
        {
            return std::visit(
                [](const auto& held) -> std::string {
                    using Held = std::decay_t<decltype(held)>;
                    if constexpr (std::is_same_v<Held, bool>)
                        return held ? "true" : "false";
                    else if constexpr (std::is_same_v<Held, std::string>)
                        return held;
                    else
                        return std::format("{}", held);
                },
                value);
        }

        void onChange(const Change& change)
        {
            if (change.filePath.empty() || change.path.size() < 2)
                return;
            std::string table;
            for (std::size_t index = 0; index + 1 < change.path.size(); ++index) {
                if (index)
                    table += '.';
                table += change.path[index];
            }
            const auto key = change.path.back();
            if (change.discard)
                g_rockConfig.discardPreviewValue(PreviewOwner::ModsConfig, table, key);
            else
                (void)g_rockConfig.setPreviewValue(PreviewOwner::ModsConfig, table, key, valueText(change.value));
        }

        void onSaved(const Saved&)
        {
            g_rockConfig.clearPreviewValues(PreviewOwner::ModsConfig);
            g_rockConfig.requestImmediateReload();
        }

        // Empty listener prevents F4SE failed-dispatch log; Saves arrive via onSaved.
        void onModsConfigMessage(F4SE::MessagingInterface::Message*) {}

        void onMenuEvent(MenuEventType event, std::string_view)
        {
            if (event == MenuEventType::MenuClosed)
                g_rockConfig.clearPreviewValues(PreviewOwner::ModsConfig);
        }
    }

    void connect() noexcept
    {
        try {
            auto& client = ModsConfigFO4Client::get();
            client.addFunction(kOpenSetupWizard, &openSetupWizard);
            client.addFunction(kToggleTestbenchCapture, &toggleTestbenchCapture);
            client.addState("modVersion", [] { return std::optional<Value>(std::string(Version::NAME)); });
            client.subscribeToChanges(&onChange);
            client.subscribeToSaves(&onSaved);
            client.subscribeToMenuEvents(&onMenuEvent);
            if (const auto* messaging = F4SE::GetMessagingInterface())
                (void)messaging->RegisterListener(&onModsConfigMessage, ::mods_config::api::MODS_CONFIG_FO4_F4SE_NAME);
            if (const int error = client.connect(kModName); error != 0)
                ROCK_LOG_INFO(Config, "Mods Config FO4 VR not connected ({}): ROCK runs without its native API", error);
            else
                ROCK_LOG_INFO(Config, "Connected to Mods Config FO4 VR (API {})", client.apiVersion());
        } catch (...) {
            ROCK_LOG_WARN(Config, "Connecting to Mods Config FO4 VR failed");
        }
    }

    void update() noexcept
    {
        auto& client = ModsConfigFO4Client::get();
        const auto* api = client.api();
        input_remap_runtime::setPointerMenuInUse(api && api->getMenuState() == MenuState::Open);
        g_pointedPreview = client.isPointedAt(kGripZoneMarkerSizeId) ? PointedPreview::GripZoneMarkerSize
            : client.isPointedAt(kFiringGripReachId)                 ? PointedPreview::FiringGripReach
                                                                     : PointedPreview::None;

        if (!g_restorePending || setup_wizard::isActive())
            return;
        g_restorePending = false;
        ModsConfigFO4Client::get().restoreMenu();
        ROCK_LOG_INFO(Config, "Setup wizard closed: Mods Config restored");
    }

    PointedPreview pointedPreview() noexcept { return g_pointedPreview; }
}
