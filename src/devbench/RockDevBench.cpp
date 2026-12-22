#include "devbench/RockDevBench.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <format>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "RockConfig.h"
#include "devbench/vendor/DevBenchAPI.h"
#include "api/ProviderRuntime.h"
#include "physics-interaction/core/PhysicsInteraction.h"
#include "physics-interaction/core/interaction/PhysicsInteractionObservers.h"
#include "physics-interaction/input/InputRemapRuntime.h"
#include "physics-interaction/performance/PerformanceProfiler.h"
#include "rock_support/TestbenchTelemetry.h"

namespace rock::devbench
{
    namespace
    {
        using json = nlohmann::json;

        constexpr int kToolContract = 1;

        constexpr auto kToolName = "rock";

        constexpr auto kGameThreadTimeout = std::chrono::milliseconds(2000);

        constexpr auto kFrameStaleAfter = std::chrono::milliseconds(250);

        std::string dump(const json& value) { return value.dump(-1, ' ', false, json::error_handler_t::replace); }

        std::string errorJson(const std::string& message)
        {
            return dump(json{ { "ok", false }, { "error", message } });
        }

        std::string argString(const json& args, const char* name)
        {
            const auto it = args.find(name);
            if (it == args.end() || it->is_null())
                return {};
            if (it->is_string())
                return it->get<std::string>();
            if (it->is_number() || it->is_boolean())
                return it->dump();
            throw std::invalid_argument(std::format("argument '{}' must be a string, number or boolean", name));
        }

        bool argBool(const json& args, const char* name)
        {
            const auto it = args.find(name);
            return it != args.end() && it->is_boolean() && it->get<bool>();
        }

        json argument(const char* type, const char* description)
        {
            return { { "type", type }, { "description", description } };
        }

        const char* ownerName(PreviewOwner owner) noexcept
        {
            return owner == PreviewOwner::DevBench ? "devbench" : "modsconfig";
        }

        const char* fileName(config::Group group) noexcept
        {
            return group == config::Group::Developer ? "ROCK_Developer.toml" : "ROCK.toml";
        }

        std::int64_t steadyMilliseconds() noexcept
        {
            return std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count();
        }

        std::pair<std::string, std::string> sectionAndKey(const json& args, const char* action)
        {
            auto section = argString(args, "section");
            auto key = argString(args, "key");
            if (section.empty() || key.empty()) {
                throw std::invalid_argument(std::format(
                    "action '{}' needs 'section' (the TOML table, as \"Grabbing\" or \"FiringHand.Left\") and 'key'",
                    action));
            }
            return { std::move(section), std::move(key) };
        }

        enum class RunOn
        {
            GameThread,
            Listener,
            FrameEnd,
        };

        struct Action
        {
            const char* name;
            const char* description;
            json arguments;
            json (*handler)(const json& args);
            RunOn runOn;
        };

        std::atomic<bool> s_registered{ false };
        std::atomic<bool> s_armed{ false };
        DevBenchAPI::IDevBenchInterface001* s_interface = nullptr;
        unsigned int s_hostBuild = 0;

        std::atomic<std::int64_t> s_lastFrameBeginMs{ 0 };

        struct Command
        {
            std::function<std::string()> fn;
            std::shared_ptr<std::promise<std::string>> result;
        };

        std::mutex s_commandsLock;
        std::vector<Command> s_commands;
        std::atomic<bool> s_hasCommands{ false };

        struct Snapshot
        {
            std::uint64_t frame = 0;
            std::chrono::steady_clock::time_point publishedAt;
            RockState state;
        };

        std::atomic<std::shared_ptr<const Snapshot>> s_snapshot;
        std::uint64_t s_publishedFrames = 0;

        std::string formIdText(std::uint32_t formId) { return std::format("{:08X}", formId); }

        json livenessJson(const Snapshot& snapshot)
        {
            using std::chrono::duration_cast;
            using std::chrono::milliseconds;
            return {
                { "frame", snapshot.frame },
                { "ageMs", duration_cast<milliseconds>(std::chrono::steady_clock::now() - snapshot.publishedAt).count() },
                { "publishedAtMs", duration_cast<milliseconds>(snapshot.publishedAt.time_since_epoch()).count() },
                { "providerGeneration", snapshot.state.providerGeneration },
                { "skeletonGeneration", snapshot.state.skeletonGeneration },
            };
        }

        json handJson(const HandState& hand)
        {
            json out = { { "state", hand.state }, { "held", hand.held } };
            if (hand.heldFormId)
                out["heldObject"] = { { "formId", formIdText(hand.heldFormId) }, { "name", hand.heldName } };
            if (hand.selectedFormId) {
                out["selection"] = { { "formId", formIdText(hand.selectedFormId) }, { "name", hand.selectedName },
                    { "kind", hand.selectedKind }, { "far", hand.selectionFar } };
            }
            return out;
        }

        json weaponJson(const WeaponState& weapon)
        {
            if (!weapon.formId)
                return nullptr;
            return { { "formId", formIdText(weapon.formId) }, { "name", weapon.name }, { "firingHand", weapon.hand } };
        }

        json stateJson(const Snapshot& snapshot)
        {
            const auto& state = snapshot.state;
            json out = {
                { "frik", { { "bound", state.frikBound }, { "apiVersion", state.frikApiVersion } } },
                { "config", { { "revision", state.configRevision }, { "fileRevision", state.configFileRevision } } },
                { "interaction", nullptr },
            };
            if (state.interaction) {
                out["interaction"] = {
                    { "playerAvailable", state.playerAvailable },
                    { "weaponDrawn", state.weaponDrawn },
                    { "menuBlocking", state.menuBlocking },
                    { "inputMenuBlocking", state.inputMenuBlocking },
                    { "loading", state.loading },
                    { "hands", { { "left", handJson(state.hands[0]) }, { "right", handJson(state.hands[1]) } } },
                    { "weapons",
                        { { "twoHandedGrip", state.twoHandedGrip }, { "primary", weaponJson(state.weapons[0]) },
                            { "secondary", weaponJson(state.weapons[1]) } } },
                };
            }
            out["liveness"] = livenessJson(snapshot);
            return out;
        }

        std::shared_ptr<const Snapshot> waitForSnapshot()
        {
            auto snapshot = s_snapshot.load();
            const auto deadline = std::chrono::steady_clock::now() + kGameThreadTimeout;
            while (!snapshot && std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                snapshot = s_snapshot.load();
            }
            if (!snapshot) {
                throw std::runtime_error(std::format("no state was published within {}ms: FRIK's frame is not "
                                                     "running (main menu, loading, or FRIK missing)",
                    kGameThreadTimeout.count()));
            }
            return snapshot;
        }

        json readState(const json&) { return stateJson(*waitForSnapshot()); }

        void emitOverride(const std::string& section, const std::string& key, const json& value)
        {
            emit("config.override", [&] {
                return json{ { "owner", "devbench" }, { "section", section }, { "key", key }, { "value", value } };
            });
        }

        void execute(const Command& command)
        {
            std::string result;
            try {
                result = command.fn();
            } catch (const std::exception& error) {
                result = errorJson(std::format("the action threw on the game thread: {}", error.what()));
            }
            try {
                command.result->set_value(std::move(result));
            } catch (const std::future_error&) {}
        }

        void executeQueued(void* context)
        {
            const std::unique_ptr<Command> command(static_cast<Command*>(context));
            execute(*command);
        }

        std::mutex s_frameEndLock;
        std::vector<Command> s_frameEndCommands;
        std::atomic<bool> s_hasFrameEndCommands{ false };
        PhysicsInteraction* s_frameEndInteraction = nullptr;

        json describeHands(const json& args)
        {
            auto side = argString(args, "hand");
            if (side.empty())
                side = "both";
            if (side != "left" && side != "right" && side != "both")
                throw std::invalid_argument(std::format("unknown hand '{}' (left, right, both)", side));
            auto* interaction = s_frameEndInteraction;
            if (!interaction)
                return { { "interaction", nullptr }, { "note", "FRIK's skeleton is not ready, so ROCK has no hands" } };
            json out = json::object();
            if (side != "right")
                out["left"] = interaction_observers::describeHandForDevBench(*interaction, true);
            if (side != "left")
                out["right"] = interaction_observers::describeHandForDevBench(*interaction, false);
            return out;
        }

        json buttonNames(std::uint64_t mask)
        {
            json names = json::array();
            for (unsigned id = 0; id < 64; ++id) {
                if (!(mask & (1ull << id)))
                    continue;
                switch (id) {
                case 0: names.push_back("system"); break;
                case 1: names.push_back("menu"); break;
                case 2: names.push_back("grip"); break;
                case 7: names.push_back("a"); break;
                case 32: names.push_back("stick"); break;
                case 33: names.push_back("trigger"); break;
                case 34:
                case 35:
                case 36: names.push_back(std::format("axis{}", id - 32)); break;
                default: names.push_back(std::format("button{}", id)); break;
                }
            }
            return names;
        }

        json blankReasonNames(std::uint32_t reasons)
        {
            using namespace testbench_telemetry;
            constexpr std::pair<std::uint32_t, const char*> kNames[] = {
                { kBlankPhysicalReload, "physical-reload" },
                { kBlankSupportTrigger, "support-trigger" },
                { kBlankSecondaryOwnsTrigger, "second-weapon-owns-trigger" },
                { kBlankProviderSuppressed, "provider-suppressed" },
                { kLeftFireRemapApplied, "left-fire-remap" },
                { kInputBlockingMenu, "input-blocking-menu" },
                { kBlankStickClickReserved, "stick-click-reserved" },
            };
            json names = json::array();
            for (const auto& [bit, name] : kNames) {
                if (reasons & bit)
                    names.push_back(name);
            }
            return names;
        }

        json suppressionFlagNames(std::uint32_t flags)
        {
            using api::input::HandInputSuppressionFlag;
            constexpr std::pair<HandInputSuppressionFlag, const char*> kNames[] = {
                { HandInputSuppressionFlag::SuppressNormalGrabPress, "normal-grab-press" },
                { HandInputSuppressionFlag::SuppressGrabRelease, "grab-release" },
                { HandInputSuppressionFlag::SuppressHeldWeaponTriggerEquip, "held-weapon-trigger-equip" },
                { HandInputSuppressionFlag::SuppressGameplayCandidates, "gameplay-candidates" },
                { HandInputSuppressionFlag::SuppressOpenVrGameInput, "openvr-game-input" },
                { HandInputSuppressionFlag::SuppressNativeVats, "native-vats" },
                { HandInputSuppressionFlag::SuppressNativeVans, "native-vans" },
                { HandInputSuppressionFlag::SuppressGrenadeQuickDraw, "grenade-quick-draw" },
                { HandInputSuppressionFlag::ReserveTriggerGripChord, "trigger-grip-chord" },
                { HandInputSuppressionFlag::ReserveButtonChord, "button-chord" },
            };
            json names = json::array();
            for (const auto& [flag, name] : kNames) {
                if (flags & static_cast<std::uint32_t>(flag))
                    names.push_back(name);
            }
            return names;
        }

        json readInput(const json&)
        {
            using button_layout_policy::Slot;
            constexpr std::pair<Slot, const char*> kSlots[] = {
                { Slot::Trigger, "trigger" },
                { Slot::Grab, "grab" },
                { Slot::LowerFace, "lowerFace" },
                { Slot::UpperFace, "upperFace" },
                { Slot::StickClick, "stickClick" },
            };
            const auto handJson = [&](bool isLeft) {
                json functions = json::object();
                for (const auto& [slot, name] : kSlots) {
                    const auto function = input_remap_runtime::functionTag(isLeft, slot);
                    functions[name] = function == function_binding_policy::Function::Count
                        ? json(nullptr)
                        : json(std::string(function_binding_policy::functionKey(function)));
                }
                const auto edit = input_remap_runtime::readGameInputEdit(isLeft);
                json game = nullptr;
                if (edit.valid) {
                    game = {
                        { "ageMs", edit.ageMilliseconds },
                        { "logicalPressed", buttonNames(edit.logicalPressed) },
                        { "gamePressed", buttonNames(edit.gamePressed) },
                        { "hidden", buttonNames(edit.logicalPressed & ~edit.gamePressed) },
                        { "reasons", blankReasonNames(edit.reasons) },
                        { "bypassed", edit.bypassed },
                    };
                }
                const auto physical = input_remap_runtime::readPhysicalTraceSnapshot(isLeft);
                const auto hand = isLeft ? api::Hand::Left : api::Hand::Right;
                return json{
                    { "physical",
                        physical.valid
                            ? json{ { "ageMs", physical.ageMilliseconds }, { "pressed", buttonNames(physical.pressed) },
                                  { "pendingPressed", buttonNames(physical.pendingPressed) },
                                  { "pendingReleased", buttonNames(physical.pendingReleased) },
                                  { "rearm", buttonNames(physical.rearm) }, { "trigger", physical.trigger } }
                            : json(nullptr) },
                    { "functions", std::move(functions) },
                    { "game", std::move(game) },
                    { "providerSuppression", suppressionFlagNames(provider::currentHandInputSuppressionFlags(hand)) },
                };
            };
            const auto routing = input_remap_runtime::publishedWeaponTriggerRouting();
            return {
                { "menuInputActive", input_remap_runtime::isMenuInputActive() },
                { "pipboyOpen", input_remap_runtime::isPipboyMenuOpen() },
                { "nativePipboySuppression", input_remap_runtime::isNativePipboyInputSuppressionActive() },
                { "triggerRouting",
                    { { "leftFiring", routing.leftFiring }, { "detached", routing.detached },
                        { "rightLoose", routing.rightLoose }, { "leftLoose", routing.leftLoose },
                        { "transferPending", routing.transferPending }, { "slotOneEquipped", routing.slotOneEquipped },
                        { "slotOneLeft", routing.slotOneLeft }, { "slotOneDrawn", routing.slotOneDrawn } } },
                { "left", handJson(true) },
                { "right", handJson(false) },
            };
        }

        json describeWeapons(const json&)
        {
            auto* interaction = s_frameEndInteraction;
            if (!interaction)
                return { { "interaction", nullptr }, { "note", "FRIK's skeleton is not ready, so ROCK has no hands" } };
            return interaction_observers::describeWeaponsForDevBench(*interaction);
        }

        json describeWeaponModel(const json&)
        {
            auto* interaction = s_frameEndInteraction;
            if (!interaction)
                return { { "interaction", nullptr }, { "note", "FRIK's skeleton is not ready, so ROCK has no hands" } };
            return interaction_observers::describeWeaponModelForDevBench(*interaction);
        }

        std::span<const Action> actions();

        json health(const json&)
        {
            json names = json::array();
            for (const auto& action : actions())
                names.push_back(action.name);
            const auto snapshot = s_snapshot.load();
            return {
                { "hasSnapshot", snapshot != nullptr },
                { "liveness", snapshot ? livenessJson(*snapshot) : json(nullptr) },
                { "plugin", "ROCK" },
                { "version", std::string(Version::NAME) },
                { "contract", kToolContract },
                { "tool", kToolName },
                { "devbench", s_hostBuild },
                { "armed", s_armed.load(std::memory_order_relaxed) },
                { "actions", names },
                { "unsupported", json::array({ "snapshot" }) },
            };
        }

        json readConfig(const json& args)
        {
            const auto [section, key] = sectionAndKey(args, "config");
            const auto setting = g_rockConfig.settingValue(section, key);
            if (!setting)
                throw std::invalid_argument(std::format("ROCK has no option [{}] {}", section, key));
            return {
                { "section", section },
                { "key", key },
                { "value", setting->value },
                { "file", fileName(setting->group) },
                { "fileValue", setting->fileValue },
                { "overriddenBy", setting->previewOwner ? json(ownerName(*setting->previewOwner)) : json(nullptr) },
            };
        }

        json setConfig(const json& args)
        {
            const auto [section, key] = sectionAndKey(args, "set");
            if (!args.contains("value"))
                throw std::invalid_argument("action 'set' needs 'value'");
            const auto value = argString(args, "value");
            const auto previews = g_rockConfig.previewValues();
            const bool hadOwn = std::ranges::any_of(previews, [&](const RockConfig::PreviewValue& entry) {
                return entry.owner == PreviewOwner::DevBench && entry.table == section && entry.key == key;
            });
            if (!g_rockConfig.setPreviewValue(PreviewOwner::DevBench, section, key, value)) {
                throw std::invalid_argument(
                    std::format("[{}] {} = '{}': no such option, or not a value of it; nothing is set", section, key,
                        value));
            }
            const auto setting = g_rockConfig.settingValue(section, key);
            if (!hadOwn && setting)
                emitOverride(section, key, setting->value);
            return {
                { "section", section },
                { "key", key },
                { "value", setting ? json(setting->value) : json(nullptr) },
                { "file", setting ? json(fileName(setting->group)) : json(nullptr) },
                { "note", "session override, applied from this frame; the file is unchanged" },
            };
        }

        json clearConfig(const json& args)
        {
            if (argBool(args, "all")) {
                const auto cleared = g_rockConfig.clearPreviewValues(PreviewOwner::DevBench);
                if (cleared)
                    emit("config.override", [] { return json{ { "owner", "devbench" }, { "all", true } }; });
                return { { "cleared", cleared },
                    { "note", "every session override set made is dropped; the files' values apply from this frame" } };
            }
            const auto [section, key] = sectionAndKey(args, "clear");
            const bool hadOverride = g_rockConfig.discardPreviewValue(PreviewOwner::DevBench, section, key);
            if (hadOverride)
                emitOverride(section, key, nullptr);
            const auto setting = g_rockConfig.settingValue(section, key);
            return {
                { "section", section },
                { "key", key },
                { "hadOverride", hadOverride },
                { "overridden", setting && setting->previewOwner.has_value() },
                { "note", "the file's value applies from this frame, unless 'overridden': Mods Config previews it too" },
            };
        }

        json listOverrides(const json&)
        {
            json overrides = json::array();
            for (const auto& entry : g_rockConfig.previewValues()) {
                overrides.push_back({ { "section", entry.table }, { "key", entry.key }, { "value", entry.value },
                    { "owner", ownerName(entry.owner) }, { "applies", entry.applies } });
            }
            return { { "overrides", overrides } };
        }

        std::string perfText(const performance_profiler::DevBenchWindow& window)
        {
            auto scopes = window.scopes;
            std::ranges::sort(scopes, std::ranges::greater{}, &performance_profiler::WindowScope::totalMs);
            const double frames = static_cast<double>((std::max)(window.frames, std::uint64_t{ 1 }));
            std::string text = std::format("perf: {:.1f}s window, {} frames, times in ms\n", window.windowMs / 1000.0,
                window.frames);
            text += std::format("{:<44} {:>9} {:>9} {:>9} {:>10} {:>9} {:>8}\n", "scope", "n", "avg", "max", "total",
                "/frame", "events");
            for (const auto& scope : scopes) {
                const double avg = scope.samples ? scope.totalMs / static_cast<double>(scope.samples) : 0.0;
                text += std::format("{:<44} {:>9} {:>9.3f} {:>9.3f} {:>10.2f} {:>9.3f} {:>8}\n", scope.name,
                    scope.samples, avg, scope.maxMs, scope.totalMs, scope.totalMs / frames, scope.events);
            }
            if (!window.counters.empty()) {
                text += "counters\n";
                for (const auto& counter : window.counters)
                    text += std::format("  {:<42} {:>9}\n", counter.name, counter.count);
            }
            if (!window.values.empty()) {
                text += std::format("{:<44} {:>9} {:>11} {:>11}\n", "values", "n", "avg", "max");
                for (const auto& value : window.values) {
                    const double avg = static_cast<double>(value.total) / static_cast<double>(value.samples);
                    text += std::format("  {:<42} {:>9} {:>11.1f} {:>11}\n", value.name, value.samples, avg, value.max);
                }
            }
            return text;
        }

        json readPerf(const json& args)
        {
            const bool reset = argBool(args, "reset");
            auto format = argString(args, "format");
            if (format.empty())
                format = "tree";
            if (format != "tree" && format != "flat" && format != "text")
                throw std::invalid_argument(std::format("unknown format '{}' (tree, flat, text)", format));

            const auto window = performance_profiler::readDevBenchWindow(reset);
            json answer = {
                { "reset", reset },
                { "windowMs", window.windowMs },
                { "frames", window.frames },
                { "collecting", window.collecting },
                { "logging", window.logging },
            };
            if (window.logging) {
                answer["note"] = "the profiler log is on: a scope's max may predate the last reset by up to one "
                                 "log interval";
            }
            if (format == "text") {
                answer["format"] = "text";
                answer["text"] = perfText(window);
                return answer;
            }
            answer["format"] = "flat";

            const double windowMs = window.windowMs;
            const double frames = static_cast<double>(window.frames);
            json sites = json::object();
            for (const auto& scope : window.scopes) {
                json site = {
                    { "n", scope.samples },
                    { "totalMs", scope.totalMs },
                    { "avgMs", scope.samples ? scope.totalMs / static_cast<double>(scope.samples) : 0.0 },
                    { "maxMs", scope.maxMs },
                    { "busyPct", windowMs > 0 ? scope.totalMs / windowMs * 100.0 : 0.0 },
                };
                if (frames > 0) {
                    site["callsPerFrame"] = static_cast<double>(scope.samples) / frames;
                    site["msPerFrame"] = scope.totalMs / frames;
                }
                if (scope.events)
                    site["events"] = scope.events;
                sites[scope.name] = std::move(site);
            }
            json counters = json::object();
            for (const auto& counter : window.counters)
                counters[counter.name] = counter.count;
            json values = json::object();
            for (const auto& value : window.values) {
                values[value.name] = { { "n", value.samples },
                    { "avg", static_cast<double>(value.total) / static_cast<double>(value.samples) },
                    { "max", value.max } };
            }
            answer["sites"] = std::move(sites);
            answer["counters"] = std::move(counters);
            answer["values"] = std::move(values);
            return answer;
        }

        std::span<const Action> actions()
        {
            static const std::vector<Action> table = [] {
                const auto section =
                    argument("string", "config/set/clear: the TOML table, as \"Grabbing\" or \"FiringHand.Left\"");
                const auto key = argument("string", "config/set/clear: the option's key in that table");
                return std::vector<Action>{
                    { "health",
                        "which ROCK and devbench build this is, the tool's contract, whether it is armed, and the "
                        "actions. Answered without the game thread, so it replies while the game is stalled",
                        json::object(), &health, RunOn::Listener },
                    { "state",
                        "what ROCK is doing as of its last frame. Read 'liveness' first: frame counts the snapshots "
                        "published since the tool armed and ageMs is how old the latest is, so a growing ageMs means "
                        "FRIK's frame stopped. frik: bound and API version; config: revision (every apply) and "
                        "fileRevision (file reloads); interaction (null until FRIK's skeleton is ready): menu and "
                        "loading gates, per hand its state machine state, what it holds (none, object, loose-weapon, "
                        "equipped-weapon, weapon-part) with the held object's and the selection's form id and name, "
                        "and the two-handed grip state and equipped weapons (primary = index 0, secondary = ROCK's "
                        "second weapon) with their firing hands. Answered from a snapshot, so it replies while the "
                        "game is stalled; a call before the first one waits for it",
                        json::object(), &readState, RunOn::Listener },
                    { "hand",
                        "one hand or both in detail, read after this frame's grab work: state machine state; poses "
                        "(raw hand, grab anchor, palm normal, pointing); the "
                        "selection (form, kind, distance, hit point and normal, score); and while holding, the held "
                        "object and its bodies, the constraint (tau, max force), the held root, pivot error, the "
                        "solve (acquisition phase, pivot source, grab point mode, pivot and rotation error, live and "
                        "desired body), support frame, palm authority, finger curls and grab clock. Positions are "
                        "world, in game units; rotations are matrices by rows",
                        { { "hand", argument("string", "hand: left, right or both (default)") } }, &describeHands,
                        RunOn::FrameEnd },
                    { "weapon",
                        "the equipped weapons in detail, read after this frame's weapon work: drawn and the native "
                        "weapon state (sheathed, want-to-draw, drawing, drawn, want-to-sheathe, sheathing), a pending "
                        "inventory equip; primary "
                        "(index 0) and secondary (ROCK's second weapon) with scope eligibility and generated collision "
                        "bodies; the roster (which hand fires each, part grips, pending grip reservations); the "
                        "two-handed grip session (state, firing hand, part carry, primary-only, hands-free, gunstock "
                        "aim, per-hand part grips); and the equip transition (held transfer phase, hand-pose handoff, "
                        "bridge model)",
                        json::object(), &describeWeapons, RunOn::FrameEnd },
                    { "weaponModel",
                        "the first weapon's model as this frame leaves it: every node and mesh under the first-person "
                        "Weapon bone in tree order, each with its parent's index, local and world transform, hidden "
                        "flag and worldError (distance between its world position and its parent's world composed "
                        "with its local). A node named like a first-person skeleton bone also carries that bone's "
                        "flattened-tree entry: parent bone, local, world, whether the tree drives this node, and "
                        "localError (distance between the bone's local position and the node's). Positions are in "
                        "game units; rotations are matrices by rows",
                        json::object(), &describeWeaponModel, RunOn::FrameEnd },
                    { "input",
                        "what ROCK does to the controller input now, per physical hand: physical buttons and pending "
                        "edges; the function each logical button (trigger, grab, lowerFace, upperFace, stickClick) "
                        "presents now when a binding moved one (null passes through); the last state handed to the "
                        "game (logical and game buttons, the ones hidden and why: physical-reload, support-trigger, "
                        "second-weapon-owns-trigger, provider-suppressed, left-fire-remap, input-blocking-menu, "
                        "stick-click-reserved); and the provider suppression flags other mods hold. Also the menu "
                        "and Pip-Boy input gates and the weapon trigger routing",
                        json::object(), &readInput, RunOn::GameThread },
                    { "config",
                        "one option as ROCK reads it from this frame: the last session value set by devbench or "
                        "Mods Config's live preview, otherwise the file's; with the file it lives in and the file's "
                        "value",
                        { { "section", section }, { "key", key } }, &readConfig, RunOn::GameThread },
                    { "set",
                        "override one option for this session without writing the file, in the text its file takes "
                        "(1/0, yes/no and \"x, y, z\" are accepted); it applies from this frame. A value its type "
                        "cannot hold is an error and sets nothing",
                        { { "section", section }, { "key", key },
                            { "value", argument("string", "set: the new value") } },
                        &setConfig, RunOn::GameThread },
                    { "clear",
                        "drop one session override that set made, or all of them with all=true, so the file's value "
                        "applies again. Mods Config's live preview of an option stays",
                        { { "section", section }, { "key", key },
                            { "all", argument("boolean", "clear: drop every session override set made") } },
                        &clearConfig, RunOn::GameThread },
                    { "overrides",
                        "the session values in effect, each with its owner ('devbench' for set, 'modsconfig' for Mods "
                        "Config's live preview) and whether it is the one that applies",
                        json::object(), &listOverrides, RunOn::GameThread },
                    { "perf",
                        "time spent in each of ROCK's profiler scopes since the last reset, all threads together "
                        "(scopes do not nest): n, total, avg and max ms, busy% of the window, calls and ms per "
                        "frame; plus the profiler's counters and value metrics. Collecting starts when the tool "
                        "registers, after the profiler's warmup frames, so reset, hold the condition, then read. "
                        "Answered without the game thread",
                        { { "reset", argument("boolean", "perf: start a new window after reading this one") },
                            { "format",
                                argument("string",
                                    "perf: flat (JSON keyed by scope name; tree is answered flat) or text (a table "
                                    "in 'text', the quickest to read)") } },
                        &readPerf, RunOn::Listener },
                };
            }();
            return table;
        }

        std::string buildDescriptor()
        {
            std::string text =
                std::format("ROCK v{}: physical hands for Fallout 4 VR - grabbing, pulling, throwing, hand, body and "
                            "weapon collision, two-handed weapons, shoulder stash, eating, grenades, settings and "
                            "profiler.\n\nThe required 'action' argument chooses the operation. Generic actions, "
                            "as in F4VR-CommonFramework mods:",
                    Version::NAME);
            json names = json::array();
            json properties = json::object();
            std::string listenerActions;
            for (const auto& action : actions()) {
                text += std::format("\n- {}: {}", action.name, action.description);
                names.push_back(action.name);
                for (const auto& [name, schema] : action.arguments.items()) {
                    if (!properties.contains(name))
                        properties[name] = schema;
                }
                if (action.runOn == RunOn::Listener)
                    listenerActions += std::format("{}{}", listenerActions.empty() ? "" : ", ", action.name);
            }
            text += std::format("\n{} answer at once, without the game thread. Every other action runs on the game "
                                "thread at ROCK's next frame, and fails after 2s if the game thread does not get there.",
                listenerActions);
            properties["action"] = { { "type", "string" }, { "enum", names }, { "description", "the operation to run" } };
            return dump(json{
                { "description", text },
                { "readOnly", false },
                { "inputSchema",
                    { { "type", "object" }, { "properties", properties }, { "required", json::array({ "action" }) } } },
            });
        }

        std::string runHandler(const Action& action, const json& args)
        {
            try {
                auto result = action.handler(args);
                if (!result.contains("ok"))
                    result["ok"] = true;
                return dump(result);
            } catch (const std::exception& error) {
                return errorJson(error.what());
            }
        }

        // Do not use F4SE's task queue: on FO4VR it runs on worker threads.
        std::string runOnGameThread(std::function<std::string()> fn)
        {
            auto promise = std::make_shared<std::promise<std::string>>();
            auto future = promise->get_future();
            Command command{ std::move(fn), std::move(promise) };

            const auto lastFrame = s_lastFrameBeginMs.load(std::memory_order_acquire);
            if (lastFrame != 0 && steadyMilliseconds() - lastFrame < kFrameStaleAfter.count()) {
                std::scoped_lock lock(s_commandsLock);
                s_commands.push_back(std::move(command));
                s_hasCommands.store(true, std::memory_order_release);
            } else if (const auto* mainThread = DevBenchAPI::GetDevBenchMainThread()) {
                auto queued = std::make_unique<Command>(std::move(command));
                if (!mainThread->RunOnMainThread(&executeQueued, queued.get()))
                    return errorJson("ROCK's frame is not running, and devbench did not queue the action");
                (void)queued.release();
            } else {
                return errorJson("ROCK's frame is not running, and this devbench has no main-thread queue");
            }

            if (future.wait_for(kGameThreadTimeout) != std::future_status::ready) {
                return errorJson(std::format(
                    "the game thread did not run the action within {}ms: it is stalled or paused, or ROCK's frame "
                    "stopped",
                    kGameThreadTimeout.count()));
            }
            return future.get();
        }

        std::string runAtFrameEnd(std::function<std::string()> fn)
        {
            const auto lastFrame = s_lastFrameBeginMs.load(std::memory_order_acquire);
            if (lastFrame == 0 || steadyMilliseconds() - lastFrame >= kFrameStaleAfter.count())
                return errorJson("ROCK's frame is not running (main menu, loading, or FRIK missing)");
            auto promise = std::make_shared<std::promise<std::string>>();
            auto future = promise->get_future();
            {
                std::scoped_lock lock(s_frameEndLock);
                s_frameEndCommands.push_back({ std::move(fn), std::move(promise) });
                s_hasFrameEndCommands.store(true, std::memory_order_release);
            }
            if (future.wait_for(kGameThreadTimeout) != std::future_status::ready) {
                return errorJson(std::format("ROCK's FrameEnd did not run the action within {}ms",
                    kGameThreadTimeout.count()));
            }
            return future.get();
        }

        std::string invoke(const char* argsJson)
        {
            json args;
            try {
                args = argsJson && *argsJson ? json::parse(argsJson) : json::object();
            } catch (const std::exception& error) {
                return errorJson(std::format("bad arguments JSON: {}", error.what()));
            }
            if (!args.is_object())
                return errorJson("the arguments must be a JSON object");

            std::string name;
            try {
                name = argString(args, "action");
            } catch (const std::exception& error) {
                return errorJson(error.what());
            }
            std::string known;
            for (const auto& action : actions())
                known += std::format("{}{}", known.empty() ? "" : "|", action.name);
            if (name.empty())
                return errorJson(std::format("missing 'action' ({})", known));

            const auto all = actions();
            const auto action = std::ranges::find_if(all, [&](const Action& entry) { return name == entry.name; });
            if (action == all.end())
                return errorJson(std::format("unknown action '{}' ({})", name, known));
            if (action->runOn == RunOn::Listener)
                return runHandler(*action, args);
            if (action->runOn == RunOn::FrameEnd)
                return runAtFrameEnd([action = *action, args] { return runHandler(action, args); });
            return runOnGameThread([action = *action, args] { return runHandler(action, args); });
        }

        void toolHandler(void*, const char* argsJson, void* sink, DevBenchAPI::WriteFn write)
        {
            std::string result;
            try {
                result = invoke(argsJson);
            } catch (const std::exception& error) {
                result = errorJson(std::format("the tool failed: {}", error.what()));
            } catch (...) {
                result = errorJson("the tool failed with an unknown exception");
            }
            write(sink, result.c_str());
        }

        void arm()
        {
            if (!s_armed.exchange(true, std::memory_order_relaxed))
                performance_profiler::setDevBenchCollection(true);
        }
    }

    void registerTool()
    {
        if (s_registered.load(std::memory_order_acquire))
            return;
        s_interface = DevBenchAPI::GetDevBenchInterface001();
        if (!s_interface) {
            logger::info("ROCK: devbench is not installed; the '{}' devbench tool is not registered.", kToolName);
            return;
        }
        s_hostBuild = s_interface->GetBuildNumber();
        const auto descriptor = buildDescriptor();
        if (!s_interface->RegisterTool(kToolName, descriptor.c_str(), &toolHandler, nullptr)) {
            logger::warn("ROCK: registering the '{}' devbench tool replaced an existing tool of that name.", kToolName);
        }
        s_registered.store(true, std::memory_order_release);
        logger::info("ROCK: devbench build {}: registered the '{}' tool.", s_hostBuild, kToolName);
        arm();
    }

    void onFrameBegin()
    {
        if (!s_registered.load(std::memory_order_relaxed))
            return;
        s_lastFrameBeginMs.store(steadyMilliseconds(), std::memory_order_release);
        if (!s_hasCommands.load(std::memory_order_acquire))
            return;
        std::vector<Command> commands;
        {
            std::scoped_lock lock(s_commandsLock);
            commands.swap(s_commands);
            s_hasCommands.store(false, std::memory_order_release);
        }
        for (const auto& command : commands)
            execute(command);
    }

    void publishState(RockState&& state)
    {
        if (!isArmed())
            return;
        auto snapshot = std::make_shared<Snapshot>();
        snapshot->frame = ++s_publishedFrames;
        snapshot->publishedAt = std::chrono::steady_clock::now();
        snapshot->state = std::move(state);
        const auto previous = s_snapshot.load();
        const auto& now = snapshot->state;
        if (previous) {
            const auto& before = previous->state;
            if (now.interaction != before.interaction)
                emit(now.interaction ? "interaction.created" : "interaction.destroyed");
            if (now.configFileRevision != before.configFileRevision)
                emit("config.reloaded", [&] { return json{ { "fileRevision", now.configFileRevision } }; });
            for (std::size_t index = 0; index < now.hands.size(); ++index) {
                const auto& hand = now.hands[index];
                const auto& old = before.hands[index];
                const char* side = index == 0 ? "left" : "right";
                const bool holds = hand.heldFormId != 0;
                const bool held = old.heldFormId != 0;
                if (held && hand.heldFormId != old.heldFormId) {
                    emit("hand.release", [&] {
                        return json{ { "hand", side }, { "formId", formIdText(old.heldFormId) }, { "name", old.heldName },
                            { "kind", old.held } };
                    });
                }
                if (holds && hand.heldFormId != old.heldFormId) {
                    emit("hand.grab", [&] {
                        return json{ { "hand", side }, { "formId", formIdText(hand.heldFormId) },
                            { "name", hand.heldName }, { "kind", hand.held } };
                    });
                }
            }
            for (std::size_t slot = 0; slot < now.weapons.size(); ++slot) {
                const auto& weapon = now.weapons[slot];
                const auto& old = before.weapons[slot];
                if (weapon.formId == old.formId)
                    continue;
                if (old.formId) {
                    emit("weapon.unequipped", [&] {
                        return json{ { "slot", slot }, { "formId", formIdText(old.formId) }, { "name", old.name } };
                    });
                }
                if (weapon.formId) {
                    emit("weapon.equipped", [&] {
                        return json{ { "slot", slot }, { "formId", formIdText(weapon.formId) }, { "name", weapon.name },
                            { "firingHand", weapon.hand } };
                    });
                }
            }
        }
        s_snapshot.store(std::move(snapshot));
    }

    void onFrameEnd(PhysicsInteraction* interaction)
    {
        if (!s_hasFrameEndCommands.load(std::memory_order_acquire))
            return;
        std::vector<Command> commands;
        {
            std::scoped_lock lock(s_frameEndLock);
            commands.swap(s_frameEndCommands);
            s_hasFrameEndCommands.store(false, std::memory_order_release);
        }
        s_frameEndInteraction = interaction;
        for (const auto& command : commands)
            execute(command);
        s_frameEndInteraction = nullptr;
    }

    bool isArmed() noexcept { return s_armed.load(std::memory_order_relaxed); }

    namespace internal
    {
        bool canEmit() noexcept { return s_registered.load(std::memory_order_acquire); }

        void emit(std::string_view topic, const nlohmann::json& payload)
        {
            if (topic.empty() || !canEmit())
                return;
            const auto fullTopic = std::format("{}.{}", kToolName, topic);
            const auto body = dump(payload);
            s_interface->EmitEvent(fullTopic.c_str(), body.c_str());
        }
    }
}
