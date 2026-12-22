#include "physics-interaction/weapon/native/NativePipboyHandMarkers.h"

#include <REL/Relocation.h>
#include <Windows.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <string>
#include "RE/Scaleform/GFx/GFx_Player.h"
#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/native/NativeMemory.h"
#include "physics-interaction/weapon/native/NativeHandEquipment.h"
#include <RPS/Runtime/HookChain.h>

namespace rock::native_pipboy_hand_markers
{
    namespace
    {
        // equipState (140C1E9A0): 2 = slot 1, 3/4 = slot 0. White letter inside EquipIcon_mc inherits selection tint.
        constexpr const char* kLetterName = "rockHandLetter";
        constexpr double kLetterColor = 0xFFFFFF;
        constexpr double kLetterScale = 2.0;

        using Value = RE::Scaleform::GFx::Value;

        bool s_installed = false;

        std::atomic<std::uint32_t> s_reports{ 0 };

        enum class Stage : std::uint8_t
        {
            None,
            Menu,
            InventoryPage,
            List,
            VisibleRow,
            EquippedRow,
            HandResolved,
            LetterShown
        };
        constexpr const char* kStageNames[]{ "none", "menu", "inventory-page", "list", "visible-row", "equipped-row",
            "hand-resolved", "letter-shown" };
        Stage s_deepest = Stage::None;

        void reach(Stage stage, std::uint32_t a = 0, std::uint32_t b = 0)
        {
            if (stage <= s_deepest)
                return;
            s_deepest = stage;
            ROCK_LOG_INFO(Weapon, "Pip-Boy hand letters reached stage={} a={} b={}",
                kStageNames[static_cast<int>(stage)], a, b);
        }

        bool isNumeric(const Value& value) { return value.IsNumber() || value.IsInt() || value.IsUInt(); }

        double numeric(const Value& value)
        {
            return value.IsNumber() ? value.GetNumber()
                : value.IsInt()     ? static_cast<double>(value.GetInt())
                : value.IsUInt()    ? static_cast<double>(value.GetUInt())
                                    : 0.0;
        }

        // GFx GetArraySize does not cover AS3 Vectors.
        std::uint32_t lengthOf(const Value& value)
        {
            Value length;
            return value.IsObject() && value.GetMember("length", &length) && isNumeric(length) && numeric(length) > 0
                ? static_cast<std::uint32_t>(numeric(length))
                : 0u;
        }

        bool member(const Value& object, const char* name, Value& out) noexcept
        {
            return object.IsObject() && object.GetMember(name, &out);
        }

        std::string text(const Value& value)
        {
            return value.IsString() && value.GetString() ? value.GetString() : std::string{};
        }

        void showSquare(Value& icon, bool visible)
        {
            Value count;
            if (!member(icon, "numChildren", count) || !isNumeric(count))
                return;
            const auto n = static_cast<int>(numeric(count));
            for (int i = 0; i < n && i < 16; ++i) {
                Value child, name;
                const Value index(static_cast<double>(i));
                if (!icon.Invoke("getChildAt", &child, &index, 1) || !child.IsObject())
                    continue;
                if (member(child, "name", name) && text(name) == kLetterName)
                    continue;
                child.SetMember("visible", Value(visible));
            }
        }

        bool letterField(RE::Scaleform::GFx::Movie* movie, Value& entry, Value& icon, Value& out)
        {
            const Value name(kLetterName);
            if (icon.Invoke("getChildByName", &out, &name, 1) && out.IsObject())
                return true;
            Value bounds, field, format, embed, x, y, w, h;
            if (!icon.Invoke("getBounds", &bounds, &icon, 1) || !member(bounds, "x", x) || !member(bounds, "y", y) ||
                !member(bounds, "width", w) || !member(bounds, "height", h) || !isNumeric(x) || !isNumeric(h) ||
                !member(entry, "textField", field) || !field.IsObject() || !field.Invoke("getTextFormat", &format) ||
                !format.IsObject())
                return false;
            movie->CreateObject(&out, "flash.text.TextField");
            if (!out.IsObject())
                return false;
            const double squareHeight = numeric(h);
            const double size = std::max(8.0, squareHeight * kLetterScale);
            format.SetMember("size", Value(size));
            format.SetMember("bold", Value(true));
            format.SetMember("color", Value(kLetterColor));
            out.SetMember("name", Value(kLetterName));
            if (member(field, "embedFonts", embed))
                out.SetMember("embedFonts", embed);
            out.SetMember("defaultTextFormat", format);
            out.SetMember("selectable", Value(false));
            out.SetMember("mouseEnabled", Value(false));
            out.SetMember("autoSize", Value("left"));
            out.SetMember("text", Value("R"));
            Value fieldWidth, fieldHeight;
            if (member(out, "width", fieldWidth) && member(out, "height", fieldHeight) && isNumeric(fieldWidth) &&
                isNumeric(fieldHeight)) {
                out.SetMember("x", Value(numeric(x) + numeric(w) * 0.5 - numeric(fieldWidth) * 0.5));
                out.SetMember("y", Value(numeric(y) + squareHeight * 0.5 - numeric(fieldHeight) * 0.5));
            }
            if (!icon.Invoke("addChild", nullptr, &out, 1))
                return false;
            if (s_reports.fetch_add(1, std::memory_order_relaxed) < 2)
                ROCK_LOG_INFO(Weapon,
                    "Pip-Boy hand letter created square=({:.1f},{:.1f} {:.1f}x{:.1f}) letterSize={:.1f}", numeric(x),
                    numeric(y), isNumeric(w) ? numeric(w) : 0.0, squareHeight, size);
            return true;
        }

        struct ReportedRow
        {
            std::uint32_t form = 0;
            const char* label = "";
        };

        std::array<ReportedRow, 16> s_reportedRows{};

        void reportRow(std::uint32_t form, int state, int slot, const char* label)
        {
            auto row = std::find_if(s_reportedRows.begin(), s_reportedRows.end(),
                [form](const ReportedRow& r) { return r.form == form; });
            if (row == s_reportedRows.end()) {
                if (!*label)
                    return;
                row = std::find_if(s_reportedRows.begin(), s_reportedRows.end(),
                    [](const ReportedRow& r) { return r.form == 0; });
                if (row == s_reportedRows.end())
                    return;
                row->form = form;
            }
            if (std::string_view{ row->label } == label)
                return;
            ROCK_LOG_INFO(Weapon, "Pip-Boy hand letters row form={:08X} equipState={} slot={} label={} previous={}",
                form, state, slot, *label ? label : "none", *row->label ? row->label : "none");
            row->label = label;
        }

        const char* rowLabel(const Value& data)
        {
            Value equip, form;
            if (!member(data, "formID", form) || !isNumeric(form))
                return "";
            const auto formID = static_cast<std::uint32_t>(numeric(form));
            const int state =
                member(data, "equipState", equip) && isNumeric(equip) ? static_cast<int>(numeric(equip)) : -1;
            const int slot = state == 2 ? 1 : state == 3 || state == 4 ? 0 : -1;
            const char* label = "";
            if (slot >= 0) {
                reach(Stage::EquippedRow);
                bool firing = true, supported = false;
                const auto hand = native_hand_equipment::wornRowHand(formID, slot, firing, supported);
                const bool left = hand == native_hand_equipment::WornHand::Left;
                label = hand == native_hand_equipment::WornHand::None ? ""
                    : supported                                       ? (left ? "LR" : "RL")
                    : firing                                          ? (left ? "L" : "R")
                                                                      : (left ? "OL" : "OR");
            }
            reportRow(formID, state, slot, label);
            return label;
        }

        void setLabel(Value& letter, const char* label)
        {
            Value x, width;
            const bool measured =
                member(letter, "x", x) && member(letter, "width", width) && isNumeric(x) && isNumeric(width);
            const double centre = measured ? numeric(x) + numeric(width) * 0.5 : 0.0;
            letter.SetMember("text", Value(label));
            Value newWidth;
            if (measured && member(letter, "width", newWidth) && isNumeric(newWidth))
                letter.SetMember("x", Value(centre - numeric(newWidth) * 0.5));
        }

        // AS3 GetMember only sees public traits (CurrentPage/numListItems, not PageA/uiNumListItems).
        const char* s_reportedStop = nullptr;

        void stop(const char* step)
        {
            if (s_reportedStop == step)
                return;
            s_reportedStop = step;
            ROCK_LOG_INFO(Weapon, "Pip-Boy hand letters stopped at {} after stage={}", step,
                kStageNames[static_cast<int>(s_deepest)]);
        }

        void updateList(RE::Scaleform::GFx::Movie* movie, Value& list)
        {
            Value entries, count;
            if (!member(list, "entryList", entries) || !entries.IsObject())
                return stop("entryList");
            if (!member(list, "numListItems", count) || !isNumeric(count))
                return stop("numListItems");
            const auto clips = static_cast<int>(numeric(count));
            const auto size = lengthOf(entries);
            reach(Stage::List, size, static_cast<std::uint32_t>(clips));
            for (int c = 0; c < clips && c < 64; ++c) {
                Value clip, visible, index, icon;
                const Value clipIndex(static_cast<double>(c));
                if (!list.Invoke("GetClipByIndex", &clip, &clipIndex, 1) || !clip.IsObject() ||
                    !member(clip, "EquipIcon_mc", icon) || !icon.IsObject())
                    continue;
                const char* hand = "";
                if (member(clip, "visible", visible) && visible.IsBoolean() && visible.GetBoolean() &&
                    member(clip, "itemIndex", index) && isNumeric(index) && numeric(index) >= 0 &&
                    numeric(index) < size) {
                    reach(Stage::VisibleRow, static_cast<std::uint32_t>(c));
                    Value data;
                    const auto key = std::to_string(static_cast<std::uint32_t>(numeric(index)));
                    if (entries.GetMember(key.c_str(), &data) && data.IsObject()) {
                        hand = rowLabel(data);
                        if (*hand)
                            reach(Stage::HandResolved);
                    }
                }
                Value letter;
                const Value name(kLetterName);
                const bool exists = icon.Invoke("getChildByName", &letter, &name, 1) && letter.IsObject();
                if (!*hand) {
                    if (!exists)
                        continue;
                    letter.SetMember("visible", Value(false));
                    showSquare(icon, true);
                    continue;
                }
                if (!exists && !letterField(movie, clip, icon, letter))
                    continue;
                Value current;
                if (!member(letter, "text", current) || text(current) != hand)
                    setLabel(letter, hand);
                letter.SetMember("visible", Value(true));
                showSquare(icon, false);
                reach(Stage::LetterShown);
            }
        }

        void updateMovie(RE::Scaleform::GFx::Movie* movie)
        {
            Value menu, page, list, doll;
            if (!movie->GetVariable(&menu, "root.Menu_mc") || !menu.IsObject())
                return stop("root.Menu_mc");
            reach(Stage::Menu);
            if (!member(menu, "CurrentPage", page) || !page.IsObject())
                return stop("CurrentPage");
            if (!member(page, "PaperDoll_mc", doll) || !doll.IsObject())
                return;
            if (!member(page, "List_mc", list) || !list.IsObject())
                return stop("List_mc");
            reach(Stage::InventoryPage);
            updateList(movie, list);
        }

        // PipboyMenu::AdvanceMovie (vtable 0x2D58418 slot 4 = 0xBA09D0, movie at menu+0x40).
        constexpr std::uintptr_t kAdvanceSlot = 0x2D58438;
        constexpr std::uintptr_t kAdvanceOriginal = 0xBA09D0;
        constexpr std::ptrdiff_t kMenuMovieOffset = 0x40;
        using Advance = void (*)(void*, float, std::uint64_t);
        Advance s_advance = nullptr;
        void* s_lastMovie = nullptr;

        void refresh(RE::Scaleform::GFx::Movie* movie, const char* source)
        {
            if (movie != s_lastMovie) {
                s_lastMovie = movie;
                s_deepest = Stage::None;
                s_reportedStop = nullptr;
                s_reportedRows = {};
                ROCK_LOG_INFO(Weapon, "Pip-Boy hand letters first refresh movie={:#x} source={}",
                    reinterpret_cast<std::uintptr_t>(movie), source);
            }
            updateMovie(movie);
        }

        void advanceMovie(void* menu, float delta, std::uint64_t time)
        {
            s_advance(menu, delta, time);
            try {
                RE::Scaleform::GFx::Movie* movie = nullptr;
                if (!native_memory::tryReadField(menu, kMenuMovieOffset, movie) || !movie)
                    return;
                refresh(movie, "advance");
            } catch (...) {
                OutputDebugStringA("ROCK: Pip-Boy hand letters failed\n");
            }
        }
    }

    void onPipboyCodeCall(void* menu) noexcept
    {
        if (!s_installed)
            return;
        try {
            RE::Scaleform::GFx::Movie* movie = nullptr;
            if (native_memory::tryReadField(menu, kMenuMovieOffset, movie) && movie)
                refresh(movie, "code-call");
        } catch (...) {
            OutputDebugStringA("ROCK: Pip-Boy hand letters failed\n");
        }
    }

    bool install() noexcept
    {
        const auto slot = REL::Offset(kAdvanceSlot).address();
        const auto resolved = RPS::Runtime::HookChain::resolveSlot(slot, REL::Offset(kAdvanceOriginal).address());
        const std::uintptr_t current = resolved.callee;
        if (resolved.foreign())
            ROCK_LOG_INFO(Weapon, "PipboyMenu advance slot already replaced by {}; ROCK calls through it",
                resolved.owner);
        if (!resolved ||
            !RPS::Runtime::HookChain::resolveCall(REL::Offset(0xBA0A95).address(), REL::Offset(0x2198D40).address())) {
            ROCK_LOG_WARN(Weapon, "Pip-Boy hand letters unavailable: PipboyMenu advance slot differs");
            return false;
        }
        s_advance = reinterpret_cast<Advance>(current);
        REL::safe_write(slot, reinterpret_cast<std::uintptr_t>(&advanceMovie));
        s_installed = true;
        ROCK_LOG_INFO(Weapon, "Pip-Boy hand markers installed");
        return true;
    }
}
