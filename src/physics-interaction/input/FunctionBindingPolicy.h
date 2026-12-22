#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "physics-interaction/input/ButtonLayoutPolicy.h"

namespace rock::function_binding_policy
{
    using button_layout_policy::Slot;
    using button_layout_policy::Source;

    enum class Function : std::uint8_t
    {
        Grab,
        Fire,
        SupportTrigger,
        Use,
        Reload,
        Scope,
        Vats,
        Grenade,
        Pipboy,
        Pause,
        StickActions,
        Palm,
        Count,
    };
    inline constexpr std::size_t kFunctionCount = static_cast<std::size_t>(Function::Count);
    inline constexpr std::size_t kSourceCount = static_cast<std::size_t>(Source::Count);

    [[nodiscard]] constexpr std::uint32_t functionBit(Function function) noexcept
    {
        return std::uint32_t{ 1 } << static_cast<unsigned>(function);
    }

    enum class BindingHand : std::uint8_t
    {
        Firing,
        Support,
        Primary,
        Offhand,
        Left,
        Right,
        Each,
    };

    enum class Gesture : std::uint8_t
    {
        Press,
        Tap,
        Hold,
        DoubleTap,
    };

    struct Control
    {
        BindingHand hand{ BindingHand::Primary };
        Source source{ Source::None };
        constexpr bool operator==(const Control&) const = default;
    };

    struct Binding
    {
        Control control{};
        Gesture gesture{ Gesture::Press };
        Control modifier{};

        [[nodiscard]] constexpr bool bound() const noexcept { return control.source != Source::None; }
        [[nodiscard]] constexpr bool chord() const noexcept { return modifier.source != Source::None; }
        constexpr bool operator==(const Binding&) const = default;
    };

    using Bindings = std::array<Binding, kFunctionCount>;

    [[nodiscard]] constexpr Binding homeBinding(Function function) noexcept
    {
        switch (function) {
        case Function::Grab: return { { BindingHand::Each, Source::Grip }, Gesture::Press };
        case Function::Fire: return { { BindingHand::Firing, Source::Trigger }, Gesture::Press };
        case Function::SupportTrigger: return { { BindingHand::Support, Source::Trigger }, Gesture::Press };
        case Function::Use: return { { BindingHand::Primary, Source::LowerFace }, Gesture::Press };
        case Function::Reload: return { { BindingHand::Firing, Source::LowerFace }, Gesture::Tap };
        case Function::Scope: return { { BindingHand::Firing, Source::LowerFace }, Gesture::Hold };
        case Function::Vats: return { { BindingHand::Primary, Source::UpperFace }, Gesture::Tap };
        case Function::Grenade: return { { BindingHand::Primary, Source::UpperFace }, Gesture::Hold };
        case Function::Pipboy: return { { BindingHand::Offhand, Source::UpperFace }, Gesture::Tap };
        case Function::Pause: return { { BindingHand::Offhand, Source::UpperFace }, Gesture::Hold };
        case Function::StickActions: return { { BindingHand::Primary, Source::Stick }, Gesture::Press };
        case Function::Palm: return { { BindingHand::Primary, Source::Stick }, Gesture::Press };
        case Function::Count: break;
        }
        return {};
    }

    [[nodiscard]] constexpr Bindings homeBindings() noexcept
    {
        Bindings bindings{};
        for (std::size_t i = 0; i < kFunctionCount; ++i) bindings[i] = homeBinding(static_cast<Function>(i));
        return bindings;
    }

    [[nodiscard]] constexpr std::string_view functionKey(Function function) noexcept
    {
        switch (function) {
        case Function::Grab: return "Grab";
        case Function::Fire: return "Fire";
        case Function::SupportTrigger: return "SupportTrigger";
        case Function::Use: return "Use";
        case Function::Reload: return "Reload";
        case Function::Scope: return "Scope";
        case Function::Vats: return "Vats";
        case Function::Grenade: return "Grenade";
        case Function::Pipboy: return "Pipboy";
        case Function::Pause: return "Pause";
        case Function::StickActions: return "StickActions";
        case Function::Palm: return "Palm";
        case Function::Count: break;
        }
        return "";
    }

    [[nodiscard]] constexpr Slot slotOf(Source source) noexcept
    {
        switch (source) {
        case Source::Trigger: return Slot::Trigger;
        case Source::Grip: return Slot::Grab;
        case Source::LowerFace: return Slot::LowerFace;
        case Source::UpperFace: return Slot::UpperFace;
        case Source::Stick: return Slot::StickClick;
        default: return Slot::Count;
        }
    }

    [[nodiscard]] constexpr bool followsWeapon(Function function) noexcept
    {
        return function == Function::Fire || function == Function::Reload || function == Function::Scope ||
            function == Function::SupportTrigger;
    }

    [[nodiscard]] constexpr bool isLogicalButton(Source source) noexcept
    {
        return slotOf(source) != Slot::Count;
    }

    [[nodiscard]] constexpr float defaultHoldSeconds(Function function) noexcept
    {
        switch (function) {
        case Function::Scope: return 0.30f;
        case Function::Grenade: return 0.25f;
        default: return 0.35f;
        }
    }

    [[nodiscard]] constexpr std::array<float, kFunctionCount> homeSeconds() noexcept
    {
        std::array<float, kFunctionCount> seconds{};
        for (std::size_t i = 0; i < kFunctionCount; ++i) {
            const auto function = static_cast<Function>(i);
            seconds[i] = homeBinding(function).gesture == Gesture::Hold ? defaultHoldSeconds(function) : 0.0f;
        }
        return seconds;
    }

    [[nodiscard]] constexpr std::optional<BindingHand> parseHand(std::string_view text) noexcept
    {
        using button_layout_policy::tokenEquals;
        if (tokenEquals(text, "firing") || tokenEquals(text, "weapon")) return BindingHand::Firing;
        if (tokenEquals(text, "support")) return BindingHand::Support;
        if (tokenEquals(text, "primary")) return BindingHand::Primary;
        if (tokenEquals(text, "offhand")) return BindingHand::Offhand;
        if (tokenEquals(text, "left")) return BindingHand::Left;
        if (tokenEquals(text, "right")) return BindingHand::Right;
        if (tokenEquals(text, "each") || tokenEquals(text, "both")) return BindingHand::Each;
        return std::nullopt;
    }

    [[nodiscard]] constexpr std::optional<Gesture> parseGesture(std::string_view text) noexcept
    {
        using button_layout_policy::tokenEquals;
        if (tokenEquals(text, "press")) return Gesture::Press;
        if (tokenEquals(text, "tap")) return Gesture::Tap;
        if (tokenEquals(text, "hold")) return Gesture::Hold;
        if (tokenEquals(text, "double") || tokenEquals(text, "doubletap")) return Gesture::DoubleTap;
        return std::nullopt;
    }

    [[nodiscard]] inline std::optional<Binding> parseLegacyBinding(std::string_view text) noexcept
    {
        std::array<std::string_view, 6> tokens{};
        std::size_t count = 0;
        std::size_t i = 0;
        while (i < text.size()) {
            while (i < text.size() && (text[i] == ' ' || text[i] == '\t' || text[i] == ',')) ++i;
            if (i >= text.size()) break;
            std::size_t end = i;
            while (end < text.size() && text[end] != ' ' && text[end] != '\t' && text[end] != ',') ++end;
            if (count == tokens.size()) return std::nullopt;
            tokens[count++] = text.substr(i, end - i);
            i = end;
        }
        if (count == 0) return Binding{};
        if (count == 1) {
            const auto none = button_layout_policy::parseSource(tokens[0]);
            return none && *none == Source::None ? std::optional<Binding>(Binding{}) : std::nullopt;
        }
        if (count < 3) return std::nullopt;
        const auto hand = parseHand(tokens[0]);
        const auto gesture = parseGesture(tokens[1]);
        const auto source = button_layout_policy::parseSource(tokens[2]);
        if (!hand || !gesture || !source || *source == Source::None) return std::nullopt;
        Binding binding{ { *hand, *source }, *gesture };
        if (count > 3) {
            auto first = tokens[3];
            if (first.empty() || first.front() != '+') return std::nullopt;
            first.remove_prefix(1);
            std::string_view modifierHand = first.empty() && count > 4 ? tokens[4] : first;
            std::size_t next = first.empty() ? 5 : 4;
            std::optional<BindingHand> modifierBindingHand = parseHand(modifierHand);
            std::string_view modifierSource;
            if (modifierBindingHand) {
                if (next >= count) return std::nullopt;
                modifierSource = tokens[next++];
            } else {
                modifierBindingHand = *hand;
                modifierSource = modifierHand;
            }
            if (next != count) return std::nullopt;
            const auto parsed = button_layout_policy::parseSource(modifierSource);
            if (!parsed || *parsed == Source::None) return std::nullopt;
            binding.modifier = { *modifierBindingHand, *parsed };
        }
        return binding;
    }

    inline constexpr double kVirtualTapSeconds = 0.08;
    inline constexpr float kDefaultHoldSeconds = 0.35f;
    inline constexpr float kDefaultDoubleTapSeconds = 0.40f;

    [[nodiscard]] constexpr bool exclusiveWhenEligible(Function function) noexcept
    {
        return function == Function::Use;
    }

    struct Context
    {
        bool firingIsLeft{ false };
        bool primaryIsLeft{ false };
        bool bypass{ false };
        std::uint32_t eligible{ ~std::uint32_t{ 0 } };
        double seconds{ 0.0 };
        std::array<float, kFunctionCount> gestureSeconds{};
    };

    struct HandSample
    {
        std::array<bool, kSourceCount> pressed{};
        float triggerAnalog{ 0.0f };
        float gripAnalog{ 0.0f };
    };

    struct HandOutput
    {
        std::array<bool, button_layout_policy::kSlotCount> synthesized{};
        std::array<bool, button_layout_policy::kSlotCount> pressed{};
        std::array<Function, button_layout_policy::kSlotCount> tag{};
        std::uint32_t functions{ 0 };
        float triggerAnalog{ 0.0f };
        float gripAnalog{ 0.0f };
    };

    [[nodiscard]] constexpr bool sideMatches(BindingHand hand, bool isLeft, const Context& context) noexcept
    {
        switch (hand) {
        case BindingHand::Firing: return isLeft == context.firingIsLeft;
        case BindingHand::Support: return isLeft != context.firingIsLeft;
        case BindingHand::Primary: return isLeft == context.primaryIsLeft;
        case BindingHand::Offhand: return isLeft != context.primaryIsLeft;
        case BindingHand::Left: return isLeft;
        case BindingHand::Right: return !isLeft;
        case BindingHand::Each: return true;
        }
        return false;
    }

    class Composer
    {
    public:
        void configure(const Bindings& bindings) noexcept
        {
            _bindings = bindings;
            _identity = bindings == homeBindings();
            reset();
        }

        [[nodiscard]] bool identity() const noexcept { return _identity; }
        [[nodiscard]] const Bindings& bindings() const noexcept { return _bindings; }

        void reset() noexcept
        {
            _controls = {};
            _functions = {};
        }

        [[nodiscard]] std::array<HandOutput, 2> update(const Context& context, const std::array<HandSample, 2>& samples) noexcept
        {
            std::array<HandOutput, 2> output{};
            for (auto& hand : output) hand.tag.fill(Function::Count);
            if (_identity) return output;

            const auto affected = affectedSlots(context);
            for (std::size_t side = 0; side < 2; ++side) {
                const bool isLeft = side == 0;
                for (std::size_t source = 0; source < kSourceCount; ++source) {
                    recognize(context, samples, isLeft, static_cast<Source>(source), affected);
                }
            }
            if (context.bypass) {
                _functions = {};
                return output;
            }
            for (std::size_t side = 0; side < 2; ++side) {
                const bool isLeft = side == 0;
                auto& hand = output[side];
                for (std::size_t slot = 0; slot < button_layout_policy::kSlotCount; ++slot) {
                    if (!affected[side][slot]) continue;
                    hand.synthesized[slot] = true;
                    for (std::size_t f = 0; f < kFunctionCount; ++f) {
                        const auto function = static_cast<Function>(f);
                        const auto home = homeBinding(function).control;
                        if (slotOf(home.source) != static_cast<Slot>(slot) || !sideMatches(home.hand, isLeft, context)) continue;
                        if (!presenting(function, isLeft, context.seconds)) continue;
                        hand.pressed[slot] = true;
                        hand.functions |= functionBit(function);
                        if (hand.tag[slot] == Function::Count) hand.tag[slot] = function;
                        analog(function, isLeft, static_cast<Slot>(slot), context, samples, hand);
                    }
                }
            }
            return output;
        }

    private:
        enum class Phase : std::uint8_t
        {
            Idle,
            Pending,
            WaitingSecond,
            Spent,
            Blocked,
        };

        struct ControlState
        {
            Phase phase{ Phase::Idle };
            bool wasPressed{ false };
            double pressedAt{ 0.0 };
            double releasedAt{ 0.0 };
            std::uint32_t candidates{ 0 };
            std::array<std::uint32_t, 2> activeHeld{};
        };

        struct FunctionState
        {
            std::array<bool, 2> held{};
            std::array<double, 2> tapUntil{ -1.0, -1.0 };
            std::array<Source, 2> source{ Source::None, Source::None };
            std::array<bool, 2> sourceLeft{};
        };

        using AffectedSlots = std::array<std::array<bool, button_layout_policy::kSlotCount>, 2>;

        [[nodiscard]] AffectedSlots affectedSlots(const Context& context) const noexcept
        {
            AffectedSlots affected{};
            const auto mark = [&](const Control& control) {
                const auto slot = slotOf(control.source);
                if (slot == Slot::Count) return;
                for (std::size_t side = 0; side < 2; ++side)
                    if (sideMatches(control.hand, side == 0, context)) affected[side][static_cast<std::size_t>(slot)] = true;
            };
            for (std::size_t f = 0; f < kFunctionCount; ++f) {
                const auto function = static_cast<Function>(f);
                const auto& binding = _bindings[f];
                if (binding == homeBinding(function)) continue;
                mark(homeBinding(function).control);
                if (binding.bound()) mark(binding.control);
                if (binding.chord()) mark(binding.modifier);
            }
            return affected;
        }

        [[nodiscard]] bool recognized(Function function, bool isLeft, const Context& context, const AffectedSlots& affected) const noexcept
        {
            const auto home = homeBinding(function).control;
            for (std::size_t side = 0; side < 2; ++side) {
                if (!sideMatches(home.hand, side == 0, context)) continue;
                const auto slot = slotOf(home.source);
                if (slot != Slot::Count && affected[side][static_cast<std::size_t>(slot)]) {
                    if (home.hand != BindingHand::Each || (side == 0) == isLeft) return true;
                }
            }
            return false;
        }

        [[nodiscard]] static bool modifierHeld(const Binding& binding, bool isLeft, const Context& context,
            const std::array<HandSample, 2>& samples) noexcept
        {
            if (!binding.chord()) return true;
            for (std::size_t side = 0; side < 2; ++side) {
                const bool sideLeft = side == 0;
                const bool same = binding.modifier.hand == BindingHand::Each ? sideLeft == isLeft :
                    sideMatches(binding.modifier.hand, sideLeft, context);
                if (same && samples[side].pressed[static_cast<std::size_t>(binding.modifier.source)]) return true;
            }
            return false;
        }

        [[nodiscard]] bool presenting(Function function, bool isLeft, double seconds) const noexcept
        {
            const auto& state = _functions[static_cast<std::size_t>(function)];
            const std::size_t side = isLeft ? 0 : 1;
            if (homeBinding(function).control.hand == BindingHand::Each)
                return state.held[side] || seconds < state.tapUntil[side];
            return state.held[0] || state.held[1] || seconds < state.tapUntil[0] || seconds < state.tapUntil[1];
        }

        void analog(Function function, bool isLeft, Slot slot, const Context& context, const std::array<HandSample, 2>& samples,
            HandOutput& hand) const noexcept
        {
            const auto& state = _functions[static_cast<std::size_t>(function)];
            std::size_t side = isLeft ? 0 : 1;
            if (homeBinding(function).control.hand != BindingHand::Each && state.source[side] == Source::None)
                side = 1 - side;
            const auto source = state.source[side];
            const auto& sample = samples[state.sourceLeft[side] ? 0 : 1];
            const bool tapping = context.seconds < state.tapUntil[side];
            const float value = tapping ? 1.0f : source == Source::Trigger ? sample.triggerAnalog :
                source == Source::Grip ? sample.gripAnalog : 1.0f;
            if (slot == Slot::Trigger) hand.triggerAnalog = (std::max)(hand.triggerAnalog, value > 0.0f ? value : 1.0f);
            if (slot == Slot::Grab) hand.gripAnalog = (std::max)(hand.gripAnalog, value > 0.0f ? value : 1.0f);
        }

        void activate(Function function, bool isLeft, Source source, bool sourceLeft, bool held, double seconds) noexcept
        {
            auto& state = _functions[static_cast<std::size_t>(function)];
            const std::size_t side = isLeft ? 0 : 1;
            state.source[side] = source;
            state.sourceLeft[side] = sourceLeft;
            if (held) state.held[side] = true;
            else state.tapUntil[side] = seconds + kVirtualTapSeconds;
        }

        void releaseHeld(std::uint32_t functions, bool isLeft) noexcept
        {
            for (std::size_t f = 0; f < kFunctionCount; ++f)
                if (functions & functionBit(static_cast<Function>(f))) _functions[f].held[isLeft ? 0 : 1] = false;
        }

        [[nodiscard]] static bool presentSide(Function function, bool controlLeft) noexcept
        {
            return homeBinding(function).control.hand == BindingHand::Each ? controlLeft : false;
        }

        void recognize(const Context& context, const std::array<HandSample, 2>& samples, bool isLeft, Source source,
            const AffectedSlots& affected) noexcept
        {
            auto& control = _controls[isLeft ? 0 : 1][static_cast<std::size_t>(source)];
            const bool down = samples[isLeft ? 0 : 1].pressed[static_cast<std::size_t>(source)];
            const bool pressEdge = down && !control.wasPressed;
            const bool releaseEdge = !down && control.wasPressed;
            control.wasPressed = down;

            struct Entry
            {
                Function function;
                const Binding* binding;
            };
            std::array<Entry, kFunctionCount> entries{};
            std::size_t count = 0;
            for (std::size_t f = 0; f < kFunctionCount; ++f) {
                const auto function = static_cast<Function>(f);
                const auto& binding = _bindings[f];
                if (!binding.bound() || binding.control.source != source || !sideMatches(binding.control.hand, isLeft, context))
                    continue;
                if (!recognized(function, isLeft, context, affected)) continue;
                entries[count++] = { function, &binding };
            }
            const auto bitsOf = [&](auto predicate) {
                std::uint32_t bits = 0;
                for (std::size_t i = 0; i < count; ++i)
                    if (predicate(entries[i])) bits |= functionBit(entries[i].function);
                return bits;
            };
            std::array<std::uint32_t, 2> entryBitsBySide{};
            for (std::size_t i = 0; i < count; ++i) {
                entryBitsBySide[presentSide(entries[i].function, isLeft)] |= functionBit(entries[i].function);
            }
            const auto releaseAllOwnedHeld = [&] {
                for (std::size_t pSide = 0; pSide < 2; ++pSide) {
                    if (control.activeHeld[pSide]) {
                        releaseHeld(control.activeHeld[pSide], pSide);
                        control.activeHeld[pSide] = 0;
                    }
                }
            };
            const auto releaseEntries = [&] {
                releaseAllOwnedHeld();
                for (std::size_t i = 0; i < count; ++i)
                    releaseHeld(functionBit(entries[i].function), presentSide(entries[i].function, isLeft));
            };

            if (context.bypass || count == 0) {
                releaseEntries();
                control.phase = down ? Phase::Blocked : Phase::Idle;
                control.candidates = 0;
                return;
            }

            for (std::size_t pSide = 0; pSide < 2; ++pSide) {
                const std::uint32_t orphaned = control.activeHeld[pSide] & ~entryBitsBySide[pSide];
                if (orphaned) {
                    releaseHeld(orphaned, pSide);
                    control.activeHeld[pSide] &= ~orphaned;
                }
            }

            if (releaseEdge) releaseEntries();

            const auto gestureBits = [&](Gesture gesture, std::uint32_t within) {
                return bitsOf([&](const Entry& entry) { return entry.binding->gesture == gesture; }) & within;
            };
            const auto fire = [&](std::uint32_t functions, bool held) {
                for (std::size_t i = 0; i < count; ++i) {
                    const auto bit = functionBit(entries[i].function);
                    if (functions & bit) {
                        const auto pSide = presentSide(entries[i].function, isLeft);
                        activate(entries[i].function, pSide, source, isLeft, held, context.seconds);
                        if (held) control.activeHeld[pSide] |= bit;
                    }
                }
            };
            const auto holdThreshold = [&](std::uint32_t holds) {
                float threshold = 1000.0f;
                for (std::size_t i = 0; i < count; ++i)
                    if (holds & functionBit(entries[i].function)) {
                        const float value = context.gestureSeconds[static_cast<std::size_t>(entries[i].function)];
                        threshold = (std::min)(threshold, value > 0.0f ? value : kDefaultHoldSeconds);
                    }
                return threshold;
            };
            const auto doubleWindow = [&](std::uint32_t doubles) {
                float window = 0.0f;
                for (std::size_t i = 0; i < count; ++i)
                    if (doubles & functionBit(entries[i].function)) {
                        const float value = context.gestureSeconds[static_cast<std::size_t>(entries[i].function)];
                        window = (std::max)(window, value > 0.0f ? value : kDefaultDoubleTapSeconds);
                    }
                return window > 0.0f ? window : kDefaultDoubleTapSeconds;
            };

            switch (control.phase) {
            case Phase::Blocked:
            case Phase::Spent:
                if (!down) control.phase = Phase::Idle;
                return;
            case Phase::WaitingSecond: {
                const double window = doubleWindow(gestureBits(Gesture::DoubleTap, control.candidates));
                if (pressEdge && context.seconds - control.releasedAt <= window) {
                    const auto doubles = gestureBits(Gesture::DoubleTap, control.candidates);
                    fire(doubles, true);
                    control.phase = Phase::Spent;
                    control.candidates = 0;
                    return;
                }
                if (context.seconds - control.releasedAt > window || pressEdge) {
                    fire(gestureBits(Gesture::Tap, control.candidates), false);
                    control.phase = Phase::Idle;
                    control.candidates = 0;
                    if (!pressEdge) return;
                    break;
                }
                return;
            }
            case Phase::Pending: {
                const auto holds = gestureBits(Gesture::Hold, control.candidates);
                if (!down) {
                    const auto taps = gestureBits(Gesture::Tap, control.candidates);
                    if (gestureBits(Gesture::DoubleTap, control.candidates)) {
                        control.phase = Phase::WaitingSecond;
                        control.releasedAt = context.seconds;
                    } else {
                        fire(taps, false);
                        control.phase = Phase::Idle;
                        control.candidates = 0;
                    }
                    return;
                }
                if (holds && context.seconds - control.pressedAt >= holdThreshold(holds)) {
                    const float threshold = holdThreshold(holds);
                    std::uint32_t reached = 0;
                    for (std::size_t i = 0; i < count; ++i) {
                        const auto bit = functionBit(entries[i].function);
                        const float value = context.gestureSeconds[static_cast<std::size_t>(entries[i].function)];
                        if ((holds & bit) && (value > 0.0f ? value : kDefaultHoldSeconds) <= threshold) reached |= bit;
                    }
                    fire(reached, true);
                    control.phase = Phase::Spent;
                    control.candidates = 0;
                }
                return;
            }
            case Phase::Idle:
                break;
            }

            if (!pressEdge) return;

            std::uint32_t chords = 0, plain = 0;
            for (std::size_t i = 0; i < count; ++i) {
                const auto bit = functionBit(entries[i].function);
                if ((context.eligible & bit) == 0) continue;
                if (entries[i].binding->chord()) {
                    if (modifierHeld(*entries[i].binding, isLeft, context, samples)) chords |= bit;
                } else {
                    plain |= bit;
                }
            }
            std::uint32_t candidates = chords ? chords : plain;
            for (std::size_t i = 0; i < count; ++i) {
                if ((candidates & functionBit(entries[i].function)) && exclusiveWhenEligible(entries[i].function)) {
                    candidates = functionBit(entries[i].function);
                    break;
                }
            }
            control.pressedAt = context.seconds;
            fire(gestureBits(Gesture::Press, candidates), true);
            const auto taps = gestureBits(Gesture::Tap, candidates);
            const auto holds = gestureBits(Gesture::Hold, candidates);
            const auto doubles = gestureBits(Gesture::DoubleTap, candidates);
            if (taps && !holds && !doubles) {
                fire(taps, false);
                control.phase = Phase::Spent;
                control.candidates = 0;
            } else if (holds || doubles) {
                control.phase = Phase::Pending;
                control.candidates = taps | holds | doubles;
            } else {
                control.phase = Phase::Spent;
                control.candidates = 0;
            }
        }

        Bindings _bindings{ homeBindings() };
        bool _identity{ true };
        std::array<std::array<ControlState, kSourceCount>, 2> _controls{};
        std::array<FunctionState, kFunctionCount> _functions{};
    };
}
