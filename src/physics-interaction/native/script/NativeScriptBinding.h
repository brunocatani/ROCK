#pragma once

#include "RE/Bethesda/BSScript/Object.h"
#include "RE/Bethesda/BSTSmartPointer.h"

namespace RE
{
    class TESObjectREFR;

    namespace BSScript
    {
        class IVirtualMachine;
    }
}

namespace rock::native_script_binding
{
    struct BoundScript
    {
        RE::BSScript::IVirtualMachine* vm = nullptr;
        RE::BSTSmartPointer<RE::BSScript::Object> script{};
        const char* failedStage = nullptr;
    };

    [[nodiscard]] BoundScript findBoundScript(RE::TESObjectREFR* ref, const char* scriptName);

    [[nodiscard]] bool readBoolProperty(const BoundScript& bound, const char* propertyName, bool& value,
        const char*& failedStage);
}
