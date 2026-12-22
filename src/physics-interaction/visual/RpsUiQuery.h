#pragma once

#include "api/OutdatedConsumers.h"

#include <RPS_UI_Framework/Client.h>

#include <Windows.h>

namespace rock::rps_ui
{
    [[nodiscard]] inline rpsui::api::QueryInterfaceV1 query() noexcept
    {
        const auto module = GetModuleHandleW(rpsui::api::kModuleName);
        if (!module)
            return nullptr;
        const auto function = reinterpret_cast<rpsui::api::QueryInterfaceV1>(
            GetProcAddress(module, rpsui::api::kQueryExportName));
        if (!function)
            rock::api::discovery::noteRpsUiWithoutDiscovery();
        return function;
    }

    class BindGate
    {
    public:
        [[nodiscard]] rpsui::api::QueryInterfaceV1 due() noexcept
        {
            if (_absent || (_retryAtMilliseconds != 0 && GetTickCount64() < _retryAtMilliseconds))
                return nullptr;
            _retryAtMilliseconds = 0;
            if (!_query) {
                _query = query();
                _absent = !_query;
            }
            return _query;
        }

        [[nodiscard]] bool absent() const noexcept { return _absent; }

        void refused() noexcept { _retryAtMilliseconds = GetTickCount64() + kRefusalPauseMilliseconds; }

    private:
        static constexpr ULONGLONG kRefusalPauseMilliseconds = 1000;

        rpsui::api::QueryInterfaceV1 _query{ nullptr };
        ULONGLONG _retryAtMilliseconds{ 0 };
        bool _absent{ false };
    };
}
