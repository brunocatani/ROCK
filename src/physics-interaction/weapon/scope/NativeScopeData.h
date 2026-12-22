#pragma once

#include <cstdint>

namespace rock::native_scope_data
{
    using ManualScopeQuery = bool (*)(const void* weaponIdentity, const void* instanceIdentity) noexcept;
    [[nodiscard]] bool install(ManualScopeQuery query);
    void beginGameFrame();
    void setEnabled(bool enabled);
    void restoreNativeHousing();
    [[nodiscard]] bool configureManual(void* worldScope, std::uint32_t overlay);
    void setSecondaryTarget(bool active, std::uint32_t overlay, float magnification);
    void reportDiagnostics();
}
