#pragma once

#include <vector>

#include "setup-wizard/SetupWizardPanel.h"

namespace rock::setup_wizard::settings
{
    [[nodiscard]] SessionStart read();

    void write(const std::vector<SettingWrite>& writes, FinishResult& result);
}
