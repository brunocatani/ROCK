#pragma once

#include <cstdint>

namespace rock
{
    class PhysicsInteraction;

    bool installHavokTimingFixHook();
    void installNativeGrabHook();
    bool validateNativeMeleeSuppressionHookTargets();
    bool installNativeMeleeSuppressionHooks();
    void enforceNativeMeleeVelocityGate(bool forceCheck = false);
    void enforceNativeGrabHapticRuntimeSuppression(bool forceCheck = false);
    void installRefreshManifoldHook();
    void setProcessConstraintsPhysicsInteraction(PhysicsInteraction* instance);

    void advanceNativeRuntimeSettingFrameClock();
}
