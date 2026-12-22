#pragma once

// Runs at FrameBegin before FRIK's carry: native unequip orphans left-carried scope rig nodes.
namespace rock::scope_rig_parent_repair
{
    void reattachOrphanedScopeRig() noexcept;
}
