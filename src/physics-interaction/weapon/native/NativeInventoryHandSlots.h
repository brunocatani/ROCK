#pragma once

namespace RE
{
    class TESObjectREFR;
    class BGSEquipSlot;
}

namespace rock::native_inventory_hand_slots
{
    class Scope
    {
        bool _previous;

    public:
        explicit Scope(const RE::TESObjectREFR* owner) noexcept;
        ~Scope();
        Scope(const Scope&) = delete;
        Scope& operator=(const Scope&) = delete;
    };

    bool install() noexcept;
    [[nodiscard]] bool heldOnRightLeaf(const RE::BGSEquipSlot* slot) noexcept;
    bool ownsNativeUnequipEntry() noexcept;
}
