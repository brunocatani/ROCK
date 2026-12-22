#pragma once
#include <ROCK/WeaponParts.h>
#include <span>

namespace RE
{
    class TESObjectREFR;
    class NiAVObject;
}

namespace rock::loose_item_model
{
    namespace contract = api::weaponparts;

    api::Status set(api::OwnerToken owner, std::span<const contract::LooseItemModel> models);
    api::Status clear(api::OwnerToken owner);

    void present(RE::TESObjectREFR* reference, RE::NiAVObject* model) noexcept;

    void refresh(RE::TESObjectREFR* reference) noexcept;

    std::size_t references(std::span<std::uint32_t> output);
    bool presents(std::uint32_t reference);
}
