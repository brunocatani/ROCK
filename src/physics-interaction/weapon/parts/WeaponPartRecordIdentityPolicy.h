#pragma once

#include <cstdint>
#include <string_view>

#include "physics-interaction/weapon/classification/WeaponSemantics.h"
#include "physics-interaction/weapon/classification/WeaponTypes.h"

namespace rock::weapon_part_record_identity_policy
{
    enum class StructureAnchor : std::uint8_t
    {
        None = 0,
        SlotMagazine,
        SlotBarrel,
        SlotMuzzle,
        SlotSight,
        SlotRearFurniture,
        SlotPistolGrip,
        SlotHandguard,
        SlotBipod,
        SlotReceiver,
        RigBolt,
        RigMagazineDisplay,
    };

    inline constexpr std::uint32_t kAttachPointMagazine = 0x0005D4D7;
    inline constexpr std::uint32_t kAttachPointBarrel = 0x0002249D;
    inline constexpr std::uint32_t kAttachPointMuzzle = 0x0002249C;
    inline constexpr std::uint32_t kAttachPointSight = 0x00022499;
    inline constexpr std::uint32_t kAttachPointGripStock = 0x0002249F;
    inline constexpr std::uint32_t kAttachPointReceiver = 0x00024004;

    [[nodiscard]] inline constexpr StructureAnchor resolveStructureAnchor(std::string_view nodeName)
    {
        if (nodeName == "P-Mag") {
            return StructureAnchor::SlotMagazine;
        }
        if (nodeName == "P-Barrel") {
            return StructureAnchor::SlotBarrel;
        }
        if (nodeName == "P-Muzzle" || nodeName == "P-Compensator" || nodeName == "P-Suppressor") {
            return StructureAnchor::SlotMuzzle;
        }
        if (nodeName == "P-Scope" || nodeName == "P-Sights") {
            return StructureAnchor::SlotSight;
        }
        if (nodeName == "P-Grip" || nodeName == "P-Stock") {
            return StructureAnchor::SlotRearFurniture;
        }
        if (nodeName == "P-PGrip") {
            return StructureAnchor::SlotPistolGrip;
        }
        if (nodeName == "P-Handguard" || nodeName == "P-HandguardU") {
            return StructureAnchor::SlotHandguard;
        }
        if (nodeName == "P-Bipod" ||
            (nodeName.starts_with("P-") &&
                (nodeName.find("Bipod") != std::string_view::npos || nodeName.find("bipod") != std::string_view::npos ||
                    nodeName.find("BIPOD") != std::string_view::npos))) {
            return StructureAnchor::SlotBipod;
        }
        if (nodeName == "P-Receiver") {
            return StructureAnchor::SlotReceiver;
        }
        if (nodeName == "WeaponBolt") {
            return StructureAnchor::RigBolt;
        }
        if (nodeName == "WeaponMagazine" || nodeName.starts_with("WeaponMagazineChild")) {
            return StructureAnchor::RigMagazineDisplay;
        }
        return StructureAnchor::None;
    }

    [[nodiscard]] inline constexpr std::uint32_t attachPointFormIdForAnchor(StructureAnchor anchor)
    {
        switch (anchor) {
        case StructureAnchor::SlotMagazine:
            return kAttachPointMagazine;
        case StructureAnchor::SlotBarrel:
            return kAttachPointBarrel;
        case StructureAnchor::SlotMuzzle:
            return kAttachPointMuzzle;
        case StructureAnchor::SlotSight:
            return kAttachPointSight;
        case StructureAnchor::SlotRearFurniture:
            return kAttachPointGripStock;
        case StructureAnchor::SlotReceiver:
            return kAttachPointReceiver;
        case StructureAnchor::SlotPistolGrip:
        case StructureAnchor::SlotHandguard:
        case StructureAnchor::SlotBipod:
        default:
            return 0;
        }
    }

    [[nodiscard]] inline constexpr StructureAnchor chooseStructureAnchor(StructureAnchor slotAnchor,
        StructureAnchor rigAnchor) noexcept
    {
        if (slotAnchor == StructureAnchor::None) {
            return rigAnchor;
        }
        if (slotAnchor == StructureAnchor::SlotReceiver && rigAnchor != StructureAnchor::None) {
            return rigAnchor;
        }
        return slotAnchor;
    }

    [[nodiscard]] inline WeaponPartKind partKindForAnchor(StructureAnchor anchor)
    {
        switch (anchor) {
        case StructureAnchor::SlotMagazine:
            return WeaponPartKind::Magazine;
        case StructureAnchor::SlotBarrel:
            return WeaponPartKind::Barrel;
        case StructureAnchor::SlotMuzzle:
            return WeaponPartKind::MuzzleDevice;
        case StructureAnchor::SlotSight:
            return WeaponPartKind::Sight;
        case StructureAnchor::SlotRearFurniture:
            return WeaponPartKind::Stock;
        case StructureAnchor::SlotPistolGrip:
            return WeaponPartKind::Grip;
        case StructureAnchor::SlotHandguard:
            return WeaponPartKind::Handguard;
        case StructureAnchor::SlotBipod:
            return WeaponPartKind::Bipod;
        case StructureAnchor::SlotReceiver:
            return WeaponPartKind::Receiver;
        case StructureAnchor::RigBolt:
            return WeaponPartKind::Bolt;
        case StructureAnchor::RigMagazineDisplay:
            return WeaponPartKind::CosmeticAmmo;
        case StructureAnchor::None:
        default:
            return WeaponPartKind::Other;
        }
    }

    [[nodiscard]] inline constexpr bool isAmmoPieceKind(WeaponPartKind kind) noexcept
    {
        return kind == WeaponPartKind::Shell || kind == WeaponPartKind::Round || kind == WeaponPartKind::LaserCell ||
            kind == WeaponPartKind::CosmeticAmmo;
    }

    [[nodiscard]] inline constexpr bool anchorOverridesName(StructureAnchor anchor, WeaponPartKind namePartKind,
        bool nameHasActionRole, bool nameGameplayCritical)
    {
        switch (anchor) {
        case StructureAnchor::SlotMagazine:
            return !nameHasActionRole && !isAmmoPieceKind(namePartKind);
        case StructureAnchor::SlotBarrel:
        case StructureAnchor::SlotMuzzle:
        case StructureAnchor::SlotSight:
        case StructureAnchor::SlotRearFurniture:
        case StructureAnchor::SlotPistolGrip:
        case StructureAnchor::SlotHandguard:
            return !nameHasActionRole;
        case StructureAnchor::SlotBipod:
            return true;
        case StructureAnchor::SlotReceiver:
        case StructureAnchor::RigBolt:
        case StructureAnchor::RigMagazineDisplay:
            return !nameGameplayCritical;
        case StructureAnchor::None:
        default:
            return false;
        }
    }

    [[nodiscard]] inline WeaponPartClassification applyStructureAnchor(const WeaponPartClassification& nameResult,
        StructureAnchor anchor)
    {
        if (!anchorOverridesName(anchor, nameResult.partKind, nameResult.actionRole != WeaponActionRole::None,
                nameResult.gameplayCritical)) {
            return nameResult;
        }

        WeaponPartClassification result = classifyWeaponPartKind(partKindForAnchor(anchor));
        result.classificationSource =
            (anchor == StructureAnchor::RigBolt || anchor == StructureAnchor::RigMagazineDisplay)
            ? WeaponPartClassificationSource::RigAnchor
            : WeaponPartClassificationSource::SlotAnchor;
        result.attachPointFormId = attachPointFormIdForAnchor(anchor);
        return result;
    }
}
