// Saves and loads the HNDS co-save record: which hand holds each equipped
// weapon and each hand's melee reverse grip.
#include "physics-interaction/weapon/equip/WeaponHandSave.h"

#include "physics-interaction/PhysicsLog.h"
#include "physics-interaction/weapon/grip/KnifeReverseGrip.h"
#include "physics-interaction/weapon/native/NativeHandEquipment.h"

#include <F4SE/API.h>
#include <F4SE/Interfaces.h>
#include <RE/Bethesda/TESDataHandler.h>
#include <RE/Bethesda/TESFile.h>
#include <RE/Bethesda/TESForms.h>
#include <RPS/Runtime/SavedForm.h>

#include <Windows.h>
#include <array>
#include <cstdint>

namespace rock::weapon_hand_save
{
    namespace
    {
        namespace saved_forms = RPS::Runtime::SavedForms;
        using FormDirectory = saved_forms::EngineFormDirectory<RE::TESDataHandler, RE::TESForm>;

        constexpr std::uint32_t kUniqueId = 0x524F434B; // 'ROCK'
        constexpr std::uint32_t kRecordType = 0x484E4453; // 'HNDS'
        // Version 2: primary, secondary, right grip and left grip weapons as
        // saved forms (plugin and local ID), then the flags. Version 1 stored
        // raw form IDs, resolved through F4SE.
        constexpr std::uint32_t kRecordVersion = 2;
        constexpr std::uint32_t kRecordVersionRawIds = 1;

        enum Flags : std::uint32_t
        {
            kPrimaryLeft = 1u << 0,
            kPrimaryFiring = 1u << 1,
            kPrimarySupported = 1u << 2,
            kSecondaryLeft = 1u << 3,
            kRightGripReversed = 1u << 4,
            kLeftGripReversed = 1u << 5,
        };

        // The record's forms in their saved order.
        struct Record
        {
            std::array<std::uint32_t, 4> forms{}; // primary, secondary, right grip, left grip
            std::uint32_t flags{};
        };

        // Version 1 layout, still read.
        struct RecordV1
        {
            std::uint32_t primaryForm;
            std::uint32_t secondaryForm;
            std::uint32_t gripForm[2]; // right, left
            std::uint32_t flags;
        };

        static_assert(sizeof(RecordV1) == 20);

        // No exception crosses the F4SE callback boundary.
        template <class Body>
        void guarded(const char* what, Body&& body) noexcept
        {
            try {
                body();
            } catch (...) {
                OutputDebugStringA(what);
            }
        }

        void saveRecord(const F4SE::SerializationInterface* serialization)
        {
            const auto hands = native_hand_equipment::savedHands();
            const auto right = knife_reverse_grip::savedGrip(false);
            const auto left = knife_reverse_grip::savedGrip(true);
            std::uint32_t flags = 0;
            if (hands.primaryLeft)
                flags |= kPrimaryLeft;
            if (hands.primaryFiring)
                flags |= kPrimaryFiring;
            if (hands.primarySupported)
                flags |= kPrimarySupported;
            if (hands.secondaryLeft)
                flags |= kSecondaryLeft;
            if (right.reversed)
                flags |= kRightGripReversed;
            if (left.reversed)
                flags |= kLeftGripReversed;
            const Record record{ { hands.primaryForm, hands.secondaryForm, right.formID, left.formID }, flags };
            auto* handler = RE::TESDataHandler::GetSingleton();
            if (!handler) {
                ROCK_LOG_WARN(Weapon, "Saved weapon hands not written: no data handler");
                return;
            }
            const FormDirectory directory{ *handler };
            const auto write = [&](const void* data, const std::uint32_t bytes) {
                return serialization->WriteRecordData(data, bytes);
            };
            if (!serialization->OpenRecord(kRecordType, kRecordVersion)) {
                ROCK_LOG_WARN(Weapon, "Saved weapon hands not written: the co-save refused the record");
                return;
            }
            for (const auto formID : record.forms) {
                auto saved = saved_forms::save(formID, directory);
                if (!saved) {
                    ROCK_LOG_WARN(Weapon, "Saved weapon hands: form {:08X} names no loaded plugin; saved as none", formID);
                    saved = saved_forms::SavedForm{};
                }
                if (!saved_forms::write(*saved, write)) {
                    ROCK_LOG_WARN(Weapon, "Saved weapon hands not written: the co-save refused a form");
                    return;
                }
            }
            if (!serialization->WriteRecordData(record.flags)) {
                ROCK_LOG_WARN(Weapon, "Saved weapon hands not written: the co-save refused the flags");
                return;
            }
            ROCK_LOG_INFO(Weapon, "Saved weapon hands written version={} primary={:08X} secondary={:08X} grips={:08X}/{:08X}",
                kRecordVersion, record.forms[0], record.forms[1], record.forms[2], record.forms[3]);
        }

        void clear()
        {
            native_hand_equipment::restoreHands({});
            knife_reverse_grip::restoreGrip(false, {});
            knife_reverse_grip::restoreGrip(true, {});
        }

        void onSave(const F4SE::SerializationInterface* serialization)
        {
            guarded("ROCK: saving weapon hands failed\n", [&] { saveRecord(serialization); });
        }

        void onRevert(const F4SE::SerializationInterface*)
        {
            guarded("ROCK: clearing saved weapon hands failed\n", [] { clear(); });
        }

        // A form of a plugin no longer loaded resolves to nothing.
        std::uint32_t resolve(const F4SE::SerializationInterface* serialization, const std::uint32_t formID)
        {
            if (!formID)
                return 0;
            if (const auto resolved = serialization->ResolveFormID(formID))
                return *resolved;
            ROCK_LOG_INFO(Weapon, "Saved weapon hands: form {:08X} no longer resolves", formID);
            return 0;
        }

        // Version 1: raw form IDs, resolved through F4SE as before.
        [[nodiscard]] bool readRawIds(const F4SE::SerializationInterface* serialization, const std::uint32_t length, Record& record)
        {
            RecordV1 old{};
            if (length != sizeof(old) || serialization->ReadRecordData(&old, sizeof(old)) != sizeof(old))
                return false;
            record = { { resolve(serialization, old.primaryForm), resolve(serialization, old.secondaryForm),
                           resolve(serialization, old.gripForm[0]), resolve(serialization, old.gripForm[1]) },
                old.flags };
            return true;
        }

        [[nodiscard]] bool readSavedForms(const F4SE::SerializationInterface* serialization, std::uint32_t length, Record& record)
        {
            auto* handler = RE::TESDataHandler::GetSingleton();
            if (!handler)
                return false;
            const FormDirectory directory{ *handler };
            const auto read = [&](void* data, const std::uint32_t bytes) { return serialization->ReadRecordData(data, bytes); };
            for (auto& formID : record.forms) {
                const auto saved = saved_forms::read(read, length);
                if (!saved)
                    return false;
                const auto resolved = saved_forms::resolve(*saved, directory);
                formID = resolved.formID;
                if (resolved.status != saved_forms::Status::Resolved && resolved.status != saved_forms::Status::None) {
                    ROCK_LOG_INFO(Weapon, "Saved weapon hands: {} {:06X} {}", saved->file, saved->id,
                        saved_forms::statusName(resolved.status));
                }
            }
            return length == sizeof(record.flags) &&
                   serialization->ReadRecordData(&record.flags, sizeof(record.flags)) == sizeof(record.flags);
        }

        void loadRecords(const F4SE::SerializationInterface* serialization)
        {
            std::uint32_t type = 0, version = 0, length = 0;
            while (serialization->GetNextRecordInfo(type, version, length)) {
                if (type != kRecordType)
                    continue;
                Record record{};
                const bool read = version == kRecordVersion          ? readSavedForms(serialization, length, record) :
                                  version == kRecordVersionRawIds ? readRawIds(serialization, length, record) :
                                                                         false;
                if (!read) {
                    ROCK_LOG_WARN(Weapon, "Saved weapon hands unreadable version={} length={}", version, length);
                    continue;
                }
                ROCK_LOG_INFO(Weapon, "Saved weapon hands read version={} primary={:08X} secondary={:08X} grips={:08X}/{:08X}",
                    version, record.forms[0], record.forms[1], record.forms[2], record.forms[3]);
                native_hand_equipment::restoreHands({
                    .primaryForm = record.forms[0],
                    .primaryLeft = (record.flags & kPrimaryLeft) != 0,
                    .primaryFiring = (record.flags & kPrimaryFiring) != 0,
                    .primarySupported = (record.flags & kPrimarySupported) != 0,
                    .secondaryForm = record.forms[1],
                    .secondaryLeft = (record.flags & kSecondaryLeft) != 0,
                });
                knife_reverse_grip::restoreGrip(false, { record.forms[2], (record.flags & kRightGripReversed) != 0 });
                knife_reverse_grip::restoreGrip(true, { record.forms[3], (record.flags & kLeftGripReversed) != 0 });
            }
        }
    }

    namespace
    {
        void onLoad(const F4SE::SerializationInterface* serialization)
        {
            guarded("ROCK: loading weapon hands failed\n", [&] { loadRecords(serialization); });
        }
    }

    bool install() noexcept
    {
        const auto* serialization = F4SE::GetSerializationInterface();
        if (!serialization)
            return false;
        serialization->SetUniqueID(kUniqueId);
        serialization->SetSaveCallback(onSave);
        serialization->SetLoadCallback(onLoad);
        serialization->SetRevertCallback(onRevert);
        return true;
    }
}
