#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include "RE/Bethesda/BSFixedString.h"
#include "RE/Bethesda/MemoryManager.h"

namespace rock::native_subgraph_metadata
{
    // Heap-owned list for FO4VR 1016340 arg 9 (1B96110 allocator; do not pass to scrap dtor 101B590).
    struct List
    {
        struct Record
        {
            RE::BSFixedString name;
            std::uint64_t flags;
            std::uint64_t identifier;
        };

        struct Block
        {
            std::array<std::byte, 0x300> records;
            Block* next;
        };

        Block* head{};
        Block** tail{ &head };
        Block* current{};
        Block* free{};
        Record* write{};
        Record* read{};
        std::uint32_t count{};
        std::uint32_t pad{};
        List() = default;
        List(const List&) = delete;
        List& operator=(const List&) = delete;

        ~List()
        {
            auto* block = head;
            auto* record = read;
            for (std::uint32_t i = 0; i < count; ++i) {
                record->name.~BSFixedString();
                ++record;
                if (block && reinterpret_cast<std::byte*>(record) >= block->records.data() + 0x300) {
                    block = block->next;
                    record = block ? reinterpret_cast<Record*>(block->records.data()) : nullptr;
                }
            }
            while (head) {
                auto* next = head->next;
                RE::free(head);
                head = next;
            }
            while (free) {
                auto* next = free->next;
                RE::free(free);
                free = next;
            }
        }
    };

    static_assert(sizeof(List) == 0x38);
    static_assert(sizeof(List::Record) == 0x18);
    static_assert(sizeof(List::Block) == 0x308);
}
