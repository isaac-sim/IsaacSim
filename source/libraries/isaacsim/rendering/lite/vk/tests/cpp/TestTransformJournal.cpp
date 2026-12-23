// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "provider/source/transform_journal.h"

#include <doctest/doctest.h>
#include <isaacsim/common/ovstage/TransformJournal.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

namespace
{
struct ProducerJournal
{
    isaacsim::common::ovstage::TransformJournalHeader header;
    std::array<isaacsim::common::ovstage::TransformJournalEntry, 2> entries{};

    ProducerJournal()
    {
        header.generation = 3;
        header.baseOrdinal = 10;
        header.ordinal = 20;
        header.entryCount = entries.size();
        for (size_t index = 0; index < entries.size(); ++index)
        {
            entries[index].primPath = 100 + index;
            for (size_t diagonal = 0; diagonal < 16; diagonal += 5)
            {
                entries[index].worldMatrix[diagonal] = 1;
            }
        }
        entries[1].worldMatrix[12] = 7;
    }

    std::vector<uint8_t> encode() const
    {
        std::vector<uint8_t> bytes(sizeof(header) + sizeof(entries));
        std::memcpy(bytes.data(), &header, sizeof(header));
        std::memcpy(bytes.data() + sizeof(header), entries.data(), sizeof(entries));
        return bytes;
    }
};
}

TEST_SUITE("shared source transform journal")
{
    TEST_CASE("consumer reads the actual producer wire format from unaligned storage")
    {
        const ProducerJournal producer;
        const auto bytes = producer.encode();
        std::vector<uint8_t> unaligned(bytes.size() + 1);
        std::memcpy(unaligned.data() + 1, bytes.data(), bytes.size());
        ovr::source::TransformJournalView view;
        REQUIRE(view.parse({ unaligned.data() + 1, bytes.size() }));
        CHECK(view.header().generation == producer.header.generation);
        CHECK(view.header().ordinal == producer.header.ordinal);
        CHECK(view.size() == producer.entries.size());
        CHECK(view.path(0) == 100);
        CHECK(view.path(1) == 101);
        double world[16];
        REQUIRE(view.world(1, world));
        CHECK(std::memcmp(world, producer.entries[1].worldMatrix, sizeof(world)) == 0);
    }

    TEST_CASE("incompatible headers clear a previously accepted payload")
    {
        const ProducerJournal valid;
        const auto validBytes = valid.encode();
        ovr::source::TransformJournalView view;
        for (size_t variant = 0; variant < 5; ++variant)
        {
            REQUIRE(view.parse({ validBytes.data(), validBytes.size() }));
            ProducerJournal invalid;
            switch (variant)
            {
            case 0:
                invalid.header.magic = 0;
                break;
            case 1:
                ++invalid.header.version;
                break;
            case 2:
                invalid.header.baseOrdinal = invalid.header.ordinal;
                break;
            case 3:
                invalid.header.entryCount = 0;
                break;
            default:
                invalid.header.entryCount = std::numeric_limits<uint64_t>::max();
                break;
            }
            const auto bytes = invalid.encode();
            CHECK_FALSE(view.parse({ bytes.data(), bytes.size() }));
            CHECK(view.size() == 0);
            CHECK(view.header().magic == 0);
            CHECK(view.header().ordinal == 0);
        }
    }

    TEST_CASE("empty, truncated, and trailing payloads are refused without borrowing bytes")
    {
        const ProducerJournal producer;
        auto bytes = producer.encode();
        ovr::source::TransformJournalView view;
        CHECK_FALSE(view.parse({}));
        CHECK_FALSE(view.parse({ bytes.data(), sizeof(producer.header) - 1 }));
        CHECK_FALSE(view.parse({ bytes.data(), sizeof(producer.header) }));
        CHECK_FALSE(view.parse({ bytes.data(), bytes.size() - 1 }));
        bytes.push_back(0);
        CHECK_FALSE(view.parse({ bytes.data(), bytes.size() }));
        CHECK(view.size() == 0);
    }

    TEST_CASE("matrix validation is separate from structural payload validation")
    {
        ProducerJournal producer;
        producer.entries[1].worldMatrix[5] = std::numeric_limits<double>::infinity();
        const auto bytes = producer.encode();
        ovr::source::TransformJournalView view;
        REQUIRE(view.parse({ bytes.data(), bytes.size() }));
        double world[16];
        CHECK(view.world(0, world));
        CHECK_FALSE(view.world(1, world));
        CHECK(std::isinf(world[5]));
    }
}
