// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <isaacsim/common/ovstage/ReadColumn.hpp>

#include <array>
#include <cstddef>

TEST_SUITE("isaacsim.common.ovstage")
{
    TEST_CASE("A single-attribute read group yields its column only when it holds exactly one")
    {
        std::array<ovstage_read_column_t, 2> columns{};
        columns[0].ordinal = 7;
        ovstage_read_group_t group{};
        group.prims.count = 3;
        group.columns = columns.data();
        for (const size_t count : { size_t{ 0 }, size_t{ 2 } })
        {
            CAPTURE(count);
            group.column_count = count;
            CHECK_FALSE(isaacsim::common::ovstage::singleColumnView(group).has_value());
        }
        group.column_count = 1;
        const auto column = isaacsim::common::ovstage::singleColumnView(group);
        REQUIRE(column.has_value());
        CHECK(column->ordinal == 7);
        CHECK(column->prims.count == 3);
        group.columns = nullptr;
        CHECK_FALSE(isaacsim::common::ovstage::singleColumnView(group).has_value());
    }
}
