// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "../../src/PublishedColumns.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
using isaacsim::context::local::details::packField;

using DofCounts = std::map<std::string, int64_t>;
using Excluded = std::set<std::pair<std::string, std::string>>;

/** @brief A published column as the publisher packed it before it passed whole reads through: paths and values. */
using Packed = std::pair<std::vector<std::string>, interfaces::Values>;

/** @brief The columns of one field as the publisher packed them before: copied through float vectors, row by row. */
std::vector<Packed> packAsBefore(const std::string& field,
                                 const std::vector<std::string>& paths,
                                 const array::Array& data,
                                 const DofCounts& dofCounts,
                                 const Excluded& excluded)
{
    const auto width = data.shape()[1];
    const auto numbers = data.toDtype(array::Dtype::Float32()).flatten().get<std::vector<float>>();
    std::map<int64_t, std::pair<std::vector<std::string>, std::vector<float>>> byWidth;
    for (size_t row = 0; row < paths.size(); ++row)
    {
        const auto& path = paths[row];
        const auto rowWidth = interfaces::details::isDofOutputName(field) ? std::min(dofCounts.at(path), width) : width;
        if (rowWidth <= 0 || excluded.count({ field, path }))
        {
            continue;
        }
        auto& column = byWidth[rowWidth];
        column.first.push_back(path);
        const auto first = numbers.begin() + static_cast<std::ptrdiff_t>(row * static_cast<size_t>(width));
        column.second.insert(column.second.end(), first, first + rowWidth);
    }
    std::vector<Packed> packed;
    for (const auto& [rowWidth, column] : byWidth)
    {
        interfaces::Values values(
            array::Array(column.second).reshape(array::Shape({ static_cast<int64_t>(column.first.size()), rowWidth })));
        const auto type = interfaces::details::physicsRowType(field);
        values.setTypeName(type.empty() ? std::string("float[]") : std::string(type));
        packed.emplace_back(column.first, std::move(values));
    }
    return packed;
}

/** @brief The bytes of a numeric value, in row-major order. */
std::vector<unsigned char> bytesOf(const interfaces::Values& values)
{
    const auto numbers = std::get<array::Array>(values.getStorage()).contiguous();
    const auto* first = static_cast<const unsigned char*>(numbers.data());
    return { first, first + numbers.nbytes() };
}

/** @brief Checks that packField() publishes what the publisher published before: paths, dtype, shape, type, bytes. */
void checkAsBefore(const std::string& field,
                   const std::vector<std::string>& paths,
                   const array::Array& data,
                   const DofCounts& dofCounts = {},
                   const Excluded& excluded = {})
{
    const auto before = packAsBefore(field, paths, data, dofCounts, excluded);
    const auto columns = packField(field, paths, data, dofCounts, excluded);
    REQUIRE_EQ(columns.size(), before.size());
    for (size_t index = 0; index < columns.size(); ++index)
    {
        CAPTURE(index);
        const auto values = columns[index].toValues();
        const auto& expected = before[index].second;
        CHECK_EQ(columns[index].field, field);
        CHECK_EQ(columns[index].paths, before[index].first);
        CHECK_EQ(values.getTypeName(), expected.getTypeName());
        const auto& numbers = std::get<array::Array>(values.getStorage());
        const auto& expectedNumbers = std::get<array::Array>(expected.getStorage());
        CHECK_EQ(numbers.dtype(), expectedNumbers.dtype());
        CHECK_EQ(numbers.shape(), expectedNumbers.shape());
        CHECK_EQ(bytesOf(values), bytesOf(expected));
    }
}

/** @brief A float32 tensor of @p rows rows of @p width distinct values. */
array::Array makeRows(int64_t rows, int64_t width, float offset = 0.f)
{
    std::vector<float> numbers(static_cast<size_t>(rows * width));
    for (size_t index = 0; index < numbers.size(); ++index)
    {
        numbers[index] = offset + 0.25f * static_cast<float>(index) + 1.f / 3.f;
    }
    return array::Array(numbers).reshape(array::Shape({ rows, width }));
}

const std::vector<std::string> g_kBodies{ "/World/B", "/World/A", "/World/C" };

} // namespace

TEST_SUITE("PublishedColumns")
{
    TEST_CASE("A whole float32 read is published as it was read, without a copy")
    {
        const auto velocities = makeRows(3, 3);
        checkAsBefore("physics:velocity", g_kBodies, velocities);
        const auto columns = packField("physics:velocity", g_kBodies, velocities, {}, {});
        REQUIRE_EQ(columns.size(), 1u);
        CHECK_EQ(columns.front().numbers.data(), velocities.data());
        // So is a DOF read whose articulations all have the read's width.
        const DofCounts full{ { "/World/B", 3 }, { "/World/A", 3 }, { "/World/C", 3 } };
        checkAsBefore("articulation:dof-positions", g_kBodies, velocities, full);
        const auto dofs = packField("articulation:dof-positions", g_kBodies, velocities, full, {});
        REQUIRE_EQ(dofs.size(), 1u);
        CHECK_EQ(dofs.front().numbers.data(), velocities.data());
    }

    TEST_CASE("DOF rows keep their articulation's DOFs, one column per width, in increasing width")
    {
        const std::vector<std::string> articulations{ "/Arm", "/Hand", "/Base", "/Leg", "/Static" };
        const auto positions = makeRows(5, 4);
        // The widest articulation's count pads every row; one has no DOFs, and another as many as the padded width.
        const DofCounts counts{ { "/Arm", 4 }, { "/Hand", 2 }, { "/Base", 4 }, { "/Leg", 1 }, { "/Static", 0 } };
        for (const std::string field :
             { "articulation:dof-positions", "articulation:dof-velocities", "articulation:dof-projected-joint-forces" })
        {
            CAPTURE(field);
            checkAsBefore(field, articulations, positions, counts);
            CHECK_EQ(packField(field, articulations, positions, counts, {}).size(), 3u);
        }
        // Rows of a field that is not a DOF output keep their width whatever the articulation's count.
        checkAsBefore("articulation:root-velocities", articulations, makeRows(5, 6), counts);
    }

    TEST_CASE("DOF rows of equal width narrower than the read are compacted")
    {
        const std::vector<std::string> articulations{ "/Arm", "/Hand" };
        const auto positions = makeRows(2, 4);
        const DofCounts counts{ { "/Arm", 2 }, { "/Hand", 2 } };
        checkAsBefore("articulation:dof-positions", articulations, positions, counts);
        const auto columns = packField("articulation:dof-positions", articulations, positions, counts, {});
        REQUIRE_EQ(columns.size(), 1u);
        CHECK_EQ(columns.front().numbers.shape(), array::Shape({ 2, 2 }));
    }

    TEST_CASE("Excluded rows are left out of their field only")
    {
        const auto velocities = makeRows(3, 3);
        const Excluded excluded{ { "physics:velocity", "/World/A" }, { "physics:angularVelocity", "/World/C" } };
        checkAsBefore("physics:velocity", g_kBodies, velocities, {}, excluded);
        checkAsBefore("physics:angularVelocity", g_kBodies, velocities, {}, excluded);
        const auto counts = DofCounts{ { "/World/B", 3 }, { "/World/A", 1 }, { "/World/C", 3 } };
        checkAsBefore("articulation:dof-positions", g_kBodies, velocities, counts,
                      { { "articulation:dof-positions", "/World/B" } });
        // Every row excluded publishes nothing.
        CHECK_UNARY(
            packField("physics:velocity", { "/World/A" }, makeRows(1, 3), {}, { { "physics:velocity", "/World/A" } })
                .empty());
    }

    TEST_CASE("A strided read is published compacted")
    {
        // The linear part of packed velocities, as the engine read gives physics:velocity.
        const auto packed = makeRows(3, 6);
        const auto linear = packed.at({ array::slice(), array::slice(0, 3) });
        REQUIRE_FALSE(linear.isContiguous());
        checkAsBefore("physics:velocity", g_kBodies, linear);
        // And a strided DOF read of mixed widths.
        checkAsBefore("articulation:dof-positions", g_kBodies, packed.at({ array::slice(), array::slice(1, 5) }),
                      { { "/World/B", 4 }, { "/World/A", 2 }, { "/World/C", 3 } });
    }

    TEST_CASE("Strided reads keep their values whether whole, filtered or one row")
    {
        const auto packed = makeRows(6, 6);
        const Excluded excludeA{ { "physics:velocity", "/World/A" } };
        // The linear part of one body's packed velocities, as PhysX reads physics:velocity for one body.
        const auto single = makeRows(1, 6).at({ array::slice(), array::slice(0, 3) });
        checkAsBefore("physics:velocity", { "/World/A" }, single);
        checkAsBefore("physics:velocity", { "/World/A" }, single, {}, excludeA);
        // Every second row, then every second row of a column slice: strided rows and columns.
        const auto rows = packed.at({ array::slice(0, 6, 2), array::slice() }).at({ array::slice(), array::slice(1, 4) });
        REQUIRE_FALSE(rows.isContiguous());
        checkAsBefore("physics:velocity", g_kBodies, rows);
        checkAsBefore("physics:velocity", g_kBodies, rows, {}, excludeA);
        checkAsBefore("articulation:dof-velocities", g_kBodies, rows,
                      { { "/World/B", 3 }, { "/World/A", 1 }, { "/World/C", 2 } });
        // A float64 read of strided rows and columns, whole and filtered.
        const auto doubles = packed.toDtype(array::Dtype::Float64()) * 1.1;
        const auto strided = doubles.at({ array::slice(1, 6, 2), array::slice(3, 6) });
        checkAsBefore("physics:angularVelocity", g_kBodies, strided);
        checkAsBefore("physics:velocity", g_kBodies, strided, {}, excludeA);
        // Every second column, float32 and float64, filtered.
        const auto columns = packed.at({ array::slice(0, 3), array::slice(0, 6, 2) });
        checkAsBefore("physics:velocity", g_kBodies, columns, {}, excludeA);
        checkAsBefore(
            "physics:velocity", g_kBodies, doubles.at({ array::slice(0, 3), array::slice(0, 6, 2) }), {}, excludeA);
    }

    TEST_CASE("A read of another element type is published as float32")
    {
        const auto integers = makeRows(3, 3).toDtype(array::Dtype::Int32());
        checkAsBefore("physics:velocity", g_kBodies, integers);
        checkAsBefore("physics:velocity", g_kBodies, integers, {}, { { "physics:velocity", "/World/C" } });
        checkAsBefore("articulation:dof-positions", g_kBodies, integers,
                      { { "/World/B", 2 }, { "/World/A", 3 }, { "/World/C", 1 } });
    }

    TEST_CASE("A float64 read is published as float32")
    {
        const auto velocities = makeRows(3, 3).toDtype(array::Dtype::Float64()) * 1.1;
        REQUIRE_EQ(velocities.dtype(), array::Dtype::Float64());
        checkAsBefore("physics:angularVelocity", g_kBodies, velocities);
        checkAsBefore("articulation:dof-velocities", g_kBodies, velocities,
                      { { "/World/B", 3 }, { "/World/A", 2 }, { "/World/C", 3 } });
    }

    TEST_CASE("No rows publish nothing")
    {
        CHECK_UNARY(packField("physics:velocity", {}, makeRows(0, 3), {}, {}).empty());
        checkAsBefore("physics:velocity", {}, makeRows(0, 3));
        checkAsBefore("physics:velocity", g_kBodies, makeRows(3, 0));
    }

    TEST_CASE("The row of one prim and the rows without some are those of the column")
    {
        const auto columns = packField("physics:velocity", g_kBodies, makeRows(3, 3), {}, {});
        REQUIRE_EQ(columns.size(), 1u);
        const auto& column = columns.front();
        const auto single = column.row(1);
        CHECK_EQ(single.paths, std::vector<std::string>{ "/World/A" });
        CHECK_EQ(single.numbers.flatten().get<std::vector<float>>(),
                 makeRows(3, 3).at(1).flatten().get<std::vector<float>>());
        const auto rest = column.without({ false, true, false });
        CHECK_EQ(rest.paths, std::vector<std::string>{ "/World/B", "/World/C" });
        CHECK_EQ(rest.numbers.shape(), array::Shape({ 2, 3 }));
        checkAsBefore("physics:velocity", rest.paths, rest.numbers);
        CHECK_EQ(bytesOf(rest.toValues()), bytesOf(packAsBefore("physics:velocity", g_kBodies, makeRows(3, 3), {},
                                                                { { "physics:velocity", "/World/A" } })
                                                       .front()
                                                       .second));
    }

    TEST_CASE("A stored row keeps its values when the engine changes the read's buffer afterwards")
    {
        auto context = isaacsim::context::local::makeLocalContext();
        REQUIRE_UNARY(context->create().hasValue());
        for (const auto& path : { "/World", "/World/B", "/World/A", "/World/C" })
        {
            REQUIRE_UNARY(context->definePrim(interfaces::Paths(std::vector<std::string>{ path }), "Xform").hasValue());
        }
        REQUIRE_UNARY(context->finalize().hasValue());
        auto created = isaacsim::usd::ovstage::WorldState::create(context->getStageId());
        REQUIRE_UNARY(created.hasValue());
        auto& state = *created.getValue();
        // The engine's buffer, and the read of it that is published whole: contiguous, or strided, which the store
        // compacts.
        auto buffer = makeRows(3, 3);
        auto velocities = buffer;
        SUBCASE("contiguous")
        {
        }
        SUBCASE("strided")
        {
            buffer = makeRows(3, 6);
            velocities = buffer.at({ array::slice(), array::slice(0, 3) });
            REQUIRE_FALSE(velocities.isContiguous());
        }
        const auto published = velocities.flatten().get<std::vector<float>>();
        const auto columns = packField("physics:velocity", g_kBodies, velocities, {}, {});
        REQUIRE_EQ(columns.size(), 1u);
        CHECK_EQ(columns.front().numbers.data(), velocities.data());
        const auto ordinal = state.getWriteFloor().getValue() + 1;
        REQUIRE_UNARY(
            state
                .writeAttributes({ { columns.front().paths, "physics:velocity", columns.front().toValues() } }, ordinal)
                .hasValue());
        REQUIRE_UNARY(state.advanceWriteFloor(ordinal, isaacsim::usd::ovstage::SealedWrites::eWorldStateOnly).hasValue());
        // The engine reuses the buffer it read into.
        std::fill_n(static_cast<float*>(buffer.data()), buffer.size(), -1.f);
        const auto stored = state.read(interfaces::Paths(g_kBodies), "physics:velocity", ordinal);
        REQUIRE_UNARY(stored.hasValue());
        CHECK_EQ(std::get<array::Array>(stored.getValue().getStorage())
                     .toDtype(array::Dtype::Float32())
                     .flatten()
                     .get<std::vector<float>>(),
                 published);
    }
}
