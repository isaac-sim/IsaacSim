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

#include "../../src/details/ValueTypes.cpp" // Internal value type helpers; the module does not export them.
#include "../../src/details/WorldStateNative.hpp"

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace isaacsim::usd::ovstage;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

namespace
{

// /Cube authors its extent, /Fallback takes the Cube schema's, and /Mesh holds an extent and a custom float3[].
constexpr const char* g_kStage = R"(#usda 1.0
def Cube "Cube" {
    float3[] extent = [(-1, -2, -3), (4, 5, 6)]
}
def Cube "Fallback" {
}
def Mesh "Mesh" {
    point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
    float3[] extent = [(0, 0, 0), (1, 1, 0)]
    float3[] custom:v = [(1, 2, 3), (4, 5, 6)]
}
def Xform "Plain" {
}
)";

/** @brief One stored value as native storage holds it. */
struct StoredValue
{
    DLDataType element{};
    bool array = false;
    std::vector<double> numbers;
};

/** @brief Read one prim's attribute natively, folding the components of an element into its lanes. */
StoredValue readStored(int64_t stage, const std::string& path, const std::string& attribute)
{
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stage));
    REQUIRE(instance != nullptr);
    const isaacsim::usd::ovstage::details::NativePathQuery query(instance, std::vector<std::string>{ path });
    const auto token = isaacsim::usd::ovstage::details::internToken(instance, attribute);
    ovstage_ordinal_range_t range{};
    range.end_ordinal = OVSTAGE_ORDINAL_MAX;
    isaacsim::usd::ovstage::details::RetainedRead read(instance);
    const auto enqueued = ovstage_read_attributes(instance, query.handle(), &token, 1, range, read.getHandleSlot());
    REQUIRE(enqueued.status == OVSTAGE_OK);
    ovstage_wait_op(instance, enqueued.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
    ovstage_release_op(instance, enqueued.op_index);
    StoredValue stored;
    while (const auto* column = read.next())
    {
        const auto& group = *column;
        if (!group.is_delete && group.data.tensors && group.data.tensor_count && group.prims.count)
        {
            const DLTensor& tensor = group.data.tensors[0];
            stored.element = tensor.dtype;
            int64_t count = 1;
            for (int axis = 0; axis < tensor.ndim; ++axis)
            {
                count *= tensor.shape[axis];
                if (axis > 0)
                {
                    stored.element.lanes = static_cast<uint16_t>(stored.element.lanes * tensor.shape[axis]);
                }
            }
            stored.array = group.is_array;
            if (tensor.dtype.code == kDLFloat && tensor.dtype.bits == 64)
            {
                stored.numbers.resize(static_cast<size_t>(count * tensor.dtype.lanes));
                std::memcpy(stored.numbers.data(), static_cast<const char*>(tensor.data) + tensor.byte_offset,
                            stored.numbers.size() * sizeof(double));
            }
        }
    }
    return stored;
}

/** @brief Check that a prim's extent is stored in the pinned layout, holding @p numbers. */
void checkPinned(int64_t stage, const std::string& path, const std::vector<double>& numbers)
{
    const auto stored = readStored(stage, path, "extent");
    CHECK(stored.element.code == kDLFloat);
    CHECK(stored.element.bits == 64);
    CHECK(stored.element.lanes == 6);
    CHECK_FALSE(stored.array);
    CHECK(stored.numbers == numbers);
}

array::Array points(const std::vector<float>& values, int64_t rows)
{
    return array::Array(values).reshape(array::Shape(std::vector<int64_t>{ rows, 2, 3 }));
}

std::vector<float> floats(const array::Array& values)
{
    return values.flatten().get<std::vector<float>>();
}

const array::Array& numeric(const interfaces::Values& values)
{
    return std::get<array::Array>(values.getStorage());
}

interfaces::Values typed(interfaces::Values values, std::string name)
{
    values.setTypeName(std::move(name));
    return values;
}

/** @brief The test stage with world-state access, sealing each write at the next ordinal. */
struct Fixture
{
    Fixture() : stageId(importStageFromString(g_kStage))
    {
        REQUIRE(stageId >= 0);
        auto created = WorldState::create(stageId);
        REQUIRE(created.hasValue());
        state = std::move(created.getValue());
        floor = state->getWriteFloor().getValue();
    }

    ~Fixture()
    {
        state.reset();
        closeStage(stageId);
    }

    interfaces::Result<void> publish(const std::vector<std::string>& paths,
                                     const std::string& attribute,
                                     const interfaces::Values& values)
    {
        const auto ordinal = floor + 1;
        auto written = state->write(paths, attribute, values, ordinal);
        if (written)
        {
            REQUIRE(state->advanceWriteFloor(ordinal).hasValue());
            floor = ordinal;
        }
        return written;
    }

    interfaces::Values read(const std::vector<std::string>& paths, const std::string& attribute) const
    {
        auto values = state->read(paths, attribute, floor);
        REQUIRE(values.hasValue());
        return std::move(values.getValue());
    }

    int64_t stageId;
    std::unique_ptr<WorldState> state;
    uint64_t floor = 0;
};

} // namespace

TEST_SUITE("Pinned extent")
{
    TEST_CASE("Only an extent of six fixed doubles is pinned, and it converts to and from two float points")
    {
        CHECK(details::isPinnedExtent("extent", { { kDLFloat, 64, 6 }, OVSTAGE_SEMANTIC_NONE, false }));
        CHECK_FALSE(details::isPinnedExtent("extent", { { kDLFloat, 64, 6 }, OVSTAGE_SEMANTIC_NONE, true }));
        CHECK_FALSE(details::isPinnedExtent("extent", { { kDLFloat, 32, 3 }, OVSTAGE_SEMANTIC_NONE, true }));
        CHECK_FALSE(details::isPinnedExtent("bounds", { { kDLFloat, 64, 6 }, OVSTAGE_SEMANTIC_NONE, false }));
        CHECK(details::usdValueTypeName(details::pinnedExtentType()) == "float3[]");
        CHECK(details::nameValueType(details::pinnedExtentType()) == "float3_array");

        const std::vector<double> stored{ -1, -2, -3, 4, 5, 6, 0, 0, 0, 1, 1, 0 };
        const auto presented = details::presentPinnedExtent(array::Array(stored).reshape(array::Shape({ 2, 6 })));
        CHECK(presented.dtype() == array::Dtype::Float32());
        CHECK(presented.shape() == array::Shape({ 2, 2, 3 }));
        CHECK(floats(presented) == std::vector<float>{ -1, -2, -3, 4, 5, 6, 0, 0, 0, 1, 1, 0 });
        CHECK_THROWS_AS(
            details::presentPinnedExtent(array::Array(std::vector<double>{ 1, 2, 3 })), std::invalid_argument);

        for (const auto& input : { points({ -1, -2, -3, 4, 5, 6, 0, 0, 0, 1, 1, 0 }, 2),
                                   points({ -1, -2, -3, 4, 5, 6, 0, 0, 0, 1, 1, 0 }, 2).toDtype(array::Dtype::Float64()),
                                   array::Array(stored).reshape(array::Shape({ 2, 6 })) })
        {
            const auto rows = details::storePinnedExtent(input, 2);
            CHECK(rows.dtype() == array::Dtype::Float64());
            CHECK(rows.shape() == array::Shape({ 2, 6 }));
            CHECK(rows.flatten().get<std::vector<double>>() == stored);
        }
        // Integer points convert, as numbers convert to any stored type.
        CHECK(details::storePinnedExtent(
                  array::Array(std::vector<int32_t>{ -1, -2, -3, 4, 5, 6 }).reshape(array::Shape({ 1, 2, 3 })), 1)
                  .flatten()
                  .get<std::vector<double>>() == std::vector<double>{ -1, -2, -3, 4, 5, 6 });
        // Rows of another count or shape, and bools, are refused rather than reinterpreted.
        CHECK_THROWS_AS(details::storePinnedExtent(points(std::vector<float>(12, 0.f), 2), 3), std::invalid_argument);
        CHECK_THROWS_AS(
            details::storePinnedExtent(array::Array(std::vector<float>(12, 0.f)).reshape(array::Shape({ 2, 3, 2 })), 2),
            std::invalid_argument);
        CHECK_THROWS_AS(
            details::storePinnedExtent(array::Array(std::vector<bool>(12, true)).reshape(array::Shape({ 2, 2, 3 })), 2),
            std::invalid_argument);
    }

    TEST_CASE("Stage reads and writes present a pinned extent as float3[] points and keep its stored layout")
    {
        const auto stage = importStageFromString(g_kStage);
        REQUIRE(stage >= 0);
        checkPinned(stage, "/Cube", { -1, -2, -3, 4, 5, 6 });
        const std::vector<std::string> prims{ "/Cube", "/Fallback", "/Mesh" };

        const auto read = [&](const std::vector<std::string>& paths, const std::string& attribute)
        { return std::get<array::Array>(getPrimAttributeValues(stage, paths, attribute)); };
        const auto extents = read(prims, "extent");
        CHECK(extents.dtype() == array::Dtype::Float32());
        CHECK(extents.shape() == array::Shape({ 3, 2, 3 }));
        CHECK(floats(extents) == std::vector<float>{ -1, -2, -3, 4, 5, 6, -1, -1, -1, 1, 1, 1, 0, 0, 0, 1, 1, 0 });
        CHECK(getPrimAttributeTypeName(stage, "/Cube", "extent") == "float3[]");
        // Out of stage order and repeated, each prim's rows stay paired with its path.
        CHECK(floats(read({ "/Mesh", "/Fallback", "/Cube", "/Mesh" }, "extent")) ==
              std::vector<float>{ 0, 0, 0, 1, 1, 0, -1, -1, -1, 1, 1, 1, -1, -2, -3, 4, 5, 6, 0, 0, 0, 1, 1, 0 });

        SUBCASE("Float points, double points and the stored doubles all write the stored layout")
        {
            CHECK(setPrimAttributeValues(
                      stage, { "/Cube", "/Mesh" }, "extent", points({ -2, -2, -2, 2, 2, 2, -3, -4, -5, 3, 4, 5 }, 2)) ==
                  std::vector<bool>{ true, true });
            CHECK(floats(read({ "/Cube", "/Mesh" }, "extent")) ==
                  std::vector<float>{ -2, -2, -2, 2, 2, 2, -3, -4, -5, 3, 4, 5 });
            checkPinned(stage, "/Cube", { -2, -2, -2, 2, 2, 2 });
            checkPinned(stage, "/Mesh", { -3, -4, -5, 3, 4, 5 });

            CHECK(setPrimAttributeValues(
                      stage, { "/Fallback" }, "extent",
                      points({ -0.5f, -0.5f, -0.5f, 0.5f, 0.5f, 0.5f }, 1).toDtype(array::Dtype::Float64())) ==
                  std::vector<bool>{ true });
            checkPinned(stage, "/Fallback", { -0.5, -0.5, -0.5, 0.5, 0.5, 0.5 });

            CHECK(setPrimAttributeValues(
                      stage, { "/Cube" }, "extent",
                      array::Array(std::vector<double>{ -7, -8, -9, 7, 8, 9 }).reshape(array::Shape({ 1, 6 }))) ==
                  std::vector<bool>{ true });
            CHECK(floats(read({ "/Cube" }, "extent")) == std::vector<float>{ -7, -8, -9, 7, 8, 9 });
            checkPinned(stage, "/Cube", { -7, -8, -9, 7, 8, 9 });

            // Integer points convert, as numbers written to any stored type do.
            CHECK(setPrimAttributeValues(
                      stage, { "/Cube" }, "extent",
                      array::Array(std::vector<int32_t>{ -1, -1, -1, 1, 1, 1 }).reshape(array::Shape({ 1, 2, 3 }))) ==
                  std::vector<bool>{ true });
            checkPinned(stage, "/Cube", { -1, -1, -1, 1, 1, 1 });
        }

        SUBCASE("Values that do not hold two points per prim are refused and store nothing")
        {
            CHECK_THROWS_AS(
                setPrimAttributeValues(stage, { "/Cube" }, "extent", array::Array(std::vector<float>{ 1, 2, 3 })),
                std::invalid_argument);
            CHECK_THROWS_AS(
                setPrimAttributeValues(stage, { "/Cube", "/Mesh" }, "extent", points({ -2, -2, -2, 2, 2, 2 }, 1)),
                std::invalid_argument);
            checkPinned(stage, "/Cube", { -1, -2, -3, 4, 5, 6 });
        }

        SUBCASE("A float3[] stored normally, as the custom attribute, is untouched")
        {
            const auto custom = read({ "/Mesh" }, "custom:v");
            CHECK(custom.dtype() == array::Dtype::Float32());
            CHECK(custom.shape() == array::Shape({ 1, 2, 3 }));
            CHECK(getPrimAttributeTypeName(stage, "/Mesh", "custom:v") == "float3[]");
            const auto stored = readStored(stage, "/Mesh", "custom:v");
            CHECK(stored.element.bits == 32);
            CHECK(stored.element.lanes == 3);
            CHECK(stored.array);
        }
        closeStage(stage);
    }

    TEST_CASE("World-state reads present pinned extents as float3_array points, and a float3[] stored normally as itself")
    {
        Fixture fixture;
        const auto extents = fixture.read({ "/Cube", "/Fallback", "/Mesh" }, "extent");
        CHECK(extents.getTypeName() == std::optional<std::string>("float3_array"));
        CHECK(numeric(extents).dtype() == array::Dtype::Float32());
        CHECK(numeric(extents).shape() == array::Shape({ 3, 2, 3 }));
        CHECK(floats(numeric(extents)) ==
              std::vector<float>{ -1, -2, -3, 4, 5, 6, -1, -1, -1, 1, 1, 1, 0, 0, 0, 1, 1, 0 });

        // A typed write gives a prim without an extent one, which native storage pins like every extent.
        REQUIRE(fixture.publish({ "/Plain" }, "extent", typed(points({ 0, 0, 0, 2, 2, 2 }, 1), "float3_array")));
        checkPinned(fixture.stageId, "/Plain", { 0, 0, 0, 2, 2, 2 });

        // Repeated rows read in path order as one float3_array.
        const auto mixed = fixture.read({ "/Plain", "/Cube", "/Plain", "/Mesh" }, "extent");
        CHECK(mixed.getTypeName() == std::optional<std::string>("float3_array"));
        CHECK(numeric(mixed).shape() == array::Shape({ 4, 2, 3 }));
        CHECK(floats(numeric(mixed)) ==
              std::vector<float>{ 0, 0, 0, 2, 2, 2, -1, -2, -3, 4, 5, 6, 0, 0, 0, 2, 2, 2, 0, 0, 0, 1, 1, 0 });

        const auto custom = fixture.read({ "/Mesh" }, "custom:v");
        CHECK(custom.getTypeName() == std::optional<std::string>("float3_array"));
        CHECK(numeric(custom).shape() == array::Shape({ 1, 2, 3 }));
    }

    TEST_CASE("World-state writes take float or double points, typed or not, and the stored doubles")
    {
        Fixture fixture;
        const std::vector<std::string> prims{ "/Cube", "/Mesh" };
        const auto expect = [&](const std::vector<float>& values)
        {
            const auto read = fixture.read(prims, "extent");
            CHECK(floats(numeric(read)) == values);
            checkPinned(fixture.stageId, "/Cube", std::vector<double>(values.begin(), values.begin() + 6));
            checkPinned(fixture.stageId, "/Mesh", std::vector<double>(values.begin() + 6, values.end()));
        };

        SUBCASE("Untyped float points")
        {
            REQUIRE(fixture.publish(prims, "extent", points({ -2, -2, -2, 2, 2, 2, -3, -4, -5, 3, 4, 5 }, 2)));
            expect({ -2, -2, -2, 2, 2, 2, -3, -4, -5, 3, 4, 5 });
        }
        SUBCASE("Float points named float3_array, as reads name them")
        {
            const auto scaled = points({ -2, -4, -6, 8, 10, 12, 0, 0, 0, 2, 2, 0 }, 2);
            REQUIRE(fixture.state->checkWrite(prims, "extent", typed(scaled, "float3_array")));
            REQUIRE(fixture.publish(prims, "extent", typed(scaled, "float3_array")));
            expect({ -2, -4, -6, 8, 10, 12, 0, 0, 0, 2, 2, 0 });
            // A declared type that is neither the stored nor the presented one is refused.
            CHECK(fixture.publish(prims, "extent", typed(points(std::vector<float>(12, 0.f), 2), "point3f")).getError().code ==
                  interfaces::StatusCode::eInvalidArgument);
        }
        SUBCASE("Double points and the stored six doubles")
        {
            REQUIRE(fixture.publish(
                prims, "extent",
                points({ -2, -2, -2, 2, 2, 2, -3, -4, -5, 3, 4, 5 }, 2).toDtype(array::Dtype::Float64())));
            expect({ -2, -2, -2, 2, 2, 2, -3, -4, -5, 3, 4, 5 });
            REQUIRE(fixture.publish(prims, "extent",
                                    array::Array(std::vector<double>{ -1, -1, -1, 1, 1, 1, -9, -9, -9, 9, 9, 9 })
                                        .reshape(array::Shape({ 2, 6 }))));
            expect({ -1, -1, -1, 1, 1, 1, -9, -9, -9, 9, 9, 9 });
            // Half-precision points are floating-point too.
            REQUIRE(fixture.publish(
                prims, "extent",
                points({ -4, -4, -4, 4, 4, 4, -8, -8, -8, 8, 8, 8 }, 2).toDtype(array::Dtype::Float16())));
            expect({ -4, -4, -4, 4, 4, 4, -8, -8, -8, 8, 8, 8 });
        }
        SUBCASE("A multi-attribute write converts the extent with the rest")
        {
            const auto ordinal = fixture.floor + 1;
            REQUIRE(fixture.state->writeAttributes(
                { { prims, "extent", interfaces::Values(points({ 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4 }, 2)) } }, ordinal));
            REQUIRE(fixture.state->advanceWriteFloor(ordinal));
            fixture.floor = ordinal;
            expect({ 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4 });
        }
        SUBCASE("One write over a pinned extent and a prim without one stores each row at its prim")
        {
            const std::vector<std::string> mixed{ "/Plain", "/Cube" };
            REQUIRE(fixture.publish(
                mixed, "extent", typed(points({ 0, 0, 0, 2, 2, 2, -5, -5, -5, 5, 5, 5 }, 2), "float3_array")));
            checkPinned(fixture.stageId, "/Plain", { 0, 0, 0, 2, 2, 2 });
            checkPinned(fixture.stageId, "/Cube", { -5, -5, -5, 5, 5, 5 });
            CHECK(floats(numeric(fixture.read({ "/Cube", "/Plain" }, "extent"))) ==
                  std::vector<float>{ -5, -5, -5, 5, 5, 5, 0, 0, 0, 2, 2, 2 });
        }
        SUBCASE("Integer points and other shapes are refused before anything is stored")
        {
            const auto refused = [&](const interfaces::Values& values)
            {
                const auto written = fixture.publish(prims, "extent", values);
                REQUIRE_FALSE(written);
                CHECK(written.getError().code == interfaces::StatusCode::eInvalidArgument);
                CHECK(written.getError().details.count("mutation_started") == 0);
            };
            refused(interfaces::Values(array::Array(std::vector<int32_t>(12, 1)).reshape(array::Shape({ 2, 2, 3 }))));
            refused(interfaces::Values(array::Array(std::vector<float>(12, 1.f)).reshape(array::Shape({ 2, 3, 2 }))));
            refused(interfaces::Values(array::Array(std::vector<float>(6, 1.f)).reshape(array::Shape({ 2, 3 }))));
            // Unlike other fixed layouts, flat values are not split into rows: extent is an array of points.
            refused(interfaces::Values(array::Array(std::vector<float>(12, 1.f))));
            expect({ -1, -2, -3, 4, 5, 6, 0, 0, 0, 1, 1, 0 });
        }
    }

    TEST_CASE("Multi-attribute and change reads present the pinned extent too")
    {
        Fixture fixture;
        const auto before = fixture.floor;
        REQUIRE(fixture.publish({ "/Mesh" }, "extent", points({ -3, -3, -3, 3, 3, 3 }, 1)));
        const auto published = fixture.floor;

        auto all = fixture.state->readAttributes({ "/Cube", "/Mesh" }, { "extent" }, fixture.floor);
        REQUIRE(all.hasValue());
        const auto& rows = all.getValue().front();
        CHECK(rows.paths == std::vector<std::string>{ "/Cube", "/Mesh" });
        CHECK(rows.values.getTypeName() == std::optional<std::string>("float3_array"));
        CHECK(numeric(rows.values).shape() == array::Shape({ 2, 2, 3 }));
        CHECK(floats(numeric(rows.values)) == std::vector<float>{ -1, -2, -3, 4, 5, 6, -3, -3, -3, 3, 3, 3 });

        auto changed = fixture.state->readAttributes({ "/Cube", "/Mesh" }, { "extent" }, fixture.floor, before);
        REQUIRE(changed.hasValue());
        CHECK(changed.getValue().front().paths == std::vector<std::string>{ "/Mesh" });
        CHECK(changed.getValue().front().publicationOrdinals == std::vector<uint64_t>{ published });
        CHECK(floats(numeric(changed.getValue().front().values)) == std::vector<float>{ -3, -3, -3, 3, 3, 3 });

        auto changes = fixture.state->readChanges(before, fixture.floor);
        REQUIRE(changes.hasValue());
        bool found = false;
        for (const auto& attribute : changes.getValue())
        {
            if (attribute.attribute != "extent")
            {
                continue;
            }
            found = true;
            CHECK(attribute.paths == std::vector<std::string>{ "/Mesh" });
            CHECK(attribute.values.getTypeName() == std::optional<std::string>("float3_array"));
            CHECK(numeric(attribute.values).shape() == array::Shape({ 1, 2, 3 }));
            CHECK(floats(numeric(attribute.values)) == std::vector<float>{ -3, -3, -3, 3, 3, 3 });
        }
        CHECK(found);

        std::vector<uint64_t> ordinals;
        auto timed = fixture.state->read(
            interfaces::PrimPaths(std::vector<std::string>{ "/Mesh", "/Cube" }), "extent", fixture.floor, &ordinals);
        REQUIRE(timed.hasValue());
        CHECK(numeric(timed.getValue()).shape() == array::Shape({ 2, 2, 3 }));
        CHECK(ordinals.size() == 2);
        CHECK(ordinals.front() == published);
    }
}
