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

#include "../../src/details/ChangeSpans.hpp"
#include "../../src/details/MergeRows.hpp"
#include "../../src/details/UsdHelpers.hpp"
#include "../../src/details/WorldStateNative.hpp"

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/common/ovstage/TransformJournal.hpp>
#include <isaacsim/common/ovstage/TransformJournalWriter.hpp>
#include <isaacsim/usd/ovstage/MergedWrites.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <future>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <new>
#include <numeric>
#include <optional>
#include <ostream> // IWYU pragma: keep
#include <random>
#include <set>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::usd::ovstage;
using isaacsim::common::ovstage::ForeignWriteKind;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

namespace
{

/** @brief Run access that records the writes it takes and refuses the attribute "refused". */
struct RecordingRunAccess final : IRunAccess
{
    interfaces::Result<void> writeInput(const interfaces::Query& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& values,
                                        std::optional<interfaces::Timestamp> /*time*/) override
    {
        written.push_back(interfaces::details::QueryAccess::pathList(paths)->front() + "." + std::string(attribute) +
                          "=" + std::to_string(values.getBatchSize()));
        if (attribute == "refused")
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eWriteConflict, "refused by the run", {} });
        }
        return {};
    }

    interfaces::Result<void> writeInputBatch(const std::vector<interfaces::AttributeWrite>& /*writes*/,
                                             std::optional<interfaces::Timestamp> /*time*/) override
    {
        return {};
    }

    interfaces::Result<RunLease> acquire() override
    {
        return RunLease(nullptr, false);
    }

    std::vector<std::string> written;
};

/**
 * @brief Stage with /World, /World/A and /World/B, and world-state access to it.
 */
struct Fixture
{
    Fixture() : stageId(createStage())
    {
        definePrim(stageId, "/World", "Xform");
        definePrim(stageId, "/World/A", "Xform");
        definePrim(stageId, "/World/B", "Xform");
        auto created = WorldState::create(stageId);
        REQUIRE(created.hasValue());
        state = std::move(created.getValue());
        auto initial = state->getWriteFloor();
        REQUIRE(initial.hasValue());
        floor = initial.getValue();
    }

    ~Fixture()
    {
        state.reset();
        closeStage(stageId);
    }

    /** @brief Write at the next ordinal and seal it; returns that ordinal. */
    uint64_t publish(const interfaces::Paths& paths, std::string_view attribute, const interfaces::Values& values)
    {
        const auto ordinal = ++floor;
        REQUIRE(state->write(paths, attribute, values, ordinal).hasValue());
        REQUIRE(state->advanceWriteFloor(ordinal).hasValue());
        return ordinal;
    }

    int64_t stageId;
    std::unique_ptr<WorldState> state;
    uint64_t floor = 0;
};

const array::Array& numeric(const interfaces::Values& values)
{
    return std::get<array::Array>(values.getStorage());
}

interfaces::StatusCode codeOf(const interfaces::Result<interfaces::Values>& result)
{
    return result.getError().code;
}

} // namespace

TEST_SUITE("WorldState")
{
    TEST_CASE("Prim validation follows structural edits independently of prim type and publication")
    {
        Fixture fixture;
        CHECK(isPrimValid(fixture.stageId, "/"));
        CHECK(isPrimValid(fixture.stageId, "/World/A"));
        CHECK_FALSE(isPrimValid(fixture.stageId, "/Absent"));
        definePrim(fixture.stageId, "/Implicit/Child", "Xform");
        CHECK(isPrimValid(fixture.stageId, "/Implicit"));
        REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "usd-prim-type"));
        CHECK(isPrimValid(fixture.stageId, "/World/A"));
        const auto floor = fixture.state->getWriteFloor().getValue();
        REQUIRE(fixture.state->removePrims({ "/World/A" }, floor + 1));
        CHECK_FALSE(isPrimValid(fixture.stageId, "/World/A"));
        REQUIRE(fixture.state->advanceWriteFloor(floor + 1));
        CHECK_FALSE(isPrimValid(fixture.stageId, "/World/A"));
        definePrim(fixture.stageId, "/World/A", "");
        CHECK(isPrimValid(fixture.stageId, "/World/A"));
        removePrim(fixture.stageId, "/World/A");
        CHECK_FALSE(isPrimValid(fixture.stageId, "/World/A"));
    }

    TEST_CASE("Multi-array writes validate current prim existence after type and structural edits")
    {
        Fixture fixture;
        REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "usd-prim-type"));
        const interfaces::Values values =
            interfaces::Values::ArrayList{ array::Array(std::vector<int64_t>{ 7 }).reshape({ 1, 1 }) };
        fixture.floor = fixture.state->getWriteFloor().getValue();
        const auto sealed = fixture.publish({ "/World/A" }, "image", values);
        // Both the retained-value fast path and a new attribute must reject a removed prim immediately.
        REQUIRE(fixture.state->removePrims({ "/World/A" }, sealed + 1));
        for (const auto* attribute : { "image", "newImage" })
        {
            auto written = fixture.state->write(interfaces::Paths{ "/World/A" }, attribute, values, sealed + 2);
            REQUIRE_FALSE(written.hasValue());
            // The former token layout has an unsealed deletion, which already reports a write conflict.
            // A new attribute reaches prim validation: a write does not create the missing prim.
            const auto expected = std::string_view(attribute) == "image" ? interfaces::StatusCode::eWriteConflict :
                                                                           interfaces::StatusCode::eNotSupported;
            CHECK(written.getError().code == expected);
        }
        REQUIRE(fixture.state->advanceWriteFloor(sealed + 1));
        for (const auto* attribute : { "image", "newImage" })
        {
            auto written = fixture.state->write(interfaces::Paths{ "/World/A" }, attribute, values, sealed + 2);
            REQUIRE_FALSE(written.hasValue());
            CHECK(written.getError().code == interfaces::StatusCode::eNotSupported);
        }
        definePrim(fixture.stageId, "/World/A", "");
        const auto ordinal = fixture.state->getWriteFloor().getValue() + 1;
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "image", values, ordinal).hasValue());
        REQUIRE(fixture.state->advanceWriteFloor(ordinal).hasValue());
        auto read = fixture.state->read(interfaces::Paths{ "/World/A" }, "image", ordinal);
        REQUIRE(read.hasValue());
        CHECK(std::get<interfaces::Values::ArrayList>(read.getValue().getStorage())[0]
                  .reshape({ 1 })
                  .get<std::vector<int64_t>>() == std::vector<int64_t>{ 7 });
    }

    TEST_CASE("Writes of many prims in any order store each row on its prim, step after step, and name a missing one")
    {
        Fixture fixture;
        std::vector<std::string> sorted;
        for (int index = 0; index < 12; ++index)
        {
            sorted.push_back("/World/P" + std::to_string(index));
            definePrim(fixture.stageId, sorted.back(), "Xform");
        }
        fixture.floor = fixture.state->getWriteFloor().getValue();
        // Reversed, so the write lists the prims in the opposite order to the read.
        const std::vector<std::string> reversed(sorted.rbegin(), sorted.rend());
        for (int step = 0; step < 3; ++step)
        {
            CAPTURE(step);
            std::vector<float> values;
            for (size_t row = 0; row < reversed.size(); ++row)
            {
                values.push_back(static_cast<float>(100 * step + row));
            }
            fixture.publish(reversed, "mass", array::Array(values));
            auto read = fixture.state->read(sorted, "mass", fixture.floor);
            REQUIRE(read.hasValue());
            const auto stored = numeric(read.getValue()).flatten().get<std::vector<float>>();
            REQUIRE(stored.size() == sorted.size());
            for (size_t row = 0; row < sorted.size(); ++row)
            {
                // Row `row` of the sorted read is row size - 1 - row of the reversed write.
                CHECK(stored[row] == static_cast<float>(100 * step + (sorted.size() - 1 - row)));
            }
        }
        // A missing prim between present ones fails the write and is the prim the failure names.
        std::vector<std::string> gapped = reversed;
        gapped.insert(gapped.begin() + 5, "/World/Gap");
        auto written = fixture.state->write(
            gapped, "mass", array::Array(std::vector<float>(gapped.size(), 1.0f)), fixture.floor + 1);
        REQUIRE_FALSE(written.hasValue());
        CHECK(written.getError().code == interfaces::StatusCode::eNotSupported);
        CHECK(written.getError().message.find("'/World/Gap'") != std::string::npos);
    }

    TEST_CASE("A repeated write names the first path that repeats in list order")
    {
        Fixture fixture;
        // In list order /World/B repeats first; sorted, /World/A would come first.
        auto written = fixture.state->write(std::vector<std::string>{ "/World/B", "/World/A", "/World/B", "/World/A" },
                                            "mass", array::Array(std::vector<float>{ 1, 2, 3, 4 }), fixture.floor + 1);
        REQUIRE_FALSE(written.hasValue());
        CHECK(written.getError().code == interfaces::StatusCode::eWriteConflict);
        CHECK(written.getError().message == "Repeated write to '/World/B'");
    }

    TEST_CASE("A write checked through its query still finds prims removed after the check")
    {
        Fixture fixture;
        const interfaces::Query query(std::vector<std::string>{ "/World/A", "/World/B" });
        const interfaces::Values values(array::Array(std::vector<float>{ 1, 2 }));
        REQUIRE(fixture.state->checkWrite(query, "mass", values).hasValue());
        REQUIRE(fixture.state->removePrims({ "/World/B" }, fixture.floor + 1).hasValue());
        REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor).hasValue());
        // A copy shares the query's cache, as the output a step write stages does.
        const interfaces::Query copy = query;
        auto written = fixture.state->write(copy, "mass", values, fixture.floor + 1);
        REQUIRE_FALSE(written.hasValue());
        CHECK(written.getError().code == interfaces::StatusCode::eNotSupported);
        CHECK(written.getError().message.find("'/World/B'") != std::string::npos);
        // The paths that remain write through a query that was checked and written before.
        const interfaces::Query remaining(std::vector<std::string>{ "/World/A" });
        const interfaces::Values one(array::Array(std::vector<float>{ 3 }));
        REQUIRE(fixture.state->checkWrite(remaining, "mass", one).hasValue());
        REQUIRE(fixture.state->write(remaining, "mass", one, fixture.floor + 1).hasValue());
    }

    TEST_CASE("A query checked before exclusive use ended still finds prims removed afterward")
    {
        Fixture fixture;
        const interfaces::Query query(std::vector<std::string>{ "/World/A", "/World/B" });
        const interfaces::Values values(array::Array(std::vector<float>{ 1, 2 }));
        REQUIRE(fixture.state->checkWrite(query, "mass", values).hasValue());
        // Ending exclusive use releases the cached selections of this world state's queries.
        REQUIRE(fixture.state->beginExclusiveUse().hasValue());
        fixture.state->endExclusiveUse();
        REQUIRE(fixture.state->removePrims({ "/World/B" }, fixture.floor + 1).hasValue());
        REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor).hasValue());
        auto written = fixture.state->write(query, "mass", values, fixture.floor + 1);
        REQUIRE_FALSE(written.hasValue());
        CHECK(written.getError().code == interfaces::StatusCode::eNotSupported);
        CHECK(written.getError().message.find("'/World/B'") != std::string::npos);
    }

    TEST_CASE("A write finds prims defined after its query's check failed for them")
    {
        Fixture fixture;
        const interfaces::Query query(std::vector<std::string>{ "/World/A", "/World/Later" });
        const interfaces::Values values(array::Array(std::vector<float>{ 1, 2 }));
        auto checked = fixture.state->checkWrite(query, "mass", values);
        REQUIRE_FALSE(checked.hasValue());
        CHECK(checked.getError().code == interfaces::StatusCode::eNotSupported);
        definePrim(fixture.stageId, "/World/Later", "Xform");
        // Defining the prim published it at the next ordinal.
        const auto floor = fixture.state->getWriteFloor();
        REQUIRE(floor.hasValue());
        auto written = fixture.state->write(query, "mass", values, floor.getValue() + 1);
        REQUIRE_MESSAGE(written.hasValue(), (written ? std::string() : written.getError().message));
    }

    TEST_CASE("A query a read selected with is still checked for repeated paths when it is written")
    {
        Fixture fixture;
        const interfaces::Query repeated(std::vector<std::string>{ "/World/A", "/World/A" });
        (void)fixture.state->read(repeated, "usd-path", fixture.floor);
        auto written = fixture.state->write(
            repeated, "mass", interfaces::Values(array::Array(std::vector<float>{ 1, 2 })), fixture.floor + 1);
        REQUIRE_FALSE(written.hasValue());
        CHECK(written.getError().code == interfaces::StatusCode::eWriteConflict);
    }

    TEST_CASE("A query whose check failed is checked again when it is written")
    {
        Fixture fixture;
        const interfaces::Query repeated(std::vector<std::string>{ "/World/A", "/World/A" });
        const interfaces::Values values(array::Array(std::vector<float>{ 1, 2 }));
        auto checked = fixture.state->checkWrite(repeated, "mass", values);
        REQUIRE_FALSE(checked.hasValue());
        CHECK(checked.getError().code == interfaces::StatusCode::eWriteConflict);
        auto written = fixture.state->write(repeated, "mass", values, fixture.floor + 1);
        REQUIRE_FALSE(written.hasValue());
        CHECK(written.getError().code == interfaces::StatusCode::eWriteConflict);
    }

    TEST_CASE("A write reports the first failing row in list order, before probing later rows' layouts")
    {
        Fixture fixture;
        fixture.publish(std::string("/World/A"), "mass", array::Array(std::vector<float>{ 9 }));
        // Another writer leaves /World/B's value unsealed, so probing its layout would fail.
        auto other = WorldState::create(fixture.stageId);
        REQUIRE(other.hasValue());
        REQUIRE(other.getValue()
                    ->write(std::string("/World/B"), "mass", array::Array(std::vector<float>{ 1 }), fixture.floor + 1)
                    .hasValue());
        // /World/A, first, holds floats, so integers do not match it; that is the failure reported.
        auto written = fixture.state->write(std::vector<std::string>{ "/World/A", "/World/B" }, "mass",
                                            array::Array(std::vector<int32_t>{ 1, 2 }), fixture.floor + 2);
        REQUIRE_FALSE(written.hasValue());
        CHECK(written.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(written.getError().message == "Write of 'mass' at '/World/A' does not match its stored element type");
    }

    TEST_CASE("A write whose prims split into layout groups stores each row on its prim, step after step")
    {
        Fixture fixture;
        definePrim(fixture.stageId, "/World/C", "Xform");
        fixture.floor = fixture.state->getWriteFloor().getValue();
        // /World/A holds a stored layout; /World/B and /World/C do not, so the write splits into two groups whose rows
        // interleave in the list.
        fixture.publish(std::string("/World/A"), "mass", array::Array(std::vector<float>{ 9 }));
        const std::vector<std::string> paths{ "/World/B", "/World/A", "/World/C" };
        for (int step = 0; step < 2; ++step)
        {
            CAPTURE(step);
            const float base = 10.0f * static_cast<float>(step + 1);
            fixture.publish(paths, "mass", array::Array(std::vector<float>{ base + 1, base + 2, base + 3 }));
            for (size_t row = 0; row < paths.size(); ++row)
            {
                CAPTURE(paths[row]);
                auto read = fixture.state->read(std::string(paths[row]), "mass", fixture.floor);
                REQUIRE(read.hasValue());
                CHECK(numeric(read.getValue()).flatten().get<std::vector<float>>() ==
                      std::vector<float>{ base + static_cast<float>(row + 1) });
            }
        }
    }

    TEST_CASE("Authored transform hints require complete bounded ordinal coverage")
    {
        Fixture fixture;
        auto* native = static_cast<ovstage_instance_t*>(getStagePtr(fixture.stageId));
        const auto before = fixture.floor;
        setXformLocalPoses(fixture.stageId, { "/World/A" },
                           array::Array(std::vector<std::vector<double>>{ { 1, 2, 3 } }), std::nullopt);
        const auto first = fixture.state->getWriteFloor().getValue();
        auto edits = WorldState::readAuthoredTransforms(native, before, first);
        REQUIRE(edits);
        CHECK(edits->at("/World/A")[12] == 1);
        CHECK(edits->at("/World/A")[13] == 2);
        fixture.floor = first;
        fixture.publish(std::string("/World/B"), "untracked", array::Array(std::vector<float>{ 1 }));
        setXformLocalPoses(fixture.stageId, { "/World/B" },
                           array::Array(std::vector<std::vector<double>>{ { 4, 5, 6 } }), std::nullopt);
        const auto last = fixture.state->getWriteFloor().getValue();
        CHECK_FALSE(WorldState::readAuthoredTransforms(native, before, last));
        REQUIRE(WorldState::readAuthoredTransforms(native, fixture.floor, last));
        for (int index = 0; index < 65; ++index)
        {
            setXformLocalPoses(fixture.stageId, { "/World/B" },
                               array::Array(std::vector<std::vector<double>>{ { double(index), 0, 0 } }), std::nullopt);
        }
        CHECK_FALSE(WorldState::readAuthoredTransforms(native, before, first));
    }

    TEST_CASE("A generic write of local matrices records authored transform hints")
    {
        Fixture fixture;
        auto* native = static_cast<ovstage_instance_t*>(getStagePtr(fixture.stageId));
        const auto before = fixture.floor;
        const std::vector<double> matrix{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 7, 8, 9, 1 };
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "omni:xform", "matrix4d"));
        const auto created = fixture.state->getWriteFloor().getValue();
        REQUIRE(setPrimAttributeValues(fixture.stageId, { "/World/A" }, "omni:xform",
                                       array::Array(std::vector<std::vector<double>>{ matrix }))
                    .front());
        const auto written = fixture.state->getWriteFloor().getValue();
        const auto edits = WorldState::readAuthoredTransforms(native, created, written);
        REQUIRE(edits);
        CHECK(edits->at("/World/A")[12] == 7);
        CHECK(edits->at("/World/A")[14] == 9);
        // Creating the attribute is not a transform-only publication.
        CHECK_FALSE(WorldState::readAuthoredTransforms(native, before, written));
    }

    TEST_CASE("A renderer can read sealed transform hints while its publication callback waits")
    {
        Fixture fixture;
        definePrim(fixture.stageId, "/Body", "Xform");
        const auto before = fixture.state->getWriteFloor().getValue();
        setXformLocalPoses(
            fixture.stageId, { "/Body" }, array::Array(std::vector<std::vector<double>>{ { 1, 2, 3 } }), std::nullopt);
        const auto sealed = fixture.state->getWriteFloor().getValue();
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(fixture.stageId));
        using TransformHints = decltype(WorldState::readAuthoredTransforms(instance, before, sealed));
        // Keep the future outside the callback: a regression must release its publication lock before joining.
        std::future<TransformHints> renderer;
        bool readyDuringPublication = false;
        const auto published = fixture.state->publishExclusive(
            [&](uint64_t) -> interfaces::Result<void>
            {
                renderer = std::async(
                    std::launch::async, [=] { return WorldState::readAuthoredTransforms(instance, before, sealed); });
                readyDuringPublication = renderer.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
                return {};
            });
        CHECK(readyDuringPublication);
        REQUIRE(renderer.valid());
        const auto hints = renderer.get();
        REQUIRE(published);
        REQUIRE(hints);
        REQUIRE(hints->size() == 1);
        const std::array<double, 16> expected{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 2, 3, 1 };
        CHECK(hints->at("/Body") == expected);
    }

    TEST_CASE("Reusable queries survive context changes and stage closure")
    {
        const auto query = interfaces::PrimPaths({ "/World/A" });
        {
            Fixture first;
            Fixture second;
            first.publish(std::string("/World/A"), "mass", array::Array(std::vector<float>{ 1.0f }));
            second.publish(std::string("/World/A"), "mass", array::Array(std::vector<float>{ 2.0f }));
            for (int iteration = 0; iteration < 2; ++iteration)
            {
                auto left = first.state->read(query, "mass", first.floor);
                auto right = second.state->read(query, "mass", second.floor);
                REQUIRE(left);
                REQUIRE(right);
                CHECK(numeric(left.getValue()).get<std::vector<float>>() == std::vector<float>{ 1.0f });
                CHECK(numeric(right.getValue()).get<std::vector<float>>() == std::vector<float>{ 2.0f });
            }
            REQUIRE(second.state->beginExclusiveUse());
            second.state->endExclusiveUse();
            REQUIRE(second.state->read(query, "mass", second.floor));
        }
        // The same description remains usable after both former native cache owners have closed.
        Fixture replacement;
        replacement.publish(std::string("/World/A"), "mass", array::Array(std::vector<float>{ 3.0f }));
        auto value = replacement.state->read(query, "mass", replacement.floor);
        REQUIRE(value);
        CHECK(numeric(value.getValue()).get<std::vector<float>>() == std::vector<float>{ 3.0f });
    }

    TEST_CASE("Creation requires an open stage")
    {
        auto missing = WorldState::create(-1);
        REQUIRE_FALSE(missing.hasValue());
        CHECK_EQ(missing.getError().code, interfaces::StatusCode::eInvalidArgument);

        Fixture fixture;
        CHECK_EQ(fixture.state->getStageId(), fixture.stageId);
    }

    TEST_CASE("Values become readable once sealed and follow the requested path order")
    {
        Fixture fixture;
        const auto ordinal = fixture.floor + 1;
        REQUIRE(fixture.state
                    ->write(std::vector<std::string>{ "/World/A", "/World/B" }, "mass",
                            interfaces::Values(array::Array(std::vector<float>{ 1.5f, 2.5f })), ordinal)
                    .hasValue());

        auto unsealed = fixture.state->read(std::string("/World/A"), "mass", ordinal);
        REQUIRE_FALSE(unsealed.hasValue());
        CHECK_EQ(codeOf(unsealed), interfaces::StatusCode::eOutOfRange);

        REQUIRE(fixture.state->advanceWriteFloor(ordinal).hasValue());
        CHECK_EQ(fixture.state->getWriteFloor().getValue(), ordinal);
        auto values =
            fixture.state->read(std::vector<std::string>{ "/World/B", "/World/A", "/World/B" }, "mass", ordinal);
        REQUIRE(values.hasValue());
        CHECK_EQ(numeric(values.getValue()).get<std::vector<float>>(), std::vector<float>{ 2.5f, 1.5f, 2.5f });
    }

    TEST_CASE("A read older than the retained value is out of range")
    {
        Fixture fixture;
        const auto first = fixture.publish(std::string("/World/A"), "mass", array::Array(std::vector<float>{ 1.0f }));
        const auto second = fixture.publish(std::string("/World/A"), "mass", array::Array(std::vector<float>{ 2.0f }));

        auto latest = fixture.state->read(std::string("/World/A"), "mass", second);
        REQUIRE(latest.hasValue());
        CHECK_EQ(numeric(latest.getValue()).get<std::vector<float>>(), std::vector<float>{ 2.0f });
        CHECK_EQ(
            codeOf(fixture.state->read(std::string("/World/A"), "mass", first)), interfaces::StatusCode::eOutOfRange);
    }

    TEST_CASE("Reads reject missing values and invalid paths")
    {
        Fixture fixture;
        const auto ordinal = fixture.publish(std::string("/World/A"), "mass", array::Array(std::vector<float>{ 1.0f }));
        CHECK_EQ(codeOf(fixture.state->read(std::vector<std::string>{ "/World/A", "/World/B" }, "mass", ordinal)),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(codeOf(fixture.state->read(std::string("World/A"), "mass", ordinal)),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(codeOf(fixture.state->read(std::string("/World/A.mass"), "mass", ordinal)),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(codeOf(fixture.state->read(std::string("/World/A"), "", ordinal)),
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Writes reject conflicts and malformed requests before mutating")
    {
        Fixture fixture;
        const auto ordinal = fixture.floor + 1;
        const interfaces::Values two(array::Array(std::vector<float>{ 1.0f, 2.0f }));
        const auto codeOfWrite = [&](const interfaces::Paths& paths, std::string_view attribute,
                                     const interfaces::Values& values, uint64_t at)
        {
            auto result = fixture.state->write(paths, attribute, values, at);
            REQUIRE_FALSE(result.hasValue());
            return result.getError().code;
        };
        CHECK_EQ(codeOfWrite(std::vector<std::string>{ "/World/A", "/World/A" }, "mass", two, ordinal),
                 interfaces::StatusCode::eWriteConflict);
        CHECK_EQ(codeOfWrite(std::vector<std::string>{ "/World/A", "/World/B" }, "mass", two, fixture.floor),
                 interfaces::StatusCode::eWriteConflict);
        CHECK_EQ(codeOfWrite(std::string("/World/A"), "mass", two, ordinal), interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(codeOfWrite(std::vector<std::string>{ "/World/A", "/World/Missing" }, "mass", two, ordinal),
                 interfaces::StatusCode::eNotSupported);
        CHECK_EQ(codeOfWrite(std::vector<std::string>{ "/World/A", "/World/B" }, WorldState::s_kChildrenAttribute, two,
                             ordinal),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(codeOfWrite(std::vector<std::string>{ "/World/A", "/World/B" }, "label",
                             interfaces::Values(interfaces::Values::StringList{ "a", "b", "c" }), ordinal),
                 interfaces::StatusCode::eInvalidArgument);
        // Nothing was stored, so the ordinal is still free.
        REQUIRE(fixture.state->write(std::vector<std::string>{ "/World/A", "/World/B" }, "mass", two, ordinal).hasValue());
    }

    TEST_CASE("Existing vector attributes keep their layout")
    {
        Fixture fixture;
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "velocity", "float3"));
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/B", "velocity", "float3"));
        setPrimAttributeValues(fixture.stageId, { "/World/A", "/World/B" }, "velocity",
                               array::Array(std::vector<std::vector<float>>{ { 0, 0, 0 }, { 0, 0, 0 } }));
        fixture.floor = fixture.state->getWriteFloor().getValue();

        const auto ordinal = fixture.publish(std::vector<std::string>{ "/World/A", "/World/B" }, "velocity",
                                             array::Array(std::vector<std::vector<float>>{ { 1, 2, 3 }, { 4, 5, 6 } }));
        auto values = fixture.state->read(std::vector<std::string>{ "/World/B", "/World/A" }, "velocity", ordinal);
        REQUIRE(values.hasValue());
        CHECK_EQ(numeric(values.getValue()).get<std::vector<std::vector<float>>>(),
                 std::vector<std::vector<float>>{ { 4, 5, 6 }, { 1, 2, 3 } });
    }

    TEST_CASE("Writes broadcast to existing non-array layouts")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        for (const auto& path : both)
        {
            REQUIRE(createPrimAttribute(fixture.stageId, path, "mass", "float"));
            REQUIRE(createPrimAttribute(fixture.stageId, path, "velocity", "float3"));
            REQUIRE(createPrimAttribute(fixture.stageId, path, "samples", "float[]"));
        }
        setPrimAttributeValues(fixture.stageId, both, "mass", array::Array(std::vector<float>{ 0, 0 }));
        setPrimAttributeValues(fixture.stageId, both, "velocity",
                               array::Array(std::vector<std::vector<float>>{ { 0, 0, 0 }, { 0, 0, 0 } }));
        setPrimAttributeValues(
            fixture.stageId, both, "samples", array::Array(std::vector<std::vector<float>>{ { 0, 0 }, { 0, 0 } }));
        fixture.floor = fixture.state->getWriteFloor().getValue();

        // A single value is broadcast to every path
        auto ordinal = fixture.publish(both, "mass", interfaces::Values(array::Array(2.0f)));
        auto masses = fixture.state->read(both, "mass", ordinal);
        REQUIRE(masses.hasValue());
        CHECK_EQ(numeric(masses.getValue()).flatten().get<std::vector<float>>(), std::vector<float>{ 2, 2 });

        ordinal = fixture.publish(both, "velocity", interfaces::Values(array::Array(std::vector<float>{ 1, 2, 3 })));
        auto velocities = fixture.state->read(both, "velocity", ordinal);
        REQUIRE(velocities.hasValue());
        CHECK_EQ(numeric(velocities.getValue()).get<std::vector<std::vector<float>>>(),
                 std::vector<std::vector<float>>{ { 1, 2, 3 }, { 1, 2, 3 } });

        // Flat values are split into rows of the stored element count
        ordinal =
            fixture.publish(both, "velocity", interfaces::Values(array::Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 })));
        velocities = fixture.state->read(both, "velocity", ordinal);
        REQUIRE(velocities.hasValue());
        CHECK_EQ(numeric(velocities.getValue()).get<std::vector<std::vector<float>>>(),
                 std::vector<std::vector<float>>{ { 1, 2, 3 }, { 4, 5, 6 } });

        // Array layouts are not broadcast
        CHECK_EQ(fixture.state
                     ->checkWrite(
                         both, "samples", interfaces::Values(array::Array(std::vector<std::vector<float>>{ { 1, 2 } })))
                     .getError()
                     .code,
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Writes broadcast a single string to every path")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        auto ordinal = fixture.publish(both, "label", interfaces::Values(std::string("same")));
        auto labels = fixture.state->read(both, "label", ordinal);
        REQUIRE(labels.hasValue());
        CHECK_EQ(std::get<interfaces::Values::StringList>(labels.getValue().getStorage()),
                 interfaces::Values::StringList{ "same", "same" });

        ordinal = fixture.publish(both, "label", interfaces::Values(interfaces::Values::StringList{ "other" }));
        labels = fixture.state->read(both, "label", ordinal);
        REQUIRE(labels.hasValue());
        CHECK_EQ(std::get<interfaces::Values::StringList>(labels.getValue().getStorage()),
                 interfaces::Values::StringList{ "other", "other" });

        // String-array values are not broadcast
        CHECK_EQ(
            fixture.state->checkWrite(both, "tags", interfaces::Values(interfaces::Values::NestedStringList{ { "x" } }))
                .getError()
                .code,
            interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Boolean values read back as bool")
    {
        Fixture fixture;
        const auto ordinal = fixture.publish(std::vector<std::string>{ "/World/A", "/World/B" }, "enabled",
                                             array::Array(std::vector<bool>{ true, false }));
        auto values = fixture.state->read(std::vector<std::string>{ "/World/A", "/World/B" }, "enabled", ordinal);
        REQUIRE(values.hasValue());
        CHECK_EQ(numeric(values.getValue()).dtype(), array::Dtype::Bool());
        CHECK_EQ(numeric(values.getValue()).get<std::vector<bool>>(), std::vector<bool>{ true, false });
    }

    TEST_CASE("Children list the direct child paths of each prim")
    {
        Fixture fixture;
        auto children = fixture.state->read(
            std::vector<std::string>{ "/World", "/World/A", "/" }, WorldState::s_kChildrenAttribute, fixture.floor);
        REQUIRE(children.hasValue());
        const auto& lists = std::get<interfaces::Values::NestedStringList>(children.getValue().getStorage());
        REQUIRE_EQ(lists.size(), 3);
        auto worldChildren = lists[0];
        std::sort(worldChildren.begin(), worldChildren.end());
        CHECK_EQ(worldChildren, std::vector<std::string>{ "/World/A", "/World/B" });
        CHECK(lists[1].empty());
        CHECK_EQ(lists[2], std::vector<std::string>{ "/World" });
        CHECK_EQ(
            codeOf(fixture.state->read(std::string("/World/Missing"), WorldState::s_kChildrenAttribute, fixture.floor)),
            interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("checkWrite reports write failures without storing anything")
    {
        Fixture fixture;
        const interfaces::Values two(array::Array(std::vector<float>{ 1.0f, 2.0f }));
        CHECK(fixture.state->checkWrite(std::vector<std::string>{ "/World/A", "/World/B" }, "mass", two).hasValue());
        CHECK_EQ(fixture.state->checkWrite(std::string("/World/A"), "mass", two).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(
            fixture.state->checkWrite(std::vector<std::string>{ "/World/A", "/World/Missing" }, "mass", two).getError().code,
            interfaces::StatusCode::eNotSupported);
        CHECK_EQ(fixture.state->getWriteFloor().getValue(), fixture.floor);
        CHECK_EQ(codeOf(fixture.state->read(std::string("/World/A"), "mass", fixture.floor)),
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Exclusive use blocks stage authoring until the world state is released")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse().hasValue());
        CHECK(fixture.state->beginExclusiveUse().hasValue());
        auto other = WorldState::create(fixture.stageId);
        REQUIRE(other.hasValue());
        CHECK_EQ(other.getValue()->beginExclusiveUse().getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_THROWS_AS(definePrim(fixture.stageId, "/World/C", "Xform"), std::logic_error);
        // A running simulation's stage cannot be closed under it.
        CHECK_FALSE(closeStage(fixture.stageId));
        CHECK(isStageValid(fixture.stageId));
        fixture.state->endExclusiveUse();
        fixture.state->endExclusiveUse();
        definePrim(fixture.stageId, "/World/C", "Xform");
        CHECK(isPrimValid(fixture.stageId, "/World/C"));
        // Exclusive use can be taken again, and destruction ends it too.
        REQUIRE(fixture.state->beginExclusiveUse().hasValue());
        fixture.state.reset();
        definePrim(fixture.stageId, "/World/D", "Xform");
        CHECK(isPrimValid(fixture.stageId, "/World/D"));
    }

    TEST_CASE("A registered run access takes attribute writes while its world state holds exclusive use")
    {
        Fixture fixture;
        const interfaces::Query paths(std::vector<std::string>{ "/World/A" });
        const interfaces::Values values(array::Array(std::vector<float>{ 3.0f }));
        auto access = std::make_shared<RecordingRunAccess>();
        CHECK_FALSE(findRunInput(fixture.stageId));
        CHECK_EQ(runInputId(fixture.stageId), 0u);

        auto registered = registerRunAccess(*fixture.state, access, nullptr);
        REQUIRE(registered.hasValue());
        auto registration = std::move(registered.getValue());
        // A stage has one run access, and a null access registers nothing.
        CHECK_EQ(registerRunAccess(*fixture.state, std::make_shared<RecordingRunAccess>(), nullptr).getError().code,
                 interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(registerRunAccess(*fixture.state, nullptr, nullptr).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
        // Registered but not running: writes author the stage.
        CHECK_FALSE(findRunInput(fixture.stageId));
        CHECK_EQ(runInputId(fixture.stageId), 0u);

        // Another world state's exclusive use, such as publishExclusive(), is not the run.
        auto other = WorldState::create(fixture.stageId);
        REQUIRE(other.hasValue());
        REQUIRE(other.getValue()->beginExclusiveUse().hasValue());
        CHECK_FALSE(findRunInput(fixture.stageId));
        CHECK_EQ(runInputId(fixture.stageId), 0u);
        other.getValue()->endExclusiveUse();

        REQUIRE(fixture.state->beginExclusiveUse().hasValue());
        const auto running = findRunInput(fixture.stageId);
        REQUIRE(running);
        CHECK_EQ(running, access);
        const auto firstRun = runInputId(fixture.stageId);
        CHECK_NE(firstRun, 0u);
        CHECK(running->writeInput(paths, "mass", values, std::nullopt).hasValue());
        CHECK_EQ(running->writeInput(paths, "refused", values, std::nullopt).getError().code,
                 interfaces::StatusCode::eWriteConflict);
        CHECK_EQ(access->written, std::vector<std::string>{ "/World/A.mass=1", "/World/A.refused=1" });
        // Structure authoring stays refused, and other stages take no run input.
        CHECK_THROWS_AS(definePrim(fixture.stageId, "/World/C", "Xform"), std::logic_error);
        CHECK_FALSE(findRunInput(fixture.stageId + 1000));
        // A repeated begin keeps the run and its id.
        REQUIRE(fixture.state->beginExclusiveUse().hasValue());
        CHECK_EQ(runInputId(fixture.stageId), firstRun);

        fixture.state->endExclusiveUse();
        CHECK_FALSE(findRunInput(fixture.stageId));
        CHECK_EQ(runInputId(fixture.stageId), 0u);

        // The next run gets a new id; unregistering ends the run input even while exclusive use lasts.
        REQUIRE(fixture.state->beginExclusiveUse().hasValue());
        const auto secondRun = runInputId(fixture.stageId);
        CHECK_NE(secondRun, 0u);
        CHECK_NE(secondRun, firstRun);
        registration.reset();
        CHECK_FALSE(findRunInput(fixture.stageId));
        CHECK_EQ(runInputId(fixture.stageId), 0u);

        // Registering during exclusive use starts a run at once; a moved-from handle unregisters nothing, and
        // destroying the world state ends its registration, so a new registration is taken.
        auto again = registerRunAccess(*fixture.state, access, nullptr);
        REQUIRE(again.hasValue());
        RunAccessRegistration moved(std::move(again.getValue()));
        CHECK_EQ(findRunInput(fixture.stageId), access);
        CHECK_NE(runInputId(fixture.stageId), 0u);
        fixture.state.reset();
        CHECK_FALSE(findRunInput(fixture.stageId));
        CHECK_EQ(runInputId(fixture.stageId), 0u);
        auto replacement = WorldState::create(fixture.stageId);
        REQUIRE(replacement.hasValue());
        auto taken = registerRunAccess(*replacement.getValue(), std::make_shared<RecordingRunAccess>(), nullptr);
        REQUIRE(taken.hasValue());
        // The stale handle does not unregister the new access.
        moved.reset();
        REQUIRE(replacement.getValue()->beginExclusiveUse().hasValue());
        CHECK(findRunInput(fixture.stageId));
        CHECK_NE(findRunInput(fixture.stageId), access);
        taken.getValue().reset();
        CHECK_EQ(access->written.size(), 2);
    }

    TEST_CASE("Closing a stage releases its run access, and a later reset does nothing")
    {
        const auto stageId = createStage();
        auto created = WorldState::create(stageId);
        REQUIRE(created.hasValue());
        auto access = std::make_shared<RecordingRunAccess>();
        auto registered = registerRunAccess(*created.getValue(), access, nullptr);
        REQUIRE(registered.hasValue());
        CHECK_EQ(access.use_count(), 2);
        REQUIRE(closeStage(stageId));
        CHECK_EQ(access.use_count(), 1);
        registered.getValue().reset();
        created.getValue().reset();
        CHECK_EQ(access.use_count(), 1);
    }

    TEST_CASE("Assigning a registration over a live one unregisters the replaced access")
    {
        Fixture first;
        Fixture second;
        auto firstAccess = std::make_shared<RecordingRunAccess>();
        auto secondAccess = std::make_shared<RecordingRunAccess>();
        auto kept = registerRunAccess(*first.state, firstAccess, nullptr);
        auto moved = registerRunAccess(*second.state, secondAccess, nullptr);
        REQUIRE(kept.hasValue());
        REQUIRE(moved.hasValue());
        kept.getValue() = std::move(moved.getValue());
        // The first stage's access is gone, so it takes a new one; the second stays registered until reset.
        CHECK_EQ(firstAccess.use_count(), 1);
        auto again = registerRunAccess(*first.state, std::make_shared<RecordingRunAccess>(), nullptr);
        CHECK(again.hasValue());
        CHECK_EQ(registerRunAccess(*second.state, std::make_shared<RecordingRunAccess>(), nullptr).getError().code,
                 interfaces::StatusCode::ePreconditionFailed);
        moved.getValue().reset();
        CHECK_EQ(secondAccess.use_count(), 2);
        kept.getValue().reset();
        CHECK_EQ(secondAccess.use_count(), 1);
        CHECK(registerRunAccess(*second.state, secondAccess, nullptr).hasValue());
    }

    TEST_CASE("A closed stage takes no run access")
    {
        const auto stageId = createStage();
        auto created = WorldState::create(stageId);
        REQUIRE(created.hasValue());
        REQUIRE(closeStage(stageId));
        CHECK_EQ(registerRunAccess(*created.getValue(), std::make_shared<RecordingRunAccess>(), nullptr).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Text values round-trip as strings and string lists")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        const auto labels = fixture.publish(
            both, "label", interfaces::Values(interfaces::Values::StringList{ "alpha", std::string("b\0c", 3) }));
        auto scalars = fixture.state->read(std::vector<std::string>{ "/World/B", "/World/A" }, "label", labels);
        REQUIRE(scalars.hasValue());
        CHECK_EQ(std::get<interfaces::Values::StringList>(scalars.getValue().getStorage()),
                 interfaces::Values::StringList{ std::string("b\0c", 3), "alpha" });

        const auto tags = fixture.publish(
            both, "tags", interfaces::Values(interfaces::Values::NestedStringList{ { "x", "", "y" }, {} }));
        auto lists = fixture.state->read(both, "tags", tags);
        REQUIRE(lists.hasValue());
        CHECK_EQ(std::get<interfaces::Values::NestedStringList>(lists.getValue().getStorage()),
                 interfaces::Values::NestedStringList{ { "x", "", "y" }, {} });

        // A single string is a batch of one.
        const auto single = fixture.publish(std::string("/World/A"), "name", interfaces::Values(std::string("solo")));
        auto named = fixture.state->read(std::string("/World/A"), "name", single);
        REQUIRE(named.hasValue());
        CHECK_EQ(std::get<interfaces::Values::StringList>(named.getValue().getStorage()),
                 interfaces::Values::StringList{ "solo" });

        // Text and numbers do not mix on one attribute.
        CHECK_EQ(fixture.state
                     ->checkWrite(
                         std::string("/World/A"), "label", interfaces::Values(array::Array(std::vector<float>{ 1.0f })))
                     .getError()
                     .code,
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("A string and a string array replace each other through one query")
    {
        Fixture fixture;
        const interfaces::Query query(std::vector<std::string>{ "/World/A", "/World/B" });
        const interfaces::Values lists(interfaces::Values::NestedStringList{ { "x", "y" }, {} });
        const interfaces::Values strings(interfaces::Values::StringList{ "alpha", "beta" });
        const auto expect = [&](const interfaces::Values* values)
        {
            auto read = fixture.state->read(query, "tags", fixture.floor);
            REQUIRE(read.hasValue());
            if (values == &strings)
            {
                CHECK_EQ(std::get<interfaces::Values::StringList>(read.getValue().getStorage()),
                         interfaces::Values::StringList{ "alpha", "beta" });
            }
            else
            {
                CHECK_EQ(std::get<interfaces::Values::NestedStringList>(read.getValue().getStorage()),
                         interfaces::Values::NestedStringList{ { "x", "y" }, {} });
            }
        };
        // Every write after the first finds the query's layouts remembered. The last write at an ordinal decides the
        // kind of text read there, also when an earlier write at that ordinal stored the other kind.
        const std::vector<std::vector<const interfaces::Values*>> ordinals{
            { &strings }, { &lists }, { &lists, &strings }, { &strings, &lists }, { &lists, &strings }
        };
        for (const auto& writes : ordinals)
        {
            for (const auto* values : writes)
            {
                REQUIRE(fixture.state->checkWrite(query, "tags", *values).hasValue());
                REQUIRE(fixture.state->write(query, "tags", *values, fixture.floor + 1).hasValue());
            }
            REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor).hasValue());
            expect(writes.back());
        }
    }

    TEST_CASE("Token attributes keep their token storage")
    {
        Fixture fixture;
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "kind", "token"));
        setPrimAttributeValues(fixture.stageId, { "/World/A" }, "kind", std::vector<std::string>{ "initial" });
        fixture.floor = fixture.state->getWriteFloor().getValue();
        const auto ordinal = fixture.publish(
            std::string("/World/A"), "kind", interfaces::Values(interfaces::Values::StringList{ "fast" }));
        auto kinds = fixture.state->read(std::string("/World/A"), "kind", ordinal);
        REQUIRE(kinds.hasValue());
        CHECK_EQ(std::get<interfaces::Values::StringList>(kinds.getValue().getStorage()),
                 interfaces::Values::StringList{ "fast" });
    }

    TEST_CASE("Unsealed writes of the same attribute can follow each other")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        const auto first = fixture.floor + 1;
        REQUIRE(fixture.state->write(both, "mass", interfaces::Values(array::Array(std::vector<float>{ 1, 2 })), first)
                    .hasValue());
        REQUIRE(
            fixture.state->write(both, "mass", interfaces::Values(array::Array(std::vector<float>{ 3, 4 })), first + 1)
                .hasValue());
        REQUIRE(fixture.state->advanceWriteFloor(first + 1).hasValue());
        auto values = fixture.state->read(both, "mass", first + 1);
        REQUIRE(values.hasValue());
        CHECK_EQ(numeric(values.getValue()).get<std::vector<float>>(), std::vector<float>{ 3, 4 });
    }

    TEST_CASE("One write covers paths with different stored layouts")
    {
        Fixture fixture;
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "offset", "float3"));
        setPrimAttributeValues(
            fixture.stageId, { "/World/A" }, "offset", array::Array(std::vector<std::vector<float>>{ { 0, 0, 0 } }));
        fixture.floor = fixture.state->getWriteFloor().getValue();
        // /World/A keeps its fixed float3; /World/B has no value yet and stores a float array.
        const auto ordinal = fixture.publish(std::vector<std::string>{ "/World/A", "/World/B" }, "offset",
                                             array::Array(std::vector<std::vector<float>>{ { 1, 2, 3 }, { 4, 5, 6 } }));
        auto first = fixture.state->read(std::string("/World/A"), "offset", ordinal);
        REQUIRE(first.hasValue());
        CHECK_EQ(numeric(first.getValue()).get<std::vector<std::vector<float>>>(),
                 std::vector<std::vector<float>>{ { 1, 2, 3 } });
        auto second = fixture.state->read(std::string("/World/B"), "offset", ordinal);
        REQUIRE(second.hasValue());
        CHECK_EQ(numeric(second.getValue()).get<std::vector<std::vector<float>>>(),
                 std::vector<std::vector<float>>{ { 4, 5, 6 } });
    }

    TEST_CASE("Writes reject element types and shapes that do not match")
    {
        Fixture fixture;
        fixture.publish(std::string("/World/A"), "mass", interfaces::Values(array::Array(std::vector<float>{ 1 })));
        CHECK_EQ(fixture.state
                     ->checkWrite(
                         std::string("/World/A"), "mass", interfaces::Values(array::Array(std::vector<int32_t>{ 1 })))
                     .getError()
                     .code,
                 interfaces::StatusCode::eInvalidArgument);
        // New attributes take scalar or one-dimensional rows only.
        const auto cube = array::Array(std::vector<float>(8, 0.0f)).reshape(array::Shape{ 2, 2, 2 });
        CHECK_EQ(fixture.state
                     ->checkWrite(std::vector<std::string>{ "/World/A", "/World/B" }, "cube", interfaces::Values(cube))
                     .getError()
                     .code,
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Reads reject a mix of bool and uint8 values")
    {
        Fixture fixture;
        fixture.publish(std::string("/World/A"), "flag", interfaces::Values(array::Array(std::vector<bool>{ true })));
        const auto ordinal = fixture.publish(
            std::string("/World/B"), "flag", interfaces::Values(array::Array(std::vector<uint8_t>{ 1 })));
        CHECK_EQ(codeOf(fixture.state->read(std::vector<std::string>{ "/World/A", "/World/B" }, "flag", ordinal)),
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Token, asset and string array values are validated")
    {
        Fixture fixture;
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "modes", "token[]"));
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "model", "asset"));
        setPrimAttributeValues(
            fixture.stageId, { "/World/A" }, "modes", std::vector<std::vector<std::string>>{ { "initial" } });
        setPrimAttributeValues(fixture.stageId, { "/World/A" }, "model", std::vector<std::string>{ "/initial.usd" });
        fixture.floor = fixture.state->getWriteFloor().getValue();

        const auto modes = fixture.publish(std::string("/World/A"), "modes",
                                           interfaces::Values(interfaces::Values::NestedStringList{ { "a", "", "b" } }));
        auto tokens = fixture.state->read(std::string("/World/A"), "modes", modes);
        REQUIRE(tokens.hasValue());
        CHECK_EQ(std::get<interfaces::Values::NestedStringList>(tokens.getValue().getStorage()),
                 interfaces::Values::NestedStringList{ { "a", "", "b" } });

        for (const std::string asset : { "", "omniverse://server/robot.usd" })
        {
            const auto ordinal = fixture.publish(
                std::string("/World/A"), "model", interfaces::Values(interfaces::Values::StringList{ asset }));
            auto assets = fixture.state->read(std::string("/World/A"), "model", ordinal);
            REQUIRE(assets.hasValue());
            CHECK_EQ(std::get<interfaces::Values::StringList>(assets.getValue().getStorage()),
                     interfaces::Values::StringList{ asset });
        }
        CHECK_EQ(fixture.state
                     ->checkWrite(std::string("/World/A"), "model",
                                  interfaces::Values(interfaces::Values::StringList{ "relative/robot.usd" }))
                     .getError()
                     .code,
                 interfaces::StatusCode::eInvalidArgument);
        // String array elements are NUL-separated natively.
        CHECK_EQ(fixture.state
                     ->checkWrite(std::string("/World/B"), "tags",
                                  interfaces::Values(interfaces::Values::NestedStringList{ { std::string("a\0b", 3) } }))
                     .getError()
                     .code,
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Empty text rows write zero-length rows of an existing numeric array")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        fixture.publish(
            both, "joints", interfaces::Values(array::Array(std::vector<std::vector<float>>{ { 1, 2 }, { 3, 4 } })));
        const auto ordinal =
            fixture.publish(both, "joints", interfaces::Values(interfaces::Values::NestedStringList{ {}, {} }));
        auto values = fixture.state->read(both, "joints", ordinal);
        REQUIRE(values.hasValue());
        CHECK_EQ(numeric(values.getValue()).dtype(), array::Dtype::Float32());
        CHECK_EQ(numeric(values.getValue()).size(), 0);
    }

    TEST_CASE("Written value types survive the end of exclusive use")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        REQUIRE(fixture.state->beginExclusiveUse().hasValue());
        fixture.publish(
            both, "flags", interfaces::Values(array::Array(std::vector<std::vector<bool>>{ { true }, { false } })));
        const auto tags = fixture.publish(
            std::string("/World/A"), "tags", interfaces::Values(interfaces::Values::NestedStringList{ { "a" } }));
        // Zero-length rows of a bool array stay bool.
        const auto flags =
            fixture.publish(both, "flags", interfaces::Values(interfaces::Values::NestedStringList{ {}, {} }));
        fixture.state->endExclusiveUse();
        auto values = fixture.state->read(both, "flags", flags);
        REQUIRE(values.hasValue());
        CHECK_EQ(numeric(values.getValue()).dtype(), array::Dtype::Bool());
        auto text = fixture.state->read(std::string("/World/A"), "tags", tags);
        REQUIRE(text.hasValue());
        CHECK_EQ(std::get<interfaces::Values::NestedStringList>(text.getValue().getStorage()),
                 interfaces::Values::NestedStringList{ { "a" } });
    }

    TEST_CASE("Value types follow the stored values across writers")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse().hasValue());
        fixture.publish(std::string("/World/A"), "flags",
                        interfaces::Values(array::Array(std::vector<std::vector<bool>>{ { true } })));
        fixture.publish(
            std::string("/World/A"), "tags", interfaces::Values(interfaces::Values::NestedStringList{ { "a" } }));
        // Native storage keeps a bool attribute bool, so uint8 is rejected up front.
        CHECK_EQ(fixture.state
                     ->checkWrite(std::string("/World/A"), "flags",
                                  interfaces::Values(array::Array(std::vector<std::vector<uint8_t>>{ { 7 } })))
                     .getError()
                     .code,
                 interfaces::StatusCode::eInvalidArgument);
        fixture.state->endExclusiveUse();
        // Another writer stores a new bool and replaces the text array with a scalar string.
        auto other = WorldState::create(fixture.stageId);
        REQUIRE(other.hasValue());
        auto& writer = *other.getValue();
        const auto ordinal = ++fixture.floor;
        REQUIRE(writer
                    .write(std::string("/World/A"), "flags",
                           interfaces::Values(array::Array(std::vector<std::vector<bool>>{ { false } })), ordinal)
                    .hasValue());
        REQUIRE(writer
                    .write(std::string("/World/A"), "tags", interfaces::Values(interfaces::Values::StringList{ "b" }),
                           ordinal)
                    .hasValue());
        REQUIRE(writer.advanceWriteFloor(ordinal).hasValue());
        auto flags = fixture.state->read(std::string("/World/A"), "flags", ordinal);
        REQUIRE(flags.hasValue());
        CHECK_EQ(numeric(flags.getValue()).dtype(), array::Dtype::Bool());
        auto tags = fixture.state->read(std::string("/World/A"), "tags", ordinal);
        REQUIRE(tags.hasValue());
        CHECK_EQ(std::get<interfaces::Values::StringList>(tags.getValue().getStorage()),
                 interfaces::Values::StringList{ "b" });
    }

    TEST_CASE("Writes over populated attributes require the stored element type")
    {
        Fixture fixture;
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "flag", "bool"));
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "flags", "bool[]"));
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "byte", "uchar"));
        setPrimAttributeValues(fixture.stageId, { "/World/A" }, "flag", array::Array(std::vector<bool>{ true }));
        setPrimAttributeValues(
            fixture.stageId, { "/World/A" }, "flags", array::Array(std::vector<std::vector<bool>>{ { true } }));
        setPrimAttributeValues(fixture.stageId, { "/World/A" }, "byte", array::Array(std::vector<uint8_t>{ 1 }));
        fixture.floor = fixture.state->getWriteFloor().getValue();
        // A fresh object probes each stored layout instead of using one it cached.
        auto created = WorldState::create(fixture.stageId);
        REQUIRE(created.hasValue());
        auto& fresh = *created.getValue();
        const auto rejects = [&](const char* attribute, interfaces::Values values)
        {
            const auto checked = fresh.checkWrite(std::string("/World/A"), attribute, values);
            return !checked.hasValue() && checked.getError().code == interfaces::StatusCode::eInvalidArgument;
        };
        CHECK(rejects("flag", interfaces::Values(array::Array(std::vector<uint8_t>{ 1 }))));
        CHECK(rejects("flags", interfaces::Values(array::Array(std::vector<std::vector<uint8_t>>{ { 1 } }))));
        CHECK(rejects("byte", interfaces::Values(array::Array(std::vector<bool>{ true }))));
        const auto ordinal = fixture.floor + 1;
        REQUIRE(fresh
                    .write(std::string("/World/A"), "flag",
                           interfaces::Values(array::Array(std::vector<bool>{ false })), ordinal)
                    .hasValue());
        REQUIRE(fresh.advanceWriteFloor(ordinal).hasValue());
        auto flag = fresh.read(std::string("/World/A"), "flag", ordinal);
        REQUIRE(flag.hasValue());
        CHECK_EQ(numeric(flag.getValue()).get<std::vector<bool>>(), std::vector<bool>{ false });
    }

    TEST_CASE("Beginning exclusive use drops layouts probed before")
    {
        Fixture fixture;
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "gain", "float"));
        setPrimAttributeValues(fixture.stageId, { "/World/A" }, "gain", array::Array(std::vector<float>{ 1.0f }));
        const interfaces::Values integer(array::Array(std::vector<int32_t>{ 2 }));
        // Probing caches the float layout, so an int write is rejected.
        CHECK_EQ(fixture.state->checkWrite(std::string("/World/A"), "gain", integer).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
        REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "gain"));
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "gain", "int"));
        setPrimAttributeValues(fixture.stageId, { "/World/A" }, "gain", array::Array(std::vector<int32_t>{ 1 }));
        REQUIRE(fixture.state->beginExclusiveUse().hasValue());
        CHECK(fixture.state->checkWrite(std::string("/World/A"), "gain", integer).hasValue());
    }

    TEST_CASE("Empty text rows convert a natively stored half array")
    {
        Fixture fixture;
        // Store a float16 array natively, as USD population does.
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(fixture.stageId));
        auto* dictionary = ovstage_get_path_dictionary(instance);
        const std::string path = "/World/A";
        const ovx_string_t pathString{ path.data(), path.size() };
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        REQUIRE(path_dictionary_create_path_list_from_strings(dictionary, &pathString, 1, &list).status ==
                OVX_API_SUCCESS);
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        REQUIRE(ovstage_query_from_path_list(instance, list, &query) == OVSTAGE_OK);
        std::vector<uint16_t> bits{ 0x3f80, 0x4000 };
        int64_t shape = static_cast<int64_t>(bits.size());
        DLTensor tensor{};
        tensor.data = bits.data();
        tensor.device = { kDLCPU, 0 };
        tensor.ndim = 1;
        tensor.dtype = { kDLFloat, 16, 1 };
        tensor.shape = &shape;
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        data.is_array = true;
        const std::string name = "weights";
        const ovx_token_or_string_t attribute{ OVX_INVALID_TOKEN, { name.data(), name.size() } };
        const auto ordinal = ++fixture.floor;
        const auto written = ovstage_write_attribute(instance, query, attribute, ordinal, data, OVSTAGE_PRIM_MODE_UPSERT);
        REQUIRE(written.status == OVSTAGE_OK);
        ovstage_wait_op(instance, written.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
        ovstage_release_op(instance, written.op_index);
        const auto released = ovstage_release_query(instance, query);
        ovstage_wait_op(instance, released.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
        ovstage_release_op(instance, released.op_index);
        path_dictionary_release_path_list_reference(dictionary, list);
        REQUIRE(fixture.state->advanceWriteFloor(ordinal).hasValue());

        // Empty rows become zero-length rows of the stored half elements.
        const auto empty = ++fixture.floor;
        REQUIRE(
            fixture.state->write(path, "weights", interfaces::Values(interfaces::Values::NestedStringList{ {} }), empty)
                .hasValue());
        REQUIRE(fixture.state->advanceWriteFloor(empty).hasValue());
        auto weights = fixture.state->read(path, "weights", empty);
        REQUIRE(weights.hasValue());
        CHECK_EQ(numeric(weights.getValue()).dtype(), array::Dtype::Float16());
        CHECK_EQ(numeric(weights.getValue()).shape(), array::Shape({ 1, 0 }));
        CHECK_EQ(weights.getValue().getTypeName(), std::optional<std::string>("half_array"));
        // Multi-array values are rejected rather than read as text.
        CHECK_EQ(fixture.state
                     ->checkWrite(
                         path, "weights",
                         interfaces::Values(interfaces::Values::ArrayList{ array::Array(std::vector<float>{ 1.f }) }))
                     .getError()
                     .code,
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Time code values are numeric")
    {
        Fixture fixture;
        // The authoring adapter has no time code type, so write one natively.
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(fixture.stageId));
        auto* dictionary = ovstage_get_path_dictionary(instance);
        const std::string path = "/World/A";
        const ovx_string_t pathString{ path.data(), path.size() };
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        REQUIRE(path_dictionary_create_path_list_from_strings(dictionary, &pathString, 1, &list).status ==
                OVX_API_SUCCESS);
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        REQUIRE(ovstage_query_from_path_list(instance, list, &query) == OVSTAGE_OK);
        const auto value = array::Array(std::vector<double>{ 2.5 });
        DLTensor tensor = array::toDLPackBorrowed(value);
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        data.semantic = OVSTAGE_SEMANTIC_TIME_CODE;
        const std::string name = "when";
        const ovx_token_or_string_t attribute{ OVX_INVALID_TOKEN, { name.data(), name.size() } };
        const auto ordinal = ++fixture.floor;
        const auto written = ovstage_write_attribute(instance, query, attribute, ordinal, data, OVSTAGE_PRIM_MODE_UPSERT);
        REQUIRE(written.status == OVSTAGE_OK);
        ovstage_wait_op(instance, written.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
        ovstage_release_op(instance, written.op_index);
        const auto released = ovstage_release_query(instance, query);
        ovstage_wait_op(instance, released.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
        ovstage_release_op(instance, released.op_index);
        path_dictionary_release_path_list_reference(dictionary, list);
        REQUIRE(fixture.state->advanceWriteFloor(ordinal).hasValue());

        auto values = fixture.state->read(path, "when", ordinal);
        REQUIRE(values.hasValue());
        CHECK_EQ(numeric(values.getValue()).get<std::vector<double>>(), std::vector<double>{ 2.5 });
    }

    TEST_CASE("Advancing the floor to or below its current ordinal leaves it unchanged")
    {
        Fixture fixture;
        const auto ordinal =
            fixture.publish(std::string("/World/A"), "mass", interfaces::Values(array::Array(std::vector<float>{ 1 })));
        REQUIRE(fixture.state->advanceWriteFloor(ordinal).hasValue());
        REQUIRE(fixture.state->advanceWriteFloor(ordinal - 1).hasValue());
        CHECK_EQ(fixture.state->getWriteFloor().getValue(), ordinal);
    }

    TEST_CASE("The physics bodies of a stage are its rigid bodies, articulation links included")
    {
        const auto stageId = createStage();
        definePrim(stageId, "/World/Body", "Cube");
        applyApi(stageId, "/World/Body", "PhysicsRigidBodyAPI");
        definePrim(stageId, "/World/Robot", "Xform");
        applyApi(stageId, "/World/Robot", "PhysicsArticulationRootAPI");
        definePrim(stageId, "/World/Robot/Link", "Xform");
        applyApi(stageId, "/World/Robot/Link", "PhysicsRigidBodyAPI");
        // Static geometry and plain transforms do not move with physics.
        definePrim(stageId, "/World/Ground", "Cube");
        applyApi(stageId, "/World/Ground", "PhysicsCollisionAPI");
        definePrim(stageId, "/World/Static", "Xform");
        {
            auto state = WorldState::create(stageId).getValue();
            const auto floor = state->getWriteFloor().getValue();
            auto bodies = readPhysicsBodyPaths(*state, floor);
            REQUIRE_MESSAGE(bodies.hasValue(), (bodies ? std::string() : bodies.getError().message));
            CHECK_EQ(bodies.getValue(), std::vector<std::string>{ "/World/Body", "/World/Robot/Link" });
            CHECK_EQ(readPhysicsBodyPaths(*state, floor + 1).getError().code, interfaces::StatusCode::eOutOfRange);
        }
        closeStage(stageId);
    }

    TEST_CASE("The physics bodies of an imported stage are sorted and include kinematic and disabled bodies")
    {
        const auto stageId = importStageFromString(R"usd(#usda 1.0
def Xform "World"
{
    def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]) {}
    def Cube "Kinematic" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        bool physics:kinematicEnabled = 1
    }
    def Cube "Disabled" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        bool physics:rigidBodyEnabled = 0
    }
    def Cube "Ground" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {}
    def Cube "PhysxOnly" (prepend apiSchemas = ["PhysxRigidBodyAPI"]) {}
    def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
        def Cube "LinkB" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysicsCollisionAPI"]) {}
        def Cube "LinkA" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysicsCollisionAPI"]) {}
    }
    def Xform "Static" {}
}
)usd");
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            auto bodies = readPhysicsBodyPaths(*state, state->getWriteFloor().getValue());
            REQUIRE_MESSAGE(bodies.hasValue(), (bodies ? std::string() : bodies.getError().message));
            CHECK_EQ(bodies.getValue(), std::vector<std::string>{ "/World/Body", "/World/Disabled", "/World/Kinematic",
                                                                  "/World/Robot/LinkA", "/World/Robot/LinkB" });
        }
        closeStage(stageId);
    }

    TEST_CASE("The enabled physics bodies leave out the bodies whose rigid body is disabled")
    {
        const auto stageId = importStageFromString(R"usd(#usda 1.0
def Xform "World"
{
    def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Cube "Kinematic" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        bool physics:kinematicEnabled = 1
    }
    def Cube "Disabled" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        bool physics:rigidBodyEnabled = 0
    }
    def Cube "Enabled" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        bool physics:rigidBodyEnabled = 1
    }
}
)usd");
        REQUIRE(stageId >= 0);
        {
            auto state = WorldState::create(stageId).getValue();
            const auto floor = state->getWriteFloor().getValue();
            auto bodies = readEnabledPhysicsBodyPaths(*state, floor);
            REQUIRE_MESSAGE(bodies.hasValue(), (bodies ? std::string() : bodies.getError().message));
            // A body that does not author the flag is enabled, as the schema's fallback says; a kinematic body moves.
            CHECK_EQ(bodies.getValue(), std::vector<std::string>{ "/World/Body", "/World/Enabled", "/World/Kinematic" });
            CHECK_EQ(readEnabledPhysicsBodyPaths(*state, floor + 1).getError().code, interfaces::StatusCode::eOutOfRange);
        }
        closeStage(stageId);
    }

    TEST_CASE("The enabled physics bodies of a stage without bodies, or whose bodies author no flag, are all of them")
    {
        const auto stageId = createStage();
        definePrim(stageId, "/World", "Xform");
        {
            auto state = WorldState::create(stageId).getValue();
            auto none = readEnabledPhysicsBodyPaths(*state, state->getWriteFloor().getValue());
            REQUIRE_MESSAGE(none.hasValue(), (none ? std::string() : none.getError().message));
            CHECK(none.getValue().empty());
        }
        definePrim(stageId, "/World/B", "Cube");
        applyApi(stageId, "/World/B", "PhysicsRigidBodyAPI");
        definePrim(stageId, "/World/A", "Cube");
        applyApi(stageId, "/World/A", "PhysicsRigidBodyAPI");
        {
            auto state = WorldState::create(stageId).getValue();
            auto bodies = readEnabledPhysicsBodyPaths(*state, state->getWriteFloor().getValue());
            REQUIRE_MESSAGE(bodies.hasValue(), (bodies ? std::string() : bodies.getError().message));
            CHECK_EQ(bodies.getValue(), std::vector<std::string>{ "/World/A", "/World/B" });
        }
        closeStage(stageId);
    }

    TEST_CASE("A stage without physics bodies lists none")
    {
        const auto stageId = createStage();
        definePrim(stageId, "/World", "Xform");
        {
            auto state = WorldState::create(stageId).getValue();
            auto bodies = readPhysicsBodyPaths(*state, state->getWriteFloor().getValue());
            REQUIRE_MESSAGE(bodies.hasValue(), (bodies ? std::string() : bodies.getError().message));
            CHECK(bodies.getValue().empty());
        }
        closeStage(stageId);
    }

    TEST_CASE("Exclusive use requires an open stage")
    {
        const auto stageId = createStage();
        auto created = WorldState::create(stageId);
        REQUIRE(created.hasValue());
        closeStage(stageId);
        CHECK_EQ(created.getValue()->beginExclusiveUse().getError().code, interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Device-resident values are copied to the host")
    {
        if (!array::Device::Cuda(0).isAvailable())
        {
            MESSAGE("No CUDA device; skipping");
            return;
        }
        Fixture fixture;
        // Write device memory natively, as a GPU engine would, then read it through the world state.
        const auto device = array::Array(std::vector<float>{ 3.0f, 4.0f }).toDevice(array::Device::Cuda(0));
        DLTensor tensor = array::toDLPackBorrowed(device);
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(fixture.stageId));
        auto* dictionary = ovstage_get_path_dictionary(instance);
        const std::vector<std::string> paths{ "/World/A", "/World/B" };
        std::vector<ovx_string_t> strings;
        for (const auto& path : paths)
        {
            strings.push_back({ path.data(), path.size() });
        }
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        REQUIRE(path_dictionary_create_path_list_from_strings(dictionary, strings.data(), strings.size(), &list).status ==
                OVX_API_SUCCESS);
        ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
        REQUIRE(ovstage_query_from_path_list(instance, list, &query) == OVSTAGE_OK);
        ovstage_write_data_t data{};
        data.tensors = &tensor;
        data.tensor_count = 1;
        const std::string name = "speed";
        const ovx_token_or_string_t attribute{ OVX_INVALID_TOKEN, { name.data(), name.size() } };
        const auto ordinal = ++fixture.floor;
        const auto written = ovstage_write_attribute(instance, query, attribute, ordinal, data, OVSTAGE_PRIM_MODE_UPSERT);
        REQUIRE(written.status == OVSTAGE_OK);
        ovstage_wait_op(instance, written.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
        ovstage_release_op(instance, written.op_index);
        const auto released = ovstage_release_query(instance, query);
        ovstage_wait_op(instance, released.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
        ovstage_release_op(instance, released.op_index);
        // The query wraps the caller-owned path list, so release the list after the query.
        path_dictionary_release_path_list_reference(dictionary, list);
        REQUIRE(fixture.state->advanceWriteFloor(ordinal).hasValue());

        auto values = fixture.state->read(std::vector<std::string>{ "/World/B", "/World/A" }, "speed", ordinal);
        REQUIRE(values.hasValue());
        CHECK(numeric(values.getValue()).device().isCpu());
        CHECK_EQ(numeric(values.getValue()).get<std::vector<float>>(), std::vector<float>{ 4.0f, 3.0f });
    }
}

TEST_CASE("An absent value fails a read as absent, naming the first listed path without it and what is missing")
{
    Fixture fixture;
    const auto mass = fixture.publish("/World/A", "mass", interfaces::Values(array::Array(std::vector<float>{ 2.f })));
    const auto checkAbsent = [&](const interfaces::Result<interfaces::Values>& read, const std::string& path,
                                 const std::string& attribute, interfaces::details::Absence absence,
                                 const std::string& message)
    {
        REQUIRE_FALSE(read.hasValue());
        const auto& status = read.getError();
        CAPTURE(status.message);
        CHECK_EQ(status.code, interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(status.message, message);
        CHECK_EQ(interfaces::details::getAbsence(status), absence);
        CHECK_EQ(std::get<std::string>(status.details.at("attribute")), attribute);
        CHECK_EQ(std::get<std::string>(status.details.at("path")), path);
        CHECK_EQ(status.details.size(), size_t{ 3 });
    };
    const auto noValue = [](const std::string& attribute, const std::string& path)
    { return "No value for attribute '" + attribute + "' at path '" + path + "'"; };
    struct Case
    {
        std::vector<std::string> paths;
        std::string attribute;
        std::string first;
        interfaces::details::Absence absence;
    };
    const std::vector<Case> cases{
        { { "/World/A" }, "nope", "/World/A", interfaces::details::Absence::eAttribute },
        { { "/" }, "nope", "/", interfaces::details::Absence::eAttribute },
        { { "/World/Missing" }, "nope", "/World/Missing", interfaces::details::Absence::ePrim },
        { { "/World/B", "/World/A" }, "mass", "/World/B", interfaces::details::Absence::eAttribute },
        { { "/World/A", "/World/Missing", "/World/B" }, "mass", "/World/Missing", interfaces::details::Absence::ePrim },
    };
    for (const auto& absent : cases)
    {
        CAPTURE(absent.first);
        CAPTURE(absent.attribute);
        const auto message = noValue(absent.attribute, absent.first);
        checkAbsent(fixture.state->read(absent.paths, absent.attribute, mass), absent.first, absent.attribute,
                    absent.absence, message);
        std::vector<uint64_t> ordinals;
        checkAbsent(fixture.state->read(interfaces::Query(absent.paths), absent.attribute, mass, &ordinals),
                    absent.first, absent.attribute, absent.absence, message);
    }

    // Multi-array values: a prim without a retained sample while another prim's publication is pending, and a released
    // publication.
    const std::string image = "image";
    const auto sample = array::Array(std::vector<int64_t>{ 1, 2, 3 }).reshape({ 1, 3 });
    const auto published = fixture.publish("/World/A", image, interfaces::Values::ArrayList{ sample });
    REQUIRE(fixture.state->write("/World/A", image, interfaces::Values::ArrayList{ sample }, published + 1));
    checkAbsent(fixture.state->read(std::vector<std::string>{ "/World/B", "/World/A" }, image, published), "/World/B",
                image, interfaces::details::Absence::eAttribute, "Runtime buffer has no publication");
    const std::string frame = "frame";
    const auto framed = fixture.publish("/World/B", frame, interfaces::Values::ArrayList{ sample });
    fixture.state->releaseArrays("/World/B", frame);
    checkAbsent(fixture.state->read(std::vector<std::string>{ "/World/B" }, frame, framed), "/World/B", frame,
                interfaces::details::Absence::eAttribute, "Runtime buffer publication was released");
}

TEST_CASE("multi-array values retain allocations across replacement and writer shutdown")
{
    Fixture fixture;
    const std::string attribute = "image";
    auto first = array::Array(std::vector<int64_t>{ 1, 2, 3 }).reshape({ 1, 3 });
    const auto pointer = static_cast<const array::Array&>(first).data();
    auto ordinal = fixture.publish("/World/A", attribute, interfaces::Values::ArrayList{ first });
    auto read = fixture.state->read("/World/A", attribute, ordinal);
    REQUIRE(read);
    auto held = std::get<interfaces::Values::ArrayList>(read.getValue().getStorage()).front();
    CHECK(static_cast<const array::Array&>(held).data() == pointer);
    auto secondWriter = WorldState::create(fixture.stageId).getValue();
    auto second = array::Array(std::vector<int64_t>{ 4, 5, 6 }).reshape({ 1, 3 });
    REQUIRE(secondWriter->write("/World/A", attribute, interfaces::Values::ArrayList{ second }, ++ordinal));
    REQUIRE(secondWriter->advanceWriteFloor(ordinal));
    fixture.state.reset();
    auto current = secondWriter->read("/World/A", attribute, ordinal);
    REQUIRE(current);
    CHECK(std::get<interfaces::Values::ArrayList>(current.getValue().getStorage())
              .front()
              .reshape({ 3 })
              .get<std::vector<int64_t>>() == std::vector<int64_t>{ 4, 5, 6 });
    secondWriter->releaseArrays("/World/A", attribute);
    CHECK(secondWriter->read("/World/A", attribute, ordinal).getError().code == interfaces::StatusCode::eInvalidArgument);
    secondWriter.reset();
    CHECK(held.reshape({ 3 }).get<std::vector<int64_t>>() == std::vector<int64_t>{ 1, 2, 3 });
}

TEST_CASE("multi-array writes validate every array batch before publication")
{
    Fixture fixture;
    const auto value = array::Array(std::vector<int64_t>{ 1, 2 }).reshape({ 1, 2 });
    CHECK_FALSE(fixture.state->checkWrite("/World/A", "image", interfaces::Values::ArrayList{}));
    CHECK_FALSE(fixture.state->checkWrite(
        std::vector<std::string>{ "/World/A", "/World/B" }, "image", interfaces::Values::ArrayList{ value }));
    CHECK(fixture.state->checkWrite("/World/A", "image", interfaces::Values::ArrayList{ value }));
}

TEST_CASE("pending multi-array publications preserve the latest sealed value")
{
    Fixture fixture;
    const std::string attribute = "image";
    auto value = array::Array(std::vector<int64_t>{ 1 }).reshape({ 1, 1 });
    auto ordinal = fixture.publish("/World/A", attribute, interfaces::Values::ArrayList{ value });
    for (int64_t next = 2; next < 20; ++next)
    {
        value = array::Array(std::vector<int64_t>{ next }).reshape({ 1, 1 });
        REQUIRE(fixture.state->write("/World/A", attribute, interfaces::Values::ArrayList{ value }, ordinal + 1));
        auto sealed = fixture.state->read("/World/A", attribute, ordinal);
        REQUIRE(sealed);
        CHECK(std::get<interfaces::Values::ArrayList>(sealed.getValue().getStorage()).front().get<int64_t>() == next - 1);
        REQUIRE(fixture.state->advanceWriteFloor(++ordinal));
        std::vector<uint64_t> publications;
        auto current =
            fixture.state->read(interfaces::Query(interfaces::Paths("/World/A")), attribute, ordinal, &publications);
        REQUIRE(current);
        CHECK(publications == std::vector<uint64_t>{ ordinal });
    }
}

TEST_CASE("multi-array writes reject scalar overwrites and reads report expired snapshots")
{
    Fixture fixture;
    const std::string attribute = "image";
    auto value = array::Array(std::vector<int64_t>{ 1 }).reshape({ 1, 1 });
    const auto first = fixture.publish("/World/A", attribute, interfaces::Values::ArrayList{ value });
    for (int i = 0; i < 4; ++i)
    {
        fixture.publish("/World/A", attribute, interfaces::Values::ArrayList{ value });
    }
    CHECK(fixture.state->read("/World/A", attribute, first).getError().code == interfaces::StatusCode::eOutOfRange);
    const auto ordinal = fixture.state->getWriteFloor().getValue();
    const auto rejected =
        fixture.state->write("/World/A", attribute,
                             interfaces::Values(array::Array(std::vector<int64_t>{ 1 }).reshape({ 1, 1 })), ordinal + 1);
    CHECK_FALSE(rejected);
    CHECK(rejected.getError().code == interfaces::StatusCode::eInvalidArgument);
    REQUIRE(fixture.state->read("/World/A", attribute, ordinal));
}

TEST_CASE("multi-array clone and removal preserve held storage")
{
    Fixture fixture;
    const auto value = array::Array(std::vector<int64_t>{ 42 }).reshape({ 1, 1 });
    auto ordinal = fixture.publish("/World/A", "image", interfaces::Values::ArrayList{ value });
    REQUIRE(fixture.state->clone("/World/A", { "/World/Clone" }, ++ordinal));
    REQUIRE(fixture.state->advanceWriteFloor(ordinal));
    auto cloned = fixture.state->read("/World/Clone", "image", ordinal);
    REQUIRE(cloned);
    const auto held = std::get<interfaces::Values::ArrayList>(cloned.getValue().getStorage()).front();
    CHECK(held.get<int64_t>() == 42);
    REQUIRE(fixture.state->removePrims({ "/World/Clone" }, ++ordinal));
    REQUIRE(fixture.state->advanceWriteFloor(ordinal));
    CHECK_FALSE(fixture.state->hasArrayValues({ "/World/Clone" }, "image"));
    CHECK_FALSE(fixture.state->read("/World/Clone", "image", ordinal));
    CHECK(held.get<int64_t>() == 42);
    REQUIRE(fixture.state->read("/World/A", "image", ordinal));
}

TEST_CASE("an unsealed removal keeps multi-array values readable below it and never exposes tokens")
{
    Fixture fixture;
    const auto value = array::Array(std::vector<int64_t>{ 4242 }).reshape({ 1, 1 });
    const auto sealed = fixture.publish("/World/A", "image", interfaces::Values::ArrayList{ value });
    REQUIRE(fixture.state->removePrims({ "/World/A" }, sealed + 1));

    CHECK(fixture.state->hasArrayValues({ "/World/A" }, "image"));
    auto before = fixture.state->read("/World/A", "image", sealed);
    REQUIRE(before);
    const auto* arrays = std::get_if<interfaces::Values::ArrayList>(&before.getValue().getStorage());
    REQUIRE(arrays);
    CHECK(arrays->front().get<int64_t>() == 4242);

    REQUIRE(fixture.state->advanceWriteFloor(sealed + 1));
    auto after = fixture.state->read("/World/A", "image", sealed + 1);
    REQUIRE_FALSE(after);
    CHECK(after.getError().code == interfaces::StatusCode::eInvalidArgument);
    CHECK_FALSE(fixture.state->hasArrayValues({ "/World/A" }, "image"));
}

TEST_CASE("pending multi-array publications are bounded without losing the sealed value")
{
    Fixture fixture;
    const auto value = array::Array(std::vector<int64_t>{ 42 }).reshape({ 1, 1 });
    const auto ordinal = fixture.publish("/World/A", "image", interfaces::Values::ArrayList{ value });
    for (uint64_t offset = 1; offset <= 4; ++offset)
    {
        REQUIRE(fixture.state->write("/World/A", "image", interfaces::Values::ArrayList{ value }, ordinal + offset));
    }
    const auto rejected = fixture.state->write("/World/A", "image", interfaces::Values::ArrayList{ value }, ordinal + 5);
    REQUIRE_FALSE(rejected);
    CHECK(rejected.getError().code == interfaces::StatusCode::ePreconditionFailed);
    REQUIRE(fixture.state->read("/World/A", "image", ordinal));
    REQUIRE(fixture.state->advanceWriteFloor(ordinal + 4));
    REQUIRE(fixture.state->write("/World/A", "image", interfaces::Values::ArrayList{ value }, ordinal + 5));
}

TEST_CASE("concurrent array readers observe coherent publications while a producer seals")
{
    Fixture fixture;
    const auto initial = array::Array(std::vector<int64_t>{ 0, 0 }).reshape({ 1, 2 });
    auto ordinal = fixture.publish("/World/A", "image", interfaces::Values::ArrayList{ initial });
    std::atomic<bool> done{ false };
    std::atomic<bool> coherent{ true };
    std::atomic<unsigned> reads{ 0 };
    std::thread reader(
        [&]
        {
            do
            {
                auto floor = fixture.state->getWriteFloor();
                if (!floor)
                {
                    coherent = false;
                    break;
                }
                auto value = fixture.state->read("/World/A", "image", floor.getValue());
                if (!value)
                {
                    if (value.getError().code != interfaces::StatusCode::eOutOfRange)
                    {
                        coherent = false;
                    }
                    continue;
                }
                const auto& columns = std::get<interfaces::Values::ArrayList>(value.getValue().getStorage());
                const auto pair = columns.front().reshape({ 2 }).get<std::vector<int64_t>>();
                if (pair[0] != pair[1])
                {
                    coherent = false;
                }
                ++reads;
            } while (!done);
        });
    std::string failure;
    for (int64_t index = 1; index <= 200 && failure.empty(); ++index)
    {
        auto value = array::Array(std::vector<int64_t>{ index, index }).reshape({ 1, 2 });
        auto written = fixture.state->write("/World/A", "image", interfaces::Values::ArrayList{ value }, ++ordinal);
        if (!written)
        {
            failure = "write: " + written.getError().message;
        }
        else if (auto sealed = fixture.state->advanceWriteFloor(ordinal); !sealed)
        {
            failure = "seal: " + sealed.getError().message;
        }
    }
    done = true;
    reader.join();
    CHECK_MESSAGE(failure.empty(), failure);
    CHECK(coherent.load());
    CHECK(reads.load() > 0);
}

TEST_CASE("canceled publications preserve sealed samples and permit repeated retries")
{
    int64_t count = 1;
    SUBCASE("one prim")
    {
    }
    SUBCASE("two prims")
    {
        count = 2;
    }
    const interfaces::Paths paths =
        count == 1 ? std::vector<std::string>{ "/World/A" } : std::vector<std::string>{ "/World/A", "/World/B" };
    Fixture fixture;
    const std::string attribute = "test:retained";
    const auto first = array::Array(std::vector<int64_t>(count, 7)).reshape({ count, int64_t{ 1 } });
    const auto next = array::Array(std::vector<int64_t>(count, 8)).reshape({ count, int64_t{ 1 } });
    const auto sealed = fixture.publish(paths, attribute, interfaces::Values::ArrayList{ first });
    for (int attempt = 0; attempt < 8; ++attempt)
    {
        auto failed = fixture.state->publishExclusive(
            [&](uint64_t ordinal) -> interfaces::Result<void>
            {
                auto written = fixture.state->write(paths, attribute, interfaces::Values::ArrayList{ next }, ordinal);
                INFO((written ? std::string() : written.getError().message));
                REQUIRE(written.hasValue());
                return interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eInternalError, "Injected metadata failure", {} });
            });
        CHECK_FALSE(failed.hasValue());
        auto value = fixture.state->read(paths, attribute, sealed);
        REQUIRE(value.hasValue());
        CHECK(std::get<interfaces::Values::ArrayList>(value.getValue().getStorage())[0]
                  .reshape({ count })
                  .get<std::vector<int64_t>>() == std::vector<int64_t>(count, 7));
    }
    REQUIRE(fixture.state
                ->publishExclusive(
                    [&](uint64_t ordinal)
                    { return fixture.state->write(paths, attribute, interfaces::Values::ArrayList{ next }, ordinal); })
                .hasValue());
    auto value = fixture.state->read(paths, attribute, sealed + 1);
    REQUIRE(value.hasValue());
    CHECK(std::get<interfaces::Values::ArrayList>(value.getValue().getStorage())[0]
              .reshape({ count })
              .get<std::vector<int64_t>>() == std::vector<int64_t>(count, 8));
}

TEST_CASE("a clone publishes the source's current multi-array value only at the clone ordinal")
{
    Fixture fixture;
    const auto sealedValue = array::Array(std::vector<int64_t>{ 1 }).reshape({ 1, 1 });
    const auto pendingValue = array::Array(std::vector<int64_t>{ 2 }).reshape({ 1, 1 });
    const auto sealed = fixture.publish("/World/A", "image", interfaces::Values::ArrayList{ sealedValue });
    REQUIRE(fixture.state->write("/World/A", "image", interfaces::Values::ArrayList{ pendingValue }, sealed + 1));
    REQUIRE(fixture.state->clone("/World/A", { "/World/Clone" }, sealed + 2));

    // The clone does not exist below its ordinal, so it must not expose the source's earlier samples.
    CHECK_FALSE(fixture.state->read("/World/Clone", "image", sealed));

    REQUIRE(fixture.state->advanceWriteFloor(sealed + 2));
    std::vector<uint64_t> ordinals;
    auto cloned = fixture.state->read(interfaces::Query(std::string("/World/Clone")), "image", sealed + 2, &ordinals);
    REQUIRE(cloned);
    CHECK(std::get<interfaces::Values::ArrayList>(cloned.getValue().getStorage()).front().get<int64_t>() == 2);
    CHECK(ordinals == std::vector<uint64_t>{ sealed + 2 });
    CHECK_FALSE(fixture.state->read("/World/Clone", "image", sealed + 1));
}

TEST_CASE("a held stage cannot close until its world state is destroyed")
{
    Fixture fixture;
    REQUIRE(fixture.state->holdStageOpen());
    REQUIRE(fixture.state->holdStageOpen());
    CHECK_FALSE(closeStage(fixture.stageId));
    fixture.state.reset();
    CHECK(closeStage(fixture.stageId));
}

TEST_CASE("multi-array publications can be canceled, released per path and discarded after removal")
{
    Fixture fixture;
    const auto one = array::Array(std::vector<int64_t>{ 1, 1 }).reshape({ 2, 1 });
    const auto two = array::Array(std::vector<int64_t>{ 2 }).reshape({ 1, 1 });
    const auto sealed = fixture.publish(
        std::vector<std::string>{ "/World/A", "/World/B" }, "image", interfaces::Values::ArrayList{ one });
    const auto attributes = WorldState::arrayAttributes(static_cast<ovstage_instance_t*>(getStagePtr(fixture.stageId)));
    CHECK(attributes->count("image") == 1);

    // A canceled publication keeps the sealed sample, and a retry at the same ordinal replaces it.
    REQUIRE(fixture.state->write("/World/A", "image", interfaces::Values::ArrayList{ two }, sealed + 1));
    fixture.state->cancelArrays("/World/A", "image", sealed + 1);
    REQUIRE(fixture.state->write("/World/A", "image", interfaces::Values::ArrayList{ two }, sealed + 1));
    REQUIRE(fixture.state->advanceWriteFloor(sealed + 1));
    auto retried = fixture.state->read("/World/A", "image", sealed + 1);
    REQUIRE(retried);
    CHECK(std::get<interfaces::Values::ArrayList>(retried.getValue().getStorage()).front().get<int64_t>() == 2);

    // Releasing one path leaves the other readable, and returns its values, including the retry.
    const auto released = fixture.state->releaseArrays("/World/A", "image");
    CHECK(std::any_of(released.begin(), released.end(),
                      [](const interfaces::Values::ArrayList& value) { return value.front().get<int64_t>() == 2; }));
    CHECK(fixture.state->releaseArrays("/World/A", "image").empty());
    CHECK(codeOf(fixture.state->read("/World/A", "image", sealed + 1)) == interfaces::StatusCode::eInvalidArgument);
    REQUIRE(fixture.state->read("/World/B", "image", sealed + 1));

    // Values of a prim removed by stage authoring are forgotten once discarded.
    REQUIRE(removePrim(fixture.stageId, "/World/B"));
    fixture.state->discardArrays({ "/World/B" }, {});
    CHECK_FALSE(fixture.state->hasArrayValues({ "/World/B" }, "image"));
}

TEST_CASE("released multi-array values live until the caller destroys them")
{
    // Declared first, so that it outlives a value that the fixture still retains.
    bool destroyed = false;
    Fixture fixture;
    {
        std::shared_ptr<std::byte[]> buffer(new std::byte[sizeof(int64_t)]{},
                                            [&destroyed](std::byte* data)
                                            {
                                                delete[] data;
                                                destroyed = true;
                                            });
        const auto value = array::Array::fromBuffer(std::move(buffer), sizeof(int64_t), { 1, 1 }, array::Dtype::Int64());
        fixture.publish("/World/A", "image", interfaces::Values::ArrayList{ value });
    }
    auto released = fixture.state->releaseArrays({}, {});
    REQUIRE(released.size() == 1);
    CHECK_FALSE(destroyed);
    released.clear();
    CHECK(destroyed);
}

TEST_CASE("closing a stage hands every writer's multi-array values to the caller")
{
    // Declared first, so that it outlives values that the fixture still retains.
    int destroyed = 0;
    Fixture fixture;
    const auto counted = [&destroyed]
    {
        std::shared_ptr<std::byte[]> buffer(new std::byte[sizeof(int64_t)]{},
                                            [&destroyed](std::byte* data)
                                            {
                                                delete[] data;
                                                ++destroyed;
                                            });
        return interfaces::Values::ArrayList{ array::Array::fromBuffer(
            std::move(buffer), sizeof(int64_t), { 1, 1 }, array::Dtype::Int64()) };
    };
    auto ordinal = fixture.publish("/World/A", "image", counted());
    auto second = WorldState::create(fixture.stageId).getValue();
    REQUIRE(second->write("/World/B", "image", counted(), ++ordinal));
    REQUIRE(second->advanceWriteFloor(ordinal));

    // A stage that is held open or in exclusive use stays open and hands over nothing.
    std::vector<interfaces::Values::ArrayList> released;
    {
        auto holder = WorldState::create(fixture.stageId).getValue();
        REQUIRE(holder->holdStageOpen());
        CHECK_FALSE(closeStageReleasingArrays(fixture.stageId, released));
        CHECK(released.empty());
    }
    {
        auto exclusive = WorldState::create(fixture.stageId).getValue();
        REQUIRE(exclusive->beginExclusiveUse());
        CHECK_FALSE(closeStageReleasingArrays(fixture.stageId, released));
        CHECK(released.empty());
    }

    REQUIRE(closeStageReleasingArrays(fixture.stageId, released));
    CHECK(released.size() == 2);
    CHECK(destroyed == 0);
    released.clear();
    CHECK(destroyed == 2);
}

TEST_CASE("repeated writes at one ordinal take one pending slot")
{
    Fixture fixture;
    const auto sealed = fixture.publish(
        "/World/A", "image", interfaces::Values::ArrayList{ array::Array(std::vector<int64_t>{ 0 }).reshape({ 1, 1 }) });
    for (int64_t value = 1; value <= 2 * static_cast<int64_t>(WorldState::s_kPublicationLimit); ++value)
    {
        REQUIRE(fixture.state->write(
            "/World/A", "image",
            interfaces::Values::ArrayList{ array::Array(std::vector<int64_t>{ value }).reshape({ 1, 1 }) }, sealed + 1));
    }
    REQUIRE(fixture.state->advanceWriteFloor(sealed + 1));
    auto value = fixture.state->read("/World/A", "image", sealed + 1);
    REQUIRE(value);
    CHECK(std::get<interfaces::Values::ArrayList>(value.getValue().getStorage()).front().get<int64_t>() ==
          2 * static_cast<int64_t>(WorldState::s_kPublicationLimit));
}

TEST_CASE("a sealed cancellation does not cost the latest sealed sample while publications are pending")
{
    Fixture fixture;
    const auto value = [](int64_t number) {
        return interfaces::Values::ArrayList{ array::Array(std::vector<int64_t>{ number }).reshape({ 1, 1 }) };
    };
    const auto sealed = fixture.publish("/World/A", "image", value(1));
    REQUIRE(fixture.state->write("/World/A", "image", value(2), sealed + 1));
    fixture.state->cancelArrays("/World/A", "image", sealed + 1);
    REQUIRE(fixture.state->advanceWriteFloor(sealed + 1));
    for (uint64_t offset = 2; offset < 2 + WorldState::s_kPublicationLimit; ++offset)
    {
        REQUIRE(fixture.state->write("/World/A", "image", value(static_cast<int64_t>(offset + 1)), sealed + offset));
    }
    auto latest = fixture.state->read("/World/A", "image", sealed + 1);
    REQUIRE(latest);
    CHECK(std::get<interfaces::Values::ArrayList>(latest.getValue().getStorage()).front().get<int64_t>() == 1);
}

TEST_CASE("A read of usd-schemas returns the names of the applied schemas")
{
    const auto stage =
        importStageFromString("#usda 1.0\ndef Xform \"A\" (\n    prepend apiSchemas = [\"PhysicsRigidBodyAPI\"]\n) {}\n");
    REQUIRE(stage >= 0);
    auto state = WorldState::create(stage);
    REQUIRE(state.hasValue());
    const auto floor = state.getValue()->getWriteFloor();
    REQUIRE(floor.hasValue());
    auto values =
        state.getValue()->read(interfaces::Query(std::vector<std::string>{ "/A" }), "usd-schemas", floor.getValue());
    REQUIRE(values.hasValue());
    std::vector<std::string> names;
    if (const auto* nested = std::get_if<interfaces::Values::NestedStringList>(&values.getValue().getStorage()))
    {
        REQUIRE_EQ(nested->size(), 1u);
        names = nested->front();
    }
    else
    {
        const auto* flat = std::get_if<interfaces::Values::StringList>(&values.getValue().getStorage());
        REQUIRE(flat != nullptr);
        names = *flat;
    }
    CHECK(std::find(names.begin(), names.end(), "PhysicsRigidBodyAPI") != names.end());
    state.getValue().reset();
    closeStage(stage);
}

TEST_CASE("A typed definePrim records its type's ancestry, which type queries match")
{
    Fixture fixture;
    definePrim(fixture.stageId, "/World/C", "Cube");
    CHECK(isA(fixture.stageId, "/World/C", "Gprim"));
    const auto floor = fixture.state->getWriteFloor();
    REQUIRE(floor.hasValue());
    auto values = fixture.state->read(
        interfaces::Query().contains("usd-prim-type-hierarchy", "Gprim"), "usd-path", floor.getValue());
    REQUIRE(values.hasValue());
    CHECK(std::get<std::vector<std::string>>(values.getValue().getStorage()) == std::vector<std::string>{ "/World/C" });
}

TEST_CASE("Removing prims that do not exist is a no-op")
{
    Fixture fixture;
    const auto before = fixture.state->getWriteFloor();
    REQUIRE(before.hasValue());
    REQUIRE(fixture.state->removePrims({ "/World/Missing" }, before.getValue() + 1));
    REQUIRE(fixture.state->advanceWriteFloor(before.getValue() + 1));
    // Nothing was stored: the existing prims stay, and no change was published at that ordinal.
    CHECK(isPrimValid(fixture.stageId, "/World/A"));
    auto changes = fixture.state->readChanges(before.getValue(), before.getValue() + 1);
    REQUIRE(changes.hasValue());
    CHECK(changes.getValue().empty());
    // A list that mixes both removes the prims that exist.
    REQUIRE(fixture.state->removePrims({ "/World/Missing", "/World/B" }, before.getValue() + 2));
    REQUIRE(fixture.state->advanceWriteFloor(before.getValue() + 2));
    CHECK_FALSE(isPrimValid(fixture.stageId, "/World/B"));
}

TEST_CASE("Schema queries use native ancestry and reject unsupported API hierarchies")
{
    const auto stage = importStageFromString("#usda 1.0\ndef OmniNuRecFieldAsset \"Field\" {}\n");
    REQUIRE(stage >= 0);
    definePrim(stage, "/DirectField", "OmniNuRecFieldAsset");
    definePrim(stage, "/Lidar", "OmniLidar");
    auto state = WorldState::create(stage);
    REQUIRE(state.hasValue());
    const auto floor = state.getValue()->getWriteFloor();
    REQUIRE(floor.hasValue());
    auto values = state.getValue()->read(
        interfaces::Query().contains("usd-prim-type-hierarchy", "Xformable"), "usd-path", floor.getValue());
    REQUIRE(values.hasValue());
    auto paths = std::get<std::vector<std::string>>(values.getValue().getStorage());
    std::sort(paths.begin(), paths.end());
    CHECK(paths == std::vector<std::string>{ "/Field", "/Lidar" });
    for (const auto& query : { interfaces::Query().has("usd-schemas-hierarchy"),
                               interfaces::Query().contains("usd-schemas-hierarchy", "PhysicsDriveAPI") })
    {
        const auto unsupported = state.getValue()->read(query, "usd-path", floor.getValue());
        REQUIRE_FALSE(unsupported.hasValue());
        CHECK(unsupported.getError().code == interfaces::StatusCode::eNotSupported);
    }
    state.getValue().reset();
    closeStage(stage);
}

namespace
{

/** @brief The prims that a HAS query on @p attribute selects, sorted. */
std::vector<std::string> holding(WorldState& state, std::string_view attribute, uint64_t ordinal)
{
    auto selected = state.read(interfaces::Query().has(attribute), "usd-path", ordinal);
    REQUIRE(selected.hasValue());
    auto paths = std::get<std::vector<std::string>>(selected.getValue().getStorage());
    std::sort(paths.begin(), paths.end());
    return paths;
}

/** @brief The prims of @p paths on which a read of @p attribute succeeds, sorted. */
std::vector<std::string> readable(WorldState& state,
                                  const std::vector<std::string>& paths,
                                  std::string_view attribute,
                                  uint64_t ordinal)
{
    std::vector<std::string> result;
    for (const auto& path : paths)
    {
        if (state.read(interfaces::Query(std::vector<std::string>{ path }), attribute, ordinal).hasValue())
        {
            result.push_back(path);
        }
    }
    std::sort(result.begin(), result.end());
    return result;
}

} // namespace

TEST_CASE("A query's stored layouts follow its prims being removed and defined again")
{
    Fixture fixture;
    const interfaces::Query query(std::vector<std::string>{ "/World/A" });
    const auto floats = interfaces::Values(array::Array(std::vector<float>{ 1.5f }));
    const auto integers = interfaces::Values(array::Array(std::vector<int64_t>{ 7 }));
    auto ordinal = fixture.floor + 1;
    REQUIRE(fixture.state->write(query, "x", floats, ordinal));
    REQUIRE(fixture.state->advanceWriteFloor(ordinal));
    // The query now knows /World/A stores x as float32, and refuses integers for it.
    CHECK(fixture.state->checkWrite(query, "x", integers).getError().code == interfaces::StatusCode::eInvalidArgument);
    const auto replace = [&](WorldState& remover)
    {
        ordinal = fixture.state->getWriteFloor().getValue() + 1;
        REQUIRE(remover.removePrims({ "/World/A" }, ordinal));
        REQUIRE(remover.advanceWriteFloor(ordinal));
        definePrim(fixture.stageId, "/World/A", "Xform");
        ordinal = fixture.state->getWriteFloor().getValue() + 1;
        // The prim defined again has no x yet, so the write declares it anew.
        REQUIRE(fixture.state->write(query, "x", integers, ordinal));
        REQUIRE(fixture.state->advanceWriteFloor(ordinal));
        auto read = fixture.state->read(query, "x", ordinal);
        REQUIRE(read);
        CHECK(numeric(read.getValue()).dtype() == array::Dtype::Int64());
    };
    SUBCASE("Removed through the same world state")
    {
        replace(*fixture.state);
    }
    SUBCASE("Removed through another world state of the stage")
    {
        auto other = WorldState::create(fixture.stageId);
        REQUIRE(other);
        replace(*other.getValue());
    }
    SUBCASE("Authored again on the stage before exclusive use")
    {
        // Stage authoring replaces the stored value; exclusive use forgets the authored layouts this object kept.
        REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "x"));
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "x", "int64"));
        REQUIRE(setPrimAttributeValues(fixture.stageId, { "/World/A" }, "x",
                                       array::Array(std::vector<int64_t>{ 3 }).reshape(array::Shape{ 1 }))
                    .front());
        REQUIRE(fixture.state->beginExclusiveUse());
        ordinal = fixture.state->getWriteFloor().getValue() + 1;
        REQUIRE(fixture.state->write(query, "x", integers, ordinal));
        REQUIRE(fixture.state->advanceWriteFloor(ordinal));
        fixture.state->endExclusiveUse();
    }
}

TEST_CASE("Has queries select the prims whose transform attributes a read sees")
{
    SUBCASE("Written by the transform setters")
    {
        Fixture fixture;
        std::vector<double> matrix(16, 0.0);
        matrix[0] = matrix[5] = matrix[10] = matrix[15] = 1.0;
        setXformLocalMatrices(fixture.stageId, { "/World/A" }, array::Array(matrix).reshape(array::Shape{ 1, 16 }));
        setXformResetXformStacks(fixture.stageId, { "/World/A" }, { true });
        const auto floor = fixture.state->getWriteFloor();
        REQUIRE(floor.hasValue());
        const std::vector<std::string> prims{ "/World", "/World/A", "/World/B" };
        for (const std::string_view attribute : { "omni:xform", "omni:resetXformStack" })
        {
            CAPTURE(attribute);
            CHECK(readable(*fixture.state, prims, attribute, floor.getValue()) == std::vector<std::string>{ "/World/A" });
            CHECK(holding(*fixture.state, attribute, floor.getValue()) == std::vector<std::string>{ "/World/A" });
        }
    }
    SUBCASE("Populated from an imported stage")
    {
        const auto stage = importStageFromString(R"(#usda 1.0
def Xform "Moved"
{
    double3 xformOp:translate = (0, 0, 1)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "Reset"
{
    uniform token[] xformOpOrder = ["!resetXformStack!"]
}
def Scope "Group"
{
}
)");
        REQUIRE(stage >= 0);
        auto state = WorldState::create(stage);
        REQUIRE(state.hasValue());
        const auto floor = state.getValue()->getWriteFloor();
        REQUIRE(floor.hasValue());
        auto all = state.getValue()->read(interfaces::Query().prefix("usd-path", "/"), "usd-path", floor.getValue());
        REQUIRE(all.hasValue());
        const auto prims = std::get<std::vector<std::string>>(all.getValue().getStorage());
        for (const std::string_view attribute : { "omni:xform", "omni:resetXformStack", "omni:fabric:worldMatrix" })
        {
            CAPTURE(attribute);
            const auto expected = readable(*state.getValue(), prims, attribute, floor.getValue());
            CHECK_FALSE(expected.empty());
            CHECK(holding(*state.getValue(), attribute, floor.getValue()) == expected);
        }
        state.getValue().reset();
        closeStage(stage);
    }
}

namespace
{

/** @brief The oldest ordinal whose changes a stage still tells apart, read natively; zero while it keeps them all. */
uint64_t oldestPreserved(int64_t stageId)
{
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
    ovstage_ordinal_query_handle_t handle = OVSTAGE_INVALID_ORDINAL_QUERY_HANDLE;
    ovstage_ordinal_t oldest = 0;
    details::complete(instance, ovstage_get_oldest_preserved_ordinal(instance, &handle), "Query oldest ordinal");
    details::check(ovstage_fetch_ordinal(instance, handle, OVSTAGE_TIMEOUT_INFINITE, &oldest), "Fetch oldest ordinal");
    details::complete(instance, ovstage_release_ordinal_query(instance, handle), "Release oldest ordinal");
    return oldest < 0 ? 0 : static_cast<uint64_t>(oldest);
}

/** @brief Write one double of an attribute to a prim at an ordinal natively, as a writer outside WorldState does. */
void writeNatively(int64_t stageId, const std::string& path, const std::string& name, uint64_t ordinal)
{
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
    const details::NativePathQuery query(instance, std::vector<std::string>{ path }, std::nothrow);
    REQUIRE(query.valid());
    double value = 1.0;
    int64_t shape = 1;
    DLTensor tensor{};
    tensor.data = &value;
    tensor.device = { kDLCPU, 0 };
    tensor.ndim = 1;
    tensor.dtype = { kDLFloat, 64, 1 };
    tensor.shape = &shape;
    ovstage_write_data_t data{};
    data.tensors = &tensor;
    data.tensor_count = 1;
    const ovx_token_or_string_t attribute{ OVX_INVALID_TOKEN, { name.data(), name.size() } };
    details::complete(instance,
                      ovstage_write_attribute(instance, query.handle(), attribute,
                                              static_cast<ovstage_ordinal_t>(ordinal), data, OVSTAGE_PRIM_MODE_UPSERT),
                      "Write natively");
}

/** @brief Seal natively, as a writer outside WorldState does. */
void sealNatively(int64_t stageId, uint64_t ordinal)
{
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
    ovstage_write_floor_desc_t description{};
    description.ordinal = static_cast<ovstage_ordinal_t>(ordinal);
    description.scope = OVSTAGE_SCOPE_ALL;
    details::complete(instance, ovstage_advance_write_floor(instance, &description), "Seal natively");
}

/** @brief The column ordinal OVStage reports for each present prim's value of an attribute, read at an ordinal. */
std::map<std::string, uint64_t> columnOrdinals(int64_t stageId,
                                               const std::vector<std::string>& paths,
                                               const std::string& name,
                                               uint64_t ordinal)
{
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
    const details::NativePathQuery query(instance, paths, std::nothrow);
    REQUIRE(query.valid());
    const auto token = details::internToken(instance, name);
    ovstage_ordinal_range_t range{};
    range.end_ordinal = static_cast<ovstage_ordinal_t>(ordinal);
    details::RetainedRead read(instance);
    details::complete(instance, ovstage_read_attributes(instance, query.handle(), &token, 1, range, read.getHandleSlot()),
                      "Read column ordinals", true);
    auto* dictionary = ovstage_get_path_dictionary(instance);
    std::map<std::string, uint64_t> ordinals;
    while (const auto* group = read.next())
    {
        for (size_t row = 0; row < group->prims.count; ++row)
        {
            if (details::rowPresent(*group, row))
            {
                ordinals[details::resolvePath(dictionary, group->prims, row)] =
                    isaacsim::common::ovstage::timelineOrdinal(group->ordinal);
            }
        }
    }
    return ordinals;
}

/** @brief Write one double of "weight" to each of the prims at an ordinal, as one write per prim. */
void writeWeight(WorldState& state, const std::vector<std::string>& paths, uint64_t ordinal)
{
    for (const auto& path : paths)
    {
        const auto written = state.write(
            interfaces::Paths{ path }, "weight", interfaces::Values(array::Array(std::vector<double>{ 1.0 })), ordinal);
        REQUIRE_MESSAGE(written.hasValue(), (written ? std::string() : written.getError().message));
    }
}

} // namespace

TEST_SUITE("WorldState publication ordinals")
{
    TEST_CASE("RecentOrdinals keeps the latest distinct ordinals and lists those in a range in order")
    {
        details::RecentOrdinals recent;
        CHECK(recent.within(0, 100).empty());
        for (const uint64_t ordinal : { 7, 3, 3, 9, 3 })
        {
            recent.record(ordinal);
        }
        CHECK(recent.within(0, 100) == std::vector<uint64_t>{ 3, 7, 9 });
        CHECK(recent.within(4, 9) == std::vector<uint64_t>{ 7, 9 });
        // Writers alternating between a few ordinals keep the older ones.
        for (int repeat = 0; repeat < 1000; ++repeat)
        {
            recent.record(repeat % 2 == 0 ? 11 : 12);
        }
        CHECK(recent.within(0, 100) == std::vector<uint64_t>{ 3, 7, 9, 11, 12 });
        // Only the newest distinct ordinals are kept.
        for (uint64_t ordinal = 100; ordinal < 100 + details::RecentOrdinals::s_kCapacity; ++ordinal)
        {
            recent.record(ordinal);
        }
        CHECK(recent.within(0, 99).empty());
        CHECK(recent.within(100, 1000).size() == details::RecentOrdinals::s_kCapacity);
    }

    TEST_CASE("A read reports when each prim's own value was published, not the newest change of its column")
    {
        Fixture fixture;
        const auto mass = [](double value) { return interfaces::Values(array::Array(std::vector<double>{ value })); };
        // /World holds a value since before any world-state write.
        REQUIRE(createPrimAttribute(fixture.stageId, "/World", "mass", "double"));
        REQUIRE(setPrimAttributeValues(fixture.stageId, { "/World" }, "mass",
                                       array::Array(std::vector<double>{ 9.0 })) == std::vector<bool>{ true });
        const auto authored = fixture.state->getWriteFloor().getValue();
        // B, then A, each at its own ordinal, sealed together.
        const auto first = authored + 1;
        const auto second = authored + 2;
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/B" }, "mass", mass(2.0), first));
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "mass", mass(1.0), second));
        REQUIRE(fixture.state->advanceWriteFloor(second, SealedWrites::eWorldStateOnly));
        fixture.floor = second;
        const auto ordinalsOf = [&](const std::vector<std::string>& paths, uint64_t ordinal)
        {
            std::vector<uint64_t> ordinals;
            const auto values = fixture.state->read(interfaces::Query(paths), "mass", ordinal, &ordinals);
            REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
            return ordinals;
        };
        // Each row is its own prim's, in any order and with repeats.
        CHECK(ordinalsOf({ "/World/A", "/World/B", "/World" }, second) ==
              std::vector<uint64_t>{ second, first, authored });
        CHECK(ordinalsOf({ "/World", "/World/A", "/World/B", "/World/A" }, second) ==
              std::vector<uint64_t>{ authored, second, first, second });
        CHECK(ordinalsOf({ "/World/B" }, second) == std::vector<uint64_t>{ first });
        // The stage keeps only the latest value of a column, so a read between two writes of it is refused.
        CHECK(fixture.state->read(std::vector<std::string>{ "/World/B" }, "mass", first).getError().code ==
              interfaces::StatusCode::eOutOfRange);

        // A plain read is unchanged.
        CHECK(numeric(fixture.state->read(std::vector<std::string>{ "/World/B", "/World/A" }, "mass", second).getValue())
                  .get<std::vector<double>>() == std::vector<double>{ 2.0, 1.0 });
    }

    TEST_CASE("Prims written at scattered ordinals each report their own newest write")
    {
        Fixture fixture;
        // Eight prims; P3 and P6 are written twice, so only their newer writes count.
        std::vector<std::string> prims;
        for (int index = 0; index < 8; ++index)
        {
            prims.push_back("/World/P" + std::to_string(index));
            definePrim(fixture.stageId, prims.back(), "Xform");
        }
        const auto base = fixture.state->getWriteFloor().getValue();
        const std::vector<std::pair<int, uint64_t>> writes{ { 3, 1 }, { 0, 2 },  { 5, 4 },  { 6, 5 },  { 2, 7 },
                                                            { 3, 8 }, { 7, 11 }, { 1, 12 }, { 6, 14 }, { 4, 15 } };
        // Another writer's outputs, recorded, so change reads place each prim's newest among them.
        std::vector<uint64_t> expected(prims.size());
        for (const auto& [prim, offset] : writes)
        {
            writeNatively(fixture.stageId, prims[prim], "mass", base + offset);
            fixture.state->recordForeignWrites(base + offset, false, ForeignWriteKind::eStructure);
            expected[prim] = base + offset;
        }
        const auto sealed = base + writes.back().second;
        REQUIRE(fixture.state->advanceWriteFloor(sealed, SealedWrites::eWorldStateOnly));
        fixture.floor = sealed;
        const std::vector<int> order{ 6, 1, 3, 7, 0, 4, 2, 5, 3 };
        std::vector<std::string> paths;
        std::vector<uint64_t> wanted;
        for (const auto index : order)
        {
            paths.push_back(prims[index]);
            wanted.push_back(expected[index]);
        }
        std::vector<uint64_t> ordinals;
        const auto values = fixture.state->read(interfaces::Query(paths), "mass", sealed, &ordinals);
        REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
        CHECK(ordinals == wanted);
    }

    TEST_CASE("A read of usd-schemas reports when each prim's own schemas were applied")
    {
        Fixture fixture;
        REQUIRE(applyApi(fixture.stageId, "/World/A", "PhysicsRigidBodyAPI"));
        const auto first = fixture.state->getWriteFloor().getValue();
        REQUIRE(applyApi(fixture.stageId, "/World/B", "PhysicsRigidBodyAPI"));
        const auto second = fixture.state->getWriteFloor().getValue();
        REQUIRE(first < second);
        std::vector<uint64_t> ordinals;
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "usd-schemas", second, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ first, second });

        // A removal is the prim's newest change.
        REQUIRE(applyApi(fixture.stageId, "/World/A", "PhysicsMassAPI"));
        REQUIRE(removeApi(fixture.stageId, "/World/A", "PhysicsMassAPI"));
        const auto removed = fixture.state->getWriteFloor().getValue();
        REQUIRE(applyApi(fixture.stageId, "/World/B", "PhysicsMassAPI"));
        const auto last = fixture.state->getWriteFloor().getValue();
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "usd-schemas", last, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ removed, last });

        // Once both changes predate the retained history, each reports the column ordinal, the newest change of either
        // prim.
        fixture.floor = last;
        for (int seal = 0; seal < 8; ++seal)
        {
            REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor));
        }
        REQUIRE(oldestPreserved(fixture.stageId) > last + 1);
        REQUIRE(fixture.state->read(interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }),
                                    "usd-schemas", fixture.floor, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ last, last });
    }

    TEST_CASE("Derived usd-path, usd-parent and usd-children report the read's ordinal, also for a new prim")
    {
        // OVStage records no changes of these attributes, so a change read could only place them before the history.
        Fixture fixture;
        for (int seal = 0; seal < 8; ++seal)
        {
            REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor));
        }
        const auto cloned = ++fixture.floor;
        REQUIRE(fixture.state->clone("/World/A", { "/World/C" }, cloned));
        REQUIRE(fixture.state->advanceWriteFloor(cloned));
        REQUIRE(oldestPreserved(fixture.stageId) <= cloned);
        definePrim(fixture.stageId, "/World/D", "Cube");
        const auto defined = fixture.state->getWriteFloor().getValue();
        for (const auto* attribute : { "usd-path", "usd-parent", "usd-children" })
        {
            std::vector<uint64_t> ordinals;
            REQUIRE(fixture.state->read(
                interfaces::Query(std::vector<std::string>{ "/World/D", "/World/C" }), attribute, defined, &ordinals));
            CHECK_MESSAGE((ordinals == std::vector<uint64_t>{ defined, defined }), attribute);
        }
    }

    TEST_CASE("findNewestChanges splits spans at the frontier, the hint, recent ordinals and otherwise the middle")
    {
        // Prims 0..7 with their newest changes; the reference answers each split, checks it starts within the history,
        // and counts the splits.
        const std::vector<int> prims{ 0, 1, 2, 3, 4, 5, 6, 7 };
        std::vector<int64_t> newest;
        int64_t frontier = 0;
        int splits = 0;
        const auto changedSince = [&](const std::vector<int>& span, int64_t start, std::vector<int>& changed)
        {
            CHECK(start >= frontier);
            CHECK(std::is_sorted(span.begin(), span.end()));
            ++splits;
            changed.clear();
            for (const auto prim : span)
            {
                if (newest[prim] >= start)
                {
                    changed.push_back(prim);
                }
            }
        };
        const auto find = [&](int64_t hint, const std::vector<int64_t>& recent)
        {
            splits = 0;
            return details::findNewestChanges(prims, frontier, 1000, hint, recent, changedSince);
        };
        frontier = 100;
        SUBCASE("Prims before the frontier take one split")
        {
            newest = { 5, 50, 99, 0, 7, 8, 9, 10 };
            CHECK(find(1000, {}) == std::vector<int64_t>(8, 99));
            CHECK(splits == 1);
        }
        SUBCASE("Prims at the hint take three splits")
        {
            newest = std::vector<int64_t>(8, 700);
            CHECK(find(700, {}) == newest);
            CHECK(splits == 3);
        }
        SUBCASE("Prims at recent ordinals are told apart without bisecting the range")
        {
            newest = { 101, 300, 300, 640, 999, 640, 101, 50 };
            const auto found = find(999, { 101, 300, 640, 999 });
            CHECK(found == std::vector<int64_t>{ 101, 300, 300, 640, 999, 640, 101, 99 });
            CHECK(splits <= 12);
        }
        SUBCASE("Prims at other ordinals are bisected")
        {
            newest = { 101, 333, 334, 640, 1000, 777, 102, 99 };
            const auto found = find(1000, { 500 });
            CHECK(found == std::vector<int64_t>{ 101, 333, 334, 640, 1000, 777, 102, 99 });
            CHECK(splits > 12);
        }
        SUBCASE("The end itself can be the frontier")
        {
            frontier = 1000;
            newest = { 1000, 999, 1000, 0, 1000, 1000, 1000, 1000 };
            CHECK(find(1000, { 1000 }) == std::vector<int64_t>{ 1000, 999, 1000, 999, 1000, 1000, 1000, 1000 });
        }
    }

    TEST_CASE("A value older than the retained history is exact, unless another writer may have written it since")
    {
        Fixture fixture;
        const auto mass = [](double value) { return interfaces::Values(array::Array(std::vector<double>{ value })); };
        // Seals that say only WorldState objects wrote, as a simulation's do.
        const auto publish = [&](const std::string& path, const std::string& attribute, double value)
        {
            const auto ordinal = ++fixture.floor;
            REQUIRE(fixture.state->write(interfaces::Paths{ path }, attribute, mass(value), ordinal));
            REQUIRE(fixture.state->advanceWriteFloor(ordinal, SealedWrites::eWorldStateOnly));
            return ordinal;
        };
        const auto gain = publish("/World/A", "gain", 5.0);
        const auto written = publish("/World/A", "mass", 1.0);
        // The stage keeps the change history of only its latest seals; later seals of B's value move it past A's.
        uint64_t newest = 0;
        for (int step = 0; step < 8; ++step)
        {
            newest = publish("/World/B", "mass", step);
        }
        REQUIRE(oldestPreserved(fixture.stageId) > written + 1);
        // Only WorldState objects wrote, so A's write, which they recorded, is its newest: exact, also beyond the
        // retained history.
        std::vector<uint64_t> ordinals;
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", fixture.floor, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ written, newest });
        // A read at an ordinal before the retained history is exact as well.
        std::vector<uint64_t> old;
        const auto earlier =
            fixture.state->read(interfaces::Query(std::vector<std::string>{ "/World/A" }), "gain", gain, &old);
        REQUIRE_MESSAGE(earlier.hasValue(), (earlier ? std::string() : earlier.getError().message));
        CHECK(old == std::vector<uint64_t>{ gain });

        // A writer outside WorldState writes B and seals natively: once that is older than the retained history, A
        // may have been written there too, so A reports it, an upper bound.
        const auto outside = ++fixture.floor;
        writeNatively(fixture.stageId, "/World/B", "mass", outside);
        sealNatively(fixture.stageId, outside);
        for (int step = 0; step < 8; ++step)
        {
            publish("/World/A", "gain", step);
        }
        REQUIRE(oldestPreserved(fixture.stageId) > outside + 1);
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", fixture.floor, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ outside, outside });
    }

    TEST_CASE("Clones, removals and aliases keep recorded publications exact beyond the retained history")
    {
        Fixture fixture;
        const auto mass = interfaces::Values(array::Array(std::vector<double>{ 1.0 }));
        const auto worldStateOnly = SealedWrites::eWorldStateOnly;
        const auto sealMany = [&]
        {
            for (int seal = 0; seal < 8; ++seal)
            {
                REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor, worldStateOnly));
            }
            REQUIRE(oldestPreserved(fixture.stageId) > fixture.floor - 7);
        };
        const auto ordinalsOf = [&](const std::vector<std::string>& paths, const std::string& attribute)
        {
            std::vector<uint64_t> ordinals;
            const auto values = fixture.state->read(interfaces::Query(paths), attribute, fixture.floor, &ordinals);
            REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
            return ordinals;
        };
        // Authored before any write, so no write is older than the authoring.
        definePrim(fixture.stageId, "/World/A/Kid", "Xform");
        fixture.floor = fixture.state->getWriteFloor().getValue();
        const auto written = ++fixture.floor;
        REQUIRE(fixture.state->write(interfaces::Query(std::vector<std::string>{ "/World/A", "/World/A/Kid" }), "mass",
                                     interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })), written));
        REQUIRE(fixture.state->advanceWriteFloor(written, worldStateOnly));
        // A clone writes every value of its subtree at its ordinal.
        const auto cloned = ++fixture.floor;
        REQUIRE(fixture.state->clone("/World/A", { "/World/C" }, cloned));
        REQUIRE(fixture.state->advanceWriteFloor(cloned, worldStateOnly));
        sealMany();
        CHECK(ordinalsOf({ "/World/C", "/World/C/Kid", "/World/A" }, "mass") ==
              std::vector<uint64_t>{ cloned, cloned, written });

        // A removal of the clone's root leaves its child, which still holds the value the clone wrote.
        const auto removed = ++fixture.floor;
        REQUIRE(fixture.state->removePrims({ "/World/C" }, removed));
        REQUIRE(fixture.state->advanceWriteFloor(removed, worldStateOnly));
        sealMany();
        CHECK(ordinalsOf({ "/World/C/Kid" }, "mass") == std::vector<uint64_t>{ cloned });
        // A removal forgets the prim's writes, so one cloned to its path again reports the new clone.
        const auto again = ++fixture.floor;
        REQUIRE(fixture.state->clone("/World/A", { "/World/C" }, again));
        REQUIRE(fixture.state->advanceWriteFloor(again, worldStateOnly));
        sealMany();
        CHECK(ordinalsOf({ "/World/C", "/World/C/Kid" }, "mass") == std::vector<uint64_t>{ again, again });

        // Aliases of a stored column share its record.
        const std::vector<double> matrix{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 7, 8, 9, 1 };
        const auto moved = ++fixture.floor;
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/B" }, "omni:xform",
                                     interfaces::Values(array::Array(std::vector<std::vector<double>>{ matrix })), moved));
        REQUIRE(fixture.state->advanceWriteFloor(moved, worldStateOnly));
        sealMany();
        CHECK(ordinalsOf({ "/World/B" }, "omni:xform") == std::vector<uint64_t>{ moved });
        CHECK(ordinalsOf({ "/World/B" }, "omni:fabric:localMatrix") == std::vector<uint64_t>{ moved });
    }

    TEST_CASE("Another writer's output that change reads may miss bounds every value read after it")
    {
        Fixture fixture;
        const auto one = interfaces::Values(array::Array(std::vector<double>{ 1.0 }));
        const auto worldStateOnly = SealedWrites::eWorldStateOnly;
        const auto written = ++fixture.floor;
        REQUIRE(fixture.state->write(interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass",
                                     interfaces::Values(array::Array(std::vector<double>{ 1.0, 1.0 })), written));
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "gain", one, written));
        REQUIRE(fixture.state->advanceWriteFloor(written, worldStateOnly));
        const auto output = ++fixture.floor;
        writeNatively(fixture.stageId, "/World/B", "mass", output);
        fixture.state->recordForeignWrites(output, true, ForeignWriteKind::eStructure);
        REQUIRE(fixture.state->advanceWriteFloor(output, worldStateOnly));
        std::vector<uint64_t> ordinals;
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", output, &ordinals));
        // B's write is found; A's may have been missed, so it reports the output. Gain may have been written too, but
        // OVStage reports no change of its column since the WorldState write, so it stays exact.
        CHECK(ordinals == std::vector<uint64_t>{ output, output });
        REQUIRE(fixture.state->read(interfaces::Query(std::vector<std::string>{ "/World/A" }), "gain", output, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ written });
    }

    TEST_CASE("Authoring outside WorldState leaves older values exact, found at a read or at the next seal")
    {
        const auto one = interfaces::Values(array::Array(std::vector<double>{ 1.0 }));
        for (const bool sealedAfter : { false, true })
        {
            CAPTURE(sealedAfter);
            Fixture fixture;
            const auto written = ++fixture.floor;
            REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "mass", one, written));
            REQUIRE(fixture.state->advanceWriteFloor(written, SealedWrites::eWorldStateOnly));
            // Authoring takes and seals ordinals of its own, which it records, so WorldState finds the floor it
            // advanced as authoring that change reads see, not as another writer that may have updated population.
            REQUIRE(createPrimAttribute(fixture.stageId, "/World/B", "mass", "double"));
            REQUIRE(setPrimAttributeValues(fixture.stageId, { "/World/B" }, "mass",
                                           array::Array(std::vector<double>{ 2.0 })) == std::vector<bool>{ true });
            const auto authored = fixture.state->getWriteFloor().getValue();
            REQUIRE(authored > written);
            auto end = authored;
            if (sealedAfter)
            {
                REQUIRE(fixture.state->advanceWriteFloor(++end, SealedWrites::eWorldStateOnly));
            }
            std::vector<uint64_t> ordinals;
            REQUIRE(fixture.state->read(
                interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", end, &ordinals));
            CHECK(ordinals == std::vector<uint64_t>{ written, authored });
        }
    }

    TEST_CASE("Authoring before the first WorldState keeps its values exact, as the stage records it from its opening")
    {
        const auto stageId = createStage();
        for (const auto* path : { "/World", "/World/A", "/World/B" })
        {
            definePrim(stageId, path, "Xform");
        }
        REQUIRE(createPrimAttribute(stageId, "/World/A", "mass", "double"));
        REQUIRE(createPrimAttribute(stageId, "/World/B", "mass", "double"));
        // Each authoring call takes and seals an ordinal of its own; B's is the newest of the column.
        for (const auto* path : { "/World/A", "/World/B" })
        {
            REQUIRE(setPrimAttributeValues(stageId, { path }, "mass", array::Array(std::vector<double>{ 1.0 })) ==
                    std::vector<bool>{ true });
        }
        auto state = std::move(WorldState::create(stageId).getValue());
        const auto end = state->getWriteFloor().getValue();
        std::vector<uint64_t> ordinals;
        REQUIRE(
            state->read(interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", end, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ end - 1, end });
        state.reset();
        closeStage(stageId);
    }

    TEST_CASE("A native seal outside the library bounds every older value, as change reads may miss its writes")
    {
        const auto one = interfaces::Values(array::Array(std::vector<double>{ 1.0 }));
        for (const bool sealedAfter : { false, true })
        {
            CAPTURE(sealedAfter);
            Fixture fixture;
            const auto written = ++fixture.floor;
            REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "mass", one, written));
            REQUIRE(fixture.state->advanceWriteFloor(written, SealedWrites::eWorldStateOnly));
            // A writer that records nothing writes and seals natively; it may have updated population.
            const auto outside = ++fixture.floor;
            writeNatively(fixture.stageId, "/World/B", "mass", outside);
            sealNatively(fixture.stageId, outside);
            auto end = outside;
            if (sealedAfter)
            {
                REQUIRE(fixture.state->advanceWriteFloor(++end, SealedWrites::eWorldStateOnly));
            }
            std::vector<uint64_t> ordinals;
            REQUIRE(fixture.state->read(
                interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", end, &ordinals));
            CHECK(ordinals == std::vector<uint64_t>{ outside, outside });
        }
    }

    TEST_CASE("A change found in a range whose writes reads may miss is bounded by the range, unless it is one ordinal")
    {
        Fixture fixture;
        const auto written = ++fixture.floor;
        REQUIRE(fixture.state->write(interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass",
                                     interfaces::Values(array::Array(std::vector<double>{ 1.0, 1.0 })), written));
        REQUIRE(fixture.state->advanceWriteFloor(written, SealedWrites::eWorldStateOnly));
        // A seal of any writer covers a change of A that reads find, and a later ordinal that may hold population
        // updates, which can write A again unseen; B's change there moves the column past it.
        const auto changed = ++fixture.floor;
        writeNatively(fixture.stageId, "/World/A", "mass", changed);
        const auto later = ++fixture.floor;
        writeNatively(fixture.stageId, "/World/B", "mass", later);
        REQUIRE(fixture.state->advanceWriteFloor(later));
        std::vector<uint64_t> ordinals;
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", later, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ later, later });
        // A recorded output of one ordinal places a change found there exactly.
        const auto output = ++fixture.floor;
        writeNatively(fixture.stageId, "/World/A", "mass", output);
        fixture.state->recordForeignWrites(output, true, ForeignWriteKind::eStructure);
        REQUIRE(fixture.state->advanceWriteFloor(output, SealedWrites::eWorldStateOnly));
        const auto last = ++fixture.floor;
        writeNatively(fixture.stageId, "/World/B", "mass", last);
        fixture.state->recordForeignWrites(last, false, ForeignWriteKind::eStructure);
        REQUIRE(fixture.state->advanceWriteFloor(last, SealedWrites::eWorldStateOnly));
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", last, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ output, last });
        // A later change of another attribute in such a seal leaves the column of A's value unchanged, so OVStage's
        // column ordinal keeps A's value exact.
        const auto own = ++fixture.floor;
        writeNatively(fixture.stageId, "/World/A", "mass", own);
        const auto other = ++fixture.floor;
        writeNatively(fixture.stageId, "/World/B", "gain", other);
        REQUIRE(fixture.state->advanceWriteFloor(other));
        REQUIRE(fixture.state->read(interfaces::Query(std::vector<std::string>{ "/World/A" }), "mass", other, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ own });
    }

    TEST_CASE("recordForeignWrites lets a seal of WorldState writes cover another writer's recorded writes")
    {
        Fixture fixture;
        const auto worldStateOnly = SealedWrites::eWorldStateOnly;
        const auto written = ++fixture.floor;
        REQUIRE(fixture.state->write(interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass",
                                     interfaces::Values(array::Array(std::vector<double>{ 1.0, 1.0 })), written));
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "gain",
                                     interfaces::Values(array::Array(std::vector<double>{ 1.0 })), written));
        REQUIRE(fixture.state->advanceWriteFloor(written, worldStateOnly));
        // Another writer writes B's mass, records it, and a seal that names only WorldState writes covers it.
        const auto outside = ++fixture.floor;
        writeNatively(fixture.stageId, "/World/B", "mass", outside);
        fixture.state->recordForeignWrites(outside, false, ForeignWriteKind::eStructure);
        REQUIRE(fixture.state->advanceWriteFloor(outside, worldStateOnly));
        // Change reads tell which values it wrote while the stage retains them.
        std::vector<uint64_t> ordinals;
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", outside, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ written, outside });
        REQUIRE(
            fixture.state->read(interfaces::Query(std::vector<std::string>{ "/World/A" }), "gain", outside, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ written });
        // Once that history is gone, it may have written any value: none is earlier than its write or after the read.
        for (int seal = 0; seal < 10; ++seal)
        {
            REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor, worldStateOnly));
        }
        REQUIRE(oldestPreserved(fixture.stageId) > outside + 1);
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", fixture.floor, &ordinals));
        CHECK(ordinals[0] >= written);
        CHECK(ordinals[1] >= outside);
        CHECK(ordinals[1] <= fixture.floor);
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A" }), "gain", fixture.floor, &ordinals));
        CHECK(ordinals[0] >= written);
        CHECK(ordinals[0] <= fixture.floor);
    }

    TEST_CASE("A native write at an ordinal WorldState also wrote at is never reported earlier")
    {
        const auto worldStateOnly = SealedWrites::eWorldStateOnly;
        const auto one = interfaces::Values(array::Array(std::vector<double>{ 1.0 }));
        for (const bool sealedNatively : { true, false })
        {
            CAPTURE(sealedNatively);
            Fixture fixture;
            for (int seal = 0; seal < 10; ++seal)
            {
                REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor, worldStateOnly));
            }
            const auto shared = ++fixture.floor;
            REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "mass", one, shared));
            writeNatively(fixture.stageId, "/World/B", "mass", shared);
            if (sealedNatively)
            {
                sealNatively(fixture.stageId, shared);
            }
            else
            {
                REQUIRE(fixture.state->advanceWriteFloor(shared));
            }
            std::vector<uint64_t> ordinals;
            REQUIRE(fixture.state->read(
                interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", shared, &ordinals));
            CHECK(ordinals == std::vector<uint64_t>{ shared, shared });
            for (int seal = 0; seal < 10; ++seal)
            {
                REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor, worldStateOnly));
            }
            REQUIRE(oldestPreserved(fixture.stageId) > shared + 1);
            REQUIRE(fixture.state->read(interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass",
                                        fixture.floor, &ordinals));
            CHECK(ordinals[0] >= shared);
            CHECK(ordinals[1] >= shared);
        }
    }

    TEST_CASE("A native output's transform journal is reported at its output")
    {
        Fixture fixture;
        for (int seal = 0; seal < 10; ++seal)
        {
            REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor, SealedWrites::eWorldStateOnly));
        }
        auto* native = static_cast<ovstage_instance_t*>(getStagePtr(fixture.stageId));
        const ovx_string_t text{ "/World/A", 8 };
        ovx_primpath_t prim = OVX_INVALID_PRIMPATH;
        REQUIRE(path_dictionary_create_paths_from_strings(ovstage_get_path_dictionary(native), &text, 1, &prim).status ==
                OVX_API_SUCCESS);
        const std::vector<double> pose{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 9, 0, 0, 1 };
        isaacsim::common::ovstage::TransformJournalWriter writer;
        isaacsim::common::ovstage::TransformJournalBatch batch;
        batch.add(&prim, pose.data(), 1);
        const auto output = ++fixture.floor;
        std::string failure;
        REQUIRE_MESSAGE(writer.publish(native, batch, output - 1, output, &failure), failure);
        // A host on the simulation's own stage records the output, which counts as a write of every attribute.
        fixture.state->recordForeignWrites(output, false, ForeignWriteKind::eStructure);
        REQUIRE(fixture.state->advanceWriteFloor(output, SealedWrites::eWorldStateOnly));
        std::vector<uint64_t> ordinals;
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ isaacsim::common::ovstage::g_kTransformJournalPrimPath }),
            isaacsim::common::ovstage::g_kTransformJournalAttribute, output, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ output });
    }

    TEST_CASE("Beyond 64 untracked ranges the ordinals come from change reads alone, bounded by writes they may miss")
    {
        Fixture fixture;
        const auto worldStateOnly = SealedWrites::eWorldStateOnly;
        const auto written = ++fixture.floor;
        REQUIRE(fixture.state->write(interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass",
                                     interfaces::Values(array::Array(std::vector<double>{ 1.0, 1.0 })), written));
        REQUIRE(fixture.state->advanceWriteFloor(written, worldStateOnly));
        // Another writer's outputs at many ordinals of one seal, all within the retained history.
        uint64_t native = 0;
        for (int output = 0; output < 70; ++output)
        {
            native = ++fixture.floor;
            writeNatively(fixture.stageId, "/World/B", "mass", native);
            fixture.state->recordForeignWrites(native, false, ForeignWriteKind::eStructure);
        }
        REQUIRE(fixture.state->advanceWriteFloor(native, worldStateOnly));
        REQUIRE(oldestPreserved(fixture.stageId) <= written);
        std::vector<uint64_t> ordinals;
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", fixture.floor, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ written, native });
        // A write the change reads may miss may have changed either prim.
        const auto missable = ++fixture.floor;
        writeNatively(fixture.stageId, "/World/B", "mass", missable);
        fixture.state->recordForeignWrites(missable, true, ForeignWriteKind::eStructure);
        REQUIRE(fixture.state->advanceWriteFloor(missable, worldStateOnly));
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", missable, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ missable, missable });
    }

    TEST_CASE("A read before the retained history of a stage authored before its first WorldState succeeds")
    {
        const auto stageId = createStage();
        definePrim(stageId, "/World", "Xform");
        definePrim(stageId, "/World/A", "Xform");
        REQUIRE(createPrimAttribute(stageId, "/World/A", "mass", "double"));
        REQUIRE(setPrimAttributeValues(stageId, { "/World/A" }, "mass", array::Array(std::vector<double>{ 1.0 })) ==
                std::vector<bool>{ true });
        for (int index = 0; index < 12; ++index)
        {
            definePrim(stageId, "/World/P" + std::to_string(index), "Xform");
        }
        // The ledger starts now: every ordinal up to this floor is one untracked range, which straddles the frontier.
        auto state = std::move(WorldState::create(stageId).getValue());
        const auto frontier = oldestPreserved(stageId);
        uint64_t end = 0;
        while (end < frontier && !state->read(std::vector<std::string>{ "/World/A" }, "mass", end))
        {
            ++end;
        }
        REQUIRE(end < frontier);
        std::vector<uint64_t> ordinals;
        const auto read = state->read(interfaces::Query(std::vector<std::string>{ "/World/A" }), "mass", end, &ordinals);
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        CHECK(ordinals[0] <= end);
        state.reset();
        closeStage(stageId);
    }

    TEST_CASE("A column OVStage derives at seals is never answered from WorldState writes")
    {
        Fixture fixture;
        const auto worldStateOnly = SealedWrites::eWorldStateOnly;
        const auto matrix = [](double x)
        {
            return interfaces::Values(
                array::Array(std::vector<std::vector<double>>{ { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, 0, 0, 1 } }));
        };
        const auto direct = ++fixture.floor;
        const auto wrote =
            fixture.state->write(interfaces::Paths{ "/World/A" }, "omni:fabric:worldMatrix", matrix(1), direct);
        REQUIRE_MESSAGE(wrote.hasValue(), (wrote ? std::string() : wrote.getError().message));
        REQUIRE(fixture.state->advanceWriteFloor(direct, worldStateOnly));
        // A local transform written later makes OVStage record a change of the world matrix, which no WorldState write
        // made.
        const auto moved = ++fixture.floor;
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "omni:xform", matrix(2), moved));
        REQUIRE(fixture.state->advanceWriteFloor(moved, worldStateOnly));
        std::vector<uint64_t> ordinals;
        const auto values = fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A" }), "omni:fabric:worldMatrix", moved, &ordinals);
        REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
        CHECK(ordinals == std::vector<uint64_t>{ moved });
        // A write the change reads may miss, as the column's newest change, may have changed A's world matrix too.
        const auto missable = ++fixture.floor;
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/B" }, "omni:fabric:worldMatrix", matrix(3), missable));
        fixture.state->recordForeignWrites(missable, true, ForeignWriteKind::eStructure);
        REQUIRE(fixture.state->advanceWriteFloor(missable, worldStateOnly));
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A" }), "omni:fabric:worldMatrix", missable, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ missable });
        // World visibility, which floor advances derive from visibility, is not answered from WorldState writes either.
        CHECK(details::isDerivedColumn("omni:fabric:worldMatrix"));
        CHECK(details::isDerivedColumn("_worldVisibility"));
        CHECK_FALSE(details::isDerivedColumn("omni:fabric:localMatrix"));
    }

    TEST_CASE("A value older than the retained history reports the column ordinal OVStage gives its newest change")
    {
        // The bound before the retained history relies on OVStage reporting the column's newest change at or below the
        // read as the column ordinal (ovstage_read_column_t::ordinal), which its contract calls informational.
        Fixture fixture;
        const auto written = fixture.publish(std::vector<std::string>{ "/World/A" }, "mass",
                                             interfaces::Values(array::Array(std::vector<double>{ 1.0 })));
        for (int seal = 0; seal < 8; ++seal)
        {
            REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor));
        }
        REQUIRE(oldestPreserved(fixture.stageId) > written + 1);
        std::vector<uint64_t> ordinals;
        REQUIRE(fixture.state->read(
            interfaces::Query(std::vector<std::string>{ "/World/A" }), "mass", fixture.floor, &ordinals));
        CHECK(ordinals == std::vector<uint64_t>{ written });
    }

    TEST_CASE("Per-prim ordinals match a reference over seeded writes, seals and reads, with writers outside WorldState")
    {
        // Prims of three types, so a read returns several native groups.
        constexpr int kPrims = 120;
        Fixture fixture;
        std::vector<std::string> names;
        for (int index = 0; index < kPrims; ++index)
        {
            names.push_back("/World/P" + std::to_string(index));
            definePrim(fixture.stageId, names.back(), index % 3 == 0 ? "Xform" : (index % 3 == 1 ? "Scope" : "Cube"));
        }
        fixture.floor = fixture.state->getWriteFloor().getValue();
        std::mt19937_64 random(12345);
        // The newest write of each prim, and of any prim; the ordinals writers outside WorldState may have written at,
        // as the seals declare them.
        std::map<std::string, uint64_t> newest;
        uint64_t newestAny = 0;
        std::set<uint64_t> untracked;
        // Ordinals of other writers' outputs that change reads may miss, floors other writers advanced included, and
        // the clone roots so far.
        std::set<uint64_t> opaque;
        std::vector<std::string> clones;
        const auto worldStateOnly = SealedWrites::eWorldStateOnly;
        int exact = 0;
        int bounded = 0;
        int older = 0;
        for (int round = 0; round < 80; ++round)
        {
            // WorldState writes of prims each at their own ordinal or sharing ordinals, sealed as WorldState-only or
            // as any writer; only another attribute; seals alone; values authored outside world-state access; native
            // writes recorded as another writer's; native writes sealed natively; native writes sealed through
            // WorldState as by any writer; native writes at an ordinal WorldState also wrote at; recorded native writes
            // change reads may miss; clones, some with children; removals of clone roots, which leave their children;
            // native writes of two prims at two ordinals sealed together as by any writer.
            const int kind = static_cast<int>(random() % 14);
            const auto before = fixture.floor;
            uint64_t ordinal = fixture.floor + 1 + random() % 3;
            if (kind < 2 || kind == 7)
            {
                std::vector<std::string> picked = names;
                std::shuffle(picked.begin(), picked.end(), random);
                picked.resize(1 + random() % kPrims);
                for (size_t next = 0; next < picked.size(); ++ordinal)
                {
                    const size_t count = kind == 0 ? 1 : 1 + random() % 8;
                    const std::vector<std::string> part(
                        picked.begin() + next, picked.begin() + std::min(picked.size(), next + count));
                    writeWeight(*fixture.state, part, ordinal);
                    for (const auto& path : part)
                    {
                        newest[path] = ordinal;
                    }
                    newestAny = ordinal;
                    next += count;
                }
                fixture.floor = ordinal - 1;
                if (kind == 7)
                {
                    // Sealed as any writer: every ordinal since the previous seal, also those WorldState wrote at, as
                    // another writer may have written them too, and updated population.
                    REQUIRE(fixture.state->advanceWriteFloor(fixture.floor));
                    for (auto gap = before + 1; gap <= fixture.floor; ++gap)
                    {
                        untracked.insert(gap);
                        opaque.insert(gap);
                    }
                }
                else
                {
                    REQUIRE(fixture.state->advanceWriteFloor(fixture.floor, worldStateOnly));
                }
            }
            else if (kind == 2)
            {
                for (int write = 0; write < 5; ++write)
                {
                    REQUIRE(fixture.state->write(interfaces::Paths{ names[random() % kPrims] }, "other",
                                                 interfaces::Values(array::Array(std::vector<double>{ 1.0 })), ordinal++));
                }
                fixture.floor = ordinal - 1;
                REQUIRE(fixture.state->advanceWriteFloor(fixture.floor, worldStateOnly));
            }
            else if (kind == 3)
            {
                for (auto seals = 1 + random() % 3; seals > 0; --seals)
                {
                    REQUIRE(fixture.state->advanceWriteFloor(++fixture.floor, worldStateOnly));
                }
            }
            else if (kind == 4)
            {
                // Authoring takes and seals its own ordinals.
                const auto& path = names[random() % kPrims];
                REQUIRE(createPrimAttribute(fixture.stageId, path, "weight", "double"));
                REQUIRE(setPrimAttributeValues(fixture.stageId, { path }, "weight",
                                               array::Array(std::vector<double>{ 1.0 })) == std::vector<bool>{ true });
                fixture.floor = fixture.state->getWriteFloor().getValue();
                newest[path] = fixture.floor;
                newestAny = fixture.floor;
                // Authoring records its ordinals, as writes change reads see.
                for (auto gap = before + 1; gap <= fixture.floor; ++gap)
                {
                    untracked.insert(gap);
                }
            }
            else if (kind == 9)
            {
                // A native write at the ordinal of a WorldState write, sealed as any writer.
                const auto& tracked = names[random() % kPrims];
                const auto& outside = names[random() % kPrims];
                writeWeight(*fixture.state, { tracked }, ordinal);
                writeNatively(fixture.stageId, outside, "weight", ordinal);
                newest[tracked] = ordinal;
                newest[outside] = ordinal;
                newestAny = ordinal;
                fixture.floor = ordinal;
                REQUIRE(fixture.state->advanceWriteFloor(ordinal));
                for (auto gap = before + 1; gap <= fixture.floor; ++gap)
                {
                    untracked.insert(gap);
                    opaque.insert(gap);
                }
            }
            else if (kind == 10)
            {
                // An output that change reads may miss: every value read after it may have been written there.
                const auto& path = names[random() % kPrims];
                writeNatively(fixture.stageId, path, "weight", ordinal);
                newest[path] = ordinal;
                newestAny = ordinal;
                fixture.floor = ordinal;
                fixture.state->recordForeignWrites(ordinal, true, ForeignWriteKind::eStructure);
                REQUIRE(fixture.state->advanceWriteFloor(ordinal, worldStateOnly));
                untracked.insert(ordinal);
                opaque.insert(ordinal);
            }
            else if (kind == 11 && !newest.empty())
            {
                // A clone of a prim with a value writes every value of its subtree, its children's too.
                const auto pick = [&]
                {
                    auto source = newest.begin();
                    std::advance(source, static_cast<std::ptrdiff_t>(random() % newest.size()));
                    return source->first;
                };
                std::vector<std::string> copied;
                const auto cloneTo = [&](const std::string& source, const std::string& target)
                {
                    REQUIRE(fixture.state->clone(source, { target }, ordinal));
                    copied.push_back(target);
                    for (auto entry = newest.upper_bound(source + "/");
                         entry != newest.end() && entry->first.rfind(source + "/", 0) == 0; ++entry)
                    {
                        copied.push_back(target + entry->first.substr(source.size()));
                    }
                };
                const auto target = "/World/C" + std::to_string(clones.size());
                cloneTo(pick(), target);
                // Half the clones get a child of their own, cloned into the subtree.
                if (random() % 2 == 0)
                {
                    cloneTo(pick(), target + "/Kid");
                }
                for (const auto& path : copied)
                {
                    newest[path] = ordinal;
                }
                newestAny = ordinal;
                clones.push_back(target);
                fixture.floor = ordinal;
                REQUIRE(fixture.state->advanceWriteFloor(ordinal, worldStateOnly));
            }
            else if (kind == 12 && !clones.empty() && newest.count(clones.back()))
            {
                // A removal of a clone's root, whose value is gone; its children keep theirs.
                REQUIRE(fixture.state->removePrims({ clones.back() }, ordinal));
                newest.erase(clones.back());
                // A removal changes the column too, so no read goes before it.
                newestAny = ordinal;
                fixture.floor = ordinal;
                REQUIRE(fixture.state->advanceWriteFloor(ordinal, worldStateOnly));
            }
            else if (kind == 13)
            {
                // Two prims of one type, which share their columns unless their attributes differ, written natively at
                // two ordinals and sealed together as by any writer: the second ordinal may hold writes that change
                // reads miss, also of the first prim.
                const auto first = static_cast<size_t>(random() % kPrims);
                const auto second = (first + 3 * (1 + random() % (kPrims / 3 - 1))) % kPrims;
                writeNatively(fixture.stageId, names[first], "weight", ordinal);
                writeNatively(fixture.stageId, names[second], "weight", ordinal + 1);
                newest[names[first]] = ordinal;
                newest[names[second]] = ordinal + 1;
                newestAny = ordinal + 1;
                fixture.floor = ordinal + 1;
                REQUIRE(fixture.state->advanceWriteFloor(fixture.floor));
                for (auto gap = before + 1; gap <= fixture.floor; ++gap)
                {
                    untracked.insert(gap);
                    opaque.insert(gap);
                }
            }
            else if (kind == 5)
            {
                // Another writer's output, recorded, then sealed as only WorldState objects and recorded writers.
                const auto& path = names[random() % kPrims];
                writeNatively(fixture.stageId, path, "weight", ordinal);
                newest[path] = ordinal;
                newestAny = ordinal;
                fixture.floor = ordinal;
                fixture.state->recordForeignWrites(ordinal, false, ForeignWriteKind::eStructure);
                REQUIRE(fixture.state->advanceWriteFloor(ordinal, worldStateOnly));
                untracked.insert(ordinal);
            }
            else
            {
                // A writer that writes natively, and seals natively or through WorldState as any writer.
                const auto& path = names[random() % kPrims];
                writeNatively(fixture.stageId, path, "weight", ordinal);
                newest[path] = ordinal;
                newestAny = ordinal;
                fixture.floor = ordinal + (kind == 8 ? 1 : 0);
                if (kind == 8)
                {
                    REQUIRE(fixture.state->advanceWriteFloor(fixture.floor));
                }
                else
                {
                    sealNatively(fixture.stageId, fixture.floor);
                }
                // A writer that records nothing, sealed either way, may have updated population.
                for (auto gap = before + 1; gap <= fixture.floor; ++gap)
                {
                    untracked.insert(gap);
                    opaque.insert(gap);
                }
            }
            const auto frontier = oldestPreserved(fixture.stageId);
            for (int read = 0; read < 6 && !newest.empty(); ++read)
            {
                // Reads at the floor and, when no prim was written after it, at an older ordinal.
                uint64_t end = fixture.floor;
                if (read >= 4)
                {
                    if (newestAny >= fixture.floor)
                    {
                        continue;
                    }
                    end = newestAny + random() % (fixture.floor - newestAny + 1);
                    ++older;
                }
                std::vector<std::string> paths;
                for (const auto& entry : newest)
                {
                    paths.push_back(entry.first);
                }
                std::shuffle(paths.begin(), paths.end(), random);
                paths.resize(1 + random() % paths.size());
                // Repeated paths, interleaved.
                const size_t distinct = paths.size();
                for (size_t repeat = 0; repeat < distinct / 3; ++repeat)
                {
                    paths.insert(paths.begin() + static_cast<std::ptrdiff_t>(random() % paths.size()),
                                 paths[random() % distinct]);
                }
                const std::set<std::string> distinctPaths(paths.begin(), paths.end());
                std::vector<uint64_t> ordinals;
                const auto values = fixture.state->read(interfaces::Query(paths), "weight", end, &ordinals);
                REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
                REQUIRE(ordinals.size() == paths.size());
                // The derived usd-parent, which records no changes, reports the read's ordinal.
                std::vector<uint64_t> parents;
                REQUIRE(fixture.state->read(interfaces::Query(paths), "usd-parent", end, &parents));
                CHECK(parents == std::vector<uint64_t>(paths.size(), end));
                const auto columns = columnOrdinals(
                    fixture.stageId, std::vector<std::string>(distinctPaths.begin(), distinctPaths.end()), "weight", end);
                for (size_t row = 0; row < paths.size(); ++row)
                {
                    const auto published = newest[paths[row]];
                    // Never before the write nor after the read; exact unless a writer outside WorldState may have
                    // written since, where change-range reads no longer tell, before the retained history.
                    CHECK_MESSAGE(ordinals[row] >= published, paths[row] << " published " << published << " end " << end);
                    CHECK(ordinals[row] <= end);
                    // No later than OVStage's newest change of the value's column either.
                    CHECK(ordinals[row] <= columns.at(paths[row]));
                    const auto newer = untracked.upper_bound(published);
                    const auto missable = opaque.upper_bound(published);
                    if ((missable == opaque.end() || *missable > end) &&
                        (published >= frontier || newer == untracked.end() || *newer >= frontier))
                    {
                        CHECK_MESSAGE(ordinals[row] == published, paths[row] << " published " << published << " end "
                                                                             << end << " frontier " << frontier);
                        ++exact;
                    }
                    else
                    {
                        // A write change reads may miss counts as a write of the value too, unless OVStage reports no
                        // change of the value's column since.
                        if (missable != opaque.end() && *missable <= end)
                        {
                            const auto newestMissable = *std::prev(opaque.upper_bound(end));
                            CHECK_MESSAGE(ordinals[row] >= std::min(newestMissable, columns.at(paths[row])),
                                          paths[row] << " published " << published << " missable " << newestMissable
                                                     << " end " << end);
                        }
                        ++bounded;
                    }
                }
            }
        }
        // Every kind of row was compared, exact and bounded, also before the retained history.
        CHECK(exact > 1000);
        CHECK(bounded > 50);
        CHECK(older > 10);
    }

    TEST_CASE("Seals during a read of ordinals never make a prim report before its write or after the read")
    {
        constexpr int kPrims = 200;
        Fixture fixture;
        std::vector<std::string> names;
        for (int index = 0; index < kPrims; ++index)
        {
            names.push_back("/World/R" + std::to_string(index));
            definePrim(fixture.stageId, names.back(), "Xform");
        }
        fixture.floor = fixture.state->getWriteFloor().getValue();
        for (int attempt = 0; attempt < 30; ++attempt)
        {
            // Each prim at its own ordinal, sealed in three steps, so they span the retained history.
            std::vector<uint64_t> written(kPrims);
            for (int index = 0; index < kPrims; ++index)
            {
                written[index] = ++fixture.floor;
                writeWeight(*fixture.state, { names[index] }, written[index]);
                if (index % 70 == 69)
                {
                    REQUIRE(fixture.state->advanceWriteFloor(fixture.floor));
                }
            }
            REQUIRE(fixture.state->advanceWriteFloor(fixture.floor));
            const auto end = fixture.floor;
            std::atomic<uint64_t> sealed{ end };
            std::thread sealer(
                [&]
                {
                    for (int seal = 0; seal < 40; ++seal)
                    {
                        if (fixture.state->advanceWriteFloor(sealed.load() + 1))
                        {
                            ++sealed;
                        }
                    }
                });
            std::vector<uint64_t> ordinals;
            const auto values = fixture.state->read(interfaces::Query(names), "weight", end, &ordinals);
            sealer.join();
            fixture.floor = sealed.load();
            REQUIRE_MESSAGE(values.hasValue(), (values ? std::string() : values.getError().message));
            for (int index = 0; index < kPrims; ++index)
            {
                CHECK(ordinals[index] >= written[index]);
                CHECK(ordinals[index] <= end);
            }
        }
    }
}

namespace
{

interfaces::Values typed(interfaces::Values values, std::string name)
{
    values.setTypeName(std::move(name));
    return values;
}

array::Array reshaped(const std::vector<float>& values, const array::Shape& shape, array::Dtype dtype)
{
    return array::Array(values, dtype).reshape(shape);
}

} // namespace

TEST_SUITE("WorldState value types")
{
    TEST_CASE("Reads name the type of every populated USD value type that native storage identifies")
    {
        const auto stage = importStageFromString(R"(#usda 1.0
def Xform "P" {
    bool b = 1
    bool[] ba = [1, 0]
    uchar u = 3
    uchar[] ua = [1, 2]
    int i = 1
    int3 i3 = (1, 2, 3)
    int64 i64 = 5
    uint64 ui64 = 6
    half h = 1
    half3 h3 = (1, 2, 3)
    color3h c3h = (1, 2, 3)
    vector3h v3h = (1, 2, 3)
    quath qh = (1, 0, 0, 0)
    quatf qf = (1, 0, 0, 0)
    quatd qd = (1, 0, 0, 0)
    float fs = 2
    float[] fa = [1, 2]
    double2 d2 = (1, 2)
    double3[] d3a = [(1, 2, 3)]
    point3f[] p3a = [(1, 2, 3)]
    normal3d n3 = (0, 0, 1)
    texCoord2f tc2 = (1, 2)
    color4f c4 = (1, 2, 3, 4)
    matrix2d m2 = ((1, 0), (0, 1))
    matrix3d m3 = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    matrix4d m = ((1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1))
    frame4d f = ((1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1))
    timecode tc = 2
    timecode[] tca = [1, 2]
    token t = "tk"
    token[] ta = ["a"]
    asset a = @a.usd@
    asset[] aa = [@a.usd@]
    pathExpression pe = "/a"
    rel r = </P>
    string s = "x"
    color3f mixed = (1, 2, 3)
    color3f tint = (1, 2, 3)
}
def Xform "Q" {
    float3 mixed = (4, 5, 6)
    float3 tint = (4, 5, 6)
}
def Xform "R" {
}
def Xform "S" {
    color3f tint = (7, 8, 9)
}
)");
        REQUIRE(stage >= 0);
        auto created = WorldState::create(stage);
        REQUIRE(created.hasValue());
        auto& state = *created.getValue();
        const auto floor = state.getWriteFloor().getValue();
        const std::vector<std::pair<const char*, const char*>> expected{
            { "b", "bool" },
            { "ba", "bool_array" },
            { "u", "uchar" },
            { "ua", "uchar_array" },
            { "i", "int" },
            { "i3", "int3" },
            { "i64", "int64" },
            { "h", "half" },
            { "h3", "half3" },
            { "c3h", "color3h" },
            { "v3h", "vector3h" },
            { "qh", "quath" },
            { "qf", "quatf" },
            { "qd", "quatd" },
            { "fs", "float" },
            { "fa", "float_array" },
            { "d2", "double2" },
            { "d3a", "double3_array" },
            { "p3a", "point3f_array" },
            { "n3", "normal3d" },
            { "tc2", "texCoord2f" },
            { "c4", "color4f" },
            { "m2", "matrix2d" },
            { "m3", "matrix3d" },
            { "m", "matrix4d" },
            { "f", "frame4d" },
            { "tc", "timecode" },
            { "tca", "timecode_array" },
            { "t", "token" },
            { "ta", "token_array" },
            { "a", "asset" },
            { "aa", "asset_array" },
            { "pe", "string" },
            { "r", "string_array" },
        };
        for (const auto& [attribute, name] : expected)
        {
            CAPTURE(attribute);
            auto values = state.read(std::string("/P"), attribute, floor);
            REQUIRE(values.hasValue());
            CHECK_EQ(values.getValue().getTypeName(), std::optional<std::string>(name));
        }
        auto half = state.read(std::string("/P"), "h3", floor);
        REQUIRE(half.hasValue());
        CHECK_EQ(numeric(half.getValue()).dtype(), array::Dtype::Float16());
        CHECK_EQ(numeric(half.getValue()).get<std::vector<std::vector<float>>>(),
                 std::vector<std::vector<float>>{ { 1.f, 2.f, 3.f } });
        auto expression = state.read(std::string("/P"), "pe", floor);
        REQUIRE(expression.hasValue());
        CHECK_EQ(std::get<interfaces::Values::StringList>(expression.getValue().getStorage()),
                 interfaces::Values::StringList{ "/a" });
        // Population stores strings as dictionary ids in the uint64 layout, so neither type is named.
        for (const auto* attribute : { "s", "ui64" })
        {
            CAPTURE(attribute);
            auto values = state.read(std::string("/P"), attribute, floor);
            REQUIRE(values.hasValue());
            CHECK_FALSE(values.getValue().getTypeName().has_value());
        }
        // Rows of different declared types share no name, even with one storage.
        auto mixed = state.read(std::vector<std::string>{ "/P", "/Q" }, "mixed", floor);
        REQUIRE(mixed.hasValue());
        CHECK_FALSE(mixed.getValue().getTypeName().has_value());
        CHECK_EQ(numeric(mixed.getValue()).shape(), array::Shape({ 2, 3 }));

        // Values read with their names write back unchanged, including the string names of path expressions and
        // relationship targets. /R gets a color written with its name, in a group of its own.
        const auto written = floor + 1;
        for (const auto* attribute : { "pe", "r", "c3h", "m", "qh" })
        {
            CAPTURE(attribute);
            auto values = state.read(std::string("/P"), attribute, floor);
            REQUIRE(values.hasValue());
            CHECK(state.write(std::string("/P"), attribute, values.getValue(), written).hasValue());
        }
        auto tint = state.read(std::string("/P"), "tint", floor);
        REQUIRE(tint.hasValue());
        REQUIRE(state.write(std::string("/R"), "tint", tint.getValue(), written).hasValue());
        REQUIRE(state.advanceWriteFloor(written).hasValue());
        auto rewritten = state.read(std::string("/P"), "pe", written);
        REQUIRE(rewritten.hasValue());
        CHECK_EQ(rewritten.getValue().getTypeName(), std::optional<std::string>("string"));
        CHECK_EQ(std::get<interfaces::Values::StringList>(rewritten.getValue().getStorage()),
                 interfaces::Values::StringList{ "/a" });
        auto targets = state.read(std::string("/P"), "r", written);
        REQUIRE(targets.hasValue());
        CHECK_EQ(std::get<interfaces::Values::NestedStringList>(targets.getValue().getStorage()),
                 interfaces::Values::NestedStringList{ { "/P" } });
        // Rows of one type from separate native groups share it; a type between two equal ones does not.
        auto shared = state.read(std::vector<std::string>{ "/P", "/R", "/S" }, "tint", written);
        REQUIRE(shared.hasValue());
        CHECK_EQ(shared.getValue().getTypeName(), std::optional<std::string>("color3f"));
        auto interleaved = state.read(std::vector<std::string>{ "/P", "/Q", "/P" }, "tint", written);
        REQUIRE(interleaved.hasValue());
        CHECK_FALSE(interleaved.getValue().getTypeName().has_value());
        created.getValue().reset();
        closeStage(stage);
    }

    TEST_CASE("Writes create attributes of their declared type, which reads name again")
    {
        Fixture fixture;
        const std::vector<std::string> paths{ "/World/A", "/World/B" };
        const std::vector<float> six{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f };
        std::vector<float> thirtyTwo(32, 0.f);
        const std::vector<std::tuple<std::string, interfaces::Values, std::optional<std::string>>> cases{
            { "bool", array::Array(std::vector<bool>{ true, false }), "bool" },
            { "uchar", array::Array(std::vector<uint8_t>{ 1, 2 }), "uchar" },
            { "int", array::Array(std::vector<int32_t>{ 1, 2 }), "int" },
            { "uint", array::Array(std::vector<uint32_t>{ 1, 2 }), "uint" },
            { "int64", array::Array(std::vector<int64_t>{ 1, 2 }), "int64" },
            // A uint64 reads back unnamed: population stores strings in the same layout.
            { "uint64", array::Array(std::vector<uint64_t>{ 1, 2 }), std::nullopt },
            { "half", array::Array(std::vector<float>{ 1.f, 2.f }, array::Dtype::Float16()), "half" },
            { "double", array::Array(std::vector<double>{ 1.0, 2.0 }), "double" },
            { "timecode", array::Array(std::vector<double>{ 1.0, 2.0 }), "timecode" },
            { "int2", array::Array(std::vector<std::vector<int32_t>>{ { 1, 2 }, { 3, 4 } }), "int2" },
            { "float3", reshaped(six, array::Shape({ 2, 3 }), array::Dtype::Float32()), "float3" },
            { "half3", reshaped(six, array::Shape({ 2, 3 }), array::Dtype::Float16()), "half3" },
            { "point3f", reshaped(six, array::Shape({ 2, 3 }), array::Dtype::Float32()), "point3f" },
            { "texCoord3h", reshaped(six, array::Shape({ 2, 3 }), array::Dtype::Float16()), "texCoord3h" },
            { "color4d", reshaped({ 1, 2, 3, 4, 5, 6, 7, 8 }, array::Shape({ 2, 4 }), array::Dtype::Float64()),
              "color4d" },
            { "quatf", reshaped({ 0, 0, 0, 1, 0, 0, 0, 1 }, array::Shape({ 2, 4 }), array::Dtype::Float32()), "quatf" },
            { "quath", reshaped({ 0, 0, 0, 1, 0, 0, 0, 1 }, array::Shape({ 2, 4 }), array::Dtype::Float16()), "quath" },
            { "matrix2d", reshaped({ 1, 0, 0, 1, 1, 0, 0, 1 }, array::Shape({ 2, 2, 2 }), array::Dtype::Float64()),
              "matrix2d" },
            { "matrix4d", reshaped(thirtyTwo, array::Shape({ 2, 4, 4 }), array::Dtype::Float64()), "matrix4d" },
            { "frame4d", reshaped(thirtyTwo, array::Shape({ 2, 16 }), array::Dtype::Float64()), "frame4d" },
            { "float3_array", reshaped(std::vector<float>(12, 1.f), array::Shape({ 2, 2, 3 }), array::Dtype::Float32()),
              "float3_array" },
            { "double[]", array::Array(std::vector<std::vector<double>>{ { 1.0 }, { 2.0 } }), "double_array" },
            { "token", interfaces::Values::StringList{ "a", "b" }, "token" },
            { "token_array", interfaces::Values::NestedStringList{ { "a" }, { "b", "c" } }, "token_array" },
            { "asset", interfaces::Values::StringList{ "/assets/a.usd", "omniverse://server/b.usd" }, "asset" },
            { "asset_array", interfaces::Values::NestedStringList{ { "/assets/a.usd" }, {} }, "asset_array" },
            { "string", interfaces::Values::StringList{ "x", "y" }, "string" },
            { "string_array", interfaces::Values::NestedStringList{ { "x", "y" }, { "z" } }, "string_array" },
            // Path expressions read back as strings, as the OV Sim Data API carries them.
            { "pathExpression", interfaces::Values::StringList{ "/a", "/b" }, "string" },
            { "pathExpression_array", interfaces::Values::NestedStringList{ { "/a" }, { "/b", "/c" } }, "string_array" },
        };
        for (const auto& [name, values, expected] : cases)
        {
            CAPTURE(name);
            const std::string attribute =
                "v_" + (name.find('[') == std::string::npos ? name : "usd_" + name.substr(0, name.find('[')));
            const auto ordinal = fixture.publish(paths, attribute, typed(values, name));
            auto read = fixture.state->read(paths, attribute, ordinal);
            REQUIRE(read.hasValue());
            CHECK_EQ(read.getValue().getTypeName(), expected);
            CHECK_EQ(read.getValue().getBatchSize(), 2);
        }
        auto tokens = fixture.state->read(paths, "v_token_array", fixture.floor);
        REQUIRE(tokens.hasValue());
        CHECK_EQ(std::get<interfaces::Values::NestedStringList>(tokens.getValue().getStorage()),
                 interfaces::Values::NestedStringList{ { "a" }, { "b", "c" } });
        auto points = fixture.state->read(paths, "v_point3f", fixture.floor);
        REQUIRE(points.hasValue());
        CHECK_EQ(numeric(points.getValue()).get<std::vector<std::vector<float>>>(),
                 std::vector<std::vector<float>>{ { 1.f, 2.f, 3.f }, { 4.f, 5.f, 6.f } });

        // Without a declared type, rows of several numbers still create an array per prim.
        const auto ordinal =
            fixture.publish(paths, "untyped", reshaped(six, array::Shape({ 2, 3 }), array::Dtype::Float32()));
        auto untyped = fixture.state->read(paths, "untyped", ordinal);
        REQUIRE(untyped.hasValue());
        CHECK_EQ(untyped.getValue().getTypeName(), std::optional<std::string>("float_array"));
    }

    TEST_CASE("Declared types must fit their values and the stored attribute")
    {
        Fixture fixture;
        const std::vector<std::string> paths{ "/World/A", "/World/B" };
        const std::vector<float> six{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f };
        const auto vectors = reshaped(six, array::Shape({ 2, 3 }), array::Dtype::Float32());
        const auto codeOfWrite = [&](const std::string& attribute, const interfaces::Values& values)
        { return fixture.state->checkWrite(paths, attribute, values).getError().code; };

        CHECK_EQ(codeOfWrite(
                     "a", typed(array::Array(std::vector<std::vector<int32_t>>{ { 1, 2, 3 }, { 4, 5, 6 } }), "float3")),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(codeOfWrite("a", typed(vectors, "float5")), interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(codeOfWrite("a", typed(vectors, "float2")), interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(codeOfWrite("a", typed(vectors, "token")), interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(codeOfWrite("a", typed(interfaces::Values::StringList{ "x", "y" }, "token_array")),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(codeOfWrite("a", typed(interfaces::Values::StringList{ "x", "y" }, "opaque")),
                 interfaces::StatusCode::eNotSupported);

        // A role and its plain type share storage, so either is accepted over the other; other types are not.
        fixture.publish(paths, "v", typed(vectors, "float3"));
        CHECK(fixture.state->checkWrite(paths, "v", typed(vectors, "color3f")).hasValue());
        CHECK(fixture.state->checkWrite(paths, "v", vectors).hasValue());
        CHECK_EQ(codeOfWrite("v", typed(reshaped(six, array::Shape({ 2, 3 }), array::Dtype::Float64()), "double3")),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(codeOfWrite("v", typed(vectors, "timecode")), interfaces::StatusCode::eInvalidArgument);
        // Half roles and frames share storage with their plain types too.
        const auto halves = reshaped(six, array::Shape({ 2, 3 }), array::Dtype::Float16());
        fixture.publish(paths, "h", typed(halves, "half3"));
        CHECK(fixture.state->checkWrite(paths, "h", typed(halves, "normal3h")).hasValue());
        const auto matrices = reshaped(std::vector<float>(32, 0.f), array::Shape({ 2, 16 }), array::Dtype::Float64());
        fixture.publish(paths, "m", typed(matrices, "matrix4d"));
        CHECK(fixture.state->checkWrite(paths, "m", typed(matrices, "frame4d")).hasValue());
        CHECK_EQ(codeOfWrite("m", typed(matrices, "double4_array")), interfaces::StatusCode::eInvalidArgument);
        fixture.publish(paths, "t", typed(interfaces::Values::StringList{ "x", "y" }, "token"));
        CHECK_EQ(codeOfWrite("t", typed(interfaces::Values::StringList{ "x", "y" }, "string")),
                 interfaces::StatusCode::eInvalidArgument);
        // A single string with a declared type is broadcast and keeps the type.
        const auto ordinal = fixture.publish(paths, "single", typed(interfaces::Values(std::string("s")), "token"));
        auto single = fixture.state->read(paths, "single", ordinal);
        REQUIRE(single.hasValue());
        CHECK_EQ(single.getValue().getTypeName(), std::optional<std::string>("token"));
    }

    TEST_CASE("A write of a declared attribute without a value takes the declared type")
    {
        Fixture fixture;
        const std::vector<std::string> paths{ "/World/A", "/World/B" };
        for (const auto& path : paths)
        {
            REQUIRE(createPrimAttribute(fixture.stageId, path, "size", "float3"));
            REQUIRE(createPrimAttribute(fixture.stageId, path, "label", "token"));
        }
        fixture.floor = fixture.state->getWriteFloor().getValue();
        // Before the first write the attribute has no value to read.
        CHECK_EQ(codeOf(fixture.state->read(paths, "size", fixture.floor)), interfaces::StatusCode::eInvalidArgument);

        // A typed write of another type is refused, an untyped one of another element type too.
        const std::vector<float> six{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f };
        CHECK_EQ(
            fixture.state->checkWrite(paths, "size", typed(reshaped(six, { 2, 3 }, array::Dtype::Float64()), "double3"))
                .getError()
                .code,
            interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(
            fixture.state->checkWrite(paths, "size", reshaped(six, { 2, 3 }, array::Dtype::Float64())).getError().code,
            interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(fixture.state->checkWrite(paths, "size", interfaces::Values::StringList{ "x", "y" }).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
        // A role of the declared type shares its storage.
        CHECK(
            fixture.state->checkWrite(paths, "size", typed(reshaped(six, { 2, 3 }, array::Dtype::Float32()), "color3f"))
                .hasValue());

        // The first untyped write takes the declared type; flat values split into its rows as for a stored value.
        auto ordinal =
            fixture.publish(paths, "size", reshaped({ 1.f, 2.f, 3.f, 1.f, 2.f, 3.f }, { 6 }, array::Dtype::Float32()));
        auto size = fixture.state->read(paths, "size", ordinal);
        REQUIRE(size.hasValue());
        CHECK_EQ(size.getValue().getTypeName(), std::optional<std::string>("float3"));
        CHECK(numeric(size.getValue()).flatten().get<std::vector<float>>() ==
              std::vector<float>{ 1.f, 2.f, 3.f, 1.f, 2.f, 3.f });
        ordinal = fixture.publish(paths, "label", interfaces::Values::StringList{ "x", "y" });
        auto label = fixture.state->read(paths, "label", ordinal);
        REQUIRE(label.hasValue());
        CHECK_EQ(label.getValue().getTypeName(), std::optional<std::string>("token"));

        // Removing the declared attribute forgets its type, so a later declaration may change it.
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "count", "int"));
        const auto doubleCount = interfaces::Values(array::Array(std::vector<double>{ 2.0 }));
        CHECK_EQ(fixture.state->checkWrite(std::string("/World/A"), "count", doubleCount).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
        REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "count"));
        CHECK(fixture.state->checkWrite(std::string("/World/A"), "count", doubleCount).hasValue());
        fixture.floor = fixture.state->getWriteFloor().getValue();
        fixture.publish(std::string("/World/A"), "count", doubleCount);
        auto count = fixture.state->read(std::string("/World/A"), "count", fixture.floor);
        REQUIRE(count.hasValue());
        CHECK_EQ(numeric(count.getValue()).dtype(), array::Dtype::Float64());
    }
}

TEST_SUITE("WorldState multi-attribute access")
{
    TEST_CASE("Multi-attribute reads return every attribute from one ordinal, omitting prims that lack it")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        fixture.publish(both, "mass", interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })));
        fixture.publish(std::string("/World/B"), "label",
                        typed(interfaces::Values(interfaces::Values::StringList{ "b" }), "token"));
        const auto ordinal =
            fixture.publish(both, "mass", interfaces::Values(array::Array(std::vector<double>{ 3.0, 4.0 })));

        // Paths in reverse order: rows follow the selection, not storage order.
        auto result = fixture.state->readAttributes({ "/World/B", "/World/A" }, { "label", "mass", "absent" }, ordinal);
        REQUIRE(result.hasValue());
        const auto& rows = result.getValue();
        REQUIRE(rows.size() == 3);
        CHECK(rows[0].attribute == "label");
        CHECK(rows[0].paths == std::vector<std::string>{ "/World/B" });
        CHECK(std::get<interfaces::Values::StringList>(rows[0].values.getStorage()) ==
              interfaces::Values::StringList{ "b" });
        CHECK(rows[0].values.getTypeName() == std::optional<std::string>("token"));
        CHECK(rows[1].paths == std::vector<std::string>{ "/World/B", "/World/A" });
        CHECK(numeric(rows[1].values).get<std::vector<double>>() == std::vector<double>{ 4.0, 3.0 });
        CHECK(rows[1].values.getTypeName() == std::optional<std::string>("double"));
        CHECK(rows[1].publicationOrdinals == std::vector<uint64_t>{ ordinal, ordinal });
        CHECK(rows[2].paths.empty());
        CHECK(rows[2].values.getBatchSize() == 0);

        // The rows match ordinary reads of the same prims.
        auto plain = fixture.state->read(std::vector<std::string>{ "/World/B", "/World/A" }, "mass", ordinal);
        REQUIRE(plain.hasValue());
        CHECK(numeric(plain.getValue()).get<std::vector<double>>() == std::vector<double>{ 4.0, 3.0 });
    }

    TEST_CASE("Change reads return only rows published in the range and the attributes removed there")
    {
        Fixture fixture;
        fixture.publish(std::vector<std::string>{ "/World/A", "/World/B" }, "mass",
                        interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })));
        const auto before = fixture.publish(
            std::string("/World/A"), "size", interfaces::Values(array::Array(std::vector<double>{ 5.0 })));
        const auto moved = fixture.publish(
            std::string("/World/B"), "mass", interfaces::Values(array::Array(std::vector<double>{ 7.0 })));
        REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "size"));
        const auto floor = fixture.state->getWriteFloor().getValue();
        auto changes = fixture.state->readAttributes({ "/World/A", "/World/B" }, { "mass", "size" }, floor, before);
        REQUIRE(changes.hasValue());
        const auto& rows = changes.getValue();
        CHECK(rows[0].paths == std::vector<std::string>{ "/World/B" });
        CHECK(numeric(rows[0].values).get<std::vector<double>>() == std::vector<double>{ 7.0 });
        CHECK(rows[0].publicationOrdinals == std::vector<uint64_t>{ moved });
        CHECK(rows[1].paths.empty());
        CHECK(rows[1].removedFrom == std::vector<std::string>{ "/World/A" });
        // Without a range every current row is returned.
        auto all = fixture.state->readAttributes({ "/World/A", "/World/B" }, { "mass" }, floor);
        REQUIRE(all.hasValue());
        CHECK(all.getValue()[0].paths == std::vector<std::string>{ "/World/A", "/World/B" });
    }

    TEST_CASE("A stage-wide change read returns every attribute published in the range, without naming them")
    {
        Fixture fixture;
        fixture.publish(std::vector<std::string>{ "/World/A", "/World/B" }, "mass",
                        interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })));
        // Two attributes change at one ordinal; mass of /World/A does not.
        const auto start = fixture.floor;
        const auto ordinal = start + 1;
        // A hidden attribute, named with a leading `_`, changes too but is not read.
        REQUIRE(fixture.state->writeAttributes(
            { { { "/World/B" }, "mass", interfaces::Values(array::Array(std::vector<double>{ 7.0 })) },
              { { "/World/B", "/World/A" }, "label", interfaces::Values(interfaces::Values::StringList{ "b", "a" }) },
              { { "/World/A" }, "_internal", interfaces::Values(array::Array(std::vector<double>{ 1.0 })) } },
            ordinal));
        REQUIRE(fixture.state->advanceWriteFloor(ordinal));
        fixture.floor = ordinal;

        auto changes = fixture.state->readChanges(start, ordinal);
        REQUIRE_MESSAGE(changes.hasValue(), (changes ? std::string() : changes.getError().message));
        const auto& rows = changes.getValue();
        // One entry per changed attribute, by name, with its rows in path order.
        REQUIRE_EQ(rows.size(), 2u);
        CHECK_EQ(rows[0].attribute, "label");
        CHECK(rows[0].paths == std::vector<std::string>{ "/World/A", "/World/B" });
        CHECK(std::get<interfaces::Values::StringList>(rows[0].values.getStorage()) ==
              interfaces::Values::StringList{ "a", "b" });
        CHECK(rows[0].publicationOrdinals == std::vector<uint64_t>{ ordinal, ordinal });
        CHECK_EQ(rows[1].attribute, "mass");
        CHECK(rows[1].paths == std::vector<std::string>{ "/World/B" });
        CHECK(numeric(rows[1].values).get<std::vector<double>>() == std::vector<double>{ 7.0 });
        CHECK(rows[1].publicationOrdinals == std::vector<uint64_t>{ ordinal });
        // A skipped attribute is left out, and the others are read as before; a skipped name that did not change, or
        // does not exist, changes nothing.
        auto unskipped = fixture.state->readChanges(start, ordinal, { "label", "size", "neverWritten" });
        REQUIRE(unskipped.hasValue());
        REQUIRE_EQ(unskipped.getValue().size(), 1u);
        CHECK_EQ(unskipped.getValue()[0].attribute, "mass");
        CHECK(unskipped.getValue()[0].paths == std::vector<std::string>{ "/World/B" });
        CHECK(numeric(unskipped.getValue()[0].values).get<std::vector<double>>() == std::vector<double>{ 7.0 });

        // Named attributes are read instead of every attribute: their rows and removals, nothing else.
        auto named = fixture.state->readChanges(start, ordinal, {}, std::vector<std::string>{ "mass", "neverWritten" });
        REQUIRE_MESSAGE(named.hasValue(), (named ? std::string() : named.getError().message));
        REQUIRE_EQ(named.getValue().size(), 1u);
        CHECK_EQ(named.getValue()[0].attribute, "mass");
        CHECK(named.getValue()[0].paths == std::vector<std::string>{ "/World/B" });
        auto none = fixture.state->readChanges(start, ordinal, {}, std::vector<std::string>{});
        REQUIRE(none.hasValue());
        CHECK(none.getValue().empty());
        CHECK(fixture.state->readChanges(start, ordinal, {}, std::vector<std::string>{ "ma*" }).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(fixture.state->readChanges(start, ordinal, {}, std::vector<std::string>{ "" }).getError().code ==
              interfaces::StatusCode::eInvalidArgument);

        // A removed attribute lists the prims it was removed from.
        fixture.publish(std::string("/World/A"), "size", interfaces::Values(array::Array(std::vector<double>{ 5.0 })));
        const auto beforeRemoval = fixture.state->getWriteFloor().getValue();
        REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "size"));
        const auto removal = fixture.state->getWriteFloor().getValue();
        auto removed = fixture.state->readChanges(beforeRemoval, removal);
        REQUIRE_MESSAGE(removed.hasValue(), (removed ? std::string() : removed.getError().message));
        REQUIRE_EQ(removed.getValue().size(), 1u);
        CHECK_EQ(removed.getValue()[0].attribute, "size");
        CHECK(removed.getValue()[0].paths.empty());
        CHECK(removed.getValue()[0].removedFrom == std::vector<std::string>{ "/World/A" });
        // Naming the removed attribute reads its removal.
        auto namedRemoval = fixture.state->readChanges(beforeRemoval, removal, {}, std::vector<std::string>{ "size" });
        REQUIRE(namedRemoval.hasValue());
        REQUIRE_EQ(namedRemoval.getValue().size(), 1u);
        CHECK(namedRemoval.getValue()[0].removedFrom == std::vector<std::string>{ "/World/A" });
        // A skipped attribute's removal is left out too.
        auto skippedRemoval = fixture.state->readChanges(beforeRemoval, removal, { "size" });
        REQUIRE(skippedRemoval.hasValue());
        CHECK(skippedRemoval.getValue().empty());

        // An empty or unsealed range is refused, and so are changes older than the stage retains.
        CHECK(fixture.state->readChanges(removal, removal).getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(fixture.state->readChanges(removal, removal + 1).getError().code == interfaces::StatusCode::eOutOfRange);
        CHECK(fixture.state->readChanges(0, removal).getError().code == interfaces::StatusCode::eOutOfRange);
    }

    TEST_CASE("A change read skips one of two attributes written to the same prims at one ordinal")
    {
        Fixture fixture;
        const auto start = fixture.floor;
        const auto ordinal = start + 1;
        const std::vector<std::string> paths{ "/World/B", "/World/A" };
        REQUIRE(fixture.state->writeAttributes(
            { { paths, "mass", interfaces::Values(array::Array(std::vector<double>{ 2.0, 1.0 })) },
              { paths, "size", interfaces::Values(array::Array(std::vector<double>{ 20.0, 10.0 })) } },
            ordinal));
        REQUIRE(fixture.state->advanceWriteFloor(ordinal));
        const auto expectMass = [](const std::vector<AttributeRows>& rows)
        {
            REQUIRE_EQ(rows.size(), 1u);
            CHECK_EQ(rows[0].attribute, "mass");
            CHECK(rows[0].paths == std::vector<std::string>{ "/World/A", "/World/B" });
            CHECK(numeric(rows[0].values).get<std::vector<double>>() == std::vector<double>{ 1.0, 2.0 });
        };
        auto skipped = fixture.state->readChanges(start, ordinal, { "size" });
        REQUIRE(skipped.hasValue());
        expectMass(skipped.getValue());
        auto named = fixture.state->readChanges(start, ordinal, {}, std::vector<std::string>{ "mass" });
        REQUIRE(named.hasValue());
        expectMass(named.getValue());
    }

    TEST_CASE("Change reads keep path order as the changed prims stay the same or change")
    {
        Fixture fixture;
        definePrim(fixture.stageId, "/World/C", "Xform");
        fixture.floor = fixture.state->getWriteFloor().getValue();
        const auto changed = [&](const std::vector<std::string>& paths, double base)
        {
            std::vector<double> values;
            for (size_t index = 0; index < paths.size(); ++index)
            {
                values.push_back(base + static_cast<double>(index));
            }
            const auto before = fixture.floor;
            const auto ordinal = fixture.publish(paths, "mass", interfaces::Values(array::Array(values)));
            auto changes = fixture.state->readChanges(before, ordinal);
            REQUIRE(changes.hasValue());
            REQUIRE_EQ(changes.getValue().size(), 1u);
            return std::make_pair(
                changes.getValue()[0].paths, numeric(changes.getValue()[0].values).get<std::vector<double>>());
        };
        // Each read gives its rows in path order with their own values, whether its prims repeat or not.
        const std::vector<std::string> sorted{ "/World/A", "/World/B", "/World/C" };
        CHECK(changed({ "/World/C", "/World/A", "/World/B" }, 1) ==
              std::make_pair(sorted, std::vector<double>{ 2, 3, 1 }));
        CHECK(changed({ "/World/C", "/World/A", "/World/B" }, 4) ==
              std::make_pair(sorted, std::vector<double>{ 5, 6, 4 }));
        CHECK(changed({ "/World/B", "/World/C" }, 7) ==
              std::make_pair(std::vector<std::string>{ "/World/B", "/World/C" }, std::vector<double>{ 7, 8 }));
        CHECK(changed({ "/World/A", "/World/B", "/World/C" }, 9) ==
              std::make_pair(sorted, std::vector<double>{ 9, 10, 11 }));
    }

    TEST_CASE("Multi-attribute reads reject unsupported requests and values newer than the ordinal")
    {
        Fixture fixture;
        const auto old = fixture.publish(
            std::string("/World/A"), "mass", interfaces::Values(array::Array(std::vector<double>{ 1.0 })));
        fixture.publish(std::string("/World/A"), "mass", interfaces::Values(array::Array(std::vector<double>{ 2.0 })));
        const std::vector<std::string> paths{ "/World/A" };
        const auto code = [](const auto& result) { return result.getError().code; };
        CHECK(code(fixture.state->readAttributes(paths, { "mass" }, old)) == interfaces::StatusCode::eOutOfRange);
        CHECK(code(fixture.state->readAttributes(paths, { "mass" }, fixture.floor + 1)) ==
              interfaces::StatusCode::eOutOfRange);
        CHECK(code(fixture.state->readAttributes(paths, { "mass", "mass" }, fixture.floor)) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(code(fixture.state->readAttributes(paths, { "usd-path" }, fixture.floor)) ==
              interfaces::StatusCode::eNotSupported);
        CHECK(code(fixture.state->readAttributes(paths, { "usd-children" }, fixture.floor)) ==
              interfaces::StatusCode::eNotSupported);
        CHECK(code(fixture.state->readAttributes({ "/World/A", "/World/A" }, { "mass" }, fixture.floor)) ==
              interfaces::StatusCode::eInvalidArgument);
        fixture.publish(std::string("/World/B"), "image",
                        interfaces::Values(interfaces::Values::ArrayList{ array::Array(std::vector<float>{ 1.f }) }));
        CHECK(code(fixture.state->readAttributes({ "/World/B" }, { "image" }, fixture.floor)) ==
              interfaces::StatusCode::eNotSupported);
        CHECK(code(fixture.state->readAttributes({ "relative" }, { "mass" }, fixture.floor)) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(code(fixture.state->readAttributes(paths, { "mass" }, fixture.floor, fixture.floor)) ==
              interfaces::StatusCode::eInvalidArgument);
        auto empty = fixture.state->readAttributes({}, { "mass" }, fixture.floor);
        REQUIRE(empty.hasValue());
        CHECK(empty.getValue()[0].paths.empty());
    }

    TEST_CASE("Multi-attribute writes prepare every attribute before storing any")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        fixture.publish(std::string("/World/A"), "mass", interfaces::Values(array::Array(std::vector<double>{ 1.0 })));

        // A later attribute that cannot be prepared stores nothing of the earlier ones.
        const auto rejected = fixture.floor + 1;
        auto failed = fixture.state->writeAttributes(
            { { both, "size", interfaces::Values(array::Array(std::vector<double>{ 3.0, 4.0 })) },
              { { "/World/A" }, "mass", interfaces::Values(interfaces::Values::StringList{ "text" }) } },
            rejected);
        REQUIRE_FALSE(failed.hasValue());
        CHECK(failed.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK_FALSE(failed.getError().details.count("mutation_started"));
        REQUIRE(fixture.state->advanceWriteFloor(rejected).hasValue());
        fixture.floor = rejected;
        CHECK(codeOf(fixture.state->read(both, "size", rejected)) == interfaces::StatusCode::eInvalidArgument);

        const auto ordinal = ++fixture.floor;
        REQUIRE(
            fixture.state
                ->writeAttributes(
                    { { both, "size", interfaces::Values(array::Array(std::vector<double>{ 3.0, 4.0 })) },
                      { { "/World/A" }, "mass", interfaces::Values(array::Array(std::vector<double>{ 2.0 })) },
                      { both, "tag", typed(interfaces::Values(interfaces::Values::StringList{ "a", "b" }), "token") } },
                    ordinal)
                .hasValue());
        // Unsealed rows stay invisible until the floor reaches the ordinal.
        CHECK(codeOf(fixture.state->read(both, "size", ordinal)) == interfaces::StatusCode::eOutOfRange);
        REQUIRE(fixture.state->advanceWriteFloor(ordinal).hasValue());
        auto rows = fixture.state->readAttributes(both, { "size", "mass", "tag" }, ordinal);
        REQUIRE(rows.hasValue());
        CHECK(numeric(rows.getValue()[0].values).get<std::vector<double>>() == std::vector<double>{ 3.0, 4.0 });
        CHECK(numeric(rows.getValue()[1].values).get<std::vector<double>>() == std::vector<double>{ 2.0 });
        CHECK(rows.getValue()[2].values.getTypeName() == std::optional<std::string>("token"));

        const auto next = fixture.floor + 1;
        const auto code = [&](const std::vector<AttributeWrite>& writes, uint64_t at)
        { return fixture.state->writeAttributes(writes, at).getError().code; };
        CHECK(code({ { { "/World/A" }, "size", interfaces::Values(array::Array(std::vector<double>{ 1.0 })) },
                     { { "/World/A" }, "size", interfaces::Values(array::Array(std::vector<double>{ 2.0 })) } },
                   next) == interfaces::StatusCode::eWriteConflict);
        CHECK(code({ { { "/World/A" }, "size", interfaces::Values(array::Array(std::vector<double>{ 1.0 })) } },
                   fixture.floor) == interfaces::StatusCode::eWriteConflict);
        CHECK(code({ { { "/World/A" },
                       "image",
                       interfaces::Values(interfaces::Values::ArrayList{ array::Array(std::vector<float>{ 1.f }) }) } },
                   next) == interfaces::StatusCode::eNotSupported);
    }

    TEST_CASE("Type facts and layout changes are shared by every world state of a stage")
    {
        Fixture fixture;
        auto created = WorldState::create(fixture.stageId);
        REQUIRE(created.hasValue());
        auto& other = *created.getValue();
        // A text array written by another object reads back as an array here.
        auto ordinal = ++fixture.floor;
        REQUIRE(other
                    .write(std::string("/World/A"), "tags",
                           interfaces::Values(interfaces::Values::NestedStringList{ { "a", "b" } }), ordinal)
                    .hasValue());
        REQUIRE(other.advanceWriteFloor(ordinal).hasValue());
        auto tags = fixture.state->read(std::string("/World/A"), "tags", ordinal);
        REQUIRE(tags.hasValue());
        CHECK(std::get<interfaces::Values::NestedStringList>(tags.getValue().getStorage()) ==
              interfaces::Values::NestedStringList{ { "a", "b" } });
        CHECK(tags.getValue().getTypeName() == std::optional<std::string>("string_array"));

        // This object caches a double layout; another removes the prim, which takes the layout with it.
        fixture.publish(std::string("/World/B"), "mass", interfaces::Values(array::Array(std::vector<double>{ 1.0 })));
        ordinal = ++fixture.floor;
        REQUIRE(other.removePrims({ "/World/B" }, ordinal).hasValue());
        REQUIRE(other.advanceWriteFloor(ordinal).hasValue());
        definePrim(fixture.stageId, "/World/B", "Xform");
        fixture.floor = fixture.state->getWriteFloor().getValue();
        // A new int layout is accepted rather than rejected against the stale cached double layout.
        fixture.publish(std::string("/World/B"), "mass", interfaces::Values(array::Array(std::vector<int32_t>{ 5 })));
        auto mass = fixture.state->read(std::string("/World/B"), "mass", fixture.floor);
        REQUIRE(mass.hasValue());
        CHECK(numeric(mass.getValue()).dtype() == array::Dtype::Int32());
    }
}

TEST_SUITE("WorldState shared metadata")
{
    TEST_CASE("Multi-attribute reads convert bool, text-array and mixed-layout rows as read() does")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        auto created = WorldState::create(fixture.stageId);
        REQUIRE(created.hasValue());
        auto& other = *created.getValue();
        // Text arrays written by another object, bools, and one attribute with a different layout per prim.
        auto ordinal = ++fixture.floor;
        REQUIRE(other
                    .write(both, "tags",
                           interfaces::Values(interfaces::Values::NestedStringList{ { "a" }, { "b", "c" } }), ordinal)
                    .hasValue());
        REQUIRE(other.write(both, "flag", interfaces::Values(array::Array(std::vector<bool>{ true, false })), ordinal)
                    .hasValue());
        REQUIRE(other
                    .write(std::string("/World/A"), "mixed",
                           interfaces::Values(array::Array(std::vector<float>{ 1.f })), ordinal)
                    .hasValue());
        REQUIRE(other
                    .write(std::string("/World/B"), "mixed",
                           interfaces::Values(array::Array(std::vector<std::vector<float>>{ { 1.f, 2.f } })), ordinal)
                    .hasValue());
        REQUIRE(other.advanceWriteFloor(ordinal).hasValue());
        auto result = fixture.state->readAttributes(both, { "tags", "flag" }, ordinal);
        REQUIRE(result.hasValue());
        CHECK(std::get<interfaces::Values::NestedStringList>(result.getValue()[0].values.getStorage()) ==
              interfaces::Values::NestedStringList{ { "a" }, { "b", "c" } });
        CHECK(result.getValue()[0].values.getTypeName() == std::optional<std::string>("string_array"));
        CHECK(numeric(result.getValue()[1].values).dtype() == array::Dtype::Bool());
        for (const auto& attribute : { "tags", "flag", "mixed" })
        {
            CAPTURE(attribute);
            auto plain = fixture.state->read(both, attribute, ordinal);
            auto rows = fixture.state->readAttributes(both, { attribute }, ordinal);
            REQUIRE(plain.hasValue() == rows.hasValue());
            if (!plain)
            {
                // Rows of different layouts fail alike.
                CHECK(plain.getError().code == rows.getError().code);
                continue;
            }
            CHECK(plain.getValue().getTypeName() == rows.getValue()[0].values.getTypeName());
            CHECK(plain.getValue().getBatchSize() == rows.getValue()[0].values.getBatchSize());
        }
    }

    TEST_CASE("Removals by any world state or stage function clear cached layouts and type facts everywhere")
    {
        Fixture fixture;
        definePrim(fixture.stageId, "/World/C", "Xform");
        auto created = WorldState::create(fixture.stageId);
        REQUIRE(created.hasValue());
        auto& other = *created.getValue();
        fixture.floor = fixture.state->getWriteFloor().getValue();

        // The reader's own later removal must not hide another object's earlier one.
        fixture.publish(std::string("/World/B"), "mass", interfaces::Values(array::Array(std::vector<double>{ 1.0 })));
        auto ordinal = ++fixture.floor;
        REQUIRE(other.removePrims({ "/World/B" }, ordinal).hasValue());
        REQUIRE(other.advanceWriteFloor(ordinal).hasValue());
        ordinal = ++fixture.floor;
        REQUIRE(fixture.state->removePrims({ "/World/C" }, ordinal).hasValue());
        REQUIRE(fixture.state->advanceWriteFloor(ordinal).hasValue());
        definePrim(fixture.stageId, "/World/B", "Xform");
        fixture.floor = fixture.state->getWriteFloor().getValue();
        fixture.publish(std::string("/World/B"), "mass", interfaces::Values(array::Array(std::vector<int32_t>{ 5 })));

        // Stage functions removing attributes forget cached layouts for every world state.
        fixture.publish(std::string("/World/A"), "flag", interfaces::Values(array::Array(std::vector<bool>{ true })));
        fixture.publish(std::string("/World/A"), "size", interfaces::Values(array::Array(std::vector<double>{ 1.0 })));
        REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "flag"));
        REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "size"));
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "flag", "uchar"));
        fixture.floor = fixture.state->getWriteFloor().getValue();
        fixture.publish(std::string("/World/A"), "flag", interfaces::Values(array::Array(std::vector<uint8_t>{ 7 })));
        fixture.publish(std::string("/World/A"), "size", interfaces::Values(array::Array(std::vector<int32_t>{ 3 })));
        auto fresh = WorldState::create(fixture.stageId);
        REQUIRE(fresh.hasValue());
        auto flag = fresh.getValue()->read(std::string("/World/A"), "flag", fixture.floor);
        REQUIRE(flag.hasValue());
        CHECK(numeric(flag.getValue()).dtype() == array::Dtype::UInt8());
        CHECK(flag.getValue().getTypeName() == std::optional<std::string>("uchar"));

        // Removing a prim leaves its descendants and their text-array facts, through either removal path.
        definePrim(fixture.stageId, "/World/A/Child", "Xform");
        definePrim(fixture.stageId, "/World/B/Child", "Xform");
        fixture.floor = fixture.state->getWriteFloor().getValue();
        const std::vector<std::string> children{ "/World/A/Child", "/World/B/Child" };
        fixture.publish(
            children, "tags", interfaces::Values(interfaces::Values::NestedStringList{ { "x", "y" }, { "z" } }));
        fixture.publish(
            children, "on", interfaces::Values(array::Array(std::vector<std::vector<bool>>{ { true }, { false } })));
        REQUIRE(removePrim(fixture.stageId, "/World/A"));
        ordinal = fixture.state->getWriteFloor().getValue() + 1;
        REQUIRE(other.removePrims({ "/World/B" }, ordinal).hasValue());
        REQUIRE(other.advanceWriteFloor(ordinal).hasValue());
        auto kept = other.readAttributes(children, { "tags", "on" }, ordinal);
        REQUIRE(kept.hasValue());
        CHECK(kept.getValue()[0].paths == children);
        CHECK(std::get<interfaces::Values::NestedStringList>(kept.getValue()[0].values.getStorage()) ==
              interfaces::Values::NestedStringList{ { "x", "y" }, { "z" } });
        CHECK(kept.getValue()[1].paths == children);
        // Bool arrays keep their native bool storage.
        CHECK(numeric(kept.getValue()[1].values).dtype() == array::Dtype::Bool());

        // Removing the prim itself forgets its own layout: the writer that cached bool[] accepts bytes for a recreated
        // byte attribute, and they read as bytes.
        REQUIRE(removePrim(fixture.stageId, "/World/A/Child"));
        definePrim(fixture.stageId, "/World/A/Child", "Xform");
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A/Child", "on", "uchar[]"));
        fixture.floor = fixture.state->getWriteFloor().getValue();
        fixture.publish(std::string("/World/A/Child"), "on",
                        interfaces::Values(array::Array(std::vector<std::vector<uint8_t>>{ { 7 } })));
        auto recreated = other.read(std::string("/World/A/Child"), "on", fixture.floor);
        REQUIRE(recreated.hasValue());
        CHECK(numeric(recreated.getValue()).dtype() == array::Dtype::UInt8());
    }

    TEST_CASE("Past the bounded change record, every world state drops its cached layouts")
    {
        Fixture fixture;
        auto created = WorldState::create(fixture.stageId);
        REQUIRE(created.hasValue());
        auto& other = *created.getValue();
        // This object caches a double layout; another removes the prim along with more prims than it records.
        fixture.publish(std::string("/World/B"), "mass", interfaces::Values(array::Array(std::vector<double>{ 1.0 })));
        std::vector<std::string> many{ "/World/B" };
        for (int index = 0; index < 5000; ++index)
        {
            many.push_back("/Absent" + std::to_string(index));
        }
        const auto ordinal = ++fixture.floor;
        REQUIRE(other.removePrims(many, ordinal).hasValue());
        REQUIRE(other.advanceWriteFloor(ordinal).hasValue());
        definePrim(fixture.stageId, "/World/B", "Xform");
        fixture.floor = fixture.state->getWriteFloor().getValue();
        fixture.publish(std::string("/World/B"), "mass", interfaces::Values(array::Array(std::vector<int32_t>{ 5 })));
        auto mass = fixture.state->read(std::string("/World/B"), "mass", fixture.floor);
        REQUIRE(mass.hasValue());
        CHECK(numeric(mass.getValue()).dtype() == array::Dtype::Int32());
    }

    TEST_CASE("A replaced attribute is a changed row, not a removal, or its range is refused as unretained")
    {
        Fixture fixture;
        const auto before = fixture.publish(
            std::string("/World/A"), "mass", interfaces::Values(array::Array(std::vector<double>{ 1.0 })));
        REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "mass"));
        fixture.floor = fixture.state->getWriteFloor().getValue();
        fixture.publish(std::string("/World/A"), "mass", interfaces::Values(array::Array(std::vector<int32_t>{ 2 })));
        auto changes = fixture.state->readAttributes({ "/World/A" }, { "mass" }, fixture.floor, before);
        // OVStage decides how far back it retains exact changes; an unretained range is refused, never partial.
        if (!changes)
        {
            CHECK(changes.getError().code == interfaces::StatusCode::eOutOfRange);
            return;
        }
        CHECK(changes.getValue()[0].paths == std::vector<std::string>{ "/World/A" });
        CHECK(changes.getValue()[0].removedFrom.empty());
    }
}

TEST_CASE("Readers at the floor never observe part of a multi-attribute publication while a writer seals new ones")
{
    Fixture fixture;
    const std::vector<std::string> both{ "/World/A", "/World/B" };
    const auto writes = [&](double value) -> std::vector<AttributeWrite>
    {
        // Every publication keeps x == -y on both prims, so a mixed state is detectable.
        return { { both, "x", interfaces::Values(array::Array(std::vector<double>{ value, value })) },
                 { both, "y", interfaces::Values(array::Array(std::vector<double>{ -value, -value })) } };
    };
    // Prims the writer removes while readers run.
    for (int index = 0; index < 20; ++index)
    {
        definePrim(fixture.stageId, "/Removed" + std::to_string(index), "Xform");
    }
    fixture.floor = fixture.state->getWriteFloor().getValue();
    auto first = ++fixture.floor;
    REQUIRE(fixture.state->writeAttributes(writes(1.0), first).hasValue());
    REQUIRE(fixture.state->advanceWriteFloor(first).hasValue());

    struct Observer
    {
        // Multi-attribute reads, or one read() per attribute plus a children read.
        bool multiAttribute = true;
        std::unique_ptr<WorldState> state;
        size_t reads = 0;
        size_t mixed = 0;
        // Reads failing other than by a newer publication sealing between the floor query and the read.
        std::vector<std::string> failures;
    };
    std::vector<Observer> observers(3);
    observers[2].multiAttribute = false;
    for (auto& observer : observers)
    {
        auto created = WorldState::create(fixture.stageId);
        REQUIRE(created.hasValue());
        observer.state = std::move(created.getValue());
    }
    std::atomic<bool> done{ false };
    std::vector<std::thread> threads;
    for (auto& observer : observers)
    {
        threads.emplace_back(
            [&done, &both, &observer]
            {
                while (!done.load())
                {
                    const auto floor = observer.state->getWriteFloor();
                    if (!floor)
                    {
                        observer.failures.push_back(floor.getError().message);
                        continue;
                    }
                    std::vector<interfaces::Values> values;
                    std::optional<interfaces::Status> error;
                    if (observer.multiAttribute)
                    {
                        auto rows = observer.state->readAttributes(both, { "x", "y" }, floor.getValue());
                        if (rows)
                        {
                            values = { rows.getValue()[0].values, rows.getValue()[1].values };
                        }
                        else
                        {
                            error = rows.getError();
                        }
                    }
                    else
                    {
                        for (const auto* attribute : { "x", "y" })
                        {
                            auto read = observer.state->read(both, attribute, floor.getValue());
                            if (!read)
                            {
                                error = read.getError();
                                break;
                            }
                            values.push_back(read.getValue());
                        }
                        // The root's children include the prims the writer removes.
                        auto children =
                            observer.state->read(std::string("/"), WorldState::s_kChildrenAttribute, floor.getValue());
                        if (!children && !error)
                        {
                            error = children.getError();
                        }
                        // Checking a write also reads the prims natively. It reports a conflict while the writer's
                        // values are unsealed.
                        auto checked = observer.state->checkWrite(
                            both, "x", interfaces::Values(array::Array(std::vector<double>{ 0.0, 0.0 })));
                        if (!checked && checked.getError().code != interfaces::StatusCode::eWriteConflict && !error)
                        {
                            error = checked.getError();
                        }
                    }
                    if (error)
                    {
                        if (error->code != interfaces::StatusCode::eOutOfRange)
                        {
                            observer.failures.push_back(error->message);
                        }
                        continue;
                    }
                    const auto x = numeric(values[0]).get<std::vector<double>>();
                    const auto y = numeric(values[1]).get<std::vector<double>>();
                    if (x.size() != 2 || y.size() != 2 || x[0] != -y[0] || x[1] != -y[1] || x[0] != x[1])
                    {
                        ++observer.mixed;
                    }
                    ++observer.reads;
                }
            });
    }
    std::vector<int> failures;
    for (int step = 2; step < 200; ++step)
    {
        const auto ordinal = ++fixture.floor;
        auto update = writes(static_cast<double>(step));
        if (step % 10 == 0)
        {
            // New attributes change the stored layout, not only values.
            update.push_back({ both, "extra" + std::to_string(step),
                               interfaces::Values(array::Array(std::vector<float>{ 1.f, 2.f })) });
        }
        // Concurrent reads and writes must not fail each other: OVStage rejects a write overlapping an outstanding
        // read and fails a read overlapping an outstanding write.
        bool sealed = fixture.state->writeAttributes(update, ordinal).hasValue() &&
                      fixture.state->advanceWriteFloor(ordinal).hasValue();
        if (sealed && step % 10 == 5)
        {
            const auto removal = ++fixture.floor;
            sealed = fixture.state->removePrims({ "/Removed" + std::to_string(step / 10) }, removal).hasValue() &&
                     fixture.state->advanceWriteFloor(removal).hasValue();
        }
        if (!sealed)
        {
            failures.emplace_back(step);
            break;
        }
    }
    done = true;
    for (auto& thread : threads)
    {
        thread.join();
    }
    CHECK(failures.empty());
    for (const auto& observer : observers)
    {
        CHECK(observer.reads > 0);
        CHECK(observer.mixed == 0);
        INFO("first failure: " << (observer.failures.empty() ? std::string() : observer.failures.front()));
        CHECK(observer.failures.empty());
    }
}

TEST_CASE("The native access lock admits no new reader while a writer waits")
{
    details::WriterPreferringMutex mutex;
    std::vector<std::string> order;
    std::mutex orderMutex;
    const auto note = [&](const char* event)
    {
        std::lock_guard<std::mutex> guard(orderMutex);
        order.emplace_back(event);
    };
    mutex.lock_shared();
    std::thread writer(
        [&]
        {
            std::unique_lock<details::WriterPreferringMutex> lock(mutex);
            note("writer");
        });
    // Give the writer time to start waiting behind the first reader.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::thread reader(
        [&]
        {
            std::shared_lock<details::WriterPreferringMutex> lock(mutex);
            note("reader");
        });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    {
        std::lock_guard<std::mutex> guard(orderMutex);
        // Neither may proceed while the first reader holds the lock.
        CHECK(order.empty());
    }
    mutex.unlock_shared();
    writer.join();
    reader.join();
    CHECK(order == std::vector<std::string>{ "writer", "reader" });
}

namespace
{

/** @brief A transform journal as written to a stage. */
struct WrittenJournal
{
    isaacsim::common::ovstage::TransformJournalHeader header;
    std::vector<isaacsim::common::ovstage::TransformJournalEntry> entries;
};

/** @brief The newest transform journal at or below @p ordinal, or no value when the stage holds none. */
std::optional<WrittenJournal> readJournal(WorldState& state, uint64_t ordinal)
{
    using namespace isaacsim::common::ovstage;
    auto read = state.read(std::string(g_kTransformJournalPrimPath), g_kTransformJournalAttribute, ordinal);
    if (!read)
    {
        return std::nullopt;
    }
    const auto bytes = numeric(read.getValue()).flatten();
    const DLTensor tensor = array::toDLPackBorrowed(bytes);
    REQUIRE(tensor.dtype.bits == 8);
    const auto* data = static_cast<const uint8_t*>(tensor.data) + tensor.byte_offset;
    const auto size = bytes.size();
    WrittenJournal journal{};
    REQUIRE(size >= sizeof(journal.header));
    std::memcpy(&journal.header, data, sizeof(journal.header));
    REQUIRE(size == sizeof(journal.header) + journal.header.entryCount * sizeof(TransformJournalEntry));
    journal.entries.resize(journal.header.entryCount);
    std::memcpy(journal.entries.data(), data + sizeof(journal.header), size - sizeof(journal.header));
    return journal;
}

/** @brief Native id of a prim path on a stage. */
uint64_t pathId(int64_t stageId, const std::string& path)
{
    auto* dictionary = ovstage_get_path_dictionary(static_cast<ovstage_instance_t*>(getStagePtr(stageId)));
    const ovx_string_t text{ path.data(), path.size() };
    ovx_primpath_t id = OVX_INVALID_PRIMPATH;
    REQUIRE(path_dictionary_create_paths_from_strings(dictionary, &text, 1, &id).status == OVX_API_SUCCESS);
    return id.raw_id;
}

/** @brief Translation matrices, one row of 16 doubles per offset, declared as matrices. */
interfaces::Values translations(const std::vector<double>& offsets)
{
    std::vector<double> rows;
    for (const double offset : offsets)
    {
        rows.insert(rows.end(), { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, offset, 0, 0, 1 });
    }
    interfaces::Values values(
        array::Array(rows).reshape(array::Shape{ static_cast<int64_t>(offsets.size()), int64_t{ 16 } }));
    values.setTypeName("matrix4d");
    return values;
}

/** @brief Reset flags, one per prim, declared as bools. */
interfaces::Values resets(const std::vector<uint8_t>& flags)
{
    interfaces::Values values(array::Array(flags, array::Dtype::Bool()));
    values.setTypeName("bool");
    return values;
}

} // namespace

TEST_SUITE("WorldState transform journal")
{
    TEST_CASE("A world state that does not record a transform journal writes none")
    {
        Fixture fixture;
        const std::vector<std::string> bodies{ "/World/A", "/World/B" };
        const auto ordinal = fixture.floor + 1;
        REQUIRE(fixture.state->write(bodies, "omni:resetXformStack", resets({ 1, 1 }), ordinal));
        REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 1, 2 }), ordinal));
        REQUIRE(fixture.state->advanceWriteFloor(ordinal));
        CHECK_FALSE(readJournal(*fixture.state, ordinal));
    }

    TEST_CASE("Each sealed ordinal's transforms of prims that reset their stack become its journal")
    {
        Fixture fixture;
        fixture.state->recordTransformJournal();
        const std::vector<std::string> bodies{ "/World/A", "/World/B" };
        const auto a = pathId(fixture.stageId, "/World/A");
        const auto b = pathId(fixture.stageId, "/World/B");

        // The resets may follow the transforms within the ordinal.
        const auto first = ++fixture.floor;
        REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 1, 2 }), first));
        REQUIRE(fixture.state->write(bodies, "omni:resetXformStack", resets({ 1, 1 }), first));
        REQUIRE(fixture.state->advanceWriteFloor(first));
        auto journal = readJournal(*fixture.state, first);
        REQUIRE(journal);
        CHECK(journal->header.magic == isaacsim::common::ovstage::g_kTransformJournalMagic);
        CHECK(journal->header.ordinal == first);
        CHECK(journal->header.baseOrdinal == first - 1);
        REQUIRE(journal->entries.size() == 2);
        CHECK(journal->entries[0].primPath == a);
        CHECK(journal->entries[1].primPath == b);
        CHECK(journal->entries[0].worldMatrix[12] == 1);
        CHECK(journal->entries[1].worldMatrix[12] == 2);
        const auto generation = journal->header.generation;

        // The next ordinal, of the same prims, continues the chain.
        const auto second = fixture.publish(bodies, "omni:xform", translations({ 3, 4 }));
        journal = readJournal(*fixture.state, second);
        REQUIRE(journal);
        CHECK(journal->header.ordinal == second);
        CHECK(journal->header.baseOrdinal == first - 1);
        CHECK(journal->header.generation == generation);
        CHECK(journal->entries[1].worldMatrix[12] == 4);

        SUBCASE("Other prims start a new chain")
        {
            const auto third = fixture.publish(std::string("/World/A"), "omni:xform", translations({ 5 }));
            journal = readJournal(*fixture.state, third);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == third);
            CHECK(journal->header.baseOrdinal == second);
            REQUIRE(journal->entries.size() == 1);
            CHECK(journal->entries[0].primPath == a);
        }
        SUBCASE("An ordinal without transforms ends the chain")
        {
            fixture.publish(bodies, "mass", interfaces::Values(array::Array(std::vector<float>{ 1, 2 })));
            const auto fourth = fixture.publish(bodies, "omni:xform", translations({ 5, 6 }));
            journal = readJournal(*fixture.state, fourth);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == fourth);
            CHECK(journal->header.baseOrdinal == fourth - 1);
        }
        SUBCASE("Several ordinals sealed at once each get their journal")
        {
            const auto third = fixture.floor + 1;
            const auto fourth = third + 1;
            REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 5, 6 }), third));
            REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 7, 8 }), fourth));
            REQUIRE(fixture.state->advanceWriteFloor(fourth));
            fixture.floor = fourth;
            // The stage keeps only the newest journal; its chain still starts before the first, so the third
            // ordinal's journal continued it.
            journal = readJournal(*fixture.state, fourth);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == fourth);
            CHECK(journal->header.baseOrdinal == first - 1);
            CHECK(journal->entries[0].worldMatrix[12] == 7);
        }
        SUBCASE("A transform of a prim whose reset was cleared is left out of the journal")
        {
            const auto third = ++fixture.floor;
            REQUIRE(fixture.state->write(std::string("/World/B"), "omni:resetXformStack", resets({ 0 }), third));
            REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 5, 6 }), third));
            REQUIRE(fixture.state->advanceWriteFloor(third));
            journal = readJournal(*fixture.state, third);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == third);
            // Other prims than the last journal's break the chain.
            CHECK(journal->header.baseOrdinal == second);
            REQUIRE(journal->entries.size() == 1);
            CHECK(journal->entries[0].primPath == a);
            CHECK(journal->entries[0].worldMatrix[12] == 5);
        }
        SUBCASE("Removing prims forgets the resets of those prims and their descendants only")
        {
            definePrim(fixture.stageId, "/World/Ab", "Xform");
            definePrim(fixture.stageId, "/World/B/Child", "Xform");
            fixture.floor = fixture.state->getWriteFloor().getValue();
            const std::vector<std::string> others{ "/World/Ab", "/World/B/Child" };
            fixture.publish(others, "omni:resetXformStack", resets({ 1, 1 }));
            const auto third = ++fixture.floor;
            REQUIRE(fixture.state->removePrims(bodies, third));
            REQUIRE(fixture.state->write(std::string("/World/Ab"), "omni:xform", translations({ 5 }), third));
            REQUIRE(fixture.state->advanceWriteFloor(third));
            // A prim whose path only starts with a removed one's keeps its reset.
            journal = readJournal(*fixture.state, third);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == third);
            definePrim(fixture.stageId, "/World/A", "Xform");
            definePrim(fixture.stageId, "/World/B/Child", "Xform");
            fixture.floor = fixture.state->getWriteFloor().getValue();
            for (const std::string removed : { "/World/A", "/World/B/Child" })
            {
                CAPTURE(removed);
                const auto ordinal = fixture.publish(removed, "omni:xform", translations({ 7 }));
                journal = readJournal(*fixture.state, ordinal);
                REQUIRE(journal);
                CHECK(journal->header.ordinal == third);
            }
            // Writing the resets again journals the prims again.
            fixture.publish(std::string("/World/A"), "omni:resetXformStack", resets({ 1 }));
            const auto ordinal = fixture.publish(std::string("/World/A"), "omni:xform", translations({ 8 }));
            journal = readJournal(*fixture.state, ordinal);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == ordinal);
        }
    }

    TEST_CASE("A journal follows what was written at its own ordinal")
    {
        Fixture fixture;
        fixture.state->recordTransformJournal();
        const std::vector<std::string> bodies{ "/World/A", "/World/B" };
        const auto a = pathId(fixture.stageId, "/World/A");
        const auto b = pathId(fixture.stageId, "/World/B");
        fixture.publish(bodies, "omni:resetXformStack", resets({ 1, 1 }));

        SUBCASE("Writes of different prims at one ordinal form one journal")
        {
            const auto ordinal = ++fixture.floor;
            REQUIRE(fixture.state->write(std::string("/World/B"), "omni:xform", translations({ 2 }), ordinal));
            REQUIRE(fixture.state->write(std::string("/World/A"), "omni:xform", translations({ 1 }), ordinal));
            REQUIRE(fixture.state->advanceWriteFloor(ordinal));
            const auto journal = readJournal(*fixture.state, ordinal);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == ordinal);
            REQUIRE(journal->entries.size() == 2);
            CHECK(journal->entries[0].primPath == b);
            CHECK(journal->entries[1].primPath == a);
        }
        SUBCASE("A removal after a reset at one ordinal forgets that reset")
        {
            const auto ordinal = ++fixture.floor;
            REQUIRE(fixture.state->write(std::string("/World/A"), "omni:resetXformStack", resets({ 1 }), ordinal));
            REQUIRE(fixture.state->removePrims({ "/World/A" }, ordinal));
            REQUIRE(fixture.state->advanceWriteFloor(ordinal));
            definePrim(fixture.stageId, "/World/A", "Xform");
            fixture.floor = fixture.state->getWriteFloor().getValue();
            const auto moved = fixture.publish(std::string("/World/A"), "omni:xform", translations({ 1 }));
            CHECK_FALSE(readJournal(*fixture.state, moved));
        }
        SUBCASE("A prim written twice at one ordinal gets no journal")
        {
            const auto ordinal = ++fixture.floor;
            REQUIRE(fixture.state->write(std::string("/World/A"), "omni:xform", translations({ 1 }), ordinal));
            REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 3, 4 }), ordinal));
            REQUIRE(fixture.state->advanceWriteFloor(ordinal));
            CHECK_FALSE(readJournal(*fixture.state, ordinal));
        }
        SUBCASE("A prim written twice at one ordinal gets no journal, also one the journal would leave out")
        {
            const auto ordinal = ++fixture.floor;
            REQUIRE(fixture.state->write(std::string("/World/B"), "omni:resetXformStack", resets({ 0 }), ordinal));
            REQUIRE(fixture.state->write(std::string("/World/B"), "omni:xform", translations({ 1 }), ordinal));
            REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 3, 4 }), ordinal));
            REQUIRE(fixture.state->advanceWriteFloor(ordinal));
            CHECK_FALSE(readJournal(*fixture.state, ordinal));
        }
        SUBCASE("The same prims in another order continue the chain")
        {
            const auto second = fixture.publish(bodies, "omni:xform", translations({ 1, 2 }));
            const auto third = fixture.publish(
                std::vector<std::string>{ "/World/B", "/World/A" }, "omni:xform", translations({ 3, 4 }));
            const auto journal = readJournal(*fixture.state, third);
            REQUIRE(journal);
            CHECK(journal->header.baseOrdinal == second - 1);
        }
        SUBCASE("A reset written at a later ordinal does not count for an earlier one")
        {
            const auto second = ++fixture.floor;
            const auto third = ++fixture.floor;
            REQUIRE(fixture.state->write(std::string("/World/B"), "omni:resetXformStack", resets({ 0 }), second));
            REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 1, 2 }), second));
            REQUIRE(fixture.state->write(std::string("/World/B"), "omni:resetXformStack", resets({ 1 }), third));
            REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 3, 4 }), third));
            REQUIRE(fixture.state->advanceWriteFloor(second));
            auto journal = readJournal(*fixture.state, second);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == second);
            REQUIRE(journal->entries.size() == 1);
            CHECK(journal->entries[0].primPath == a);
            REQUIRE(fixture.state->advanceWriteFloor(third));
            journal = readJournal(*fixture.state, third);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == third);
            CHECK(journal->header.baseOrdinal == third - 1);
            CHECK(journal->entries.size() == 2);
        }
        SUBCASE("An ordinal another writer sealed gets no journal, and its resets still count")
        {
            auto other = WorldState::create(fixture.stageId);
            REQUIRE(other);
            const auto second = ++fixture.floor;
            REQUIRE(fixture.state->write(std::string("/World/B"), "omni:resetXformStack", resets({ 0 }), second));
            REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 1, 2 }), second));
            REQUIRE(other.getValue()->advanceWriteFloor(second));
            const auto third = fixture.publish(std::string("/World/A"), "omni:xform", translations({ 3 }));
            auto journal = readJournal(*fixture.state, third);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == third);
            // B's reset was cleared at the other writer's ordinal, so the journal holds A alone and continues.
            const auto fourth = fixture.publish(bodies, "omni:xform", translations({ 5, 6 }));
            journal = readJournal(*fixture.state, fourth);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == fourth);
            CHECK(journal->header.baseOrdinal == third - 1);
            REQUIRE(journal->entries.size() == 1);
            CHECK(journal->entries[0].primPath == a);
        }
    }

    TEST_CASE("A transform journal writer keeps one producer's chain")
    {
        using namespace isaacsim::common::ovstage;
        Fixture fixture;
        auto* native = static_cast<ovstage_instance_t*>(getStagePtr(fixture.stageId));
        const auto a = ovx_primpath_t{ pathId(fixture.stageId, "/World/A") };
        const std::vector<double> pose{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 9, 0, 0, 1 };
        TransformJournalWriter writer;
        CHECK(writer.getLastOrdinal() == 0);
        TransformJournalBatch batch;
        batch.add(&a, pose.data(), 1);

        const auto publish = [&](const TransformJournalBatch& written, uint64_t input, uint64_t ordinal)
        {
            std::string failure;
            REQUIRE_MESSAGE(writer.publish(native, written, input, ordinal, &failure), failure);
            REQUIRE(fixture.state->advanceWriteFloor(ordinal));
            fixture.floor = ordinal;
        };
        const auto first = fixture.floor + 1;
        publish(batch, first - 1, first);
        writer.advance(first - 1, first);
        auto journal = readJournal(*fixture.state, first);
        REQUIRE(journal);
        CHECK(journal->header.baseOrdinal == first - 1);
        CHECK(journal->entries[0].primPath == a.raw_id);
        CHECK(journal->entries[0].worldMatrix[12] == 9);
        const auto generation = journal->header.generation;
        CHECK((generation >> 63) == 0u);

        // The next ordinal continues the chain, whatever its input.
        publish(batch, first, first + 1);
        writer.advance(first, first + 1);
        CHECK(writer.getLastOrdinal() == first + 1);
        journal = readJournal(*fixture.state, first + 1);
        REQUIRE(journal);
        CHECK(journal->header.baseOrdinal == first - 1);
        CHECK(journal->header.generation == generation);

        // A batch that could not name its poses writes nothing.
        TransformJournalBatch invalid;
        invalid.add(&a, pose.data(), 1);
        invalid.invalidate();
        invalid.add(&a, pose.data(), 1);
        CHECK(invalid.entries.empty());
        publish(invalid, first + 1, first + 2);
        journal = readJournal(*fixture.state, first + 2);
        REQUIRE(journal);
        CHECK(journal->header.ordinal == first + 1);

        // A broken chain starts again at the input; a restart also takes a new generation.
        writer.breakChain();
        publish(batch, first + 2, first + 3);
        writer.advance(first + 2, first + 3);
        journal = readJournal(*fixture.state, first + 3);
        REQUIRE(journal);
        CHECK(journal->header.baseOrdinal == first + 2);
        writer.restart();
        CHECK(writer.getLastOrdinal() == 0);
        publish(batch, first + 3, first + 4);
        journal = readJournal(*fixture.state, first + 4);
        REQUIRE(journal);
        CHECK(journal->header.baseOrdinal == first + 3);
        CHECK(journal->header.generation != generation);

        // A journal at a sealed ordinal is refused, with OVStage's reason.
        std::string failure;
        CHECK_FALSE(writer.publish(native, batch, first + 3, first + 4, &failure));
        CHECK_FALSE(failure.empty());
    }

    TEST_CASE("A transform written through another world state of the stage is not journaled")
    {
        Fixture fixture;
        fixture.state->recordTransformJournal();
        auto other = WorldState::create(fixture.stageId);
        REQUIRE(other);
        const std::vector<std::string> bodies{ "/World/A", "/World/B" };
        const auto ordinal = fixture.floor + 1;
        REQUIRE(other.getValue()->write(bodies, "omni:resetXformStack", resets({ 1, 1 }), ordinal));
        REQUIRE(other.getValue()->write(bodies, "omni:xform", translations({ 1, 2 }), ordinal));
        REQUIRE(fixture.state->advanceWriteFloor(ordinal));
        CHECK_FALSE(readJournal(*fixture.state, ordinal));
    }

    TEST_CASE("A journal of the prims this object reset, among others written, breaks the pose at each ordinal")
    {
        Fixture fixture;
        fixture.state->recordTransformJournal();
        fixture.state->recordStageInputs();
        const std::vector<std::string> bodies{ "/World/A", "/World/B" };
        const auto a = pathId(fixture.stageId, "/World/A");
        // Only A resets its stack; B is a transform the journal leaves out.
        fixture.publish(std::string("/World/A"), "omni:resetXformStack", resets({ 1 }));
        std::optional<uint64_t> base;
        for (int step = 0; step < 3; ++step)
        {
            CAPTURE(step);
            const auto ordinal = ++fixture.floor;
            REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 1.0 + step, 10.0 + step }), ordinal));
            // A seal of WorldState writes only, as a host's. Until fix A defers the transform writes' own pose breaks,
            // they break the pose at this ordinal too, so the record check below pins the outcome only.
            REQUIRE(fixture.state->advanceWriteFloor(ordinal, SealedWrites::eWorldStateOnly));
            const auto journal = readJournal(*fixture.state, ordinal);
            REQUIRE(journal);
            CHECK(journal->header.ordinal == ordinal);
            REQUIRE(journal->entries.size() == 1);
            CHECK(journal->entries[0].primPath == a);
            CHECK(journal->entries[0].worldMatrix[12] == 1.0 + step);
            // The same subset continues the journal's chain ...
            base = base.value_or(journal->header.baseOrdinal);
            CHECK(journal->header.baseOrdinal == *base);
            // ... but never the pose: B's transform at this ordinal is in no journal.
            const auto record = fixture.state->read(
                interfaces::Paths{ std::string(isaacsim::common::ovstage::g_kStageInputWatermarksPrimPath) },
                isaacsim::common::ovstage::g_kStageInputWatermarksAttribute, ordinal);
            REQUIRE(record);
            const auto values = numeric(record.getValue()).flatten().get<std::vector<int64_t>>();
            REQUIRE(values.size() == 5);
            CHECK(values[1] == static_cast<int64_t>(ordinal));
            CHECK(values[3] == static_cast<int64_t>(ordinal));
        }
    }

    TEST_CASE("A prim whose reset another world state wrote since this object did is left out of the journal")
    {
        Fixture fixture;
        fixture.state->recordTransformJournal();
        auto other = WorldState::create(fixture.stageId);
        REQUIRE(other);
        const std::vector<std::string> bodies{ "/World/A", "/World/B" };
        const auto a = pathId(fixture.stageId, "/World/A");
        const auto b = pathId(fixture.stageId, "/World/B");
        fixture.publish(bodies, "omni:resetXformStack", resets({ 1, 1 }));
        // The other world state moves the parent and clears A's reset, so A's local is no longer its world.
        const auto cleared = ++fixture.floor;
        REQUIRE(other.getValue()->write(std::string("/World"), "omni:xform", translations({ 100 }), cleared));
        REQUIRE(other.getValue()->write(std::string("/World/A"), "omni:resetXformStack", resets({ 0 }), cleared));
        REQUIRE(fixture.state->advanceWriteFloor(cleared));
        auto moved = fixture.publish(bodies, "omni:xform", translations({ 1, 2 }));
        auto journal = readJournal(*fixture.state, moved);
        REQUIRE(journal);
        CHECK(journal->header.ordinal == moved);
        REQUIRE(journal->entries.size() == 1);
        CHECK(journal->entries[0].primPath == b);
        // Writing the reset again journals A again.
        fixture.publish(std::string("/World/A"), "omni:resetXformStack", resets({ 1 }));
        moved = fixture.publish(bodies, "omni:xform", translations({ 3, 4 }));
        journal = readJournal(*fixture.state, moved);
        REQUIRE(journal);
        CHECK(journal->header.ordinal == moved);
        REQUIRE(journal->entries.size() == 2);
        CHECK(journal->entries[0].primPath == a);
    }

    TEST_CASE("A reset this object writes at a later, unsealed ordinal leaves the prim out until it is sealed")
    {
        Fixture fixture;
        fixture.state->recordTransformJournal();
        const std::vector<std::string> bodies{ "/World/A", "/World/B" };
        const auto b = pathId(fixture.stageId, "/World/B");
        fixture.publish(bodies, "omni:resetXformStack", resets({ 1, 1 }));
        const auto moved = ++fixture.floor;
        const auto later = moved + 1;
        REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 1, 2 }), moved));
        REQUIRE(fixture.state->write(std::string("/World/A"), "omni:resetXformStack", resets({ 1 }), later));
        REQUIRE(fixture.state->write(bodies, "omni:xform", translations({ 3, 4 }), later));
        REQUIRE(fixture.state->advanceWriteFloor(moved));
        // A still resets its stack at `moved`, but the ledger's newest write of its reset is the later one.
        auto journal = readJournal(*fixture.state, moved);
        REQUIRE(journal);
        CHECK(journal->header.ordinal == moved);
        REQUIRE(journal->entries.size() == 1);
        CHECK(journal->entries[0].primPath == b);
        REQUIRE(fixture.state->advanceWriteFloor(later));
        fixture.floor = later;
        journal = readJournal(*fixture.state, later);
        REQUIRE(journal);
        CHECK(journal->header.ordinal == later);
        CHECK(journal->entries.size() == 2);
    }

    TEST_CASE("readAttributeArrays reads rows of different shapes from one ordinal, each as its own array")
    {
        Fixture fixture;
        const std::vector<std::string> a{ "/World/A" };
        const std::vector<std::string> b{ "/World/B" };
        // Point clouds of three and five points, and a scalar that only A has.
        fixture.publish(
            a, "sensor:output:Scan:Coordinates:value",
            interfaces::Values(array::Array(std::vector<std::vector<float>>{ { 1, 2, 3, 4, 5, 6, 7, 8, 9 } })));
        fixture.publish(b, "sensor:output:Scan:Coordinates:value",
                        interfaces::Values(array::Array(
                            std::vector<std::vector<float>>{ { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15 } })));
        fixture.publish(a, "sensor:frame:frameId", interfaces::Values(array::Array(std::vector<uint64_t>{ 7 })));
        fixture.publish(a, "label", interfaces::Values(interfaces::Values::StringList{ "text" }));

        const std::vector<std::string> both{ "/World/B", "/World/A" };
        const auto read = fixture.state->readAttributeArrays(
            interfaces::Query(both), { "sensor:output:Scan:Coordinates:value", "sensor:frame:frameId" }, fixture.floor);
        REQUIRE_MESSAGE(read.hasValue(), read.getError().message);
        const auto& coordinates = read.getValue().at(0);
        CHECK(coordinates.attribute == "sensor:output:Scan:Coordinates:value");
        CHECK(coordinates.paths == both); // in the order of the explicit paths
        REQUIRE(coordinates.rows.size() == 2);
        CHECK(coordinates.rows[0].dtype().kind() == array::Dtype::Kind::eFloat32);
        CHECK(coordinates.rows[0].size() == 15);
        CHECK(coordinates.rows[1].size() == 9);
        CHECK(coordinates.rows[1].flatten().get<std::vector<float>>().front() == 1.0f);
        CHECK(coordinates.publicationOrdinals.size() == 2);
        // B has no frameId: its row is omitted.
        const auto& frameIds = read.getValue().at(1);
        CHECK(frameIds.paths == std::vector<std::string>{ "/World/A" });
        REQUIRE(frameIds.rows.size() == 1);
        CHECK(frameIds.rows[0].flatten().get<std::vector<uint64_t>>() == std::vector<uint64_t>{ 7 });
        CHECK(frameIds.rows[0].shape().shape() == std::vector<int64_t>{ 1 }); // a scalar row is one element

        // Filters select the prims that hold the attribute.
        interfaces::Query holders;
        holders.has("sensor:frame:frameId");
        const auto filtered = fixture.state->readAttributeArrays(holders, { "sensor:frame:frameId" }, fixture.floor);
        REQUIRE_MESSAGE(filtered.hasValue(), filtered.getError().message);
        CHECK(filtered.getValue().at(0).paths == std::vector<std::string>{ "/World/A" });

        // Text is not supported, nor an ordinal above the floor.
        CHECK(fixture.state->readAttributeArrays(interfaces::Query(a), { "label" }, fixture.floor).getError().code ==
              interfaces::StatusCode::eNotSupported);
        CHECK(fixture.state->readAttributeArrays(interfaces::Query(a), { "sensor:frame:frameId" }, fixture.floor + 1)
                  .getError()
                  .code == interfaces::StatusCode::eOutOfRange);
    }
    TEST_CASE("readTable places every prim's row of each attribute in that prim's row, over random selections")
    {
        Fixture fixture;
        std::vector<std::string> prims{ "/World/A", "/World/B" };
        for (int index = 0; index < 5; ++index)
        {
            prims.push_back("/World/P" + std::to_string(index));
            definePrim(fixture.stageId, prims.back(), "Xform");
        }
        // Defining prims authors the stage, which advances its floor.
        fixture.floor = fixture.state->getWriteFloor().getValue();
        const std::vector<std::string> attributes{ "sensor:frame:frameId", "sensor:output:Force:value",
                                                   "sensor:output:Scan:Coordinates:value" };
        std::mt19937 random(20261127);
        const auto publish = [&](const std::string& prim, const std::string& attribute, const interfaces::Values& values)
        {
            const auto ordinal = ++fixture.floor;
            const auto written = fixture.state->write(interfaces::Paths{ prim }, attribute, values, ordinal);
            REQUIRE_MESSAGE(written.hasValue(), (written ? std::string() : written.getError().message));
            REQUIRE(fixture.state->advanceWriteFloor(ordinal));
        };
        // Each prim holds each attribute or not: a scalar, a three-vector and a point cloud of its own size.
        for (const auto& prim : prims)
        {
            const auto value = static_cast<uint64_t>(random() % 1000);
            if (random() % 3 != 0)
            {
                publish(prim, attributes[0], interfaces::Values(array::Array(std::vector<uint64_t>{ value })));
            }
            if (random() % 3 != 0)
            {
                const auto x = static_cast<float>(value);
                publish(prim, attributes[1],
                        interfaces::Values(array::Array(std::vector<std::vector<float>>{ { x, x + 1, x + 2 } })));
            }
            if (random() % 3 != 0)
            {
                std::vector<float> points(3 * (1 + random() % 4));
                std::iota(points.begin(), points.end(), static_cast<float>(value));
                publish(prim, attributes[2], interfaces::Values(array::Array(std::vector<std::vector<float>>{ points })));
            }
        }
        // The reference reads each prim's row of each attribute alone.
        const auto rowOf = [&](const std::string& prim,
                               const std::string& attribute) -> std::optional<std::vector<double>>
        {
            const auto read = fixture.state->readAttributeArrays(
                interfaces::Query(std::vector<std::string>{ prim }), { attribute }, fixture.floor);
            REQUIRE_MESSAGE(read.hasValue(), read.getError().message);
            const auto& column = read.getValue().at(0);
            if (column.rows.empty())
            {
                return std::nullopt;
            }
            return column.rows[0].flatten().get<std::vector<double>>();
        };
        const auto checkTable = [&](const interfaces::Result<interfaces::AttributeTable>& table,
                                    const std::vector<std::string>& selected, const std::vector<std::string>& requested)
        {
            REQUIRE_MESSAGE(table.hasValue(), table.getError().message);
            CHECK(table.getValue().paths == selected);
            REQUIRE(table.getValue().columns.size() == requested.size());
            for (size_t index = 0; index < requested.size(); ++index)
            {
                const auto& column = table.getValue().columns[index];
                CHECK(column.attribute == requested[index]);
                REQUIRE(column.rows.size() == selected.size());
                for (size_t row = 0; row < selected.size(); ++row)
                {
                    CAPTURE(selected[row]);
                    CAPTURE(requested[index]);
                    const auto expected = rowOf(selected[row], requested[index]);
                    REQUIRE(column.rows[row].has_value() == expected.has_value());
                    if (expected)
                    {
                        CHECK(column.rows[row]->flatten().get<std::vector<double>>() == *expected);
                    }
                }
            }
        };
        for (int trial = 0; trial < 40; ++trial)
        {
            CAPTURE(trial);
            auto selected = prims;
            std::shuffle(selected.begin(), selected.end(), random);
            selected.resize(1 + random() % selected.size());
            auto requested = attributes;
            std::shuffle(requested.begin(), requested.end(), random);
            requested.resize(1 + random() % requested.size());
            checkTable(
                fixture.state->readTable(interfaces::Query(selected), requested, fixture.floor), selected, requested);
            // Filters select the prims that hold an attribute, in the order the stage lists them.
            interfaces::Query holders;
            holders.has(requested.front());
            const auto listed = fixture.state->read(holders, "usd-path", fixture.floor);
            const auto filtered = listed ? std::get<interfaces::Values::StringList>(listed.getValue().getStorage()) :
                                           std::vector<std::string>{};
            checkTable(fixture.state->readTable(holders, requested, fixture.floor), filtered, requested);
        }
        // A repeated path and an ordinal above the floor are refused as readAttributeArrays() refuses them.
        CHECK(fixture.state
                  ->readTable(interfaces::Query(std::vector<std::string>{ "/World/A", "/World/A" }), { attributes[0] },
                              fixture.floor)
                  .getError()
                  .code == interfaces::StatusCode::eInvalidArgument);
        CHECK(fixture.state
                  ->readTable(
                      interfaces::Query(std::vector<std::string>{ "/World/A" }), { attributes[0] }, fixture.floor + 1)
                  .getError()
                  .code == interfaces::StatusCode::eOutOfRange);
    }

    TEST_CASE("readAttributeArrays reads rows of one shape as separate rows, scalars and vectors alike")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        // Rows of one shape: a scalar and a three-vector for each prim.
        fixture.publish(both, "sensor:frame:frameId", interfaces::Values(array::Array(std::vector<uint64_t>{ 3, 4 })));
        fixture.publish(both, "sensor:output:Force:value",
                        interfaces::Values(array::Array(std::vector<std::vector<float>>{ { 1, 2, 3 }, { 4, 5, 6 } })));

        const std::vector<std::string> reversed{ "/World/B", "/World/A" };
        const auto read = fixture.state->readAttributeArrays(
            interfaces::Query(reversed), { "sensor:frame:frameId", "sensor:output:Force:value" }, fixture.floor);
        REQUIRE_MESSAGE(read.hasValue(), read.getError().message);
        const auto& frameIds = read.getValue().at(0);
        CHECK(frameIds.paths == reversed);
        REQUIRE(frameIds.rows.size() == 2);
        CHECK(frameIds.rows[0].shape().shape() == std::vector<int64_t>{ 1 });
        CHECK(frameIds.rows[0].get<std::vector<uint64_t>>() == std::vector<uint64_t>{ 4 });
        CHECK(frameIds.rows[1].get<std::vector<uint64_t>>() == std::vector<uint64_t>{ 3 });
        const auto& force = read.getValue().at(1);
        REQUIRE(force.rows.size() == 2);
        CHECK(force.rows[0].shape().shape() == std::vector<int64_t>{ 3 });
        CHECK(force.rows[0].get<std::vector<float>>() == std::vector<float>{ 4, 5, 6 });
        CHECK(force.rows[1].get<std::vector<float>>() == std::vector<float>{ 1, 2, 3 });
        // Each row is its own array: a row is not a view of a later write.
        fixture.publish(both, "sensor:output:Force:value",
                        interfaces::Values(array::Array(std::vector<std::vector<float>>{ { 0, 0, 0 }, { 0, 0, 0 } })));
        CHECK(force.rows[1].get<std::vector<float>>() == std::vector<float>{ 1, 2, 3 });
    }

    TEST_CASE("readAttributeArrays copies large rows of one shape apart, and every row outlives the read")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        // Two rows of 20000 floats each: larger than rows that share a buffer.
        std::vector<std::vector<float>> large(2, std::vector<float>(20000, 0.0F));
        large[0][19999] = 1.0F;
        large[1][19999] = 2.0F;
        fixture.publish(both, "sensor:output:Large:value", interfaces::Values(array::Array(large)));
        fixture.publish(both, "sensor:frame:frameId", interfaces::Values(array::Array(std::vector<uint64_t>{ 3, 4 })));

        array::Array kept = array::Array(std::vector<float>{});
        array::Array keptId = array::Array(std::vector<uint64_t>{});
        {
            auto read = fixture.state->readAttributeArrays(
                interfaces::Query(both), { "sensor:output:Large:value", "sensor:frame:frameId" }, fixture.floor);
            REQUIRE_MESSAGE(read.hasValue(), read.getError().message);
            const auto& rows = read.getValue().at(0).rows;
            REQUIRE(rows.size() == 2);
            CHECK(rows[0].buffer() != rows[1].buffer());
            // Small rows of one shape share one buffer.
            const auto& ids = read.getValue().at(1).rows;
            REQUIRE(ids.size() == 2);
            CHECK(ids[0].buffer() == ids[1].buffer());
            kept = rows[1];
            keptId = ids[1];
        }
        CHECK(kept.get<std::vector<float>>().back() == 2.0F);
        CHECK(keptId.get<std::vector<uint64_t>>() == std::vector<uint64_t>{ 4 });
    }

    TEST_CASE("readAttributeArrays shares copies of at most 8 MiB, and every row reads its own values")
    {
        Fixture fixture;
        // 200 rows of 64 KiB: 128 rows fill one shared copy, and the other 72 share the next.
        constexpr size_t kRows = 200;
        constexpr size_t kFloats = 16 * 1024;
        std::vector<std::string> paths;
        std::vector<std::vector<float>> values(kRows, std::vector<float>(kFloats, 0.0F));
        for (size_t row = 0; row < kRows; ++row)
        {
            paths.push_back("/World/R" + std::to_string(row));
            definePrim(fixture.stageId, paths.back(), "Xform");
            values[row].front() = static_cast<float>(row);
            values[row].back() = static_cast<float>(row) + 0.5F;
        }
        fixture.floor = fixture.state->getWriteFloor().getValue(); // defining the prims sealed ordinals
        fixture.publish(paths, "sensor:output:Rows:value", interfaces::Values(array::Array(values)));

        const auto read =
            fixture.state->readAttributeArrays(interfaces::Query(paths), { "sensor:output:Rows:value" }, fixture.floor);
        REQUIRE_MESSAGE(read.hasValue(), read.getError().message);
        const auto& rows = read.getValue().at(0).rows;
        REQUIRE(rows.size() == kRows);
        for (size_t row = 0; row < kRows; ++row)
        {
            CAPTURE(row);
            const auto got = rows[row].get<std::vector<float>>();
            REQUIRE(got.size() == kFloats);
            CHECK(got.front() == static_cast<float>(row));
            CHECK(got.back() == static_cast<float>(row) + 0.5F);
        }
        CHECK(rows[0].buffer() == rows[127].buffer());
        CHECK(rows[127].buffer() != rows[128].buffer());
        CHECK(rows[128].buffer() == rows[199].buffer());
    }

    TEST_CASE("writeMergedAttributes merges at most 8 MiB into one write, and every prim stores its own row")
    {
        Fixture fixture;
        // 200 writes of one 64 KiB row: more than one merged write holds.
        constexpr size_t kRows = 200;
        constexpr size_t kFloats = 16 * 1024;
        static_assert(kRows * kFloats * sizeof(float) > g_kMaxMergedWriteBytes);
        std::vector<std::string> paths;
        std::vector<AttributeWrite> writes;
        for (size_t row = 0; row < kRows; ++row)
        {
            paths.push_back("/World/R" + std::to_string(row));
            definePrim(fixture.stageId, paths.back(), "Xform");
            std::vector<std::vector<float>> value(1, std::vector<float>(kFloats, 0.0F));
            value[0].front() = static_cast<float>(row);
            value[0].back() = static_cast<float>(row) + 0.5F;
            writes.push_back(
                AttributeWrite{ { paths.back() }, "sensor:output:Rows:value", interfaces::Values(array::Array(value)) });
        }
        // 128 rows of 64 KiB fill one 8 MiB merged write, and the other 72 take a second.
        std::vector<const AttributeWrite*> pointers;
        for (const auto& write : writes)
        {
            pointers.push_back(&write);
        }
        const auto merged = details::mergeRows(pointers, g_kDefaultMaxMergedRowBytes);
        REQUIRE(merged.size() == 2);
        CHECK(merged[0].paths.size() == 128);
        CHECK(merged[1].paths.size() == kRows - 128);

        fixture.floor = fixture.state->getWriteFloor().getValue(); // defining the prims sealed ordinals
        const auto ordinal = ++fixture.floor;
        const auto written = writeMergedAttributes(*fixture.state, writes, ordinal);
        REQUIRE_MESSAGE(written.hasValue(), written.getError().message);
        REQUIRE(fixture.state->advanceWriteFloor(ordinal).hasValue());

        const auto read =
            fixture.state->readAttributeArrays(interfaces::Query(paths), { "sensor:output:Rows:value" }, fixture.floor);
        REQUIRE_MESSAGE(read.hasValue(), read.getError().message);
        const auto& rows = read.getValue().at(0).rows;
        REQUIRE(rows.size() == kRows);
        for (size_t row = 0; row < kRows; ++row)
        {
            CAPTURE(row);
            const auto got = rows[row].get<std::vector<float>>();
            REQUIRE(got.size() == kFloats);
            CHECK(got.front() == static_cast<float>(row));
            CHECK(got.back() == static_cast<float>(row) + 0.5F);
        }
    }

    TEST_CASE("writeMergedAttributes refuses a write whose row count differs from its path count")
    {
        Fixture fixture;
        for (const char* path : { "/World/A", "/World/B", "/World/C", "/World/D" })
        {
            definePrim(fixture.stageId, path, "Xform");
        }
        fixture.floor = fixture.state->getWriteFloor().getValue(); // defining the prims sealed ordinals
        // One path with two rows and three paths with two rows: merged, they would be four paths and four rows, and
        // the second row of the first write would reach /World/B.
        const std::vector<std::vector<float>> two{ { 1.0F, 2.0F }, { 3.0F, 4.0F } };
        const std::vector<AttributeWrite> writes{
            AttributeWrite{ { "/World/A" }, "sensor:output:Rows:value", interfaces::Values(array::Array(two)) },
            AttributeWrite{ { "/World/B", "/World/C", "/World/D" },
                            "sensor:output:Rows:value",
                            interfaces::Values(array::Array(two)) },
        };
        const auto written = writeMergedAttributes(*fixture.state, writes, fixture.floor + 1);
        REQUIRE_FALSE(written.hasValue());
        CHECK(written.getError().code == interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("writeMergedAttributes writes device arrays apart, and every prim stores its own row")
    {
        if (!array::Device::Cuda(0).isAvailable())
        {
            MESSAGE("No CUDA device; skipping");
            return;
        }
        Fixture fixture;
        const std::vector<std::string> paths{ "/World/A", "/World/B", "/World/C" };
        std::vector<AttributeWrite> writes;
        for (size_t row = 0; row < paths.size(); ++row)
        {
            definePrim(fixture.stageId, paths[row], "Xform");
            const std::vector<std::vector<float>> value{ { static_cast<float>(row), static_cast<float>(row) + 0.5F } };
            // Rows of one layout on the device: merging them would copy device memory on the host.
            writes.push_back(AttributeWrite{ { paths[row] },
                                             "sensor:output:Rows:value",
                                             interfaces::Values(array::Array(value).toDevice(array::Device::Cuda(0))) });
        }
        fixture.floor = fixture.state->getWriteFloor().getValue(); // defining the prims sealed ordinals
        const auto ordinal = ++fixture.floor;
        const auto written = writeMergedAttributes(*fixture.state, writes, ordinal);
        REQUIRE_MESSAGE(written.hasValue(), written.getError().message);
        REQUIRE(fixture.state->advanceWriteFloor(ordinal).hasValue());

        const auto read =
            fixture.state->readAttributeArrays(interfaces::Query(paths), { "sensor:output:Rows:value" }, fixture.floor);
        REQUIRE_MESSAGE(read.hasValue(), read.getError().message);
        const auto& rows = read.getValue().at(0).rows;
        REQUIRE(rows.size() == paths.size());
        for (size_t row = 0; row < paths.size(); ++row)
        {
            CAPTURE(row);
            CHECK(rows[row].get<std::vector<float>>() ==
                  std::vector<float>{ static_cast<float>(row), static_cast<float>(row) + 0.5F });
        }
    }

    TEST_CASE("listAttributes lists a prim's attributes by prefix")
    {
        Fixture fixture;
        const std::vector<std::string> a{ "/World/A" };
        fixture.publish(a, "sensor:output:PointCloud:Counts:value",
                        interfaces::Values(array::Array(std::vector<std::vector<int32_t>>{ { 3 } })));
        fixture.publish(a, "sensor:output:PointCloud:Counts:shape",
                        interfaces::Values(array::Array(std::vector<std::vector<int64_t>>{ { 1 } })));
        fixture.publish(a, "sensor:frame:frameId", interfaces::Values(array::Array(std::vector<uint64_t>{ 4 })));
        // Another prim's attribute is not listed.
        fixture.publish(std::vector<std::string>{ "/World/B" }, "sensor:output:Other:value",
                        interfaces::Values(array::Array(std::vector<float>{ 1.0f })));

        const auto listed = fixture.state->listAttributes("/World/A", "sensor:output:", fixture.floor);
        REQUIRE_MESSAGE(listed.hasValue(), listed.getError().message);
        CHECK(listed.getValue() == std::vector<std::string>{ "sensor:output:PointCloud:Counts:shape",
                                                             "sensor:output:PointCloud:Counts:value" });
        const auto sensor = fixture.state->listAttributes("/World/A", "sensor:", fixture.floor);
        REQUIRE(sensor.hasValue());
        CHECK(sensor.getValue().size() == 3);
        CHECK(fixture.state->listAttributes("/World/A", "nothing:", fixture.floor).getValue().empty());
        CHECK(fixture.state->listAttributes("/World/Absent", "sensor:", fixture.floor).getValue().empty());

        const auto floor = fixture.floor;
        CHECK(fixture.state->listAttributes("/World/A", "sensor:*", floor).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(fixture.state->listAttributes("World/A", "sensor:", floor).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(fixture.state->listAttributes("/World/A", "sensor:", floor + 1).getError().code ==
              interfaces::StatusCode::eOutOfRange);
    }

    TEST_CASE("listAttributes leaves out removed and hidden names, and refuses names changed after the ordinal")
    {
        Fixture fixture;
        const std::vector<std::string> a{ "/World/A" };
        const interfaces::Values one(array::Array(std::vector<float>{ 1.0f }));
        const auto list = [&](std::string_view prefix, uint64_t ordinal)
        { return fixture.state->listAttributes("/World/A", prefix, ordinal); };

        // A removed name is not listed, and a list before the removal is refused: only the removal is retained.
        fixture.publish(a, "sensor:output:Kept:value", one);
        const auto beforeRemoval = fixture.publish(a, "sensor:output:Removed:value", one);
        REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "sensor:output:Removed:value"));
        fixture.floor = fixture.state->getWriteFloor().getValue();
        auto listed = list("sensor:", fixture.floor);
        REQUIRE_MESSAGE(listed.hasValue(), listed.getError().message);
        CHECK(listed.getValue() == std::vector<std::string>{ "sensor:output:Kept:value" });
        CHECK(list("sensor:", beforeRemoval).getError().code == interfaces::StatusCode::eOutOfRange);

        // A hidden name is listed only under a prefix in its own namespace.
        fixture.publish(a, "_hidden:value", one);
        auto visible = list("", fixture.floor);
        REQUIRE_MESSAGE(visible.hasValue(), visible.getError().message);
        CHECK(std::find(visible.getValue().begin(), visible.getValue().end(), "sensor:output:Kept:value") !=
              visible.getValue().end());
        for (const std::string& name : visible.getValue())
        {
            CHECK_MESSAGE(name.rfind('_', 0) != 0, name);
            CHECK_MESSAGE(name.rfind("usd-", 0) != 0, name);
        }
        auto hidden = list("_hidden:", fixture.floor);
        REQUIRE(hidden.hasValue());
        CHECK(hidden.getValue() == std::vector<std::string>{ "_hidden:value" });
        auto usd = list("usd-", fixture.floor);
        REQUIRE(usd.hasValue());
        CHECK(std::find(usd.getValue().begin(), usd.getValue().end(), "usd-prim-type") != usd.getValue().end());

        // A name written after the ordinal has no retained state at it, so the list is refused; names that the
        // prefix does not select do not matter.
        const auto earlier = fixture.floor;
        fixture.publish(a, "sensor:output:Kept:value", one);
        CHECK(list("sensor:", earlier).getError().code == interfaces::StatusCode::eOutOfRange);
        auto unchanged = list("_hidden:", earlier);
        REQUIRE(unchanged.hasValue());
        CHECK(unchanged.getValue() == std::vector<std::string>{ "_hidden:value" });
    }
}

namespace
{

uint64_t publishAttributes(Fixture& fixture, const std::vector<AttributeWrite>& writes)
{
    const auto floor = fixture.state->getWriteFloor();
    REQUIRE(floor.hasValue());
    const auto ordinal = floor.getValue() + 1;
    REQUIRE(fixture.state->writeAttributes(writes, ordinal).hasValue());
    REQUIRE(fixture.state->advanceWriteFloor(ordinal).hasValue());
    fixture.floor = ordinal;
    return ordinal;
}

std::vector<double> readDoubles(Fixture& fixture, const std::vector<std::string>& paths, const char* attribute)
{
    const auto values = fixture.state->read(paths, attribute, fixture.floor);
    REQUIRE(values.hasValue());
    return numeric(values.getValue()).get<std::vector<double>>();
}

void publishDoubles(Fixture& fixture, const std::vector<std::string>& paths, const std::string& attribute, double value)
{
    publishAttributes(
        fixture, { { paths, attribute, interfaces::Values(array::Array(std::vector<double>(paths.size(), value))) } });
}

} // namespace

TEST_SUITE("WorldState repeated multi-attribute writes")
{
    TEST_CASE("A blocked publication cannot be sealed by another WorldState")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse());
        const auto floor = fixture.state->getWriteFloor().getValue();
        const auto ordinal = floor + 1;
        REQUIRE(fixture.state->write(interfaces::Query("/World/A"), "pending",
                                     interfaces::Values(array::Array(std::vector<double>{ 1.0 })), ordinal));
        fixture.state->blockPublication();
        fixture.state->endExclusiveUse();

        auto reopened = WorldState::create(fixture.stageId);
        REQUIRE(reopened);
        const auto acquired = reopened.getValue()->beginExclusiveUse();
        REQUIRE_FALSE(acquired);
        CHECK_EQ(acquired.getError().code, interfaces::StatusCode::ePreconditionFailed);
        const auto sealed = reopened.getValue()->advanceWriteFloor(ordinal + 1);
        REQUIRE_FALSE(sealed);
        CHECK_EQ(sealed.getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(reopened.getValue()->getWriteFloor().getValue(), floor);
        CHECK_FALSE(reopened.getValue()->read(interfaces::Query("/World/A"), "pending", floor));
    }

    TEST_CASE("Repeated publications follow changed values, row order, holders and attribute order")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse());
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        const auto numbers = [](std::vector<double> values) { return interfaces::Values(array::Array(values)); };
        auto writes =
            std::vector<AttributeWrite>{ { both, "x", numbers({ 1.0, 2.0 }) }, { both, "y", numbers({ 10.0, 20.0 }) } };
        publishAttributes(fixture, writes);
        writes[0].values = numbers({ 3.0, 4.0 });
        writes[1].values = numbers({ 30.0, 40.0 });
        publishAttributes(fixture, writes);
        CHECK(readDoubles(fixture, both, "x") == std::vector<double>{ 3.0, 4.0 });
        CHECK(readDoubles(fixture, both, "y") == std::vector<double>{ 30.0, 40.0 });

        // The same holders in another order must receive their own new rows.
        for (auto& write : writes)
        {
            std::reverse(write.paths.begin(), write.paths.end());
        }
        writes[0].values = numbers({ 5.0, 6.0 });
        writes[1].values = numbers({ 50.0, 60.0 });
        publishAttributes(fixture, writes);
        CHECK(readDoubles(fixture, both, "x") == std::vector<double>{ 6.0, 5.0 });
        CHECK(readDoubles(fixture, both, "y") == std::vector<double>{ 60.0, 50.0 });

        // Omitting A from one attribute must leave A's earlier value intact.
        writes[0].paths = { "/World/B" };
        writes[0].values = numbers({ 7.0 });
        writes[1].values = numbers({ 70.0, 80.0 });
        std::reverse(writes.begin(), writes.end());
        publishAttributes(fixture, writes);
        CHECK(readDoubles(fixture, both, "x") == std::vector<double>{ 6.0, 7.0 });
        CHECK(readDoubles(fixture, both, "y") == std::vector<double>{ 80.0, 70.0 });

        writes[0].attribute = "z";
        writes[0].values = numbers({ 90.0, 100.0 });
        publishAttributes(fixture, writes);
        CHECK(readDoubles(fixture, both, "z") == std::vector<double>{ 100.0, 90.0 });
        CHECK(readDoubles(fixture, both, "y") == std::vector<double>{ 80.0, 70.0 });
    }

    TEST_CASE("Repeated selection still rejects incompatible current values before writing any attribute")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse());
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        auto writes = std::vector<AttributeWrite>{
            { both, "x", interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })) },
            { both, "y", interfaces::Values(array::Array(std::vector<double>{ 3.0, 4.0 })) }
        };
        publishAttributes(fixture, writes);
        publishAttributes(fixture, writes);
        const std::vector<std::pair<interfaces::Values, interfaces::StatusCode>> incompatible{
            { interfaces::Values(interfaces::Values::StringList{ "wrong", "type" }),
              interfaces::StatusCode::eInvalidArgument },
            { interfaces::Values(array::Array(std::vector<int32_t>{ 5, 6 })), interfaces::StatusCode::eInvalidArgument },
            { interfaces::Values(array::Array(std::vector<double>{ 5.0, 6.0, 7.0 })),
              interfaces::StatusCode::eInvalidArgument },
            { interfaces::Values(interfaces::Values::ArrayList{ array::Array(std::vector<double>{ 5.0 }),
                                                                array::Array(std::vector<double>{ 6.0 }) }),
              interfaces::StatusCode::eNotSupported }
        };
        for (const auto& [values, code] : incompatible)
        {
            auto invalid = writes;
            invalid[0].values = interfaces::Values(array::Array(std::vector<double>{ 99.0, 100.0 }));
            invalid[1].values = values;
            const auto failed = fixture.state->writeAttributes(invalid, fixture.floor + 1);
            REQUIRE_FALSE(failed.hasValue());
            CHECK(failed.getError().code == code);
            CHECK_FALSE(failed.getError().details.count("mutation_started"));
            CHECK(readDoubles(fixture, both, "x") == std::vector<double>{ 1.0, 2.0 });
            CHECK(readDoubles(fixture, both, "y") == std::vector<double>{ 3.0, 4.0 });
        }
        const auto stale = fixture.state->writeAttributes(writes, fixture.floor);
        REQUIRE_FALSE(stale.hasValue());
        CHECK(stale.getError().code == interfaces::StatusCode::eWriteConflict);
        writes[0].values = interfaces::Values(array::Array(std::vector<double>{ 7.0, 8.0 }));
        writes[1].values = interfaces::Values(array::Array(std::vector<double>{ 9.0, 10.0 }));
        publishAttributes(fixture, writes);
        CHECK(readDoubles(fixture, both, "x") == std::vector<double>{ 7.0, 8.0 });
        CHECK(readDoubles(fixture, both, "y") == std::vector<double>{ 9.0, 10.0 });
    }

    TEST_CASE("Changing a repeated selection to contain a duplicate pair is rejected")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse());
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        const auto writes = std::vector<AttributeWrite>{
            { both, "x", interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })) },
            { both, "y", interfaces::Values(array::Array(std::vector<double>{ 3.0, 4.0 })) }
        };
        publishAttributes(fixture, writes);
        publishAttributes(fixture, writes);
        for (const bool withinOneAttribute : { true, false })
        {
            CAPTURE(withinOneAttribute);
            auto duplicate = writes;
            if (withinOneAttribute)
            {
                duplicate[0].paths = { "/World/A", "/World/A" };
            }
            else
            {
                duplicate[1].attribute = "x";
            }
            const auto failed = fixture.state->writeAttributes(duplicate, fixture.floor + 1);
            REQUIRE_FALSE(failed.hasValue());
            CHECK(failed.getError().code == interfaces::StatusCode::eWriteConflict);
            CHECK(failed.getError().message == "Repeated write of 'x' at '/World/A'");
            CHECK_FALSE(failed.getError().details.count("mutation_started"));
            CHECK(readDoubles(fixture, both, "x") == std::vector<double>{ 1.0, 2.0 });
            publishAttributes(fixture, writes);
        }
        // Equal attribute names on disjoint holders remain valid.
        publishAttributes(
            fixture, { { { "/World/A" }, "x", interfaces::Values(array::Array(std::vector<double>{ 5.0 })) },
                       { { "/World/B" }, "x", interfaces::Values(array::Array(std::vector<double>{ 6.0 })) } });
        CHECK(readDoubles(fixture, both, "x") == std::vector<double>{ 5.0, 6.0 });
    }

    TEST_CASE("Repeated batch writes follow layout changes and prim removal across exclusive runs")
    {
        Fixture fixture;
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        REQUIRE(fixture.state->beginExclusiveUse());
        const auto doubles =
            std::vector<AttributeWrite>{ { both, "gain",
                                           interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })) } };
        publishAttributes(fixture, doubles);
        publishAttributes(fixture, doubles);
        fixture.state->endExclusiveUse();
        for (const auto& path : both)
        {
            REQUIRE(removePrimAttribute(fixture.stageId, path, "gain"));
            REQUIRE(createPrimAttribute(fixture.stageId, path, "gain", "int"));
        }
        const auto authored =
            setPrimAttributeValues(fixture.stageId, both, "gain", array::Array(std::vector<int32_t>{ 3, 4 }));
        REQUIRE_EQ(authored.size(), both.size());
        REQUIRE(std::all_of(authored.begin(), authored.end(), [](bool written) { return written; }));
        REQUIRE(fixture.state->beginExclusiveUse());
        const auto integers =
            std::vector<AttributeWrite>{ { both, "gain",
                                           interfaces::Values(array::Array(std::vector<int32_t>{ 5, 6 })) } };
        publishAttributes(fixture, integers);
        const auto values = fixture.state->read(both, "gain", fixture.floor);
        REQUIRE(values.hasValue());
        CHECK(numeric(values.getValue()).dtype() == array::Dtype::Int32());
        CHECK(numeric(values.getValue()).get<std::vector<int32_t>>() == std::vector<int32_t>{ 5, 6 });
        fixture.state->endExclusiveUse();
        removePrim(fixture.stageId, "/World/B");
        REQUIRE(fixture.state->beginExclusiveUse());
        const auto floor = fixture.state->getWriteFloor();
        REQUIRE(floor.hasValue());
        const auto missing = fixture.state->writeAttributes(integers, floor.getValue() + 1);
        REQUIRE_FALSE(missing.hasValue());
        CHECK(missing.getError().code == interfaces::StatusCode::eNotSupported);
        CHECK_FALSE(missing.getError().details.count("mutation_started"));
        fixture.state->endExclusiveUse();
        definePrim(fixture.stageId, "/World/B", "Xform");
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/B", "gain", "int"));
        REQUIRE(setPrimAttributeValues(fixture.stageId, { "/World/B" }, "gain", array::Array(std::vector<int32_t>{ 0 }))
                    .front());
        REQUIRE(fixture.state->beginExclusiveUse());
        publishAttributes(fixture, integers);
        const auto recreated = fixture.state->read(both, "gain", fixture.floor);
        REQUIRE(recreated.hasValue());
        CHECK(numeric(recreated.getValue()).get<std::vector<int32_t>>() == std::vector<int32_t>{ 5, 6 });
        fixture.state->endExclusiveUse();
    }

    TEST_CASE("A repeated batch refuses a prim removed during the same run")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse());
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        const auto writes =
            std::vector<AttributeWrite>{ { both, "gain",
                                           interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })) } };
        publishAttributes(fixture, writes);
        publishAttributes(fixture, writes);
        const auto removal = fixture.floor + 1;
        REQUIRE(fixture.state->removePrims({ "/World/B" }, removal));
        REQUIRE(fixture.state->advanceWriteFloor(removal));
        fixture.floor = removal;
        const auto failed = fixture.state->writeAttributes(writes, removal + 1);
        REQUIRE_FALSE(failed.hasValue());
        CHECK(failed.getError().code == interfaces::StatusCode::eNotSupported);
        CHECK_FALSE(failed.getError().details.count("mutation_started"));
        CHECK(readDoubles(fixture, { "/World/A" }, "gain") == std::vector<double>{ 1.0 });
        fixture.state->endExclusiveUse();
    }

    TEST_CASE("Returning to an older batch after many other selections keeps row identities")
    {
        Fixture fixture;
        std::vector<std::string> varied;
        for (int index = 0; index < 16; ++index)
        {
            varied.push_back("/World/Other" + std::to_string(index));
            definePrim(fixture.stageId, varied.back(), "Xform");
        }
        REQUIRE(fixture.state->beginExclusiveUse());
        const std::vector<std::string> both{ "/World/B", "/World/A" };
        const auto initial =
            std::vector<AttributeWrite>{ { both, "gain",
                                           interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })) } };
        publishAttributes(fixture, initial);
        for (size_t index = 0; index < varied.size(); ++index)
        {
            publishAttributes(
                fixture, { { { varied[index] },
                             "gain",
                             interfaces::Values(array::Array(std::vector<double>{ static_cast<double>(index) })) } });
        }
        publishAttributes(
            fixture, { { both, "gain", interfaces::Values(array::Array(std::vector<double>{ 3.0, 4.0 })) } });
        CHECK(readDoubles(fixture, { "/World/A", "/World/B" }, "gain") == std::vector<double>{ 4.0, 3.0 });
    }

    TEST_CASE("Retained batch selections release their queries before a held stage can close")
    {
        Fixture fixture;
        REQUIRE(fixture.state->holdStageOpen());
        const std::vector<AttributeWrite> writes{
            { { "/World/A", "/World/B" }, "gain", interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })) }
        };
        publishAttributes(fixture, writes);
        publishAttributes(fixture, writes);
        CHECK_FALSE(closeStage(fixture.stageId));
        fixture.state.reset();
        CHECK(closeStage(fixture.stageId));
    }

    TEST_CASE("Batch selections outside exclusive use or a stage hold do not outlive the stage")
    {
        Fixture fixture;
        const std::vector<AttributeWrite> writes{
            { { "/World/A", "/World/B" }, "gain", interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })) }
        };
        publishAttributes(fixture, writes);
        publishAttributes(fixture, writes);
        CHECK(closeStage(fixture.stageId));
        // Destroying the state after its stage closed must release no native selection of the closed stage; a
        // regression crashes here rather than failing an assertion.
        fixture.state.reset();
    }

    TEST_CASE("Ending exclusive use releases retained batch selections before the stage closes")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse());
        const std::vector<AttributeWrite> writes{
            { { "/World/A", "/World/B" }, "gain", interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })) }
        };
        publishAttributes(fixture, writes);
        publishAttributes(fixture, writes);
        fixture.state->endExclusiveUse();
        // A repeat of the kept selection after the scope ended must not keep a new native selection past the close.
        publishAttributes(fixture, writes);
        CHECK(closeStage(fixture.stageId));
        fixture.state.reset();
    }

    TEST_CASE("A repeated batch that names the same holders twice is rejected without writing")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse());
        const auto split = [](double a, double b)
        {
            return std::vector<AttributeWrite>{
                { { "/World/A" }, "x", interfaces::Values(array::Array(std::vector<double>{ a })) },
                { { "/World/B" }, "x", interfaces::Values(array::Array(std::vector<double>{ b })) }
            };
        };
        publishAttributes(fixture, split(1.0, 2.0));
        publishAttributes(fixture, split(1.0, 2.0));
        // Same column count, attributes and path counts as the kept selection; only the second column's path differs.
        auto repeated = split(3.0, 4.0);
        repeated[1].paths = { "/World/A" };
        const auto failed = fixture.state->writeAttributes(repeated, fixture.floor + 1);
        REQUIRE_FALSE(failed.hasValue());
        CHECK(failed.getError().code == interfaces::StatusCode::eWriteConflict);
        CHECK(readDoubles(fixture, { "/World/A", "/World/B" }, "x") == std::vector<double>{ 1.0, 2.0 });
        publishAttributes(fixture, split(5.0, 6.0));
        CHECK(readDoubles(fixture, { "/World/A", "/World/B" }, "x") == std::vector<double>{ 5.0, 6.0 });
    }

    TEST_CASE("A repeated batch wider than the per-column query cache keeps every column's values")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse());
        const std::vector<std::string> paths{ "/World/A", "/World/B" };
        std::vector<AttributeWrite> writes;
        for (int index = 0; index < 12; ++index)
        {
            writes.push_back({ index % 2 ? paths : std::vector<std::string>{ "/World/B", "/World/A" },
                               "gain" + std::to_string(index),
                               interfaces::Values(array::Array(std::vector<double>{ 0.0, 0.0 })) });
        }
        for (int round = 0; round < 3; ++round)
        {
            CAPTURE(round);
            for (size_t index = 0; index < writes.size(); ++index)
            {
                const double base = round * 100.0 + index;
                writes[index].values = interfaces::Values(array::Array(std::vector<double>{ base, base + 0.5 }));
            }
            publishAttributes(fixture, writes);
            for (size_t index = 0; index < writes.size(); ++index)
            {
                CAPTURE(index);
                const double base = round * 100.0 + index;
                CHECK(readDoubles(fixture, writes[index].paths, writes[index].attribute.c_str()) ==
                      std::vector<double>{ base, base + 0.5 });
            }
        }
    }

    TEST_CASE("Rejected writes to changing attributes leave the published batch and ordinal unchanged")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse());
        const std::vector<std::string> both{ "/World/A", "/World/B" };
        const interfaces::Values initial(array::Array(std::vector<double>{ 1.0, 2.0 }));
        publishAttributes(fixture, { { both, "gain", initial } });
        for (int index = 0; index < 32; ++index)
        {
            const auto name = "rejected" + std::to_string(index);
            const auto rejected = fixture.state->writeAttributes({ { both, name, initial } }, fixture.floor);
            REQUIRE_FALSE(rejected);
            CHECK(rejected.getError().code == interfaces::StatusCode::eWriteConflict);
            CHECK_EQ(fixture.state->getWriteFloor().getValue(), fixture.floor);
            CHECK_FALSE(fixture.state->read(both, name, fixture.floor));
        }
        CHECK(readDoubles(fixture, both, "gain") == std::vector<double>{ 1.0, 2.0 });
        publishAttributes(
            fixture, { { both, "gain", interfaces::Values(array::Array(std::vector<double>{ 3.0, 4.0 })) } });
        CHECK(readDoubles(fixture, both, "gain") == std::vector<double>{ 3.0, 4.0 });
    }

    TEST_CASE("Large path selections remain writable through cache bypass and path-budget eviction")
    {
        Fixture fixture;
        std::vector<std::string> paths;
        for (int index = 0; index < 9000; ++index)
        {
            paths.push_back("/World/Body" + std::to_string(index));
            definePrim(fixture.stageId, paths.back(), "Xform");
        }
        REQUIRE(fixture.state->beginExclusiveUse());
        publishDoubles(fixture, paths, "gain", 1.0);
        publishDoubles(fixture, paths, "gain", 2.0);
        const std::vector<std::string> first(paths.begin(), paths.begin() + 5000);
        const std::vector<std::string> second(paths.begin() + 3000, paths.begin() + 8000);
        publishDoubles(fixture, first, "gain", 3.0);
        publishDoubles(fixture, second, "gain", 4.0);
        publishDoubles(fixture, first, "gain", 5.0);
        CHECK(readDoubles(fixture, { paths.front(), paths[7000], paths.back() }, "gain") ==
              std::vector<double>{ 5.0, 4.0, 2.0 });
        fixture.state.reset();
        CHECK(closeStage(fixture.stageId));
    }

    TEST_CASE("A wide attribute batch preserves every value when its selection is not retained")
    {
        Fixture fixture;
        REQUIRE(fixture.state->beginExclusiveUse());
        const std::vector<std::string> paths{ "/World/A", "/World/B" };
        std::vector<AttributeWrite> writes;
        for (int index = 0; index < 65; ++index)
        {
            writes.push_back({ paths, "gain" + std::to_string(index),
                               interfaces::Values(array::Array(std::vector<double>(paths.size(), index))) });
        }
        publishAttributes(fixture, writes);
        for (size_t index = 0; index < writes.size(); ++index)
        {
            writes[index].values = interfaces::Values(array::Array(std::vector<double>(paths.size(), index + 100.0)));
        }
        publishAttributes(fixture, writes);
        for (size_t index = 0; index < writes.size(); ++index)
        {
            CHECK(readDoubles(fixture, paths, writes[index].attribute.c_str()) ==
                  std::vector<double>(paths.size(), index + 100.0));
        }
        fixture.state.reset();
        CHECK(closeStage(fixture.stageId));
    }

    TEST_CASE("Long path selections preserve values through byte-budget eviction and bypass")
    {
        Fixture fixture;
        std::string prefix = "/World";
        for (char segment = 'a'; segment <= 'f'; ++segment)
        {
            prefix += "/" + std::string(96, segment);
        }
        std::vector<std::string> paths;
        for (int index = 0; index < 2048; ++index)
        {
            paths.push_back(prefix + "/Body" + std::to_string(index));
            definePrim(fixture.stageId, paths.back(), "Xform");
        }
        REQUIRE(fixture.state->beginExclusiveUse());
        const std::vector<std::string> subset(paths.begin(), paths.begin() + 1024);
        publishDoubles(fixture, paths, "gain", 0.0);
        publishDoubles(fixture, subset, "gain", 1.0);
        publishDoubles(fixture, subset, "other", 2.0);
        publishDoubles(fixture, subset, "gain", 3.0);
        publishDoubles(fixture, paths, "gain", 4.0);
        publishDoubles(fixture, subset, "other", 5.0);
        CHECK(readDoubles(fixture, { paths.front(), paths.back() }, "gain") == std::vector<double>{ 4.0, 4.0 });
        CHECK(readDoubles(fixture, { subset.front(), subset.back() }, "other") == std::vector<double>{ 5.0, 5.0 });
        fixture.state.reset();
        CHECK(closeStage(fixture.stageId));
    }
}

TEST_SUITE("WorldState membership of typeless prims")
{
    /** @brief The paths a read of `usd-path` lists, or the failure's code. */
    std::variant<std::vector<std::string>, interfaces::StatusCode> listed(
        const WorldState& state, const interfaces::Query& query, uint64_t ordinal)
    {
        const auto values = state.read(query, "usd-path", ordinal);
        if (!values)
        {
            return values.getError().code;
        }
        return std::get<interfaces::Values::StringList>(values.getValue().getStorage());
    }

    /** @brief The paths of a list, sorted. */
    std::vector<std::string> sorted(std::variant<std::vector<std::string>, interfaces::StatusCode> paths)
    {
        REQUIRE(std::holds_alternative<std::vector<std::string>>(paths));
        auto result = std::get<std::vector<std::string>>(std::move(paths));
        std::sort(result.begin(), result.end());
        return result;
    }

    constexpr const char* g_kTypelessStage = R"usd(#usda 1.0
(
    metersPerUnit = 1
)
def Xform "Typed"
{
    float v = 3
}
def "Plain"
{
    float v = 2
    def "Kid"
    {
        float v = 1
    }
}
def Cube "Cube"
{
}
)usd";

    TEST_CASE("Typeless prims and the root exist at an ordinal, and selections list typeless prims but not the root")
    {
        const auto stageId = importStageFromString(g_kTypelessStage);
        REQUIRE(stageId >= 0);
        auto created = WorldState::create(stageId);
        REQUIRE(created.hasValue());
        const auto& state = *created.getValue();
        const auto floor = state.getWriteFloor();
        REQUIRE(floor.hasValue());
        const auto at = floor.getValue();

        // Explicit paths, in their order.
        const std::vector<std::string> explicitPaths{ "/Plain/Kid", "/", "/Plain", "/Typed" };
        CHECK(std::get<std::vector<std::string>>(listed(state, interfaces::Query(explicitPaths), at)) == explicitPaths);
        CHECK(std::get<std::vector<std::string>>(listed(state, interfaces::Query(std::string("/")), at)) ==
              std::vector<std::string>{ "/" });
        // A missing prim is absent, and so is a list that names one.
        CHECK(std::get<interfaces::StatusCode>(listed(state, interfaces::Query(std::string("/Missing")), at)) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(std::get<interfaces::StatusCode>(
                  listed(state, interfaces::Query(std::vector<std::string>{ "/Plain", "/Missing" }), at)) ==
              interfaces::StatusCode::eInvalidArgument);

        // Selections: HAS of a value, HAS usd-path over a list, and no predicate at all.
        CHECK(sorted(listed(state, interfaces::Query().has("v"), at)) ==
              std::vector<std::string>{ "/Plain", "/Plain/Kid", "/Typed" });
        CHECK(sorted(listed(
                  state,
                  interfaces::Query(std::vector<std::string>{ "/Missing", "/Plain", "/", "/Typed" }).has("usd-path"),
                  at)) == std::vector<std::string>{ "/Plain", "/Typed" });
        const auto all = sorted(listed(state, interfaces::Query(), at));
        for (const auto* path : { "/Cube", "/Plain", "/Plain/Kid", "/Typed" })
        {
            CHECK_MESSAGE(std::binary_search(all.begin(), all.end(), std::string(path)), path);
        }
        CHECK_FALSE(std::binary_search(all.begin(), all.end(), std::string("/")));

        // A typeless prim reads as having no type, and matches no type predicate, also one that names a part of
        // nothing but the type stored for it.
        const auto types =
            state.read(interfaces::Query(std::vector<std::string>{ "/Plain", "/Typed" }), "usd-prim-type", at);
        REQUIRE(types.hasValue());
        CHECK(std::get<interfaces::Values::StringList>(types.getValue().getStorage()) ==
              interfaces::Values::StringList{ "", "Xform" });
        CHECK(sorted(listed(state, interfaces::Query().contains("usd-prim-type", "typed"), at)).empty());
        CHECK(sorted(listed(state, interfaces::Query().contains("usd-prim-type", "Xform"), at)) ==
              std::vector<std::string>{ "/Typed" });

        // The root's children include its typeless children.
        auto children = getChildren(stageId, "/");
        std::sort(children.begin(), children.end());
        CHECK(std::binary_search(children.begin(), children.end(), std::string("/Plain")));
        CHECK(std::binary_search(children.begin(), children.end(), std::string("/Typed")));

        created.getValue().reset();
        CHECK(closeStage(stageId));
    }

    TEST_CASE("Typeless prims created and removed after an ordinal answer at it as typed prims do")
    {
        const auto stageId = importStageFromString(g_kTypelessStage);
        REQUIRE(stageId >= 0);
        auto created = WorldState::create(stageId);
        REQUIRE(created.hasValue());
        auto& state = *created.getValue();
        auto floor = state.getWriteFloor().getValue();
        const auto before = floor;
        const auto cloned = ++floor;
        REQUIRE(state.clone("/Plain", { "/PlainCopy" }, cloned));
        REQUIRE(state.clone("/Typed", { "/TypedCopy" }, cloned));
        REQUIRE(state.advanceWriteFloor(cloned));
        const auto removed = ++floor;
        REQUIRE(state.removePrims({ "/Plain/Kid", "/Cube" }, removed));
        REQUIRE(state.advanceWriteFloor(removed));

        // At the latest ordinal the copies exist and the removed prims do not.
        CHECK(std::get<std::vector<std::string>>(listed(
                  state, interfaces::Query(std::vector<std::string>{ "/PlainCopy", "/PlainCopy/Kid", "/TypedCopy" }),
                  removed)) == std::vector<std::string>{ "/PlainCopy", "/PlainCopy/Kid", "/TypedCopy" });
        for (const auto* path : { "/Plain/Kid", "/Cube" })
        {
            CAPTURE(path);
            CHECK(std::get<interfaces::StatusCode>(listed(state, interfaces::Query(std::string(path)), removed)) ==
                  interfaces::StatusCode::eInvalidArgument);
        }
        CHECK(sorted(listed(state, interfaces::Query().has("v"), removed)) ==
              std::vector<std::string>{ "/Plain", "/PlainCopy", "/PlainCopy/Kid", "/Typed", "/TypedCopy" });

        // OVStage keeps only the latest prim types, so the state before the changes is out of range for the changed
        // prims, typeless or typed; the root still exists.
        for (const auto* path : { "/PlainCopy", "/TypedCopy", "/Plain/Kid", "/Cube" })
        {
            CAPTURE(path);
            CHECK(std::get<interfaces::StatusCode>(listed(state, interfaces::Query(std::string(path)), before)) ==
                  interfaces::StatusCode::eOutOfRange);
        }
        CHECK(std::get<std::vector<std::string>>(listed(state, interfaces::Query(std::string("/")), before)) ==
              std::vector<std::string>{ "/" });

        created.getValue().reset();
        CHECK(closeStage(stageId));
    }
}
