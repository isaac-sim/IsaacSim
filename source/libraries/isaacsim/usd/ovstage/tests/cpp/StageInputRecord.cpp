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

#include "../../src/details/StageInputSeal.hpp"
#include "../../src/details/UsdHelpers.hpp"
#include "../../src/details/WorldStateNative.hpp"
#include "../../src/details/WriteLedger.hpp"

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/common/ovstage/TransformJournal.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <random>
#include <set>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace isaacsim::usd::ovstage;
using isaacsim::common::ovstage::ForeignWriteKind;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace watermarks = isaacsim::common::ovstage;

namespace
{

/** @brief A stage input record as the stage stores it: {version, sealed, range, pose, structure}. */
using Record = std::array<int64_t, 5>;

const interfaces::Values g_kOne = interfaces::Values(array::Array(std::vector<double>{ 1.0 }));

/**
 * @brief Stage with /World, /World/A and /World/B, and a world state that writes the stage input record.
 */
struct Fixture
{
    Fixture() : stageId(createStage())
    {
        definePrim(stageId, "/World", "Xform");
        definePrim(stageId, "/World/A", "Xform");
        definePrim(stageId, "/World/B", "Xform");
        state = WorldState::create(stageId).getValue();
        state->recordStageInputs();
        floor = state->getWriteFloor().getValue();
    }

    ~Fixture()
    {
        state.reset();
        closeStage(stageId);
    }

    /** @brief The record at an ordinal, or no value if the stage holds none there. */
    std::optional<Record> record(uint64_t ordinal) const
    {
        auto read = state->read(interfaces::Paths{ watermarks::g_kStageInputWatermarksPrimPath },
                                watermarks::g_kStageInputWatermarksAttribute, ordinal);
        if (!read)
        {
            return std::nullopt;
        }
        const auto stored = std::get<array::Array>(read.getValue().getStorage()).flatten().get<std::vector<int64_t>>();
        REQUIRE(stored.size() == 5);
        return Record{ stored[0], stored[1], stored[2], stored[3], stored[4] };
    }

    /** @brief Seal the next ordinal, of WorldState writes only, and return its record. */
    Record seal(SealedWrites writes = SealedWrites::eWorldStateOnly)
    {
        const auto ordinal = ++floor;
        REQUIRE(state->advanceWriteFloor(ordinal, writes));
        const auto stored = record(ordinal);
        REQUIRE(stored);
        return *stored;
    }

    /** @brief Write one double to prims at the next, unsealed ordinal. */
    void write(const std::vector<std::string>& paths, const std::string& attribute)
    {
        REQUIRE(state->write(interfaces::Paths(paths), attribute,
                             interfaces::Values(array::Array(std::vector<double>(paths.size(), 1.0))), floor + 1));
    }

    int64_t stageId;
    std::unique_ptr<WorldState> state;
    uint64_t floor = 0;
};

/** @brief Write one double natively, as a writer outside WorldState does. */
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

/** @brief Delete an attribute of a prim natively, as a writer outside WorldState does. */
void deleteNatively(int64_t stageId, const std::string& path, const std::string& name, uint64_t ordinal)
{
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
    const details::NativePathQuery query(instance, std::vector<std::string>{ path }, std::nothrow);
    REQUIRE(query.valid());
    const ovx_token_or_string_t attribute{ OVX_INVALID_TOKEN, { name.data(), name.size() } };
    details::complete(
        instance,
        ovstage_delete_attributes(instance, query.handle(), &attribute, 1, static_cast<ovstage_ordinal_t>(ordinal)),
        "Delete natively");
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

std::optional<interfaces::StatusCode> codeOf(const interfaces::Result<void>& result)
{
    return result ? std::nullopt : std::optional<interfaces::StatusCode>(result.getError().code);
}

int64_t at(uint64_t ordinal)
{
    return static_cast<int64_t>(ordinal);
}

/**
 * @brief Run tasks on their own threads, and abort the process if they do not all finish in time.
 * @details A deadlocked thread can be neither joined nor left behind while the caller's state it uses goes away, so a
 * deadlock ends the test run instead of hanging it. A task's exception is rethrown once all have finished.
 * @param[in] tasks Tasks to run, which may use the caller's state.
 * @param[in] timeout Time all of them have to finish.
 */
void runOrAbort(std::vector<std::function<void()>> tasks, std::chrono::seconds timeout)
{
    struct Shared
    {
        std::mutex mutex;
        std::condition_variable finished;
        size_t count = 0;
        std::exception_ptr failure;
    };
    const auto shared = std::make_shared<Shared>();
    for (auto& task : tasks)
    {
        std::thread(
            [shared, task = std::move(task)]
            {
                std::exception_ptr failure;
                try
                {
                    task();
                }
                catch (...)
                {
                    failure = std::current_exception();
                }
                std::lock_guard<std::mutex> lock(shared->mutex);
                shared->failure = shared->failure ? shared->failure : failure;
                ++shared->count;
                shared->finished.notify_all();
            })
            .detach();
    }
    std::unique_lock<std::mutex> lock(shared->mutex);
    if (!shared->finished.wait_for(lock, timeout, [&] { return shared->count == tasks.size(); }))
    {
        std::fprintf(stderr, "Concurrent tasks did not finish within %lld s; aborting\n",
                     static_cast<long long>(timeout.count()));
        std::abort();
    }
    if (shared->failure)
    {
        std::rethrow_exception(shared->failure);
    }
}

} // namespace

TEST_SUITE("WorldState stage input record")
{
    TEST_CASE("Only a world state that records stage inputs writes the record, at each of its seals")
    {
        Fixture fixture;
        auto other = WorldState::create(fixture.stageId).getValue();
        const auto unrecorded = ++fixture.floor;
        REQUIRE(other->advanceWriteFloor(unrecorded, SealedWrites::eWorldStateOnly));
        CHECK_FALSE(fixture.record(unrecorded));
        const auto first = fixture.seal();
        CHECK(first[0] == 1);
        CHECK(first[1] == at(fixture.floor));
        const auto second = fixture.seal();
        CHECK(second[1] == at(fixture.floor));
        // A seal that leaves the floor unchanged writes none.
        REQUIRE(fixture.state->advanceWriteFloor(fixture.floor - 1, SealedWrites::eWorldStateOnly));
        CHECK(fixture.state->getWriteFloor().getValue() == fixture.floor);
        CHECK((fixture.record(fixture.floor - 1) == std::nullopt ||
               fixture.record(fixture.floor - 1)->at(1) == at(fixture.floor) - 1));
    }

    TEST_CASE("The first record of a stage created empty has range and pose breaks of zero")
    {
        const auto stageId = createStage();
        {
            auto state = WorldState::create(stageId).getValue();
            state->recordStageInputs();
            REQUIRE(state->getWriteFloor().getValue() == 0);
            REQUIRE(state->advanceWriteFloor(1, SealedWrites::eWorldStateOnly));
            const auto read = state->read(interfaces::Paths{ watermarks::g_kStageInputWatermarksPrimPath },
                                          watermarks::g_kStageInputWatermarksAttribute, 1);
            REQUIRE(read);
            const auto& values = std::get<array::Array>(read.getValue().getStorage());
            CHECK(values.dtype() == array::Dtype::Int64());
            CHECK(values.shape() == array::Shape({ 1, 5 }));
            // The record's own prim appears with it.
            CHECK(values.flatten().get<std::vector<int64_t>>() == std::vector<int64_t>{ 1, 1, 0, 0, 1 });
        }
        closeStage(stageId);
    }

    TEST_CASE("A value write raises pose, and a pair's first value structure too")
    {
        Fixture fixture;
        fixture.seal();
        fixture.write({ "/World/A" }, "mass");
        const auto created = fixture.floor + 1;
        auto record = fixture.seal();
        CHECK(record[3] == at(created));
        CHECK(record[4] == at(created));
        fixture.write({ "/World/A" }, "mass");
        record = fixture.seal();
        CHECK(record[3] == at(fixture.floor));
        CHECK(record[4] == at(created));
        // One new prim among existing ones is a first value.
        fixture.write({ "/World/A", "/World/B" }, "mass");
        record = fixture.seal();
        CHECK(record[4] == at(fixture.floor));
        // The range break stays below them all.
        CHECK(record[2] < at(created));
    }

    TEST_CASE("A first value through a declared attribute is a new pair, cached, broadcast, probed or multi-array")
    {
        Fixture fixture;
        // Declared without values; authoring seals natively.
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "cached", "double"));
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "broadcast", "double"));
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/B", "broadcast", "double"));
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/A", "probed", "double"));
        fixture.floor = fixture.state->getWriteFloor().getValue();
        fixture.seal();
        const auto firstValue = [&](const std::function<void()>& write)
        {
            write();
            const auto record = fixture.seal();
            CHECK(record[4] == at(fixture.floor));
            write();
            const auto again = fixture.seal();
            CHECK(again[3] == at(fixture.floor));
            CHECK(again[4] == at(fixture.floor) - 1);
        };
        SUBCASE("A layout cached by a check")
        {
            REQUIRE(fixture.state->checkWrite(interfaces::Paths{ "/World/A" }, "cached", g_kOne));
            firstValue([&] { fixture.write({ "/World/A" }, "cached"); });
        }
        SUBCASE("A layout the broadcast probe found")
        {
            firstValue(
                [&]
                {
                    REQUIRE(fixture.state->write(interfaces::Paths(std::vector<std::string>{ "/World/A", "/World/B" }),
                                                 "broadcast", g_kOne, fixture.floor + 1));
                });
        }
        SUBCASE("A layout probed per row")
        {
            firstValue([&] { fixture.write({ "/World/A" }, "probed"); });
        }
        SUBCASE("Multi-array values")
        {
            firstValue(
                [&]
                {
                    REQUIRE(fixture.state->write(
                        interfaces::Paths{ "/World/A" }, "points",
                        interfaces::Values(interfaces::Values::ArrayList{
                            array::Array(std::vector<float>{ 1.f, 2.f }).reshape(array::Shape{ 1, 2 }) }),
                        fixture.floor + 1));
                });
        }
    }

    TEST_CASE("Writes of attributes that hold no scene input raise nothing, new or not")
    {
        Fixture fixture;
        fixture.seal();
        const auto before = fixture.seal();
        for (const std::string name : { "isaacsim:render:frame", "isaacsim:render:frame:p1", "sensor:frame:valid",
                                        "sensor:output:depth", "isaacsim:viewport:pickRequest",
                                        "isaacsim:viewport:pickResult", "physics:velocity", "articulation:dof-positions" })
        {
            CAPTURE(name);
            for (int repeat = 0; repeat < 2; ++repeat)
            {
                fixture.write({ "/World/A" }, name);
                const auto record = fixture.seal();
                CHECK(record[2] == before[2]);
                CHECK(record[3] == before[3]);
                CHECK(record[4] == before[4]);
            }
        }
        // A name that only starts like one is scene input.
        fixture.write({ "/World/A" }, "sensor:outputs");
        const auto scene = fixture.seal();
        CHECK(scene[4] == at(fixture.floor));
    }

    TEST_CASE("Writes of prim types, applied schemas and other usd- attributes raise structure, also repeated")
    {
        Fixture fixture;
        fixture.seal();
        // Prim types and applied schemas are stored as dictionary ids.
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(fixture.stageId));
        const auto id = [&](const std::string& name) { return details::internToken(instance, name).raw_id; };
        const std::vector<std::pair<std::string, interfaces::Values>> writes{
            { "usd-prim-type", interfaces::Values(array::Array(std::vector<uint64_t>{ id("Scope") })) },
            { "usd-schemas",
              interfaces::Values(
                  array::Array(std::vector<uint64_t>{ id("MaterialBindingAPI") }).reshape(array::Shape{ 1, 1 })) },
            { "usd-metadata:apiSchemas",
              interfaces::Values(interfaces::Values::NestedStringList{ { "MaterialBindingAPI" } }) },
        };
        for (const auto& [name, values] : writes)
        {
            CAPTURE(name);
            for (int repeat = 0; repeat < 2; ++repeat)
            {
                const auto written =
                    fixture.state->write(interfaces::Paths{ "/World/B" }, name, values, fixture.floor + 1);
                REQUIRE_MESSAGE(written, written.getError().message);
                const auto record = fixture.seal();
                CHECK(record[3] == at(fixture.floor));
                CHECK(record[4] == at(fixture.floor));
            }
        }
    }

    TEST_CASE("Clones and removals raise structure, a failed clone too")
    {
        Fixture fixture;
        fixture.seal();
        REQUIRE(fixture.state->clone("/World/A", { "/World/Clone" }, fixture.floor + 1));
        auto record = fixture.seal();
        CHECK(record[4] == at(fixture.floor));
        fixture.seal();
        REQUIRE(fixture.state->removePrims({ "/World/Clone" }, fixture.floor + 1));
        record = fixture.seal();
        CHECK(record[4] == at(fixture.floor));
        fixture.seal();
        // The break is recorded before the clone is submitted, so a clone that fails still counts.
        CHECK_FALSE(fixture.state->clone("/World/Missing", { "/World/Other" }, fixture.floor + 1));
        record = fixture.seal();
        CHECK(record[3] == at(fixture.floor));
        CHECK(record[4] == at(fixture.floor));
        // Removing only missing prims writes nothing, and raises nothing.
        REQUIRE(fixture.state->removePrims({ "/World/Missing" }, fixture.floor + 1));
        record = fixture.seal();
        CHECK(record[4] == at(fixture.floor) - 1);
    }

    TEST_CASE("A clone target's pairs count as new until written, and the object's clones and removals keep its others")
    {
        Fixture fixture;
        fixture.seal();
        const auto cloned = fixture.floor + 1;
        // The source takes its first value at a later ordinal than the clone's, which this object cannot tell the
        // clone holds.
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "mass", g_kOne, cloned + 1));
        REQUIRE(fixture.state->clone("/World/A", { "/World/Clone" }, cloned));
        fixture.seal();
        fixture.seal();
        fixture.write({ "/World/Clone" }, "mass");
        auto record = fixture.seal();
        CHECK(record[4] == at(fixture.floor));
        // Written once, it holds its value.
        fixture.write({ "/World/Clone" }, "mass");
        record = fixture.seal();
        CHECK(record[3] == at(fixture.floor));
        CHECK(record[4] == at(fixture.floor) - 1);
        // The source's own pair, which this object wrote, still holds its value after the clone, and after a removal
        // of another prim through this object.
        fixture.write({ "/World/A" }, "mass");
        record = fixture.seal();
        CHECK(record[3] == at(fixture.floor));
        CHECK(record[4] == at(fixture.floor) - 2);
        REQUIRE(fixture.state->removePrims({ "/World/Clone" }, fixture.floor + 1));
        const auto removed = fixture.floor + 1;
        fixture.seal();
        fixture.write({ "/World/A" }, "mass");
        record = fixture.seal();
        CHECK(record[3] == at(fixture.floor));
        CHECK(record[4] == at(removed));
    }

    TEST_CASE("A native value write that a clone took before its ordinal, reported after the clone, raises structure")
    {
        Fixture fixture;
        fixture.write({ "/World/A" }, "mass");
        fixture.seal();
        const auto cloned = fixture.floor + 1;
        // A native writer updates the existing value at the next ordinal, then the clone takes the source as it is now.
        writeNatively(fixture.stageId, "/World/A", "mass", cloned + 1);
        REQUIRE(fixture.state->clone("/World/A", { "/World/Clone" }, cloned));
        // The writer reports its write only now, before either seal, as one of existing values.
        fixture.state->recordForeignWrites(cloned + 1, false, ForeignWriteKind::eExistingValues);
        const auto atClone = fixture.seal();
        CHECK(atClone[4] == at(cloned));
        const auto afterClone = fixture.seal();
        // The clone's value first becomes readable with the native write, which is a structure break for it.
        CHECK_FALSE(fixture.state->read(interfaces::Paths{ "/World/Clone" }, "mass", cloned));
        CHECK(fixture.state->read(interfaces::Paths{ "/World/Clone" }, "mass", cloned + 1));
        CHECK(afterClone[3] == at(cloned + 1));
        CHECK(afterClone[4] == at(cloned + 1));
        // Once the clone's ordinal is sealed, a later report of existing values raises pose only.
        fixture.state->recordForeignWrites(fixture.floor + 1, false, ForeignWriteKind::eExistingValues);
        const auto later = fixture.seal();
        CHECK(later[3] == at(fixture.floor));
        CHECK(later[4] == at(cloned + 1));
    }

    TEST_CASE("A query rewritten after a foreign structure change and then cloned from writes values only")
    {
        Fixture fixture;
        const interfaces::Query query(std::vector<std::string>{ "/World/A" });
        const auto write = [&] { REQUIRE(fixture.state->write(query, "mass", g_kOne, fixture.floor + 1)); };
        write();
        fixture.seal();
        write();
        fixture.seal();
        fixture.state->recordForeignWrites(fixture.floor + 1, false, ForeignWriteKind::eStructure);
        fixture.seal();
        // The rewrite may give the pair its value again after the foreign change, so it raises structure.
        write();
        auto record = fixture.seal();
        CHECK(record[4] == at(fixture.floor));
        // The object's own clone keeps the pairs it knows, the one it just rewrote included.
        const auto cloned = fixture.floor + 1;
        REQUIRE(fixture.state->clone("/World/B", { "/World/Copy" }, cloned));
        fixture.seal();
        write();
        record = fixture.seal();
        CHECK(record[3] == at(fixture.floor));
        CHECK(record[4] == at(cloned));
    }

    TEST_CASE("A query written before keeps its pairs' presence itself after a change, without storing each pair")
    {
        Fixture fixture;
        const interfaces::Query query(std::vector<std::string>{ "/World/A", "/World/B" });
        const auto values = interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 }));
        const auto write = [&] { REQUIRE(fixture.state->write(query, "mass", values, fixture.floor + 1)); };
        write();
        fixture.seal();
        fixture.state->recordForeignWrites(fixture.floor + 1, false, ForeignWriteKind::eStructure);
        fixture.seal();
        write();
        auto record = fixture.seal();
        const auto rewritten = fixture.floor;
        CHECK(record[4] == at(rewritten));
        write();
        record = fixture.seal();
        CHECK(record[3] == at(fixture.floor));
        CHECK(record[4] == at(rewritten));
        // The fast path kept the query's presence and stored no pair again, so a write of the same pairs through no
        // kept query does not know they hold values, and counts as new pairs.
        fixture.write({ "/World/A", "/World/B" }, "mass");
        record = fixture.seal();
        CHECK(record[4] == at(fixture.floor));
    }

    TEST_CASE("The object's own removal keeps a query's presence, and a prim it removed counts as new when brought back")
    {
        Fixture fixture;
        definePrim(fixture.stageId, "/World/C", "Xform");
        definePrim(fixture.stageId, "/World/D", "Xform");
        fixture.floor = fixture.state->getWriteFloor().getValue();
        const interfaces::Query kept(std::vector<std::string>{ "/World/A" });
        const interfaces::Query removed(std::vector<std::string>{ "/World/A", "/World/B" });
        const auto one = interfaces::Values(array::Array(std::vector<double>{ 1.0 }));
        const auto two = interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 }));
        REQUIRE(fixture.state->write(kept, "mass", one, fixture.floor + 1));
        REQUIRE(fixture.state->write(removed, "mass", two, fixture.floor + 1));
        fixture.seal();
        REQUIRE(fixture.state->removePrims({ "/World/D" }, fixture.floor + 1));
        const auto otherRemoved = fixture.floor + 1;
        fixture.seal();
        REQUIRE(fixture.state->write(kept, "mass", one, fixture.floor + 1));
        auto record = fixture.seal();
        CHECK(record[3] == at(fixture.floor));
        CHECK(record[4] == at(otherRemoved));
        REQUIRE(fixture.state->removePrims({ "/World/B" }, fixture.floor + 1));
        fixture.seal();
        REQUIRE(fixture.state->write(kept, "mass", one, fixture.floor + 1));
        record = fixture.seal();
        CHECK(record[4] == at(fixture.floor) - 1);
        // The object's clone of a prim without the attribute brings the removed prim back; the query that selects it
        // must not take its pair as holding a value.
        REQUIRE(fixture.state->clone("/World/C", { "/World/B" }, fixture.floor + 1));
        fixture.seal();
        REQUIRE(fixture.state->write(removed, "mass", two, fixture.floor + 1));
        record = fixture.seal();
        CHECK(record[4] == at(fixture.floor));
    }

    TEST_CASE("A query's pair removed and cloned back from a prim that declares the attribute without a value is new")
    {
        Fixture fixture;
        definePrim(fixture.stageId, "/World/Src", "Xform");
        definePrim(fixture.stageId, "/World/P", "Xform");
        // The clone source declares the attribute but holds no value of it.
        REQUIRE(createPrimAttribute(fixture.stageId, "/World/Src", "mass", "double"));
        fixture.floor = fixture.state->getWriteFloor().getValue();
        const interfaces::Query query(std::vector<std::string>{ "/World/P" });
        const auto write = [&] { REQUIRE(fixture.state->write(query, "mass", g_kOne, fixture.floor + 1)); };
        write();
        fixture.seal();
        write();
        fixture.seal();
        REQUIRE(fixture.state->removePrims({ "/World/P" }, fixture.floor + 1));
        fixture.seal();
        REQUIRE(fixture.state->clone("/World/Src", { "/World/P" }, fixture.floor + 1));
        fixture.seal();
        // The removal did not keep the query's pair, so this write gives it its first value.
        write();
        const auto record = fixture.seal();
        CHECK(record[4] == at(fixture.floor));
    }

    TEST_CASE("A multi-array write cancelled before its seal leaves the pair new for the next write")
    {
        Fixture fixture;
        fixture.seal();
        const auto points = interfaces::Values(
            interfaces::Values::ArrayList{ array::Array(std::vector<float>{ 1.f }).reshape(array::Shape{ 1, 1 }) });
        const interfaces::Query query(std::vector<std::string>{ "/World/A" });
        bool throughQuery = false;
        SUBCASE("Through a path list")
        {
            throughQuery = false;
        }
        SUBCASE("Through a query written before")
        {
            throughQuery = true;
        }
        const auto write = [&](uint64_t ordinal)
        {
            return throughQuery ? fixture.state->write(query, "points", points, ordinal) :
                                  fixture.state->write(interfaces::Paths{ "/World/A" }, "points", points, ordinal);
        };
        const auto cancelled = fixture.floor + 1;
        REQUIRE(write(cancelled));
        fixture.state->cancelArrays("/World/A", "points", cancelled);
        const auto atCancel = fixture.seal();
        CHECK(atCancel[4] == at(cancelled));
        // The cancelled value is no value.
        CHECK_FALSE(fixture.state->read(interfaces::Paths{ "/World/A" }, "points", cancelled));
        REQUIRE(write(fixture.floor + 1));
        const auto next = fixture.seal();
        CHECK(fixture.state->read(interfaces::Paths{ "/World/A" }, "points", fixture.floor));
        CHECK(next[4] == at(fixture.floor));
    }

    TEST_CASE("Cancelling only samples that hold no scene input raises no break")
    {
        Fixture fixture;
        const auto sample = interfaces::Values(
            interfaces::Values::ArrayList{ array::Array(std::vector<float>{ 1.f }).reshape(array::Shape{ 1, 1 }) });
        auto other = WorldState::create(fixture.stageId).getValue();
        // A rendered frame on the product prim; with sceneInput, scene points cancelled at the same ordinal too.
        bool sceneInput = false;
        SUBCASE("A rendered frame alone")
        {
            sceneInput = false;
        }
        SUBCASE("A rendered frame and a scene multi-array")
        {
            sceneInput = true;
        }
        fixture.seal();
        // The frame was published before, so the next sample rewrites it.
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "isaacsim:render:frame", sample, fixture.floor + 1));
        if (sceneInput)
        {
            REQUIRE(fixture.state->write(interfaces::Paths{ "/World/B" }, "points", sample, fixture.floor + 1));
        }
        const auto before = fixture.seal();
        const auto cancelled = fixture.floor + 1;
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "isaacsim:render:frame", sample, cancelled));
        if (sceneInput)
        {
            REQUIRE(fixture.state->write(interfaces::Paths{ "/World/B" }, "points", sample, cancelled));
        }
        fixture.state->cancelArrays({}, {}, cancelled);
        const auto after = fixture.seal();
        REQUIRE(fixture.floor == cancelled);
        if (sceneInput)
        {
            // A cancelled scene sample counts as a removal.
            CHECK(after[4] == at(cancelled));
            CHECK(other->hasPresenceChangeSince(cancelled));
        }
        else
        {
            CHECK(after[1] == at(cancelled));
            CHECK(after[3] == before[3]);
            CHECK(after[4] == before[4]);
            CHECK_FALSE(other->hasPresenceChangeSince(cancelled));
        }
    }

    TEST_CASE("A sample of a new multi-array after a cancelled first one raises structure")
    {
        Fixture fixture;
        fixture.seal();
        const auto points = interfaces::Values(
            interfaces::Values::ArrayList{ array::Array(std::vector<float>{ 1.f }).reshape(array::Shape{ 1, 1 }) });
        // Two samples wait for their seals; the later was classified as rewriting the pair the first gave a value.
        const auto first = fixture.floor + 1;
        const auto second = fixture.floor + 2;
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "points", points, first));
        REQUIRE(fixture.state->write(interfaces::Paths{ "/World/A" }, "points", points, second));
        fixture.state->cancelArrays("/World/A", "points", first);
        fixture.seal();
        const auto record = fixture.seal();
        REQUIRE(fixture.floor == second);
        CHECK_FALSE(fixture.state->read(interfaces::Paths{ "/World/A" }, "points", first));
        CHECK(fixture.state->read(interfaces::Paths{ "/World/A" }, "points", second));
        // The second sample gives the pair its first value.
        CHECK(record[4] == at(second));
    }

    TEST_CASE(
        "Whether a write that may remove pairs lies since an ordinal is answered for the stage, also without a record")
    {
        Fixture fixture;
        auto other = WorldState::create(fixture.stageId).getValue();
        fixture.seal();
        const auto after = fixture.floor + 1;
        CHECK_FALSE(other->hasPresenceChangeSince(after));
        // A first value raises structure but removes nothing, nor does a rewrite or a recreation of values.
        fixture.write({ "/World/A" }, "mass");
        fixture.seal();
        fixture.write({ "/World/A" }, "mass");
        fixture.state->recordForeignWrites(fixture.floor + 1, false, ForeignWriteKind::eRecreatedValues);
        const auto record = fixture.seal();
        CHECK(record[4] == at(fixture.floor));
        CHECK_FALSE(other->hasPresenceChangeSince(after));
        // A foreign structure write may remove pairs, waiting for its seal or sealed, for every object of the stage.
        fixture.state->recordForeignWrites(fixture.floor + 1, false, ForeignWriteKind::eStructure);
        CHECK(other->hasPresenceChangeSince(fixture.floor + 1));
        CHECK(fixture.state->hasPresenceChangeSince(fixture.floor + 1));
        CHECK_FALSE(other->hasPresenceChangeSince(fixture.floor + 2));
        fixture.seal();
        CHECK(other->hasPresenceChangeSince(fixture.floor));
        // So does a removal.
        REQUIRE(fixture.state->removePrims({ "/World/B" }, fixture.floor + 1));
        CHECK(other->hasPresenceChangeSince(fixture.floor + 1));
        fixture.seal();
        // Exclusive use makes the next seal cover writes of every kind.
        REQUIRE(other->beginExclusiveUse());
        CHECK(fixture.state->hasPresenceChangeSince(fixture.floor + 100));
        other->endExclusiveUse();
    }

    TEST_CASE("A pair rewritten after a change of the stage this object did not make raises structure")
    {
        Fixture fixture;
        auto other = WorldState::create(fixture.stageId).getValue();
        fixture.write({ "/World/A" }, "mass");
        fixture.seal();
        fixture.write({ "/World/A" }, "mass");
        auto record = fixture.seal();
        REQUIRE(record[4] == at(fixture.floor) - 1);
        SUBCASE("A native output that deleted the attribute and reported structure")
        {
            const auto deleted = ++fixture.floor;
            deleteNatively(fixture.stageId, "/World/A", "mass", deleted);
            fixture.state->recordForeignWrites(deleted, false, ForeignWriteKind::eStructure);
            REQUIRE(fixture.state->advanceWriteFloor(deleted, SealedWrites::eWorldStateOnly));
        }
        SUBCASE("A native deletion that no writer recorded, sealed natively")
        {
            const auto deleted = ++fixture.floor;
            deleteNatively(fixture.stageId, "/World/A", "mass", deleted);
            sealNatively(fixture.stageId, deleted);
        }
        SUBCASE("Another world state's removal, and authoring that defines the prim again")
        {
            REQUIRE(other->removePrims({ "/World/A" }, fixture.floor + 1));
            fixture.seal();
            definePrim(fixture.stageId, "/World/A", "Xform");
            fixture.floor = fixture.state->getWriteFloor().getValue();
        }
        SUBCASE("Authoring that removes the attribute")
        {
            REQUIRE(removePrimAttribute(fixture.stageId, "/World/A", "mass"));
            fixture.floor = fixture.state->getWriteFloor().getValue();
        }
        fixture.write({ "/World/A" }, "mass");
        record = fixture.seal();
        CHECK(record[4] == at(fixture.floor));
        // Writes after the change is known take the pair as holding its value again.
        fixture.write({ "/World/A" }, "mass");
        fixture.seal();
        fixture.write({ "/World/A" }, "mass");
        record = fixture.seal();
        CHECK(record[3] == at(fixture.floor));
        CHECK(record[4] < at(fixture.floor));
    }

    TEST_CASE("A query written before raises structure after a change of presence, and pose once written again")
    {
        Fixture fixture;
        const interfaces::Query query(std::vector<std::string>{ "/World/A", "/World/B" });
        const auto values = interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 }));
        const auto write = [&] { REQUIRE(fixture.state->write(query, "mass", values, fixture.floor + 1)); };
        write();
        fixture.seal();
        write();
        auto record = fixture.seal();
        REQUIRE(record[4] == at(fixture.floor) - 1);
        // Sealed before the write, so only the write can raise structure at the write's ordinal.
        fixture.state->recordForeignWrites(fixture.floor + 1, false, ForeignWriteKind::eStructure);
        fixture.seal();
        write();
        record = fixture.seal();
        CHECK(record[4] == at(fixture.floor));
        write();
        record = fixture.seal();
        CHECK(record[3] == at(fixture.floor));
        CHECK(record[4] == at(fixture.floor) - 1);
    }

    TEST_CASE("Foreign writes raise the watermarks of their kind")
    {
        struct Case
        {
            ForeignWriteKind kind;
            bool withoutRangeHistory;
            bool range;
            bool pose;
            bool structure;
        };
        for (const auto& entry :
             std::vector<Case>{ { ForeignWriteKind::eStructure, false, false, true, true },
                                { ForeignWriteKind::eExistingValues, false, false, true, false },
                                { ForeignWriteKind::eContinuedTransformJournal, false, false, false, false },
                                { ForeignWriteKind::eNoSceneInput, false, false, false, false },
                                { ForeignWriteKind::eRecreatedValues, false, false, true, true },
                                { ForeignWriteKind::eExistingValues, true, true, true, true } })
        {
            CAPTURE(static_cast<int>(entry.kind));
            CAPTURE(entry.withoutRangeHistory);
            Fixture fixture;
            const auto before = fixture.seal();
            fixture.state->recordForeignWrites(fixture.floor + 1, entry.withoutRangeHistory, entry.kind);
            const auto record = fixture.seal();
            const auto expected = [&](bool raised, int64_t previous) { return raised ? at(fixture.floor) : previous; };
            CHECK(record[2] == expected(entry.range, before[2]));
            CHECK(record[3] == expected(entry.pose, before[3]));
            CHECK(record[4] == expected(entry.structure, before[4]));
        }
    }

    TEST_CASE("Authoring, seals of any writer, native seals and exclusive use raise the watermarks they may break")
    {
        Fixture fixture;
        fixture.seal();
        fixture.seal();
        // Authoring seals natively; change reads see it, but it may define prims.
        definePrim(fixture.stageId, "/World/C", "Xform");
        const auto authored = fixture.state->getWriteFloor().getValue();
        fixture.floor = authored;
        auto record = fixture.seal();
        CHECK(record[2] < at(authored));
        CHECK(record[3] == at(authored));
        CHECK(record[4] == at(authored));
        // A native seal that no writer recorded may hold anything, found at the next seal or by a read before it.
        for (const bool read : { false, true })
        {
            CAPTURE(read);
            const auto outside = ++fixture.floor;
            writeNatively(fixture.stageId, "/World/A", "outside", outside);
            sealNatively(fixture.stageId, outside);
            if (read)
            {
                std::vector<uint64_t> ordinals;
                REQUIRE(fixture.state->read(
                    interfaces::Query(std::vector<std::string>{ "/World/A" }), "outside", outside, &ordinals));
            }
            record = fixture.seal();
            CHECK(record[2] == at(outside));
            CHECK(record[3] == at(outside));
            CHECK(record[4] == at(outside));
        }
        // A seal that may cover any writer.
        record = fixture.seal(SealedWrites::eUnknown);
        CHECK(record == Record{ 1, at(fixture.floor), at(fixture.floor), at(fixture.floor), at(fixture.floor) });
        // The first seal after exclusive use begins, and only that one.
        REQUIRE(fixture.state->beginExclusiveUse());
        record = fixture.seal();
        CHECK(record == Record{ 1, at(fixture.floor), at(fixture.floor), at(fixture.floor), at(fixture.floor) });
        record = fixture.seal();
        CHECK(record[2] == at(fixture.floor) - 1);
        fixture.state->endExclusiveUse();
    }

    TEST_CASE("A world state's first transform journal raises structure, and later ones pose")
    {
        Fixture fixture;
        auto matrix =
            interfaces::Values(array::Array(std::vector<double>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 })
                                   .reshape(array::Shape{ 1, 16 }));
        matrix.setTypeName("matrix4d");
        auto reset = interfaces::Values(array::Array(std::vector<uint8_t>{ 1 }, array::Dtype::Bool()));
        reset.setTypeName("bool");
        // Another world state gives the pairs their first values.
        auto other = WorldState::create(fixture.stageId).getValue();
        const auto publish = [&](WorldState& state)
        {
            const auto ordinal = fixture.floor + 1;
            REQUIRE(state.write(interfaces::Paths{ "/World/A" }, "omni:resetXformStack", reset, ordinal));
            REQUIRE(state.write(interfaces::Paths{ "/World/A" }, "omni:xform", matrix, ordinal));
        };
        publish(*other);
        const auto created = fixture.seal()[4];
        auto journaling = WorldState::create(fixture.stageId).getValue();
        journaling->recordTransformJournal();
        journaling->recordStageInputs();
        const auto sealJournal = [&]
        {
            publish(*journaling);
            const auto ordinal = ++fixture.floor;
            REQUIRE(journaling->advanceWriteFloor(ordinal, SealedWrites::eWorldStateOnly));
            return *fixture.record(ordinal);
        };
        auto record = sealJournal();
        CHECK(created < record[4]);
        CHECK(record[4] == at(fixture.floor));
        record = sealJournal();
        CHECK(record[3] == at(fixture.floor));
        CHECK(record[4] == at(fixture.floor) - 1);
        // A journal after its prim was removed creates it again, whichever world state removed it.
        for (WorldState* remover : { journaling.get(), other.get() })
        {
            CAPTURE(remover == journaling.get());
            const auto removal = ++fixture.floor;
            REQUIRE(remover->removePrims({ watermarks::g_kTransformJournalPrimPath }, removal));
            REQUIRE(journaling->advanceWriteFloor(removal, SealedWrites::eWorldStateOnly));
            REQUIRE_FALSE(isPrimValid(fixture.stageId, watermarks::g_kTransformJournalPrimPath));
            record = sealJournal();
            CHECK(isPrimValid(fixture.stageId, watermarks::g_kTransformJournalPrimPath));
            CHECK(record[4] == at(fixture.floor));
            record = sealJournal();
            CHECK(record[4] == at(fixture.floor) - 1);
        }
    }

    TEST_CASE("Two stages keep their own records")
    {
        Fixture first;
        Fixture second;
        first.seal();
        second.seal();
        first.write({ "/World/A" }, "mass");
        const auto firstRecord = first.seal();
        const auto secondRecord = second.seal();
        CHECK(firstRecord[4] == at(first.floor));
        CHECK(secondRecord[4] < at(second.floor));
        second.state->recordForeignWrites(second.floor + 1, false, ForeignWriteKind::eExistingValues);
        const auto secondValues = second.seal();
        CHECK(secondValues[3] == at(second.floor));
        const auto firstValues = first.seal();
        CHECK(firstValues[3] == at(first.floor) - 1);
    }

    TEST_CASE("A record that cannot be written leaves the seal to go on")
    {
        Fixture fixture;
        // The reserved column holds doubles, so an int64 record write fails.
        const auto typed = ++fixture.floor;
        writeNatively(fixture.stageId, watermarks::g_kStageInputWatermarksPrimPath,
                      watermarks::g_kStageInputWatermarksAttribute, typed);
        sealNatively(fixture.stageId, typed);
        const auto ordinal = ++fixture.floor;
        REQUIRE(fixture.state->advanceWriteFloor(ordinal, SealedWrites::eWorldStateOnly));
        CHECK(fixture.state->getWriteFloor().getValue() == ordinal);
        const auto read = fixture.state->read(interfaces::Paths{ watermarks::g_kStageInputWatermarksPrimPath },
                                              watermarks::g_kStageInputWatermarksAttribute, ordinal);
        REQUIRE(read);
        CHECK(std::get<array::Array>(read.getValue().getStorage()).dtype() == array::Dtype::Float64());
    }

    TEST_CASE("Once publication is blocked, every seal on the stage fails and exposes no record")
    {
        Fixture fixture;
        fixture.seal();
        auto other = WorldState::create(fixture.stageId).getValue();
        other->blockPublication();
        const auto ordinal = fixture.floor + 1;
        CHECK(codeOf(fixture.state->advanceWriteFloor(ordinal, SealedWrites::eWorldStateOnly)) ==
              interfaces::StatusCode::ePreconditionFailed);
        CHECK(codeOf(other->advanceWriteFloor(ordinal, SealedWrites::eWorldStateOnly)) ==
              interfaces::StatusCode::ePreconditionFailed);
        CHECK(fixture.state->getWriteFloor().getValue() == fixture.floor);
        CHECK(fixture.record(fixture.floor)->at(1) == at(fixture.floor));
    }

    TEST_CASE("Seals that write records while other threads read publication ordinals finish without deadlock")
    {
        Fixture fixture;
        fixture.write({ "/World/A", "/World/B" }, "mass");
        fixture.seal();
        auto reader = WorldState::create(fixture.stageId).getValue();
        std::atomic<bool> done{ false };
        std::atomic<size_t> reads{ 0 };
        std::promise<void> firstRead;
        auto readOnce = firstRead.get_future();
        // Reads hold the stage's native access shared and account for the floor in the ledger, as seals do.
        const auto reading = [&]
        {
            bool started = false;
            while (!done.load())
            {
                std::vector<uint64_t> ordinals;
                const auto floor = reader->getWriteFloor().getValue();
                if (reader->read(interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass", floor,
                                 &ordinals))
                {
                    ++reads;
                }
                if (!started)
                {
                    // The seals start only once a read has run, so they overlap reads.
                    started = true;
                    firstRead.set_value();
                }
            }
        };
        const auto sealing = [&]
        {
            // The reads end with the seals, also failed ones.
            const std::unique_ptr<std::atomic<bool>, void (*)(std::atomic<bool>*)> stop(
                &done, [](std::atomic<bool>* flag) { flag->store(true); });
            REQUIRE(readOnce.wait_for(std::chrono::seconds(60)) == std::future_status::ready);
            for (int step = 0; step < 200; ++step)
            {
                fixture.write({ "/World/A" }, "mass");
                fixture.seal();
            }
        };
        runOrAbort({ reading, sealing }, std::chrono::seconds(120));
        CHECK(reads.load() > 0);
    }

    TEST_CASE("Two recording world states whose seals race leave sound, well-formed records")
    {
        Fixture fixture;
        auto second = WorldState::create(fixture.stageId).getValue();
        second->recordStageInputs();
        const auto start = fixture.floor;
        std::atomic<uint64_t> next{ start };
        // The host contract: seals of the stage may race each other, but no write overlaps any seal, the writing
        // object's own included. Seals hold the gate shared and writes exclusively.
        std::shared_mutex gate;
        struct Written
        {
            uint64_t ordinal;
            std::string path;
        };
        // Each object writes and seals the ordinals it takes, as two hosts of one stage would.
        const auto run = [&](WorldState& state, const std::string& path)
        {
            std::vector<Written> written;
            for (int step = 0; step < 200; ++step)
            {
                const auto ordinal = next.fetch_add(1) + 1;
                {
                    std::unique_lock<std::shared_mutex> writing(gate);
                    // A write the other object's seal overtook is refused; seals at or below the floor change nothing.
                    if (state.write(interfaces::Paths{ path }, "mass", g_kOne, ordinal))
                    {
                        written.push_back({ ordinal, path });
                    }
                }
                std::shared_lock<std::shared_mutex> sealing(gate);
                if (!state.advanceWriteFloor(ordinal, SealedWrites::eWorldStateOnly))
                {
                    return std::optional<std::vector<Written>>();
                }
            }
            return std::optional<std::vector<Written>>(std::move(written));
        };
        std::optional<std::vector<Written>> firstWritten;
        std::optional<std::vector<Written>> otherWritten;
        runOrAbort({ [&] { firstWritten = run(*fixture.state, "/World/A"); },
                     [&] { otherWritten = run(*second, "/World/B"); } },
                   std::chrono::seconds(120));
        REQUIRE(firstWritten);
        REQUIRE(otherWritten);
        CHECK(fixture.state->getWriteFloor().getValue() == next.load());
        auto written = std::move(*firstWritten);
        written.insert(written.end(), otherWritten->begin(), otherWritten->end());
        REQUIRE_FALSE(written.empty());
        // Each object writes its own path at rising ordinals, so the first write of a path in the list is its first.
        std::map<std::string, int64_t> firstWrite;
        for (const auto& write : written)
        {
            firstWrite.emplace(write.path, at(write.ordinal));
        }
        // The record visible at each ordinal is well formed, sealed at or below it, never lower than an earlier one,
        // and sound: its pose break is at least every write it seals, and its structure break at least each path's
        // first.
        Record last{ 1, 0, 0, 0, 0 };
        for (auto ordinal = start + 1; ordinal <= next.load(); ++ordinal)
        {
            CAPTURE(ordinal);
            const auto record = fixture.record(ordinal);
            if (!record)
            {
                // A seal that a later one overtook writes none, so the first ordinals may have none.
                CHECK(last[1] == 0);
                continue;
            }
            const auto& [version, sealed, range, pose, structure] = *record;
            CHECK(version == 1);
            CHECK(sealed <= at(ordinal));
            CHECK(0 <= range);
            CHECK(range <= std::min(pose, structure));
            CHECK(std::max(pose, structure) <= sealed);
            for (size_t index = 1; index < last.size(); ++index)
            {
                CHECK((*record)[index] >= last[index]);
            }
            for (const auto& write : written)
            {
                CAPTURE(write.ordinal);
                CHECK((at(write.ordinal) > sealed || pose >= at(write.ordinal)));
            }
            for (const auto& [path, firstOrdinal] : firstWrite)
            {
                CAPTURE(path);
                CHECK((firstOrdinal > sealed || structure >= firstOrdinal));
            }
            last = *record;
        }
        // The last seal wrote the record of its ordinal.
        CHECK(last[1] == at(next.load()));
    }

    TEST_CASE("A recording world state that outlives its closed stage releases nothing of it")
    {
        const auto stageId = createStage();
        auto state = WorldState::create(stageId).getValue();
        state->recordStageInputs();
        REQUIRE(state->advanceWriteFloor(1, SealedWrites::eWorldStateOnly));
        // The record's native selection goes with the stage, not with the world state.
        REQUIRE(closeStage(stageId));
        state.reset();
    }

    TEST_CASE("The reserved prim and attribute are refused by every WorldState write, clone and removal")
    {
        Fixture fixture;
        fixture.seal();
        const std::string prim = watermarks::g_kStageInputWatermarksPrimPath;
        const std::string attribute = watermarks::g_kStageInputWatermarksAttribute;
        const auto next = fixture.floor + 1;
        const auto arrays = interfaces::Values(
            interfaces::Values::ArrayList{ array::Array(std::vector<float>{ 1.f }).reshape(array::Shape{ 1, 1 }) });
        for (const auto& path : { prim, prim + "/Child" })
        {
            CAPTURE(path);
            CHECK(codeOf(fixture.state->write(interfaces::Paths{ path }, "mass", g_kOne, next)) ==
                  interfaces::StatusCode::eInvalidArgument);
            CHECK(codeOf(fixture.state->checkWrite(interfaces::Paths{ path }, "mass", g_kOne)) ==
                  interfaces::StatusCode::eInvalidArgument);
            CHECK(codeOf(fixture.state->checkWrite(interfaces::Paths{ path }, "points", arrays)) ==
                  interfaces::StatusCode::eInvalidArgument);
            CHECK(codeOf(fixture.state->write(interfaces::Paths{ path }, "points", arrays, next)) ==
                  interfaces::StatusCode::eInvalidArgument);
            CHECK(codeOf(fixture.state->writeAttributes({ AttributeWrite{ { path }, "mass", g_kOne } }, next)) ==
                  interfaces::StatusCode::eInvalidArgument);
            CHECK(codeOf(fixture.state->clone(path, { "/World/Copy" }, next)) == interfaces::StatusCode::eInvalidArgument);
            CHECK(codeOf(fixture.state->clone("/World/A", { "/World/Copy", path }, next)) ==
                  interfaces::StatusCode::eInvalidArgument);
            CHECK(codeOf(fixture.state->removePrims({ "/World/A", path }, next)) ==
                  interfaces::StatusCode::eInvalidArgument);
        }
        // The attribute is refused on any prim.
        CHECK(codeOf(fixture.state->write(interfaces::Paths{ "/World/A" }, attribute, g_kOne, next)) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(codeOf(fixture.state->checkWrite(interfaces::Paths{ "/World/A" }, attribute, arrays)) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(codeOf(fixture.state->writeAttributes({ AttributeWrite{ { "/World/A" }, attribute, g_kOne } }, next)) ==
              interfaces::StatusCode::eInvalidArgument);
        // Nothing was written: the record is unchanged and /World/A still exists.
        const auto before = *fixture.record(fixture.floor);
        const auto after = fixture.seal();
        CHECK(after[4] == before[4]);
        CHECK(isPrimValid(fixture.stageId, "/World/A"));
        // A prim whose name only starts like it is not reserved.
        REQUIRE(fixture.state->clone("/World/A", { prim + "Copy" }, fixture.floor + 1));
    }

    TEST_CASE("The reserved prim and attribute are refused by every stage authoring function")
    {
        Fixture fixture;
        fixture.seal();
        const std::string prim = watermarks::g_kStageInputWatermarksPrimPath;
        const std::string attribute = watermarks::g_kStageInputWatermarksAttribute;
        const auto stageId = fixture.stageId;
        const auto matrix = array::Array(std::vector<double>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 })
                                .reshape(array::Shape{ 1, 16 });
        const auto vector = array::Array(std::vector<double>{ 0, 0, 0 }).reshape(array::Shape{ 1, 3 });
        const auto quaternion = array::Array(std::vector<double>{ 1, 0, 0, 0 }).reshape(array::Shape{ 1, 4 });
        CHECK_THROWS_AS(definePrim(stageId, prim, "Xform"), std::invalid_argument);
        CHECK_THROWS_AS(definePrim(stageId, prim + "/Child", "Xform"), std::invalid_argument);
        CHECK_THROWS_AS(removePrim(stageId, prim), std::invalid_argument);
        CHECK_THROWS_AS(applyApi(stageId, prim, "MaterialBindingAPI"), std::invalid_argument);
        CHECK_THROWS_AS(removeApi(stageId, prim, "MaterialBindingAPI"), std::invalid_argument);
        CHECK_THROWS_AS(createPrimAttribute(stageId, prim, "mass", "double"), std::invalid_argument);
        CHECK_THROWS_AS(createPrimAttribute(stageId, "/World/A", attribute, "double"), std::invalid_argument);
        CHECK_THROWS_AS(removePrimAttribute(stageId, prim, attribute), std::invalid_argument);
        CHECK_THROWS_AS(setPrimRelationshipTargets(stageId, prim, "targets", { "/World/A" }), std::invalid_argument);
        CHECK_THROWS_AS(
            setPrimRelationshipTargets(stageId, "/World/A", attribute, { "/World/A" }), std::invalid_argument);
        CHECK_THROWS_AS(setPrimPropertyMetadata(stageId, { prim }, attribute, "doc", std::vector<std::string>{ "x" }),
                        std::invalid_argument);
        CHECK_THROWS_AS(setPrimAttributeValues(stageId, { prim }, "mass", array::Array(std::vector<double>{ 1.0 })),
                        std::invalid_argument);
        CHECK_THROWS_AS(
            setPrimAttributeValues(stageId, { "/World/A" }, attribute, array::Array(std::vector<double>{ 1.0 })),
            std::invalid_argument);
        CHECK_THROWS_AS(setXformLocalScales(stageId, { prim },
                                            array::Array(std::vector<double>{ 1, 1, 1 }).reshape(array::Shape{ 1, 3 })),
                        std::invalid_argument);
        CHECK_THROWS_AS(setXformLocalPoses(stageId, { prim }, vector, quaternion), std::invalid_argument);
        CHECK_THROWS_AS(setXformWorldPoses(stageId, { prim }, vector, quaternion), std::invalid_argument);
        CHECK_THROWS_AS(setXformLocalMatrices(stageId, { prim }, matrix), std::invalid_argument);
        CHECK_THROWS_AS(setXformResetXformStacks(stageId, { prim }, { true }), std::invalid_argument);
        // The record survives, and authoring of other prims still works.
        CHECK(isPrimValid(stageId, prim));
        definePrim(stageId, prim + "Copy", "Xform");
        CHECK(isPrimValid(stageId, prim + "Copy"));
    }

    TEST_CASE("Stage authoring refuses the reserved prim before it looks the prim up, also where none exists")
    {
        // No seal wrote a record yet, so the reserved prim does not exist, nor does a prim under it.
        Fixture fixture;
        const std::string prim = watermarks::g_kStageInputWatermarksPrimPath;
        const auto stageId = fixture.stageId;
        for (const auto& path : { prim, prim + "/Child" })
        {
            CAPTURE(path);
            REQUIRE_FALSE(isPrimValid(stageId, path));
            CHECK_THROWS_AS(removePrim(stageId, path), std::invalid_argument);
            CHECK_THROWS_AS(applyApi(stageId, path, "MaterialBindingAPI"), std::invalid_argument);
            CHECK_THROWS_AS(removeApi(stageId, path, "MaterialBindingAPI"), std::invalid_argument);
            CHECK_THROWS_AS(createPrimAttribute(stageId, path, "mass", "double"), std::invalid_argument);
            CHECK_THROWS_AS(removePrimAttribute(stageId, path, "mass"), std::invalid_argument);
            CHECK_THROWS_AS(setPrimRelationshipTargets(stageId, path, "targets", { "/World/A" }), std::invalid_argument);
        }
    }

    TEST_CASE("A USD source that brings the reserved prim is rejected, so only a seal creates the record")
    {
        // A well-formed record that claims a seal far above the stage's floor.
        const std::string forged = R"usda(#usda 1.0
def Xform "World"
{
}
def Xform "_IsaacSimStageInputs"
{
    custom int64[] _isaacsim:stageInputWatermarks = [1, 100000, 0, 0, 0]
}
)usda";
        const std::string empty = R"usda(#usda 1.0
def Xform "World"
{
}
def Xform "_IsaacSimStageInputs"
{
    def Xform "Child"
    {
    }
}
)usda";
        SUBCASE("Imported from a string")
        {
            CHECK(importStageFromString(forged) == -1);
            CHECK(importStageFromString(empty) == -1);
        }
        SUBCASE("Opened from a file")
        {
            const auto path = std::filesystem::temp_directory_path() /
                              ("stage_input_record_" + std::to_string(std::random_device()()) + ".usda");
            {
                std::ofstream file(path);
                file << forged;
            }
            CHECK(openStage(path.string()) == -1);
            std::filesystem::remove(path);
        }
        SUBCASE("An over that defines nothing brings no record")
        {
            const auto stageId = importStageFromString(R"usda(#usda 1.0
over "_IsaacSimStageInputs"
{
    custom int64[] _isaacsim:stageInputWatermarks = [1, 100000, 0, 0, 0]
}
)usda");
            REQUIRE(stageId != -1);
            {
                auto state = WorldState::create(stageId).getValue();
                CHECK_FALSE(state->read(interfaces::Paths{ watermarks::g_kStageInputWatermarksPrimPath },
                                        watermarks::g_kStageInputWatermarksAttribute, state->getWriteFloor().getValue()));
            }
            CHECK(closeStage(stageId));
        }
        SUBCASE("A prim whose name only starts like it is accepted")
        {
            const auto stageId = importStageFromString(R"usda(#usda 1.0
def Xform "_IsaacSimStageInputsCopy"
{
}
)usda");
            REQUIRE(stageId != -1);
            CHECK(isPrimValid(stageId, "/_IsaacSimStageInputsCopy"));
            CHECK_FALSE(isPrimValid(stageId, watermarks::g_kStageInputWatermarksPrimPath));
            CHECK(closeStage(stageId));
        }
    }

    TEST_CASE("Names reserved for simulation input are refused by every write and at population, and stay readable")
    {
        Fixture fixture;
        fixture.seal();
        const std::string reserved = "isaacsim:input:x";
        const auto stageId = fixture.stageId;
        const auto next = fixture.floor + 1;
        CHECK(codeOf(fixture.state->write(interfaces::Paths{ "/World/A" }, reserved, g_kOne, next)) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(codeOf(fixture.state->checkWrite(interfaces::Paths{ "/World/A" }, reserved, g_kOne)) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(codeOf(fixture.state->writeAttributes({ AttributeWrite{ { "/World/A" }, "mass", g_kOne },
                                                      AttributeWrite{ { "/World/B" }, reserved, g_kOne } },
                                                    next)) == interfaces::StatusCode::eInvalidArgument);
        CHECK_THROWS_AS(createPrimAttribute(stageId, "/World/A", reserved, "double"), std::invalid_argument);
        CHECK_THROWS_AS(removePrimAttribute(stageId, "/World/A", reserved), std::invalid_argument);
        CHECK_THROWS_AS(setPrimRelationshipTargets(stageId, "/World/A", reserved, { "/World/B" }), std::invalid_argument);
        CHECK_THROWS_AS(
            setPrimPropertyMetadata(stageId, { "/World/A" }, reserved, "doc", std::vector<std::string>{ "x" }),
            std::invalid_argument);
        CHECK_THROWS_AS(
            setPrimAttributeValues(stageId, { "/World/A" }, reserved, array::Array(std::vector<double>{ 1.0 })),
            std::invalid_argument);
        // Nothing was written: /World/A has no mass, which the refused batch also held.
        CHECK_FALSE(hasPrimAttributeValue(stageId, "/World/A", "mass"));
        CHECK_FALSE(hasPrimAttributeValue(stageId, "/World/A", reserved));
        // Reads are not refused: the name reads as any name without a value.
        const auto read = fixture.state->read(interfaces::Paths{ "/World/A" }, reserved, fixture.floor);
        const auto unknown = fixture.state->read(interfaces::Paths{ "/World/A" }, "unknownName", fixture.floor);
        REQUIRE_FALSE(read);
        REQUIRE_FALSE(unknown);
        CHECK(read.getError().code == unknown.getError().code);
        CHECK(read.getError().message.find("reserved") == std::string::npos);
        // A name that only contains the prefix, or names it without the last separator, is not reserved.
        CHECK(fixture.state->write(interfaces::Paths{ "/World/A" }, "custom:isaacsim:input:x", g_kOne, next));
        CHECK(fixture.state->write(interfaces::Paths{ "/World/A" }, "isaacsim:inputs", g_kOne, next));

        SUBCASE("A USD source that authors one is rejected, from a string or a file")
        {
            const std::string source = R"usda(#usda 1.0
def Xform "World"
{
    def Xform "Body"
    {
        custom float isaacsim:input:x = 1
    }
}
)usda";
            CHECK(importStageFromString(source) == -1);
            const auto path = std::filesystem::temp_directory_path() /
                              ("reserved_input_" + std::to_string(std::random_device()()) + ".usda");
            {
                std::ofstream file(path);
                file << source;
            }
            CHECK(openStage(path.string()) == -1);
            std::filesystem::remove(path);
            const auto accepted = importStageFromString(R"usda(#usda 1.0
def Xform "World"
{
    custom float isaacsim:inputs = 1
}
)usda");
            REQUIRE(accepted != -1);
            CHECK(closeStage(accepted));
        }
    }
}

TEST_SUITE("Stage input record seal steps")
{
    /** @brief Steps that record what ran and fail where told to. */
    struct Steps
    {
        bool failFirstWrite = false;
        bool failSecondWrite = false;
        bool failAdvance = false;
        std::vector<Record> writes;
        int advances = 0;
        int blocks = 0;

        bool run(bool rewrite)
        {
            const details::StageInputRecord record{ 9, 2, 3, 4 };
            return details::sealWithStageInputRecord(
                record, rewrite,
                [&](const Record& values)
                {
                    writes.push_back(values);
                    if ((writes.size() == 1 && failFirstWrite) || (writes.size() == 2 && failSecondWrite))
                    {
                        throw interfaces::Status{ interfaces::StatusCode::eInternalError, "write failed", {} };
                    }
                },
                [&]
                {
                    ++advances;
                    if (failAdvance)
                    {
                        throw interfaces::Status{ interfaces::StatusCode::eInternalError, "advance failed", {} };
                    }
                },
                [&] { ++blocks; });
        }
    };

    TEST_CASE("A record is written with version 1 before the floor advances")
    {
        Steps steps;
        CHECK(steps.run(false));
        CHECK(steps.writes == std::vector<Record>{ { 1, 9, 2, 3, 4 } });
        CHECK(steps.advances == 1);
        CHECK(steps.blocks == 0);
    }

    TEST_CASE("A failed first write lets the seal go on, and a failed rewrite fails it before the advance")
    {
        Steps first;
        first.failFirstWrite = true;
        CHECK_FALSE(first.run(false));
        CHECK(first.advances == 1);
        Steps rewrite;
        rewrite.failFirstWrite = true;
        CHECK_THROWS_AS(rewrite.run(true), interfaces::Status);
        CHECK(rewrite.advances == 0);
        CHECK(rewrite.writes.size() == 1);
    }

    TEST_CASE("An abandoned record is invalidated, or publication is blocked")
    {
        Steps invalidated;
        invalidated.failAdvance = true;
        CHECK_THROWS_AS(invalidated.run(false), interfaces::Status);
        // A later seal of the ordinal by any writer exposes version 0, which readers refuse.
        CHECK(invalidated.writes == std::vector<Record>{ { 1, 9, 2, 3, 4 }, { 0, 9, 2, 3, 4 } });
        CHECK(invalidated.blocks == 0);
        Steps blocked;
        blocked.failAdvance = true;
        blocked.failSecondWrite = true;
        CHECK_THROWS_AS(blocked.run(true), interfaces::Status);
        CHECK(blocked.writes.size() == 2);
        CHECK(blocked.blocks == 1);
    }
}

TEST_SUITE("WorldState stage input record against a model")
{
    TEST_CASE("Records are sound and well formed against a brute-force model over seeded stage events")
    {
        // The model keeps what each write did to the stage: changed values of scene input (pose), added prims or
        // first values of scene input (structure), or wrote without range history (range). A record sealed at S
        // certifies a read of (P, N], N <= S, when its breaks are at most P; no write of that kind may lie there. It
        // keeps which pairs hold a value, which native outputs and authoring may delete, and which a clone takes from
        // its source also when the source takes it at a later ordinal.
        enum Kind : int
        {
            eRange = 1,
            ePose = 2,
            eStructure = 4,
        };
        for (const uint32_t seed : { 11u, 12u, 13u, 14u, 15u, 16u, 17u, 18u })
        {
            CAPTURE(seed);
            std::mt19937 random(seed);
            const auto chance = [&](int percent) { return static_cast<int>(random() % 100) < percent; };
            Fixture fixture;
            auto other = WorldState::create(fixture.stageId).getValue();
            std::vector<std::string> prims{ "/World/A", "/World/B" };
            // Pairs that hold a value, and pairs declared without one.
            std::set<std::pair<std::string, std::string>> pairs;
            std::set<std::pair<std::string, std::string>> declared;
            std::map<int64_t, int> truth{ { at(fixture.floor), eRange | ePose | eStructure } };
            const auto happened = [&](uint64_t ordinal, int kind)
            {
                if (kind)
                {
                    truth[at(ordinal)] |= kind;
                }
            };
            bool pending = false;
            // Prims written, cloned or removed at the unsealed ordinal, which no clone or removal there takes.
            std::set<std::string> touched;
            // Pairs written at the ordinal after the unsealed one, and their prims, which nothing else takes until
            // then.
            std::set<std::pair<std::string, std::string>> aheadPairs;
            std::set<std::string> ahead;
            // Prims a native output deleted a value of at the unsealed ordinal, which nothing else takes there.
            std::set<std::string> deleted;
            // Queries kept by their paths, which remember that this object wrote them.
            std::map<std::vector<std::string>, interfaces::Query> queries;
            // The floor reached the unsealed ordinal: writes made ahead of it are at the next one.
            const auto advanced = [&]
            {
                pending = !ahead.empty();
                touched = ahead;
                ahead.clear();
                aheadPairs.clear();
                deleted.clear();
            };
            bool exclusive = false;
            bool recorded = false;
            int created = 0;
            std::vector<int64_t> last{ 0, 0, 0 };
            for (int event = 0; event < 300; ++event)
            {
                CAPTURE(event);
                const auto next = fixture.floor + 1;
                const auto choice = random() % 13;
                if (choice <= 2)
                {
                    // A WorldState write of a scene or non-scene attribute to some prims.
                    const std::string name =
                        std::vector<std::string>{ "mass", "size", "sensor:output:v", "decl" }[random() % 4];
                    // Every prim a write may take, through a query kept for that list, or some of them.
                    const bool kept = chance(50);
                    std::vector<std::string> paths;
                    for (const auto& prim : prims)
                    {
                        // A clone at the unsealed ordinal has no value a write can probe yet.
                        if ((kept || chance(50)) && !(touched.count(prim) && prim.find("Clone") != std::string::npos) &&
                            !ahead.count(prim) && !deleted.count(prim))
                        {
                            paths.push_back(prim);
                        }
                    }
                    if (paths.empty())
                    {
                        continue;
                    }
                    const auto values = interfaces::Values(array::Array(std::vector<double>(paths.size(), 1.0)));
                    if (kept)
                    {
                        auto query = queries.find(paths);
                        if (query == queries.end())
                        {
                            query = queries.emplace(paths, interfaces::Query(paths)).first;
                        }
                        REQUIRE(fixture.state->write(query->second, name, values, next));
                    }
                    else
                    {
                        REQUIRE(fixture.state->write(interfaces::Paths(paths), name, values, next));
                    }
                    bool first = false;
                    for (const auto& path : paths)
                    {
                        first = pairs.insert({ path, name }).second || first;
                        touched.insert(path);
                    }
                    if (name != "sensor:output:v")
                    {
                        happened(next, first ? ePose | eStructure : ePose);
                    }
                    pending = true;
                }
                else if (choice == 3)
                {
                    // Clone a prim, or remove a clone.
                    std::vector<std::string> clones;
                    std::copy_if(prims.begin(), prims.end(), std::back_inserter(clones),
                                 [&](const std::string& path)
                                 {
                                     return path.find("Clone") != std::string::npos && !touched.count(path) &&
                                            !ahead.count(path) && !deleted.count(path);
                                 });
                    std::vector<std::string> sources;
                    std::copy_if(prims.begin(), prims.end(), std::back_inserter(sources),
                                 [&](const std::string& path) { return !touched.count(path) && !deleted.count(path); });
                    if (sources.empty())
                    {
                        continue;
                    }
                    if (!clones.empty() && chance(40))
                    {
                        const auto removed = clones[random() % clones.size()];
                        REQUIRE(fixture.state->removePrims({ removed }, next));
                        prims.erase(std::find(prims.begin(), prims.end(), removed));
                        for (auto pair = pairs.begin(); pair != pairs.end();)
                        {
                            pair = pair->first == removed ? pairs.erase(pair) : std::next(pair);
                        }
                    }
                    else
                    {
                        const auto source = sources[random() % sources.size()];
                        const auto target = "/World/Clone" + std::to_string(created++);
                        // The source may take a first value at a later ordinal, which the clone takes there too.
                        const std::string later = chance(50) ? "mass" : "size";
                        const bool takesLater = chance(50) && !pairs.count({ source, later }) && !ahead.count(source);
                        if (takesLater)
                        {
                            REQUIRE(fixture.state->write(interfaces::Paths{ source }, later, g_kOne, next + 1));
                        }
                        REQUIRE(fixture.state->clone(source, { target }, next));
                        prims.push_back(target);
                        touched.insert(target);
                        const auto copied = pairs;
                        for (const auto& [path, name] : copied)
                        {
                            if (path == source && !aheadPairs.count({ path, name }))
                            {
                                pairs.insert({ target, name });
                            }
                        }
                        if (takesLater)
                        {
                            pairs.insert({ source, later });
                            pairs.insert({ target, later });
                            aheadPairs.insert({ source, later });
                            ahead.insert(source);
                            happened(next + 1, ePose | eStructure);
                        }
                    }
                    happened(next, ePose | eStructure);
                    pending = true;
                }
                else if (choice == 4)
                {
                    // A native participant's output, as its host records it.
                    const auto kind = static_cast<ForeignWriteKind>(random() % 5);
                    const bool withoutRangeHistory = chance(25);
                    fixture.state->recordForeignWrites(next, withoutRangeHistory, kind);
                    int written = 0;
                    if (withoutRangeHistory)
                    {
                        written = eRange | ePose | eStructure;
                    }
                    else if (kind == ForeignWriteKind::eStructure || kind == ForeignWriteKind::eRecreatedValues)
                    {
                        written = ePose | eStructure;
                    }
                    else if (kind == ForeignWriteKind::eExistingValues)
                    {
                        written = ePose;
                    }
                    happened(next, written);
                    pending = true;
                }
                else if (choice == 5 && !pending && !exclusive)
                {
                    // Authoring, which seals natively: a new prim, or a declared attribute without a value.
                    if (chance(50))
                    {
                        const auto path = "/World/Authored" + std::to_string(created++);
                        definePrim(fixture.stageId, path, "Xform");
                        prims.push_back(path);
                    }
                    else if (chance(50) || pairs.empty())
                    {
                        const auto path = prims[random() % prims.size()];
                        if (pairs.count({ path, "decl" }) || declared.count({ path, "decl" }))
                        {
                            continue;
                        }
                        REQUIRE(createPrimAttribute(fixture.stageId, path, "decl", "double"));
                        declared.insert({ path, "decl" });
                    }
                    else
                    {
                        // Removing an attribute that holds a value, which a later write gives its first value again.
                        const auto removed =
                            *std::next(pairs.begin(), static_cast<std::ptrdiff_t>(random() % pairs.size()));
                        REQUIRE(removePrimAttribute(fixture.stageId, removed.first, removed.second));
                        pairs.erase(removed);
                        declared.erase(removed);
                    }
                    fixture.floor = fixture.state->getWriteFloor().getValue();
                    happened(fixture.floor, ePose | eStructure);
                }
                else if (choice == 6)
                {
                    // A native seal no writer recorded, sometimes found by a read before the next seal.
                    sealNatively(fixture.stageId, next);
                    fixture.floor = next;
                    advanced();
                    if (chance(50))
                    {
                        std::vector<uint64_t> ordinals;
                        REQUIRE(fixture.state->read(interfaces::Query(std::vector<std::string>{ "/World/A" }),
                                                    "usd-prim-type", fixture.floor, &ordinals));
                    }
                }
                else if (choice == 7 && !pending)
                {
                    // Exclusive use begins or ends; layouts it drops cannot be probed for unsealed values.
                    // Exclusive use begins or ends.
                    if (exclusive)
                    {
                        fixture.state->endExclusiveUse();
                    }
                    else
                    {
                        REQUIRE(fixture.state->beginExclusiveUse());
                    }
                    exclusive = !exclusive;
                }
                else if (choice == 12)
                {
                    // A native output deletes a pair's value, and its host records it as structure, or it seals
                    // natively without a record.
                    std::vector<std::pair<std::string, std::string>> values;
                    std::copy_if(pairs.begin(), pairs.end(), std::back_inserter(values),
                                 [&](const auto& pair)
                                 { return !touched.count(pair.first) && !ahead.count(pair.first); });
                    if (values.empty())
                    {
                        continue;
                    }
                    const auto removed = values[random() % values.size()];
                    deleteNatively(fixture.stageId, removed.first, removed.second, next);
                    pairs.erase(removed);
                    declared.erase(removed);
                    happened(next, ePose | eStructure);
                    if (chance(50))
                    {
                        fixture.state->recordForeignWrites(next, false, ForeignWriteKind::eStructure);
                        deleted.insert(removed.first);
                        pending = true;
                    }
                    else
                    {
                        sealNatively(fixture.stageId, next);
                        fixture.floor = next;
                        advanced();
                    }
                }
                else if (choice == 8)
                {
                    // A world state that writes no record seals.
                    REQUIRE(other->advanceWriteFloor(next, SealedWrites::eWorldStateOnly));
                    fixture.floor = next;
                    advanced();
                }
                else
                {
                    const auto writes = chance(20) ? SealedWrites::eUnknown : SealedWrites::eWorldStateOnly;
                    REQUIRE(fixture.state->advanceWriteFloor(next, writes));
                    fixture.floor = next;
                    advanced();
                    if (!recorded)
                    {
                        // The record's prim appears.
                        happened(next, eStructure);
                        recorded = true;
                    }
                    const auto record = fixture.record(next);
                    REQUIRE(record);
                    const auto& [version, sealed, range, pose, structure] = *record;
                    REQUIRE(version == 1);
                    REQUIRE(sealed == at(next));
                    CHECK(0 <= range);
                    CHECK(range <= std::min(pose, structure));
                    CHECK(pose <= sealed);
                    CHECK(structure <= sealed);
                    CHECK(range >= last[0]);
                    CHECK(pose >= last[1]);
                    CHECK(structure >= last[2]);
                    last = { range, pose, structure };
                    // Readers whose last read was one of the latest ordinals, which recent writes may break, and
                    // others.
                    for (int reader = 0; reader < 14; ++reader)
                    {
                        const auto n =
                            reader < 6 ? sealed : 1 + static_cast<int64_t>(random() % static_cast<uint64_t>(sealed));
                        const auto p = reader < 6 ? std::max<int64_t>(0, sealed - 1 - reader) :
                                                    static_cast<int64_t>(random() % static_cast<uint64_t>(n));
                        CAPTURE(p);
                        CAPTURE(n);
                        int within = 0;
                        for (auto entry = truth.upper_bound(p); entry != truth.end() && entry->first <= n; ++entry)
                        {
                            within |= entry->second;
                        }
                        if (range <= p && structure <= p)
                        {
                            CHECK((within & (eRange | eStructure)) == 0);
                            if (pose <= p)
                            {
                                CHECK((within & ePose) == 0);
                            }
                        }
                    }
                }
            }
            if (exclusive)
            {
                fixture.state->endExclusiveUse();
            }
        }
    }
}
