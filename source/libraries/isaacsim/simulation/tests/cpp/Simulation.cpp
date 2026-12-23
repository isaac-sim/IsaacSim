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

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/common/ovstage/TransformJournal.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_population_types.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <IsaacSimTest.hpp>
#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <ios>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <ostream> // IWYU pragma: keep
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

using namespace std::chrono_literals;
namespace interfaces = isaacsim::common::interfaces;
namespace runtime = isaacsim::simulation;
namespace ovstage = isaacsim::usd::ovstage;

// A simulation handles the lifecycle only: data goes through contexts and views, and the server and contexts take its
// run identity through IRunBoundData.
static_assert(!std::is_base_of_v<interfaces::IData, runtime::Simulation>);
static_assert(!std::is_base_of_v<interfaces::IContext, runtime::Simulation>);
static_assert(std::is_base_of_v<interfaces::details::IRunBoundData, runtime::Simulation>);

namespace
{

/**
 * @brief Make a simulation over a new in-memory stage with an /Output prim, or the given Xform prims; the stage closes
 * after the simulation.
 */
std::shared_ptr<runtime::Simulation> makeTestSimulation(interfaces::Duration startupTimeout = 60s,
                                                        interfaces::Duration activationTimeout = 15s,
                                                        const std::vector<std::string>& prims = { "/Output" })
{
    const auto stageId = ovstage::createSimulationStage();
    for (const auto& prim : prims)
    {
        ovstage::definePrim(stageId, prim, "Xform");
    }
    return std::shared_ptr<runtime::Simulation>(new runtime::Simulation(stageId, startupTimeout, activationTimeout),
                                                [stageId](runtime::Simulation* simulation)
                                                {
                                                    delete simulation;
                                                    ovstage::closeStage(stageId);
                                                });
}

/** @brief One float value per path. */
interfaces::Values scalar(float value)
{
    return interfaces::Values(isaacsim::common::array::Array(std::vector<float>{ value }));
}
/** @brief Scheduled editor exercising view operations and publication acknowledgment without a caller thread. */
class ViewEditor final : public interfaces::IViewParticipant
{
public:
    std::shared_ptr<interfaces::ISimulationView> view;
    std::promise<void> published;
    interfaces::Timestamp next = 0;
    bool stepRejected = false;
    bool closed = false;

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> value) override
    {
        view = std::move(value);
        return {};
    }
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return next;
    }
    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        auto recursive = view->step();
        stepRejected = !recursive && recursive.getError().code == interfaces::StatusCode::ePreconditionFailed;
        auto edited = activation.time == 0 ? view->clonePrim("/Output", { "/Copy" }) : view->removePrim("/Copy");
        if (!edited)
        {
            return interfaces::Unexpected(edited.getError());
        }
        next = activation.time + 10;
        return true;
    }
    interfaces::Result<void> onPublished() override
    {
        if (next == 10)
        {
            published.set_value();
        }
        return {};
    }
    interfaces::Result<void> close() override
    {
        view.reset();
        closed = true;
        return {};
    }
};
/** @brief Native participant that names a stage population and records the ordinals it initializes at. */
class PopulationReader final : public interfaces::IParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    explicit PopulationReader(std::string population) : m_population(std::move(population))
    {
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization& initialization) override
    {
        inputOrdinal = initialization.inputOrdinal;
        return {};
    }

    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        m_next = activation.time + 10;
        return false;
    }

    std::string getStagePopulation() const override
    {
        return m_population;
    }

    std::optional<uint64_t> inputOrdinal;

private:
    std::string m_population;
    interfaces::Timestamp m_next = 0;
};

/** @brief Runs once, at the next blocking wait, before the wait; set by a test while waitingHook() is installed. */
std::function<void()> g_beforeWait;

/** @brief Blocking-wait hook that runs g_beforeWait first, as another Python thread may run while a caller waits. */
void waitingHook(void* state, void (*wait)(void* state))
{
    if (auto before = std::exchange(g_beforeWait, nullptr))
    {
        before();
    }
    wait(state);
}

/** @brief Native participant whose close() fails while asked to, which keeps it attached to the stage. */
class FailingClose final : public interfaces::IParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<void> close() override
    {
        if (failClose)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInternalError, "close failed on purpose", {} });
        }
        return {};
    }

    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization& /*initialization*/) override
    {
        return {};
    }

    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        m_next = activation.time + 10;
        return false;
    }

    bool failClose = false;

private:
    interfaces::Timestamp m_next = 0;
};

/**
 * @brief Native participant that writes one prim's attribute directly at its output ordinal, as physics engines do, and
 * reports no output, so only the seal of its own output covers the write.
 */
class DirectWriter final : public interfaces::IParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization& initialization) override
    {
        m_stage = static_cast<ovstage_instance_t*>(initialization.stage.stage);
        return {};
    }

    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        m_next = activation.time + 10;
        if (activation.time == writeAt)
        {
            auto* dictionary = ovstage_get_path_dictionary(m_stage);
            const std::string path = "/World/B";
            const ovx_string_t pathString{ path.data(), path.size() };
            ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
            REQUIRE(path_dictionary_create_path_list_from_strings(dictionary, &pathString, 1, &list).status ==
                    OVX_API_SUCCESS);
            ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
            REQUIRE(ovstage_query_from_path_list(m_stage, list, &query) == OVSTAGE_OK);
            double value = 2.0;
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
            const std::string name = "mass";
            const ovx_token_or_string_t attribute{ OVX_INVALID_TOKEN, { name.data(), name.size() } };
            const auto written = ovstage_write_attribute(m_stage, query, attribute,
                                                         static_cast<ovstage_ordinal_t>(activation.outputOrdinal), data,
                                                         OVSTAGE_PRIM_MODE_UPSERT);
            REQUIRE(written.status == OVSTAGE_OK);
            ovstage_wait_op(m_stage, written.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
            ovstage_release_op(m_stage, written.op_index);
            const auto released = ovstage_release_query(m_stage, query);
            ovstage_wait_op(m_stage, released.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
            ovstage_release_op(m_stage, released.op_index);
            path_dictionary_release_path_list_reference(dictionary, list);
            writtenAt = activation.outputOrdinal;
        }
        return false;
    }

    /** @brief The oldest ordinal whose changes the stage still tells apart. */
    uint64_t oldestPreserved() const
    {
        ovstage_ordinal_query_handle_t handle = OVSTAGE_INVALID_ORDINAL_QUERY_HANDLE;
        const auto queried = ovstage_get_oldest_preserved_ordinal(m_stage, &handle);
        ovstage_wait_op(m_stage, queried.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
        ovstage_release_op(m_stage, queried.op_index);
        ovstage_ordinal_t oldest = 0;
        REQUIRE(ovstage_fetch_ordinal(m_stage, handle, OVSTAGE_TIMEOUT_INFINITE, &oldest) == OVSTAGE_OK);
        const auto released = ovstage_release_ordinal_query(m_stage, handle);
        ovstage_wait_op(m_stage, released.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr);
        ovstage_release_op(m_stage, released.op_index);
        return oldest < 0 ? 0 : static_cast<uint64_t>(oldest);
    }

    std::optional<std::vector<std::string>> getNativeOutputs() const override
    {
        return std::vector<std::string>{ "mass" };
    }

    isaacsim::common::ovstage::NativeOutputWrites lastOutputWrites() const noexcept override
    {
        return report;
    }

    interfaces::Timestamp writeAt = 10;
    uint64_t writtenAt = 0;
    // What every output reports writing.
    isaacsim::common::ovstage::NativeOutputWrites report = isaacsim::common::ovstage::NativeOutputWrites::eExistingValues;

private:
    ovstage_instance_t* m_stage = nullptr;
    interfaces::Timestamp m_next = 0;
};

/** @brief A stage imported from USD, closed after the simulation over it. */
struct ImportedStage
{
    ImportedStage() : id(ovstage::importStageFromString(ISAACSIM_TEST_STAGE_HEADER "def Xform \"World\"\n{\n}\n"))
    {
        REQUIRE(id >= 0);
    }

    ~ImportedStage()
    {
        if (simulation)
        {
            static_cast<void>(simulation->close());
        }
        simulation.reset();
        ovstage::closeStage(id);
    }

    uint64_t floor() const
    {
        return ovstage::WorldState::create(id).getValue()->getWriteFloor().getValue();
    }

    int64_t id;
    std::shared_ptr<runtime::Simulation> simulation;
};

/**
 * @brief Participant that keeps only a weak reference to the view it is initialized with, and records whether the
 * view had expired by an activation.
 */
class WeakBorrower final : public interfaces::IViewParticipant
{
public:
    std::weak_ptr<interfaces::ISimulationView> handle;
    interfaces::Timestamp next = 0;
    int executions = 0;
    bool expiredInExecute = false;

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> value) override
    {
        handle = value;
        return {};
    }
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return next;
    }
    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        ++executions;
        expiredInExecute = expiredInExecute || handle.expired();
        next = activation.time + 10;
        return false;
    }
    interfaces::Result<void> close() override
    {
        return {};
    }
};

/** @brief Host-driven participant that calls a callback in each activation and another in close(). */
class ExecuteCallback final : public interfaces::IViewParticipant
{
public:
    explicit ExecuteCallback(
        std::function<void()> callback, std::function<void()> onClose = [] {})
        : m_callback(std::move(callback)), m_onClose(std::move(onClose))
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> /*data*/) override
    {
        return {};
    }
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next.load();
    }
    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        m_callback();
        m_next = activation.time + 10;
        return false;
    }
    interfaces::Result<void> close() override
    {
        m_onClose();
        return {};
    }

private:
    std::function<void()> m_callback;
    std::function<void()> m_onClose;
    std::atomic<interfaces::Timestamp> m_next{ 0 };
};

/** @brief Host-driven participant that writes its activation time to one attribute of one prim every 10 ns. */
class TimeWriter final : public interfaces::IViewParticipant
{
public:
    TimeWriter(std::string path, std::string attribute) : m_path(std::move(path)), m_attribute(std::move(attribute))
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> data) override
    {
        m_data = std::move(data);
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next.load();
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        m_next = activation.time + 10;
        auto written = m_data->write(m_path, m_attribute,
                                     interfaces::Values(isaacsim::common::array::Array(
                                         std::vector<double>{ static_cast<double>(activation.time) })));
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        return true;
    }

    interfaces::Result<void> close() override
    {
        m_data.reset();
        return {};
    }

private:
    std::string m_path;
    std::string m_attribute;
    std::shared_ptr<interfaces::IData> m_data;
    std::atomic<interfaces::Timestamp> m_next{ 0 };
};

/** @brief The outcome of a read as numbers: its status code, and its values when it succeeded. */
std::pair<std::optional<interfaces::StatusCode>, std::vector<double>> outcomeOf(
    const interfaces::Result<interfaces::Values>& read)
{
    if (!read)
    {
        return { read.getError().code, {} };
    }
    return { std::nullopt,
             std::get<isaacsim::common::array::Array>(read.getValue().getStorage()).flatten().get<std::vector<double>>() };
}

/**
 * @brief An array as text that reads the same on every platform: its dtype, its shape and each number in the shortest
 * form that converts back to it.
 */
std::string arrayText(const isaacsim::common::array::Array& values)
{
    std::string text = values.dtype().toString() + " " + values.shape().toString() + " [";
    const auto numbers = values.flatten().toDtype(isaacsim::common::array::Dtype::Float64()).get<std::vector<double>>();
    for (size_t index = 0; index < numbers.size(); ++index)
    {
        char formatted[32];
        const auto converted = std::to_chars(formatted, formatted + sizeof(formatted), numbers[index]);
        text += (index ? " " : "") + std::string(formatted, converted.ptr);
    }
    return text + "]";
}

/** @brief A read's outcome as text: its status code, or its values with one publication time per row. */
std::string readText(const interfaces::Result<interfaces::Values>& read,
                     const std::vector<interfaces::Timestamp>& timestamps)
{
    if (!read)
    {
        return "code " + std::to_string(static_cast<int>(read.getError().code));
    }
    std::string text = arrayText(std::get<isaacsim::common::array::Array>(read.getValue().getStorage())) + " at";
    for (const auto time : timestamps)
    {
        text += " " + std::to_string(time);
    }
    return text;
}

/** @brief A table read's outcome as text: its status code, or its time, paths and columns, absent rows included. */
std::string tableText(const interfaces::Result<interfaces::AttributeTable>& read)
{
    if (!read)
    {
        return "code " + std::to_string(static_cast<int>(read.getError().code));
    }
    const auto& table = read.getValue();
    std::string text = "time " + std::to_string(table.time) + " paths";
    for (const auto& path : table.paths)
    {
        text += " " + path;
    }
    for (const auto& column : table.columns)
    {
        text += " | " + column.attribute + " " + column.typeName.value_or("untyped") + ":";
        for (const auto& row : column.rows)
        {
            text += " " + (row ? arrayText(*row) : std::string("absent"));
        }
    }
    return text;
}

/**
 * @brief The run access registered for the stage a simulation serves, as a context over the stage finds it.
 * @return The run access; StatusCode::ePreconditionFailed if none is registered for the stage.
 */
interfaces::Result<std::shared_ptr<ovstage::IRunAccess>> runAccessOf(const runtime::Simulation& simulation)
{
    auto access = ovstage::lookupRunAccess(simulation.servedStageId()).access;
    if (!access)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::ePreconditionFailed, "No run access is registered", {} });
    }
    return access;
}

/**
 * @brief Read one attribute of what a simulation published to its stage, as code outside the simulation reads World
 * State: under the lease of the stage's run access, through ovstage::readPublished().
 * @return The values; StatusCode::ePreconditionFailed if no run access is registered for the stage; the lease's or
 * the read's failure.
 */
interfaces::Result<interfaces::Values> readStage(const runtime::Simulation& simulation,
                                                 const interfaces::Query& paths,
                                                 std::string_view attribute,
                                                 std::optional<interfaces::Timestamp> time = std::nullopt,
                                                 std::vector<interfaces::Timestamp>* timestamps = nullptr)
{
    const auto access = runAccessOf(simulation);
    if (!access)
    {
        return interfaces::Unexpected(access.getError());
    }
    const auto lease = access.getValue()->acquire();
    if (!lease)
    {
        return interfaces::Unexpected(lease.getError());
    }
    return ovstage::readPublished(simulation.servedStageId(), paths, attribute, time, timestamps);
}

/** @brief Take a write as input to the run of a simulation, through its stage's run access, as a context over it does.
 */
interfaces::Result<void> writeStage(const runtime::Simulation& simulation,
                                    const interfaces::Query& paths,
                                    std::string_view attribute,
                                    const interfaces::Values& values)
{
    const auto access = runAccessOf(simulation);
    if (!access)
    {
        return interfaces::Unexpected(access.getError());
    }
    return access.getValue()->writeInput(paths, attribute, values, std::nullopt);
}

/** @brief The data of a simulation's stage as a context over it serves it, through readStage() and writeStage(). */
class StageData final : public interfaces::IData
{
public:
    explicit StageData(const runtime::Simulation& simulation) : m_simulation(simulation)
    {
    }

    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time = std::nullopt) const override
    {
        return readStage(m_simulation, paths, attribute, time);
    }

    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> time = std::nullopt) override
    {
        if (time)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eNotSupported, "Writes at a time are not used here", {} });
        }
        return writeStage(m_simulation, paths, attribute, values);
    }

private:
    const runtime::Simulation& m_simulation;
};

} // namespace

TEST_SUITE("Orchestration.Simulation")
{
    TEST_CASE("The factory returns invalid stages and timeouts as errors, which the constructor throws")
    {
        const auto closed = runtime::makeSimulation(-1);
        REQUIRE_FALSE(closed);
        CHECK(closed.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK_THROWS_AS(runtime::Simulation(-1), interfaces::StatusError);

        ImportedStage stage;
        using Timeouts = std::pair<interfaces::Duration, interfaces::Duration>;
        for (const auto& [startup, activation] : { Timeouts{ 0ns, 1s }, Timeouts{ 1s, -1ns } })
        {
            const auto rejected = runtime::makeSimulation(stage.id, startup, activation);
            REQUIRE_FALSE(rejected);
            CHECK(rejected.getError().code == interfaces::StatusCode::eInvalidArgument);
            CHECK_THROWS_AS(runtime::Simulation(stage.id, startup, activation), interfaces::StatusError);
        }
        const auto created = runtime::makeSimulation(stage.id, 2s, 1s);
        REQUIRE(created);
        CHECK(created.getValue()->getState() == interfaces::SimulationState::eCreated);
    }

    TEST_CASE("The factory refuses a stage outside the simulation stage convention, as the constructor does")
    {
        // A native stage that holds no stage metadata reads as unauthored, and the remedy is the native one.
        const auto native = ovstage::createStage();
        REQUIRE(native != -1);
        const auto bare = runtime::makeSimulation(native);
        REQUIRE_FALSE(bare);
        CHECK(bare.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(bare.getError().message.rfind("OVStage stage " + std::to_string(native) +
                                                " is not a simulation stage: it has upAxis unauthored, metersPerUnit "
                                                "unauthored, kilogramsPerUnit unauthored",
                                            0) == 0);
        CHECK(bare.getError().message.find("Create the stage with createSimulationStage()") != std::string::npos);
        CHECK_THROWS_AS(runtime::Simulation{ native }, interfaces::StatusError);
        CHECK(ovstage::closeStage(native));

        // A stage populated from USD names the root layer metadata to author.
        const auto yUp = ovstage::importStageFromString("#usda 1.0\n(upAxis = \"Y\"; metersPerUnit = 1)\n");
        REQUIRE(yUp != -1);
        const auto refused = runtime::makeSimulation(yUp);
        REQUIRE_FALSE(refused);
        CHECK(refused.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(refused.getError().message.find("it has upAxis = \"Y\", metersPerUnit = 1, kilogramsPerUnit = 1") !=
              std::string::npos);
        CHECK(refused.getError().message.find("Author upAxis = \"Z\" in the stage's root layer metadata") !=
              std::string::npos);
        CHECK(ovstage::closeStage(yUp));

        // A stage from createSimulationStage() follows the convention, and the refusals left no simulation behind.
        const auto simulationStage = ovstage::createSimulationStage();
        REQUIRE(simulationStage != -1);
        {
            const auto created = runtime::makeSimulation(simulationStage);
            REQUIRE(created);
            CHECK(created.getValue()->close());
        }
        CHECK(ovstage::closeStage(simulationStage));
    }

    TEST_CASE("A stage has one simulation until that simulation is closed or destroyed")
    {
        ImportedStage stage;
        auto first = runtime::makeSimulation(stage.id);
        REQUIRE(first);
        const auto second = runtime::makeSimulation(stage.id);
        REQUIRE_FALSE(second);
        CHECK(second.getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK_THROWS_AS(runtime::Simulation(stage.id), interfaces::StatusError);
        // Invalid timeouts are reported as such, before the stage is checked.
        const auto invalid = runtime::makeSimulation(stage.id, 0ns, 1s);
        REQUIRE_FALSE(invalid);
        CHECK(invalid.getError().code == interfaces::StatusCode::eInvalidArgument);
        // Closing releases the stage, even while the closed simulation is still alive.
        REQUIRE(first.getValue()->close());
        auto replacement = runtime::makeSimulation(stage.id);
        REQUIRE(replacement);
        // Destroying a simulation that was never closed releases it too.
        replacement.getValue().reset();
        CHECK(runtime::makeSimulation(stage.id));
    }

    TEST_CASE("A closed simulation hands the stage's run input to a replacement, as a new run")
    {
        ImportedStage stage;
        const auto run = [&](const std::shared_ptr<runtime::Simulation>& simulation)
        {
            REQUIRE(simulation->create());
            REQUIRE(simulation->attachParticipant("reader", std::make_shared<PopulationReader>(""), 1));
            REQUIRE(simulation->stepTo(1));
        };
        auto first = runtime::makeSimulation(stage.id).getValue();
        // The simulation takes writes only once it runs.
        CHECK_FALSE(ovstage::findRunInput(stage.id));
        run(first);
        const auto firstAccess = ovstage::findRunInput(stage.id);
        REQUIRE(firstAccess);
        const auto firstRun = ovstage::runInputId(stage.id);
        CHECK_NE(firstRun, 0u);
        REQUIRE(first->close());
        CHECK_FALSE(ovstage::findRunInput(stage.id));
        CHECK_EQ(ovstage::runInputId(stage.id), 0u);
        // An access kept past close() reaches nothing.
        CHECK(firstAccess->writeInput(interfaces::Query("/World"), "mass", scalar(1.0f), std::nullopt).getError().code ==
              interfaces::StatusCode::ePreconditionFailed);
        // Closing releases the stage, while the closed simulation is still alive.
        auto made = runtime::makeSimulation(stage.id);
        REQUIRE(made);
        auto replacement = made.getValue();
        first.reset();
        CHECK(firstAccess->writeInput(interfaces::Query("/World"), "mass", scalar(1.0f), std::nullopt).getError().code ==
              interfaces::StatusCode::ePreconditionFailed);

        run(replacement);
        const auto replacementAccess = ovstage::findRunInput(stage.id);
        REQUIRE(replacementAccess);
        CHECK(replacementAccess != firstAccess);
        const auto replacementRun = ovstage::runInputId(stage.id);
        CHECK_NE(replacementRun, 0u);
        CHECK_NE(replacementRun, firstRun);
        REQUIRE(replacement->close());
    }

    TEST_CASE("A native participant whose close fails keeps the stage until close is retried")
    {
        ImportedStage stage;
        auto first = runtime::makeSimulation(stage.id).getValue();
        REQUIRE(first->create());
        auto participant = std::make_shared<FailingClose>();
        REQUIRE(first->attachParticipant("participant", participant, 1));
        REQUIRE(first->stepTo(1));
        participant->failClose = true;
        CHECK_FALSE(first->close());
        // The participant may still use the stage natively, so the stage stays the first simulation's.
        const auto refused = runtime::makeSimulation(stage.id);
        REQUIRE_FALSE(refused);
        CHECK(refused.getError().code == interfaces::StatusCode::ePreconditionFailed);
        participant->failClose = false;
        REQUIRE(first->close());
        CHECK(runtime::makeSimulation(stage.id));
    }

    TEST_CASE("A simulation serves the run access it registered for its stage until its close() begins, failed or not")
    {
        ImportedStage stage;
        auto simulation = runtime::makeSimulation(stage.id).getValue();
        const auto registered = ovstage::lookupRunAccess(stage.id).access;
        REQUIRE(registered);
        const void* access = static_cast<const ovstage::IRunAccess*>(registered.get());
        // Registered at construction, so it is served before the first start; the access tells the same.
        CHECK_EQ(simulation->servedRun().get(), access);
        const auto* bound = dynamic_cast<const interfaces::details::IRunBoundData*>(registered.get());
        REQUIRE(bound != nullptr);
        CHECK_EQ(bound->servedRun().get(), access);
        CHECK_EQ(simulation->servedStageId(), stage.id);
        CHECK_EQ(bound->servedStageId(), stage.id);
        REQUIRE(simulation->create());
        auto participant = std::make_shared<FailingClose>();
        REQUIRE(simulation->attachParticipant("participant", participant, 1));
        REQUIRE(simulation->stepTo(1));
        CHECK_EQ(simulation->servedRun().get(), access);
        {
            // A close() refused on a thread that holds a context call has not begun.
            const auto lease = registered->acquire();
            REQUIRE(lease);
            REQUIRE_FALSE(simulation->close());
            CHECK_EQ(simulation->servedRun().get(), access);
        }
        participant->failClose = true;
        CHECK_FALSE(simulation->close());
        // The failed close keeps the stage registered, but the run no longer serves it.
        CHECK_EQ(ovstage::lookupRunAccess(stage.id).access, registered);
        CHECK_FALSE(static_cast<bool>(simulation->servedRun()));
        CHECK_FALSE(static_cast<bool>(bound->servedRun()));
        // The stage stays the one it serves, so a caller still names it.
        CHECK_EQ(simulation->servedStageId(), stage.id);
        CHECK_EQ(bound->servedStageId(), stage.id);
        participant->failClose = false;
        REQUIRE(simulation->close());
        CHECK_FALSE(static_cast<bool>(simulation->servedRun()));
        CHECK_FALSE(ovstage::lookupRunAccess(stage.id).access);
    }

    TEST_CASE("A run's handle names it alone: a later simulation over the stage never serves it, while it is held")
    {
        ImportedStage stage;
        auto first = runtime::makeSimulation(stage.id).getValue();
        const auto handle = first->servedRun();
        REQUIRE(static_cast<bool>(handle));
        REQUIRE(first->close());
        first.reset();
        // Simulations made and closed one after another over the stage, as a replaced provider is.
        for (int replacement = 0; replacement < 20; ++replacement)
        {
            CAPTURE(replacement);
            auto next = runtime::makeSimulation(stage.id).getValue();
            const auto served = next->servedRun();
            REQUIRE(static_cast<bool>(served));
            CHECK_NE(served.get(), handle.get());
            REQUIRE(next->close());
        }
    }

    TEST_CASE("The stage's run input takes writes, refusing reserved prims")
    {
        ImportedStage stage;
        stage.simulation = runtime::makeSimulation(stage.id).getValue();
        REQUIRE(stage.simulation->create());
        REQUIRE(stage.simulation->attachParticipant("reader", std::make_shared<PopulationReader>(""), 1));
        REQUIRE(stage.simulation->stepTo(1));
        const auto run = ovstage::findRunInput(stage.id);
        REQUIRE(run);
        const interfaces::Query world("/World");
        REQUIRE(run->writeInput(world, "mass", scalar(2.0f), std::nullopt));
        REQUIRE(stage.simulation->stepTo(20));
        const auto number = [&](const std::string& attribute)
        {
            const auto read = readStage(*stage.simulation, interfaces::Query("/World"), attribute);
            REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
            return std::get<isaacsim::common::array::Array>(read.getValue().getStorage()).flatten().get<std::vector<float>>();
        };
        CHECK(number("mass") == std::vector<float>{ 2.0f });
        // The simulation's reserved prims take no input, alone or in a batch, which then queues nothing.
        CHECK(run->writeInput(interfaces::Query("/__sp"), "mass", scalar(1.0f), std::nullopt).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        const interfaces::AttributeWrite plain{ world, "mass", scalar(9.0f) };
        const interfaces::AttributeWrite reserved{ world, "__sp:error", scalar(1.0f) };
        CHECK(run->writeInputBatch({ plain, reserved }, std::nullopt).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        // Names reserved for simulation input take none either.
        CHECK(run->writeInput(world, "isaacsim:input:x", scalar(1.0f), std::nullopt).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(run->writeInputBatch({ plain, { world, "isaacsim:input:x", scalar(1.0f) } }, 20).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        // Structure is read-only, alone, at a time, or in a batch.
        const interfaces::Values kind(interfaces::Values::StringList{ "component" });
        CHECK(run->writeInput(world, "usd-kind", kind, std::nullopt).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(run->writeInput(world, "usd-kind", kind, 20).getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(run->writeInputBatch({ plain, { world, "usd-kind", kind } }, 20).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        // Input at a time is taken then, alone or as one batch.
        REQUIRE(run->writeInput(world, "mass", scalar(3.0f), 30));
        REQUIRE(run->writeInputBatch({ { world, "mass", scalar(4.0f) }, { world, "density", scalar(5.0f) } }, 40));
        REQUIRE(stage.simulation->stepTo(30));
        CHECK(number("mass") == std::vector<float>{ 3.0f });
        REQUIRE(stage.simulation->stepTo(40));
        CHECK(number("mass") == std::vector<float>{ 4.0f });
        CHECK(number("density") == std::vector<float>{ 5.0f });
    }

    TEST_CASE("The host's run input refuses masked articulation fields from the stage's run access")
    {
        ImportedStage stage;
        stage.simulation = runtime::makeSimulation(stage.id).getValue();
        REQUIRE(stage.simulation->create());
        REQUIRE(stage.simulation->attachParticipant("reader", std::make_shared<PopulationReader>(""), 1));
        REQUIRE(stage.simulation->stepTo(1));
        const auto run = ovstage::findRunInput(stage.id);
        REQUIRE(run);
        const interfaces::Query world("/World");
        REQUIRE(run->writeInput(world, "mass", scalar(2.0f), std::nullopt));
        REQUIRE(stage.simulation->stepTo(20));
        const auto read = [&](const std::string& attribute) { return readStage(*stage.simulation, world, attribute); };
        // A value and a selection flag per DOF, untyped as host code writes it and as the `float2[]` a remote client
        // sends; an engine-only field, and one that a context converts into joint attributes.
        const auto mask = [](bool typed)
        {
            interfaces::Values values(isaacsim::common::array::Array(std::vector<float>{ 0.5f, 1.0f, 0.0f, 0.0f })
                                          .reshape(isaacsim::common::array::Shape({ 1, 2, 2 })));
            if (typed)
            {
                values.setTypeName("float2[]");
            }
            return values;
        };
        const interfaces::AttributeWrite sibling{ world, "mass", scalar(9.0f) };
        for (const std::string name : { "articulation:dof-positions:masked", "articulation:dof-stiffnesses:masked" })
        {
            for (const bool typed : { false, true })
            {
                CAPTURE(name);
                CAPTURE(typed);
                for (const std::optional<interfaces::Timestamp> time :
                     { std::optional<interfaces::Timestamp>(), std::optional<interfaces::Timestamp>(30) })
                {
                    const auto refused = [&](const interfaces::Result<void>& result)
                    {
                        REQUIRE_FALSE(result.hasValue());
                        CHECK_EQ(result.getError().code, interfaces::StatusCode::eInvalidArgument);
                        CHECK_NE(result.getError().message.find("masked articulation field"), std::string::npos);
                    };
                    refused(run->writeInput(world, name, mask(typed), time));
                    refused(run->writeInputBatch({ sibling, { world, name, mask(typed) } }, time));
                }
            }
        }
        // Nothing was queued: neither the masked column nor the batches' sibling.
        REQUIRE(stage.simulation->stepTo(40));
        const auto mass = read("mass");
        REQUIRE_MESSAGE(mass.hasValue(), (mass ? std::string() : mass.getError().message));
        CHECK(std::get<isaacsim::common::array::Array>(mass.getValue().getStorage()).flatten().get<std::vector<float>>() ==
              std::vector<float>{ 2.0f });
        CHECK_FALSE(read("articulation:dof-positions:masked").hasValue());
        // Only the articulation scope's masked fields are refused: a name of another scope with the suffix is input.
        REQUIRE(run->writeInput(world, "custom:masked", scalar(3.0f), std::nullopt));
        REQUIRE(run->writeInputBatch(
            { { world, "rigid-body:x:masked", scalar(4.0f) }, { world, "articulation:masked", scalar(5.0f) } },
            std::nullopt));
        REQUIRE(stage.simulation->stepTo(50));
        CHECK(read("custom:masked").hasValue());
        CHECK(read("rigid-body:x:masked").hasValue());
        CHECK(read("articulation:masked").hasValue());
    }

    TEST_CASE("The host keeps a participant's view alive across its activations")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        auto participant = std::make_shared<WeakBorrower>();
        REQUIRE(simulation->attachParticipant("borrower", participant, 1));
        REQUIRE(simulation->stepTo(25));
        CHECK(participant->executions == 3);
        CHECK_FALSE(participant->expiredInExecute);
        REQUIRE(simulation->close());
        CHECK(participant->handle.expired());
    }

    TEST_CASE("Timestamped reads report a native participant's direct writes at their own time, never earlier")
    {
        const auto created = makeTestSimulation(60s, 15s, { "/World", "/World/A", "/World/B" });
        auto& simulation = *created;
        REQUIRE(simulation.create());
        const auto one = [](double value)
        { return interfaces::Values(isaacsim::common::array::Array(std::vector<double>{ value })); };
        // The owner's values, published with the initial world at time zero.
        REQUIRE(writeStage(simulation, interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass",
                           interfaces::Values(isaacsim::common::array::Array(std::vector<double>{ 1.0, 1.0 }))));
        REQUIRE(writeStage(simulation, interfaces::Query("/World/A"), "size", one(3.0)));
        auto writer = std::make_shared<DirectWriter>();
        REQUIRE(simulation.attachParticipant("writer", writer, 1));
        REQUIRE(simulation.stepTo(10));
        const auto timesOf = [&](const std::vector<std::string>& paths, const std::string& attribute)
        {
            std::vector<interfaces::Timestamp> timestamps;
            const auto read = readStage(simulation, interfaces::Query(paths), attribute, std::nullopt, &timestamps);
            REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
            return timestamps;
        };
        // While the stage still tells which prims the write changed, the direct write at 10 is found, and /A, which the
        // writer did not write, keeps the owner's time.
        REQUIRE(writer->writtenAt != 0);
        REQUIRE(writer->oldestPreserved() <= writer->writtenAt);
        CHECK(timesOf({ "/World/A", "/World/B" }, "mass") == std::vector<interfaces::Timestamp>{ 0, 10 });
        // Long after, when the stage no longer tells which prims the writer's outputs changed: /B is never earlier
        // than its write, /A's mass, which the writer names as its output, is bounded by its later outputs, and /A's
        // size, which it does not write, is still exact.
        REQUIRE(simulation.stepTo(200));
        const auto mass = timesOf({ "/World/A", "/World/B" }, "mass");
        CHECK(mass[0] >= 0);
        CHECK(mass[1] >= 10);
        CHECK(mass[1] <= 200);
        CHECK(timesOf({ "/World/A" }, "size") == std::vector<interfaces::Timestamp>{ 0 });
    }

    TEST_CASE("Each seal of a run writes the stage input record, which counts a native write that triggers nothing")
    {
        const auto stageId = ovstage::createSimulationStage();
        for (const auto* prim : { "/World", "/World/A", "/World/B" })
        {
            ovstage::definePrim(stageId, prim, "Xform");
        }
        const std::shared_ptr<runtime::Simulation> simulation(new runtime::Simulation(stageId, 60s, 15s),
                                                              [stageId](runtime::Simulation* closing)
                                                              {
                                                                  delete closing;
                                                                  ovstage::closeStage(stageId);
                                                              });
        REQUIRE(simulation->create());
        REQUIRE(writeStage(*simulation, interfaces::Query(std::vector<std::string>{ "/World/A", "/World/B" }), "mass",
                           interfaces::Values(isaacsim::common::array::Array(std::vector<double>{ 1.0, 1.0 }))));
        auto writer = std::make_shared<DirectWriter>();
        // The writer writes an existing value at 10 and returns false, which triggers nothing, so only its report
        // tells whether it wrote.
        bool counted = true;
        SUBCASE("A writer that reports writing existing values")
        {
            counted = true;
        }
        SUBCASE("A writer that reports writing only through the stage's world state")
        {
            writer->report = isaacsim::common::ovstage::NativeOutputWrites::eWorldStateOnly;
            counted = false;
        }
        REQUIRE(simulation->attachParticipant("writer", writer, 1));
        REQUIRE(simulation->stepTo(10));
        REQUIRE(writer->writtenAt != 0);
        const auto state = ovstage::WorldState::create(stageId).getValue();
        const auto floor = state->getWriteFloor().getValue();
        const auto read = state->read(interfaces::Paths{ isaacsim::common::ovstage::g_kStageInputWatermarksPrimPath },
                                      isaacsim::common::ovstage::g_kStageInputWatermarksAttribute, floor);
        REQUIRE_MESSAGE(read, (read ? std::string() : read.getError().message));
        const auto record =
            std::get<isaacsim::common::array::Array>(read.getValue().getStorage()).flatten().get<std::vector<int64_t>>();
        REQUIRE(record.size() == 5);
        const auto writtenAt = static_cast<int64_t>(writer->writtenAt);
        // A record of the latest seal, whose breaks are at most its ordinal.
        CHECK(record[0] == 1);
        CHECK(record[1] == static_cast<int64_t>(floor));
        CHECK(record[1] >= writtenAt);
        // The write at 10 changed an existing value with range history: it breaks only the pose, if reported.
        CHECK((record[3] >= writtenAt) == counted);
        CHECK(record[2] < writtenAt);
        CHECK(record[4] < writtenAt);
        // The record prim holds the record and no other attribute a reader would take as scene input.
        const std::string recordPrim = isaacsim::common::ovstage::g_kStageInputWatermarksPrimPath;
        CHECK(state->listAttributes(recordPrim, "", floor).getValue().empty());
        CHECK(state->listAttributes(recordPrim, "_", floor).getValue() ==
              std::vector<std::string>{ isaacsim::common::ovstage::g_kStageInputWatermarksAttribute });
        REQUIRE(simulation->close());
    }

    TEST_CASE(
        "An absent value fails a read of the stored state, naming the first listed path without it and what is "
        "missing")
    {
        // Created and never started: the store holds what the stage authored.
        const auto stageId = ovstage::importStageFromString(
            ISAACSIM_TEST_STAGE_HEADER "def Xform \"A\"\n{\n    float gain = 2\n}\ndef Xform \"B\"\n{\n}\n");
        REQUIRE(stageId >= 0);
        const std::shared_ptr<runtime::Simulation> simulation(new runtime::Simulation(stageId),
                                                              [stageId](runtime::Simulation* closing)
                                                              {
                                                                  delete closing;
                                                                  ovstage::closeStage(stageId);
                                                              });
        REQUIRE(simulation->create());
        CHECK(outcomeOf(readStage(*simulation, interfaces::Query("/A"), "gain")).second == std::vector<double>{ 2.0 });
        const std::vector<std::tuple<std::vector<std::string>, std::string, std::string, std::string>> cases{
            { { "/A" }, "nope", "/A", "attribute" },
            { { "/" }, "nope", "/", "attribute" },
            { { "/Missing" }, "nope", "/Missing", "prim" },
            { { "/B", "/A" }, "gain", "/B", "attribute" },
            { { "/A", "/Missing", "/B" }, "gain", "/Missing", "prim" },
        };
        for (const auto& [paths, attribute, first, missing] : cases)
        {
            CAPTURE(first);
            CAPTURE(attribute);
            for (const bool stamped : { false, true })
            {
                CAPTURE(stamped);
                std::vector<interfaces::Timestamp> timestamps;
                const auto read = readStage(
                    *simulation, interfaces::Query(paths), attribute, std::nullopt, stamped ? &timestamps : nullptr);
                REQUIRE_FALSE(read);
                CHECK_EQ(read.getError().code, interfaces::StatusCode::eInvalidArgument);
                CHECK(read.getError().details ==
                      interfaces::StatusDetails{ { "absent", missing }, { "attribute", attribute }, { "path", first } });
                CHECK_NE(
                    read.getError().message.find("No value for attribute '" + attribute + "' at path '" + first + "'"),
                    std::string::npos);
            }
        }
    }

    TEST_CASE("World State serves what a simulation published as the simulation reads it, at every time, across growth")
    {
        const auto stageId = ovstage::createSimulationStage();
        for (const auto* prim : { "/World", "/World/A", "/World/B" })
        {
            ovstage::definePrim(stageId, prim, "Xform");
        }
        const std::shared_ptr<runtime::Simulation> simulation(new runtime::Simulation(stageId, 60s, 15s),
                                                              [stageId](runtime::Simulation* closing)
                                                              {
                                                                  delete closing;
                                                                  ovstage::closeStage(stageId);
                                                              });
        REQUIRE(simulation->create());
        const interfaces::Query root(std::string("/__sp"));
        const interfaces::Query both(std::vector<std::string>{ "/World/A", "/World/B" });
        const std::vector<std::string> attributes{ "mass", "size", "custom:vector", "custom:a", "custom:late" };
        // Explicit lists in and out of stage order, with a repeated prim, and filters, which select in stage order.
        interfaces::Query holders;
        holders.has("custom:a");
        const std::vector<interfaces::Query> selections{
            both, interfaces::Query(std::vector<std::string>{ "/World/B", "/World/A" }),
            interfaces::Query(std::vector<std::string>{ "/World/B", "/World/A", "/World/B" }),
            interfaces::Query(std::string("/World/A")), holders
        };
        interfaces::Query massive;
        massive.has("mass");
        std::vector<interfaces::Query> tableSelections = selections;
        tableSelections.push_back(massive);
        // What World State reads, read by read, which the test compares with what the simulation itself read of this
        // run, frozen in world_state_serves.txt of the test resources.
        std::string publishedText;
        // Before the first start, no mapping is recorded, so neither reads /__sp or any time.
        for (const auto* attribute : { "__sp:timeZeroOrdinal", "__sp:roleCount" })
        {
            const auto progression = ovstage::readProgression(stageId, root, attribute, std::nullopt);
            REQUIRE(progression);
            publishedText += std::string("created progression ") + attribute + ": " + readText(*progression, {}) + "\n";
        }
        // The owner's values at time zero, a native participant's direct write of /B's mass at 10, a host-driven
        // participant's output on /A every step, and one attached later, which grows the mapping, on /B.
        REQUIRE(writeStage(*simulation, both, "mass",
                           interfaces::Values(isaacsim::common::array::Array(std::vector<double>{ 1.0, 1.0 }))));
        REQUIRE(writeStage(*simulation, both, "custom:vector",
                           interfaces::Values(isaacsim::common::array::Array(
                               std::vector<std::vector<double>>{ { 1.0, 2.0, 3.0 }, { 4.0, 5.0, 6.0 } }))));
        REQUIRE(writeStage(*simulation, interfaces::Query("/World/A"), "size",
                           interfaces::Values(isaacsim::common::array::Array(std::vector<double>{ 3.0 }))));
        REQUIRE(simulation->attachParticipant("writer", std::make_shared<DirectWriter>(), 1));
        const auto attached = simulation->attachParticipant("a", std::make_shared<TimeWriter>("/World/A", "custom:a"), 2);
        REQUIRE_MESSAGE(attached.hasValue(), (attached ? std::string() : attached.getError().message));
        REQUIRE(simulation->stepTo(30));
        for (const auto* attribute : { "__sp:timeZeroOrdinal", "__sp:roleCount" })
        {
            const auto progression = ovstage::readProgression(stageId, root, attribute, std::nullopt);
            REQUIRE(progression);
            publishedText += std::string("started progression ") + attribute + ": " + readText(*progression, {}) + "\n";
        }
        const auto late =
            simulation->attachParticipant("late", std::make_shared<TimeWriter>("/World/B", "custom:late"), 3);
        REQUIRE_MESSAGE(late.hasValue(), (late ? std::string() : late.getError().message));
        REQUIRE(simulation->stepTo(60));
        // Growth leaves the protocol-facing mapping as the first start fixed it, as the "grown" progression lines show.

        size_t served = 0;
        size_t tables = 0;
        const auto compare = [&](const std::string& phase, interfaces::Timestamp from, interfaces::Timestamp to)
        {
            for (const auto* attribute : { "__sp:timeZeroOrdinal", "__sp:roleCount" })
            {
                CAPTURE(attribute);
                const auto progression = ovstage::readProgression(stageId, root, attribute, std::nullopt);
                REQUIRE(progression);
                publishedText += phase + " progression " + attribute + ": " + readText(*progression, {}) + "\n";
            }
            const auto access = ovstage::lookupRunAccess(stageId).access;
            REQUIRE(access);
            const auto lease = access->acquire();
            REQUIRE(lease);
            std::vector<std::optional<interfaces::Timestamp>> times{ std::nullopt };
            for (interfaces::Timestamp time = from; time <= to; time += 5)
            {
                times.emplace_back(time);
            }
            for (const auto& time : times)
            {
                CAPTURE(time.value_or(-1));
                for (const auto& attribute : attributes)
                {
                    CAPTURE(attribute);
                    for (const auto& paths : selections)
                    {
                        std::vector<interfaces::Timestamp> timestamps;
                        const auto published = ovstage::readPublished(stageId, paths, attribute, time, &timestamps);
                        publishedText += phase + " read selection " + std::to_string(&paths - selections.data()) + " " +
                                         attribute + " at " + (time ? std::to_string(*time) : std::string("latest")) +
                                         ": " + readText(published, timestamps) + "\n";
                        served += published ? 1 : 0;
                    }
                }
                // Tables of every attribute, and of each alone, which a value newer than the time refuses less often.
                std::vector<std::vector<std::string>> requests{ attributes };
                for (const auto& attribute : attributes)
                {
                    requests.push_back({ attribute });
                }
                for (const auto& paths : tableSelections)
                {
                    for (const auto& request : requests)
                    {
                        const auto table = ovstage::readPublishedAttributes(stageId, paths, request, time);
                        std::string key =
                            phase + " table selection " + std::to_string(&paths - tableSelections.data()) + " of";
                        for (const auto& name : request)
                        {
                            key += " " + name;
                        }
                        publishedText += key + " at " + (time ? std::to_string(*time) : std::string("latest")) + ": " +
                                         tableText(table) + "\n";
                        tables += table ? 1 : 0;
                    }
                }
            }
        };
        compare("grown", 0, 70);
        // The latest state is always read, so the comparison is never of refusals alone.
        CHECK(served > 0);
        CHECK(tables > 0);
        served = tables = 0;
        // Long after, when the stage no longer tells which prims the native writer changed, and early values are no
        // longer retained.
        REQUIRE(simulation->stepTo(400));
        compare("later early", 0, 70);
        compare("later", 340, 410);
        CHECK(served > 0);
        CHECK(tables > 0);
        if (const char* record = std::getenv("ISAACSIM_RECORD_SIMULATION_GOLDENS"))
        {
            const auto path = (std::filesystem::path(record) / "world_state_serves.txt").string();
            std::ofstream file(path, std::ios::binary);
            REQUIRE_MESSAGE(file.is_open(), "cannot write " << path);
            file << publishedText;
            file.close();
            REQUIRE_MESSAGE(!file.fail(), "cannot write " << path);
            MESSAGE("recorded " << path);
        }
        else
        {
            const auto path =
                isaacsim::common::test::resolveResourcePath("isaacsim.simulation", "world_state_serves.txt");
            std::ifstream file(path, std::ios::binary);
            std::string golden((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
            // A checkout may convert the file's line ends.
            golden.erase(std::remove(golden.begin(), golden.end(), '\r'), golden.end());
            const auto lines = [](const std::string& text)
            {
                std::vector<std::string> split;
                std::istringstream stream(text);
                for (std::string line; std::getline(stream, line);)
                {
                    split.push_back(line);
                }
                return split;
            };
            const auto expected = lines(golden);
            const auto actual = lines(publishedText);
            for (size_t index = 0; index < std::min(expected.size(), actual.size()); ++index)
            {
                CAPTURE(index + 1);
                REQUIRE_EQ(actual[index], expected[index]);
            }
            REQUIRE_EQ(actual.size(), expected.size());
        }
        REQUIRE(simulation->close());
    }

    TEST_CASE("A start populates the stage with the population a native participant names before it initializes")
    {
        ImportedStage stage;
        // Registered after the import, so the stage does not hold it yet.
        const ovstage_population_desc_t nothing{};
        ovstage::registerPopulation("simulation-test-population", &nothing, 1);
        const auto floor = stage.floor();
        stage.simulation = runtime::makeSimulation(stage.id).getValue();
        REQUIRE(stage.simulation->create());
        auto reader = std::make_shared<PopulationReader>("Simulation-Test-Population");
        REQUIRE(stage.simulation->attachParticipant("reader", reader, 1));
        const auto stepped = stage.simulation->stepTo(1);
        ovstage::unregisterPopulation("simulation-test-population");
        REQUIRE(stepped);
        CHECK(ovstage::getAppliedPopulations(stage.id) == std::vector<std::string>{ "simulation-test-population" });
        // The population sealed one ordinal, which initialization reads at.
        REQUIRE(reader->inputOrdinal);
        CHECK(*reader->inputOrdinal == floor + 1);
    }

    TEST_CASE("A start fails, attributed to the participant, when its population cannot be applied")
    {
        // Nothing is registered under the name, or another user holds the stage exclusively.
        for (const bool exclusive : { false, true })
        {
            CAPTURE(exclusive);
            ImportedStage stage;
            const ovstage_population_desc_t nothing{};
            if (exclusive)
            {
                ovstage::registerPopulation("simulation-test-population", &nothing, 1);
            }
            auto holder = ovstage::WorldState::create(stage.id);
            REQUIRE(holder);
            if (exclusive)
            {
                REQUIRE(holder.getValue()->beginExclusiveUse());
            }
            stage.simulation = runtime::makeSimulation(stage.id).getValue();
            REQUIRE(stage.simulation->create());
            auto reader = std::make_shared<PopulationReader>("simulation-test-population");
            REQUIRE(stage.simulation->attachParticipant("reader", reader, 1));
            const auto stepped = stage.simulation->stepTo(1);
            ovstage::unregisterPopulation("simulation-test-population");
            REQUIRE_FALSE(stepped);
            CHECK(stepped.getError().code ==
                  (exclusive ? interfaces::StatusCode::ePreconditionFailed : interfaces::StatusCode::eNotFound));
            CHECK(std::get<std::string>(stepped.getError().details.at("participant")) == "reader");
            CHECK_FALSE(reader->inputOrdinal);
            CHECK(ovstage::getAppliedPopulations(stage.id).empty());
            if (exclusive)
            {
                holder.getValue()->endExclusiveUse();
            }
        }
    }

    TEST_CASE("Host driven views publish prim edits and acknowledge while paused")
    {
        auto simulation = makeTestSimulation();
        auto editor = std::make_shared<ViewEditor>();
        auto published = editor->published.get_future();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("editor", editor, 1));
        REQUIRE(simulation->step(1ns));
        REQUIRE(published.wait_for(5s) == std::future_status::ready);
        CHECK(editor->stepRejected);
        REQUIRE(readStage(*simulation, interfaces::Query("/Copy"), "usd-prim-type"));
        auto retained = editor->view;
        CHECK_FALSE(retained->removePrim("/Copy"));
        REQUIRE(simulation->step(10ns));
        const auto removed = readStage(*simulation, interfaces::Query("/Copy"), "usd-prim-type");
        REQUIRE_FALSE(removed);
        CHECK(removed.getError().code == interfaces::StatusCode::eInvalidArgument);
        REQUIRE(simulation->close());
        CHECK(editor->closed);
        CHECK_FALSE(retained->read("/Output", "usd-prim-type"));
    }

    TEST_CASE("Common view interface stages data and subtree edits")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("editor", false, 1));
        auto result =
            simulation->bindView(interfaces::SimulationViewContext{ "editor", interfaces::RationalRate{ 60, 1 } });
        REQUIRE(result);
        std::shared_ptr<interfaces::ISimulationView> view = result.getValue();
        // Python binds a simulation with ISimulation, and a view with IContext, as its base and converts without a
        // pointer adjustment.
        CHECK_UNARY(static_cast<const void*>(static_cast<interfaces::ISimulation*>(simulation.get())) ==
                    static_cast<const void*>(simulation.get()));
        CHECK_UNARY(static_cast<const void*>(static_cast<interfaces::IContext*>(result.getValue().get())) ==
                    static_cast<const void*>(result.getValue().get()));
        REQUIRE(simulation->play());
        REQUIRE(view->step().getValue());
        CHECK(view->getCurrentTime() == 0);
        REQUIRE(view->write("/Output", "label", interfaces::Values("source"), interfaces::WriteOptions{}));
        REQUIRE(view->clonePrim("/Output", { "/Copy" }));
        CHECK_FALSE(view->read("/Copy", "usd-prim-type"));
        REQUIRE(view->step(interfaces::Duration(10)).getValue());
        CHECK(view->getCurrentTime() == 10);
        REQUIRE(view->read("/Copy", "label"));
        CHECK(view->write(
                      "/Copy", "label", interfaces::Values("bad"), interfaces::WriteOptions{ interfaces::Duration(-1) })
                  .getError()
                  .code == interfaces::StatusCode::eInvalidArgument);
        CHECK(view->write(
                      "/Copy", "label", interfaces::Values("late"), interfaces::WriteOptions{ interfaces::Duration(1) })
                  .getError()
                  .code == interfaces::StatusCode::eNotSupported);
        CHECK(view->definePrim("/New", "Xform").getError().code == interfaces::StatusCode::eNotSupported);
        REQUIRE(view->removePrim("/Copy"));
        REQUIRE(view->read("/Copy", "label"));
        REQUIRE(view->step().getValue());
        CHECK_FALSE(view->read("/Copy", "label"));
        REQUIRE(view->read("/Output", "label"));
        REQUIRE(simulation->close());
        CHECK(view->removePrim("/Output").getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(view->clonePrim("/Output", { "/Copy" }).getError().code == interfaces::StatusCode::ePreconditionFailed);
    }

    TEST_CASE(
        "Body poses a participant publishes through a simulation become the host stage's transform journal, with "
        "or without the stage input record")
    {
        namespace journal = isaacsim::common::ovstage;
        ImportedStage stage;
        ovstage::definePrim(stage.id, "/Output", "Xform");
        bool recordStageInputs = true;
        SUBCASE("Record stage inputs")
        {
            recordStageInputs = true;
        }
        SUBCASE("Skip stage input recording")
        {
            recordStageInputs = false;
        }
        auto created = runtime::makeSimulation(stage.id, 60s, 15s, recordStageInputs);
        REQUIRE(created);
        stage.simulation = std::move(created).getValue();
        const auto& simulation = stage.simulation;
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("bodies", false, 1));
        auto result =
            simulation->bindView(interfaces::SimulationViewContext{ "bodies", interfaces::RationalRate{ 60, 1 } });
        REQUIRE(result);
        auto view = result.getValue();
        REQUIRE(simulation->play());
        REQUIRE(view->step().getValue());
        interfaces::Values reset(
            isaacsim::common::array::Array(std::vector<uint8_t>{ 1 }, isaacsim::common::array::Dtype::Bool()));
        reset.setTypeName("bool");
        interfaces::Values pose(
            isaacsim::common::array::Array(std::vector<double>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 4, 5, 6, 1 })
                .reshape(isaacsim::common::array::Shape{ 1, 16 }));
        pose.setTypeName("matrix4d");
        REQUIRE(view->write("/Output", "omni:resetXformStack", reset, interfaces::WriteOptions{}));
        REQUIRE(view->write("/Output", "omni:xform", pose, interfaces::WriteOptions{}));
        REQUIRE(view->step(interfaces::Duration(10)).getValue());

        auto read = readStage(*simulation, interfaces::Query(std::string(journal::g_kTransformJournalPrimPath)),
                              journal::g_kTransformJournalAttribute);
        REQUIRE(read);
        const auto bytes = std::get<isaacsim::common::array::Array>(read.getValue().getStorage()).flatten();
        REQUIRE(bytes.nbytes() == sizeof(journal::TransformJournalHeader) + sizeof(journal::TransformJournalEntry));
        journal::TransformJournalHeader header{};
        journal::TransformJournalEntry entry{};
        const auto* data = static_cast<const uint8_t*>(bytes.data());
        std::memcpy(&header, data, sizeof(header));
        std::memcpy(&entry, data + sizeof(header), sizeof(entry));
        CHECK(header.magic == journal::g_kTransformJournalMagic);
        CHECK(header.entryCount == 1);
        CHECK(header.baseOrdinal < header.ordinal);
        CHECK(entry.worldMatrix[12] == 4);
        CHECK(entry.worldMatrix[14] == 6);
        const auto record =
            readStage(*simulation, interfaces::Query(std::string(journal::g_kStageInputWatermarksPrimPath)),
                      journal::g_kStageInputWatermarksAttribute);
        CHECK(static_cast<bool>(record) == recordStageInputs);
        REQUIRE(simulation->close());
    }

    TEST_CASE("Local orchestration pauses between activations and resumes without cadence drift")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("component", false, 1));
        auto view = simulation->bindView(
            interfaces::SimulationViewContext{ "component", isaacsim::common::interfaces::RationalRate{ 60, 1 } });
        REQUIRE(view);
        auto worker = std::async(std::launch::async,
                                 [&]
                                 {
                                     std::vector<interfaces::Timestamp> times;
                                     for (;;)
                                     {
                                         auto active = view.getValue()->step();
                                         if (!active || !active.getValue())
                                         {
                                             break;
                                         }
                                         times.push_back(view.getValue()->getCurrentTime());
                                     }
                                     return times;
                                 });
        CHECK(simulation->step(25ms));
        CHECK(simulation->getState() == interfaces::SimulationState::ePaused);
        CHECK(simulation->getCurrentTime() == 25'000'000);
        CHECK(simulation->step(15ms));
        CHECK(simulation->getCurrentTime() == 40'000'000);
        simulation->stop();
        CHECK(worker.get() == std::vector<interfaces::Timestamp>{ 0, 16'666'667, 33'333'333 });
        CHECK_FALSE(view.getValue()->step().getValue());
    }

    TEST_CASE("Waiting for a run change wakes on a start, a pause at a target and a stop, not on steps")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("component", false, 1));
        auto view = simulation->bindView(
            interfaces::SimulationViewContext{ "component", isaacsim::common::interfaces::RationalRate{ 60, 1 } });
        REQUIRE(view);
        // The participant steps only once the test lets it, so the run is seen running before it reaches a target.
        std::promise<void> stepping;
        auto steppingAllowed = stepping.get_future().share();
        auto worker = std::async(std::launch::async,
                                 [&, steppingAllowed]
                                 {
                                     steppingAllowed.wait();
                                     for (auto active = view.getValue()->step(); active && active.getValue();
                                          active = view.getValue()->step())
                                     {
                                     }
                                 });
        // Destroyed before the worker's future, so a failed check releases and stops the worker before it is waited
        // for.
        bool released = false;
        const auto releaseStepping = [&]
        {
            if (!released)
            {
                released = true;
                stepping.set_value();
            }
        };
        const struct ReleaseOnExit
        {
            const std::function<void()> release;
            runtime::Simulation& simulation;
            ~ReleaseOnExit()
            {
                release();
                simulation.stop();
            }
        } releaseWorker{ releaseStepping, *simulation };
        const auto elapsedSince = [](std::chrono::steady_clock::time_point start)
        { return std::chrono::steady_clock::now() - start; };

        // Nothing moves a paused run: the wait ends at its timeout with the run unchanged.
        const auto paused = simulation->inspectTiming().getValue();
        auto started = std::chrono::steady_clock::now();
        const auto unchanged = simulation->waitForRunChange(paused, 50ms);
        REQUIRE(unchanged);
        CHECK_FALSE(interfaces::isRunChange(paused, unchanged.getValue()));
        CHECK(elapsedSince(started) >= 40ms);

        // A wait in progress wakes on the start of a bounded run, then on its pause at the target.
        auto waiting = std::async(std::launch::async, [&] { return simulation->waitForRunChange(paused, 10s); });
        CHECK(waiting.wait_for(20ms) == std::future_status::timeout);
        REQUIRE(simulation->runUntil(100'000'000));
        REQUIRE(waiting.wait_for(5s) == std::future_status::ready);
        auto seen = waiting.get();
        REQUIRE(seen);
        REQUIRE(seen.getValue().state == interfaces::SimulationState::eRunning);
        // Reaching the target wakes the wait; it does not sleep out its timeout.
        auto reaching =
            std::async(std::launch::async, [&] { return simulation->waitForRunChange(seen.getValue(), 10s); });
        CHECK(reaching.wait_for(20ms) == std::future_status::timeout);
        releaseStepping();
        REQUIRE(reaching.wait_for(5s) == std::future_status::ready);
        // A new name, as MSVC cannot assign a Result of SimulationTiming.
        const auto reached = reaching.get();
        REQUIRE(reached);
        CHECK(reached.getValue().state == interfaces::SimulationState::ePaused);
        CHECK(reached.getValue().currentTime == 100'000'000);

        // A continuous run steps on, yet the wait sleeps through its steps until a stop.
        REQUIRE(simulation->play());
        const auto running = simulation->inspectTiming().getValue();
        REQUIRE(running.state == interfaces::SimulationState::eRunning);
        started = std::chrono::steady_clock::now();
        const auto stepped = simulation->waitForRunChange(running, 100ms);
        REQUIRE(stepped);
        CHECK(elapsedSince(started) >= 90ms);
        CHECK(stepped.getValue().state == interfaces::SimulationState::eRunning);
        CHECK(stepped.getValue().currentTime > running.currentTime);
        // An observation the run already left ends the wait at once.
        started = std::chrono::steady_clock::now();
        const auto stale = simulation->waitForRunChange(paused, 10s);
        REQUIRE(stale);
        CHECK(elapsedSince(started) < 5s);
        CHECK(stale.getValue().state == interfaces::SimulationState::eRunning);
        // A stop wakes a wait in progress.
        auto stopping = std::async(std::launch::async, [&] { return simulation->waitForRunChange(running, 10s); });
        CHECK(stopping.wait_for(20ms) == std::future_status::timeout);
        simulation->stop();
        REQUIRE(stopping.wait_for(5s) == std::future_status::ready);
        CHECK(stopping.get().getValue().state == interfaces::SimulationState::eCompleted);
        worker.get();
    }

    TEST_CASE("Waiting for a run change wakes on creation and a failure, and waits as long as it is asked to")
    {
        auto simulation = makeTestSimulation();
        // A wait as long as the clock allows does not end at once; creation wakes it.
        const auto created = simulation->inspectTiming().getValue();
        REQUIRE(created.state == interfaces::SimulationState::eCreated);
        auto creating = std::async(
            std::launch::async, [&] { return simulation->waitForRunChange(created, interfaces::Duration::max()); });
        CHECK(creating.wait_for(50ms) == std::future_status::timeout);
        REQUIRE(simulation->create());
        REQUIRE(creating.wait_for(5s) == std::future_status::ready);
        CHECK(creating.get().getValue().state == interfaces::SimulationState::ePaused);

        // A failure wakes a wait in progress.
        const auto paused = simulation->inspectTiming().getValue();
        auto failing = std::async(std::launch::async, [&] { return simulation->waitForRunChange(paused, 10s); });
        CHECK(failing.wait_for(20ms) == std::future_status::timeout);
        simulation->fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "broke", {} });
        REQUIRE(failing.wait_for(5s) == std::future_status::ready);
        const auto failed = failing.get();
        REQUIRE(failed);
        CHECK(failed.getValue().state == interfaces::SimulationState::eFailed);
        CHECK(failed.getValue().failure);
    }

    TEST_CASE("A running simulation pauses, and its run target can be extended, pulled in or removed")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("component", false, 1));
        auto view = simulation->bindView(
            interfaces::SimulationViewContext{ "component", isaacsim::common::interfaces::RationalRate{ 60, 1 } });
        REQUIRE(view);
        auto worker = std::async(std::launch::async,
                                 [&]
                                 {
                                     for (auto active = view.getValue()->step(); active && active.getValue();
                                          active = view.getValue()->step())
                                     {
                                     }
                                 });
        // Declared after the worker, so a failed check stops the run before the worker's future waits for it.
        struct StopOnExit
        {
            runtime::Simulation& simulation;
            ~StopOnExit()
            {
                simulation.stop();
            }
        } stopOnExit{ *simulation };
        const auto waitFor = [](const auto& condition)
        {
            const auto deadline = std::chrono::steady_clock::now() + 10s;
            while (!condition() && std::chrono::steady_clock::now() < deadline)
            {
                std::this_thread::sleep_for(1ms);
            }
            return condition();
        };
        const auto paused = [&] { return simulation->getState() == interfaces::SimulationState::ePaused; };

        // Pausing a continuous run stops it at the time step its sealed output has reached, and it stays there.
        REQUIRE(simulation->play());
        REQUIRE(waitFor([&] { return simulation->getCurrentTime() >= 50'000'000; }));
        REQUIRE(simulation->pause());
        REQUIRE(waitFor(paused));
        const auto heldAt = simulation->getCurrentTime();
        CHECK_FALSE(simulation->inspectTiming().getValue().activeTarget);
        // Only a bounded wait can show the run stays; it ends early if the run moves on.
        const auto held = simulation->waitForRunChange(simulation->inspectTiming().getValue(), 20ms);
        REQUIRE(held);
        CHECK(held.getValue().state == interfaces::SimulationState::ePaused);
        CHECK(held.getValue().currentTime == heldAt);
        CHECK(simulation->pause());

        // While paused, a run target starts a bounded run; one at or before the current time is refused.
        CHECK(simulation->runUntil(heldAt).getError().code == interfaces::StatusCode::eInvalidArgument);
        const auto bounded = simulation->runUntil(heldAt + 100'000'000);
        REQUIRE(bounded);
        CHECK(bounded.getValue() == std::optional<interfaces::Timestamp>(heldAt + 100'000'000));
        REQUIRE(waitFor(paused));
        CHECK(simulation->getCurrentTime() == heldAt + 100'000'000);

        // A running continuous run becomes bounded, then continuous again.
        REQUIRE(simulation->play());
        const auto far = simulation->getCurrentTime() + 1'000'000'000'000;
        REQUIRE(simulation->runUntil(far).getValue() == std::optional<interfaces::Timestamp>(far));
        CHECK(simulation->inspectTiming().getValue().activeTarget == std::optional<interfaces::Timestamp>(far));
        REQUIRE(simulation->runUntil(std::nullopt).getValue() == std::nullopt);
        CHECK_FALSE(simulation->inspectTiming().getValue().activeTarget);

        // A target already behind the run is raised to the earliest time it can stop at.
        const auto pulled = simulation->runUntil(0);
        REQUIRE(pulled);
        REQUIRE(pulled.getValue());
        CHECK(*pulled.getValue() >= heldAt + 100'000'000);
        REQUIRE(waitFor(paused));
        CHECK(simulation->getCurrentTime() == *pulled.getValue());

        // A bounded run waiting for a later target completes when the run pauses before it.
        std::promise<interfaces::Result<void>> outcome;
        auto completed = outcome.get_future();
        const auto distant = simulation->getCurrentTime() + 1'000'000'000'000;
        auto handle = simulation->stepToAsync(
            distant, [&](interfaces::Result<void> result) { outcome.set_value(std::move(result)); });
        REQUIRE(handle);
        REQUIRE(simulation->pause());
        REQUIRE(completed.wait_for(10s) == std::future_status::ready);
        CHECK(completed.get());
        CHECK(simulation->getCurrentTime() < distant);

        // A stopped simulation can neither pause nor run.
        simulation->stop();
        worker.get();
        CHECK(simulation->pause().getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK_FALSE(simulation->runUntil(std::nullopt));
    }

    TEST_CASE("run until and pause refuse a simulation that cannot run as stepping does")
    {
        // Not created yet.
        auto uncreated = makeTestSimulation();
        CHECK(uncreated->runUntil(100).getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(uncreated->pause().getError().code == interfaces::StatusCode::ePreconditionFailed);

        // Created without participants, for a target in the future or the past alike.
        auto empty = makeTestSimulation();
        REQUIRE(empty->create());
        for (const interfaces::Timestamp target : { 100, 0 })
        {
            const auto ran = empty->runUntil(target);
            REQUIRE_FALSE(ran);
            CHECK(ran.getError().code == interfaces::StatusCode::ePreconditionFailed);
            CHECK(ran.getError().message == empty->stepTo(100).getError().message);
        }

        // Failed: the retained failure, as stepping returns it.
        auto failed = makeTestSimulation();
        REQUIRE(failed->create());
        REQUIRE(failed->attachParticipant("component", false, 1));
        failed->fail(interfaces::Status{ interfaces::StatusCode::eDataLoss, "lost", {} });
        CHECK(failed->runUntil(100).getError().message == "lost");
        CHECK(failed->runUntil(0).getError().message == "lost");
        CHECK(failed->pause().getError().message == "lost");
    }

    TEST_CASE("Reactive idle and feedback use writes rather than completion")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("reactive", true, 1, { "reactive" }));
        auto view = simulation->bindView(interfaces::SimulationViewContext{ "reactive" });
        REQUIRE(view);
        bool feedback = false;
        SUBCASE("NoOutput remains idle after initial activation")
        {
        }
        SUBCASE("Several writes in one activation coalesce across feedback")
        {
            feedback = true;
        }
        auto worker =
            std::async(std::launch::async,
                       [&]
                       {
                           std::vector<interfaces::Timestamp> times;
                           for (;;)
                           {
                               auto active = view.getValue()->step();
                               if (!active || !active.getValue())
                               {
                                   break;
                               }
                               times.push_back(view.getValue()->getCurrentTime());
                               if (feedback)
                               {
                                   // Two writes in one activation trigger one feedback activation.
                                   CHECK(view.getValue()->write(std::string("/Output"), "a", scalar(1)).hasValue());
                                   CHECK(view.getValue()->write(std::string("/Output"), "b", scalar(2)).hasValue());
                               }
                           }
                           return times;
                       });
        CHECK(simulation->step(5ns));
        simulation->stop();
        CHECK(worker.get() == (feedback ? std::vector<interfaces::Timestamp>{ 0, 1, 2, 3, 4, 5 } :
                                          std::vector<interfaces::Timestamp>{ 0 }));
    }

    TEST_CASE("Invalid reactive deadlines preserve the current activation and its publication")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("reactive", true, 1, { "reactive" }));
        auto view = simulation->bindView(interfaces::SimulationViewContext{ "reactive" });
        REQUIRE(view);
        auto& reactive = *view.getValue();
        auto worker = std::async(
            std::launch::async,
            [&]
            {
                std::vector<interfaces::Timestamp> times;
                // Stop on an unexpected result so the bounded caller returns instead of waiting for a timeout.
                const auto activated = [&](const interfaces::Result<bool>& result)
                {
                    CHECK(result.hasValue());
                    if (result.hasValue() && result.getValue())
                    {
                        times.push_back(reactive.getCurrentTime());
                        return true;
                    }
                    FAIL_CHECK("Expected an activation");
                    simulation->stop();
                    return false;
                };
                if (!activated(reactive.step()))
                {
                    return times;
                }
                CHECK(reactive.write(std::string("/Output"), "value", scalar(0)).hasValue());
                // Fits a timestamp, but not the ordinal mapping; rejection must not complete the activation.
                for (int attempt = 0; attempt < 2; ++attempt)
                {
                    auto rejected = reactive.step(interfaces::Duration(std::numeric_limits<int64_t>::max() - 1));
                    CHECK_FALSE(rejected.hasValue());
                    if (!rejected.hasValue())
                    {
                        CHECK(rejected.getError().code == interfaces::StatusCode::eInvalidArgument);
                    }
                    CHECK(reactive.getCurrentTime() == 0);
                    // The activation is still current, so it can write again; its writes coalesce.
                    CHECK(
                        reactive.write(std::string("/Output"), "attempt" + std::to_string(attempt), scalar(1)).hasValue());
                }
                for (int activation = 0; activation < 2; ++activation)
                {
                    if (!activated(reactive.step(10ns)))
                    {
                        return times;
                    }
                }
                auto stopped = reactive.step();
                CHECK(stopped.hasValue());
                if (stopped.hasValue())
                {
                    CHECK_FALSE(stopped.getValue());
                }
                return times;
            });
        CHECK(simulation->step(20ns));
        CHECK(simulation->getCurrentTime() == 20);
        simulation->stop();
        // The retained publication triggers time 1 once; the corrected deadline then activates at 11.
        CHECK(worker.get() == std::vector<interfaces::Timestamp>{ 0, 1, 11 });
    }

    TEST_CASE("Views supply their cadence after execution starts")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("component", false, 1));
        auto started = std::async(std::launch::async, [&] { return simulation->step(40ms); });
        // Wait for start acceptance, without waiting for the missing participant's progress.
        const auto deadline = std::chrono::steady_clock::now() + 5s;
        while (simulation->getState() == interfaces::SimulationState::ePaused &&
               std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::yield();
        }
        CHECK(simulation->getState() == interfaces::SimulationState::eRunning);
        CHECK_FALSE(simulation->attachParticipant("late", false, 2));
        CHECK_FALSE(simulation->bindView(
            interfaces::SimulationViewContext{ "unknown", isaacsim::common::interfaces::RationalRate{ 60, 1 } }));
        auto view = simulation->bindView(
            interfaces::SimulationViewContext{ "component", isaacsim::common::interfaces::RationalRate{ 60, 1 } });
        REQUIRE(view);
        CHECK_FALSE(simulation->bindView(
            interfaces::SimulationViewContext{ "component", isaacsim::common::interfaces::RationalRate{ 60, 1 } }));
        auto worker = std::async(std::launch::async,
                                 [&]
                                 {
                                     std::vector<interfaces::Timestamp> times;
                                     while (true)
                                     {
                                         auto active = view.getValue()->step();
                                         if (!active || !active.getValue())
                                         {
                                             return times;
                                         }
                                         times.push_back(view.getValue()->getCurrentTime());
                                     }
                                 });
        CHECK(started.get());
        simulation->stop();
        CHECK(worker.get() == std::vector<interfaces::Timestamp>{ 0, 16'666'667, 33'333'333 });
    }

    TEST_CASE("An unbound attachment waits for startup, times out, or is stopped")
    {
        auto simulation = makeTestSimulation(50ms);
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("missing", false, 1));
        SUBCASE("Startup timeout identifies the missing participant")
        {
            auto result = simulation->step(1ns);
            REQUIRE_FALSE(result);
            CHECK(result.getError().code == interfaces::StatusCode::eTimeout);
            CHECK(result.getError().message.find("missing") != std::string::npos);
            CHECK(simulation->getState() == interfaces::SimulationState::eFailed);
        }
        SUBCASE("Stop releases a startup wait")
        {
            REQUIRE(simulation->play());
            simulation->stop();
            CHECK(simulation->getState() == interfaces::SimulationState::eCompleted);
        }
        CHECK_FALSE(simulation->bindView(
            interfaces::SimulationViewContext{ "missing", isaacsim::common::interfaces::RationalRate{ 60, 1 } }));
    }

    TEST_CASE("Waiting for the run returns once it stops or fails")
    {
        SUBCASE("A stop from another thread")
        {
            auto simulation = makeTestSimulation();
            REQUIRE(simulation->create());
            REQUIRE(simulation->attachParticipant("view", false, 1));
            REQUIRE(simulation->play());
            auto waiting = std::async(std::launch::async, [&] { return simulation->wait(); });
            CHECK(waiting.wait_for(50ms) == std::future_status::timeout);
            simulation->stop();
            REQUIRE(waiting.wait_for(5s) == std::future_status::ready);
            CHECK(waiting.get());
        }
        SUBCASE("A participant's startup timeout")
        {
            auto simulation = makeTestSimulation(50ms);
            REQUIRE(simulation->create());
            REQUIRE(simulation->attachParticipant("missing", false, 1));
            REQUIRE(simulation->play());
            auto ended = simulation->wait();
            REQUIRE_FALSE(ended);
            CHECK(ended.getError().code == interfaces::StatusCode::eTimeout);
        }
    }

    TEST_CASE("Waiting until paused returns once paused, or reports a timeout, a stop or a failure")
    {
        auto simulation = makeTestSimulation();
        // Created is not paused: the wait ends at its timeout, and a create() ends a wait in progress.
        CHECK_FALSE(simulation->waitUntilPaused(20ms).getValue());
        auto created = std::async(std::launch::async, [&] { return simulation->waitUntilPaused(10s); });
        CHECK(created.wait_for(50ms) == std::future_status::timeout);
        REQUIRE(simulation->create());
        REQUIRE(created.wait_for(10s) == std::future_status::ready);
        CHECK(created.get().getValue());
        // While paused it returns at once, whatever the timeout.
        CHECK(simulation->waitUntilPaused(0ns).getValue());
        CHECK(simulation->waitUntilPaused(-1ns).getValue());
        // An attachment that no view binds holds startup, so the run keeps running until paused.
        REQUIRE(simulation->attachParticipant("view", false, 1));
        REQUIRE(simulation->play());
        CHECK_FALSE(simulation->waitUntilPaused(0ns).getValue());
        CHECK_FALSE(simulation->waitUntilPaused(-1ns).getValue());
        CHECK_FALSE(simulation->waitUntilPaused(20ms).getValue());
        auto waiting = std::async(std::launch::async, [&] { return simulation->waitUntilPaused(10s); });
        CHECK(waiting.wait_for(50ms) == std::future_status::timeout);
        REQUIRE(simulation->pause());
        REQUIRE(waiting.wait_for(10s) == std::future_status::ready);
        CHECK(waiting.get().getValue());

        SUBCASE("A stop ends a wait without a pause")
        {
            REQUIRE(simulation->play());
            auto stopped = std::async(std::launch::async, [&] { return simulation->waitUntilPaused(10s); });
            CHECK(stopped.wait_for(50ms) == std::future_status::timeout);
            simulation->stop();
            REQUIRE(stopped.wait_for(10s) == std::future_status::ready);
            CHECK_FALSE(stopped.get().getValue());
            CHECK_FALSE(simulation->waitUntilPaused(0ns).getValue());
        }
        SUBCASE("A close ends a wait without a pause")
        {
            REQUIRE(simulation->play());
            auto closed = std::async(std::launch::async, [&] { return simulation->waitUntilPaused(10s); });
            CHECK(closed.wait_for(50ms) == std::future_status::timeout);
            REQUIRE(simulation->close());
            REQUIRE(closed.wait_for(10s) == std::future_status::ready);
            CHECK_FALSE(closed.get().getValue());
        }
        SUBCASE("A failure ends a wait with the failure")
        {
            REQUIRE(simulation->play());
            auto failed = std::async(std::launch::async, [&] { return simulation->waitUntilPaused(10s); });
            CHECK(failed.wait_for(50ms) == std::future_status::timeout);
            simulation->fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "broke", {} });
            REQUIRE(failed.wait_for(10s) == std::future_status::ready);
            const auto result = failed.get();
            REQUIRE_FALSE(result);
            CHECK(result.getError().message == "broke");
        }
    }

    TEST_CASE("Waiting until paused waits through changes another thread makes to the run, until it pauses")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        // An attachment that no view binds holds startup, so the run keeps running until paused.
        REQUIRE(simulation->attachParticipant("view", false, 1));
        REQUIRE(simulation->play());
        auto waiting = std::async(std::launch::async, [&] { return simulation->waitUntilPaused(10s); });
        CHECK(waiting.wait_for(50ms) == std::future_status::timeout);
        // A target the held run cannot reach, then none, change the run without pausing it.
        REQUIRE(simulation->runUntil(1'000'000'000));
        CHECK(waiting.wait_for(50ms) == std::future_status::timeout);
        REQUIRE(simulation->runUntil(std::nullopt));
        CHECK(waiting.wait_for(50ms) == std::future_status::timeout);
        REQUIRE(simulation->pause());
        REQUIRE(waiting.wait_for(10s) == std::future_status::ready);
        CHECK(waiting.get().getValue());
    }

    TEST_CASE("Waiting until paused waits through the blocking-wait hook")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("view", false, 1));
        REQUIRE(simulation->play());
        // Removes the hook for the tests that follow, also after a failed check.
        struct RemoveHook
        {
            ~RemoveHook()
            {
                g_beforeWait = nullptr;
                ovstage::exchangeBlockingWaitHook(&waitingHook, nullptr);
            }
        } removeHook;
        REQUIRE(ovstage::exchangeBlockingWaitHook(nullptr, &waitingHook));
        // Run inside the hook, as another Python thread may run while the caller waits without its lock.
        g_beforeWait = [&] { CHECK(simulation->pause()); };
        CHECK(simulation->waitUntilPaused(2s).getValue());
        CHECK_FALSE(g_beforeWait);
    }

    TEST_CASE(
        "Waiting until paused is refused on a participant's worker, in its close() and in an application "
        "participant's activation")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        // Each subcase with participant callbacks declares one CloseOnExit after its state, so a failed check closes
        // the participant before that state goes away.
        struct CloseOnExit
        {
            runtime::Simulation& simulation;
            ~CloseOnExit()
            {
                static_cast<void>(simulation.close());
            }
        };
        SUBCASE("An application participant's thread inside its activation")
        {
            REQUIRE(simulation->attachParticipant("view", false, 1));
            auto view = simulation->bindView(
                interfaces::SimulationViewContext{ "view", isaacsim::common::interfaces::RationalRate{ 60, 1 } });
            REQUIRE(view);
            auto stepping = std::async(
                std::launch::async,
                [&]() -> std::optional<interfaces::StatusCode>
                {
                    std::optional<interfaces::StatusCode> code;
                    if (view.getValue()->step().getValue())
                    {
                        const auto waited = simulation->waitUntilPaused(10s);
                        code = waited ? std::nullopt : std::optional<interfaces::StatusCode>(waited.getError().code);
                    }
                    while (view.getValue()->step().getValue())
                    {
                    }
                    return code;
                });
            // Declared after the future, so a failed check stops the run before the future waits for the thread.
            struct StopOnExit
            {
                runtime::Simulation& simulation;
                ~StopOnExit()
                {
                    simulation.stop();
                }
            } stopOnExit{ *simulation };
            REQUIRE(simulation->step(20ms));
            simulation->stop();
            REQUIRE(stepping.wait_for(10s) == std::future_status::ready);
            CHECK(stepping.get() == interfaces::StatusCode::ePreconditionFailed);
        }
        SUBCASE("A host-driven participant's worker")
        {
            bool called = false;
            std::optional<interfaces::StatusCode> refusal;
            const CloseOnExit closeOnExit{ *simulation };
            REQUIRE(simulation->attachParticipant("timed",
                                                  std::make_shared<ExecuteCallback>(
                                                      [&]
                                                      {
                                                          if (!std::exchange(called, true))
                                                          {
                                                              const auto waited = simulation->waitUntilPaused(10s);
                                                              if (!waited)
                                                              {
                                                                  refusal = waited.getError().code;
                                                              }
                                                          }
                                                      }),
                                                  1));
            REQUIRE(simulation->step(10ns));
            CHECK(called);
            CHECK(refusal == interfaces::StatusCode::ePreconditionFailed);
        }
        SUBCASE("A participant's close()")
        {
            std::optional<interfaces::StatusCode> refusal;
            const CloseOnExit closeOnExit{ *simulation };
            REQUIRE(simulation->attachParticipant(
                "timed",
                std::make_shared<ExecuteCallback>([] {},
                                                  [&]
                                                  {
                                                      const auto waited = simulation->waitUntilPaused(10s);
                                                      if (!waited)
                                                      {
                                                          refusal = waited.getError().code;
                                                      }
                                                  }),
                1));
            REQUIRE(simulation->step(10ns));
            REQUIRE(simulation->close());
            CHECK(refusal == interfaces::StatusCode::ePreconditionFailed);
        }
    }

    TEST_CASE("Startup and unfinished activation deadlines wake the bounded caller")
    {
        // Each subcase arms only the deadline under test, so a late-scheduled worker cannot trip the other one first.
        const auto expectTimeout = [](interfaces::Duration startupTimeout, bool startWorker, const char* phase)
        {
            auto simulationOwner = makeTestSimulation(startupTimeout, 50ms);
            auto& simulation = *simulationOwner;
            REQUIRE(simulation.create());
            REQUIRE(simulation.attachParticipant("component", false, 1));
            auto view = simulation.bindView(
                interfaces::SimulationViewContext{ "component", isaacsim::common::interfaces::RationalRate{ 60, 1 } });
            REQUIRE(view);
            std::future<interfaces::Result<bool>> worker;
            if (startWorker)
            {
                worker = std::async(std::launch::async, [&] { return view.getValue()->step(); });
            }
            auto result = simulation.step(1ns);
            CHECK_FALSE(result);
            if (!result)
            {
                CHECK(result.getError().code == interfaces::StatusCode::eTimeout);
                CHECK(std::get<std::string>(result.getError().details.at("phase")) == phase);
            }
            CHECK(simulation.getState() == interfaces::SimulationState::eFailed);
            simulation.stop();
            if (worker.valid())
            {
                // The worker takes its activation, or wakes after the deadline and gets the run's timeout.
                const auto stepped = worker.get();
                CHECK((stepped ? stepped.getValue() : stepped.getError().code == interfaces::StatusCode::eTimeout));
            }
            auto after = view.getValue()->step();
            CHECK_FALSE(after);
        };
        SUBCASE("Missing worker times out startup")
        {
            expectTimeout(50ms, false, "startup");
        }
        SUBCASE("Worker that never completes times out activation")
        {
            // A generous startup allowance holds the step until the worker opens, however late it is scheduled.
            expectTimeout(30s, true, "activation");
        }
    }

    TEST_CASE("Attachment validation does not freeze configuration on a failed start")
    {
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        CHECK_FALSE(simulation->attachParticipant("reserved", false, 0));
        REQUIRE(simulation->attachParticipant("reactive", true, 1, { "missing" }));
        auto view = simulation->bindView(interfaces::SimulationViewContext{ "reactive" });
        REQUIRE(view);
        CHECK_FALSE(simulation->bindView(interfaces::SimulationViewContext{ "reactive" }));
        CHECK_FALSE(simulation->step(1ns));
        CHECK(simulation->getState() == interfaces::SimulationState::ePaused);
        REQUIRE(simulation->attachParticipant("missing", false, 2));
        simulation.reset();
        CHECK_FALSE(view.getValue()->step().getValue());
    }

    TEST_CASE("A completion that destroys the simulation still delivers another queued completion")
    {
        /** @brief Native participant on a 10 ns cadence that fails its activation at 20. */
        class FailsAtTwenty final : public interfaces::IViewParticipant
        {
        public:
            interfaces::Timestamp next = 0;

            interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView>) override
            {
                return {};
            }
            interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
            {
                return next;
            }
            interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
            {
                if (activation.time == 20)
                {
                    return interfaces::Unexpected(
                        interfaces::Status{ interfaces::StatusCode::eInternalError, "participant failed at 20" });
                }
                next = activation.time + 10;
                return false;
            }
            interfaces::Result<void> close() override
            {
                return {};
            }
        };
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("participant", std::make_shared<FailsAtTwenty>(), 1));
        std::promise<bool> firstResult;
        std::promise<void> released;
        auto release = released.get_future();
        // The first completion holds the dispatcher, then releases the last simulation reference on it. Its wait is
        // bounded so that a failed assertion below cannot leave the dispatcher parked forever.
        auto first = simulation->stepToAsync(
            10,
            [retained = simulation, &firstResult, &release](interfaces::Result<void> result) mutable
            {
                firstResult.set_value(result.hasValue());
                release.wait_for(10s);
                retained.reset();
            });
        REQUIRE(first);
        auto firstCompleted = firstResult.get_future();
        REQUIRE(firstCompleted.wait_for(5s) == std::future_status::ready);
        CHECK(firstCompleted.get());
        std::promise<interfaces::Result<void>> secondResult;
        auto secondCompleted = secondResult.get_future();
        auto second = simulation->stepToAsync(
            30, [&secondResult](interfaces::Result<void> result) { secondResult.set_value(std::move(result)); });
        REQUIRE(second);
        // The dispatcher is parked in the first completion and cannot probe the second wait. The run fails at 20, so
        // only a probe evaluated during destruction can report that failure; the terminal fallback reports success.
        const auto deadline = std::chrono::steady_clock::now() + 5s;
        auto timing = simulation->inspectTiming().getValue();
        while (timing.state != interfaces::SimulationState::eFailed && std::chrono::steady_clock::now() < deadline)
        {
            timing = simulation->waitForRunChange(timing, 100ms).getValue();
        }
        // Release the dispatcher before asserting, so a failure cannot block destruction of the wait handles.
        simulation.reset();
        released.set_value();
        REQUIRE(timing.state == interfaces::SimulationState::eFailed);
        REQUIRE(secondCompleted.wait_for(5s) == std::future_status::ready);
        const auto outcome = secondCompleted.get();
        REQUIRE_FALSE(outcome);
        CHECK(outcome.getError().message == timing.failure->message);
        first.getValue()->cancel();
        second.getValue()->cancel();
    }

    TEST_CASE("A simulation publishes its time-to-ordinal mapping on /__sp from its first start")
    {
        namespace progression = isaacsim::common::interfaces::details::progression;
        auto simulation = makeTestSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("editor", std::make_shared<ViewEditor>(), 1));
        // Read and written as a context over the stage reads and writes them.
        StageData data(*simulation);
        CHECK_EQ(progression::readTimeMapping(data).getError().code, interfaces::StatusCode::eOutOfRange);
        REQUIRE(simulation->step(interfaces::Duration(1)));
        auto mapping = progression::readTimeMapping(data);
        REQUIRE(mapping);
        CHECK(mapping.getValue().isValid());
        // The run's last completed step ends at the mapping's step end, so both sides agree on it.
        CHECK_EQ(mapping.getValue().getCompletedTime(mapping.getValue().getStepEnd(1).value()), 1);
        CHECK_EQ(data.write(interfaces::Query(std::string("/__sp")), "label",
                            interfaces::Values(interfaces::Values::StringList{ "x" }))
                     .getError()
                     .code,
                 interfaces::StatusCode::eInvalidArgument);
        REQUIRE(simulation->close());
    }
}
