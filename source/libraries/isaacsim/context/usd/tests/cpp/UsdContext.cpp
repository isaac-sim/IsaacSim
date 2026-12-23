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

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>
#include <isaacsim/context/usd/details/ArticulationAttributes.hpp>
#include <isaacsim/context/usd/details/GeneratedAttributes.hpp>
#include <isaacsim/context/usd/details/RunInputRelease.hpp>
#include <isaacsim/context/usd/details/StoredTable.hpp>
#include <isaacsim/usd/openusd/Schemas.hpp>
#include <isaacsim/usd/openusd/Usd.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/Schemas.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <IsaacSimTest.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::context::usd;
using namespace isaacsim::common::interfaces;
namespace array = isaacsim::common::array;

namespace
{

const std::vector<Backend> g_kBackends{ Backend::eOpenUsd, Backend::eOvStage };

std::string getBackendName(Backend backend)
{
    return backend == Backend::eOpenUsd ? "openusd" : "ovstage";
}

std::string getResourcePath(const std::string& name)
{
    return isaacsim::common::test::resolveResourcePath("isaacsim.context.usd", name);
}

template <class Value>
std::optional<StatusCode> getStatusCode(const Result<Value>& result)
{
    return result.hasValue() ? std::nullopt : std::optional<StatusCode>(result.getError().code);
}

bool isPrimValid(const UsdContext& stage, const std::string& path)
{
    return stage.getBackend() == Backend::eOpenUsd ? isaacsim::usd::openusd::isPrimValid(stage.getStageId(), path) :
                                                     isaacsim::usd::ovstage::isPrimValid(stage.getStageId(), path);
}

bool isStageValid(Backend backend, int64_t stageId)
{
    return backend == Backend::eOpenUsd ? isaacsim::usd::openusd::isStageValid(stageId) :
                                          isaacsim::usd::ovstage::isStageValid(stageId);
}

/**
 * @brief Unique temporary directory, removed on destruction.
 */
class TemporaryDirectory
{
public:
    TemporaryDirectory()
    {
        const auto ticks = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() / ("isaacsim_context_usd_" + std::to_string(ticks));
        std::filesystem::create_directories(path);
    }

    ~TemporaryDirectory()
    {
        std::error_code error;
        std::filesystem::remove_all(path, error);
    }

    std::filesystem::path path;
};

std::shared_ptr<UsdContext> makeCreatedStage(Backend backend)
{
    auto stage = makeUsdContext(backend);
    REQUIRE_UNARY(stage->create().hasValue());
    return stage;
}

// Scalar attributes are read as one single-element row per prim.
std::vector<std::vector<double>> getDoubles(const Values& values)
{
    return std::get<array::Array>(values.getStorage()).get<std::vector<std::vector<double>>>();
}

/** @brief Run access that hands each write to a function, as a running simulation takes it. */
struct FunctionRunAccess final : isaacsim::usd::ovstage::IRunAccess
{
    using Write = std::function<Result<void>(const Query&, std::string_view, const Values&)>;

    explicit FunctionRunAccess(Write write) : write(std::move(write))
    {
    }

    Result<void> writeInput(const Query& paths,
                            std::string_view attribute,
                            const Values& values,
                            std::optional<Timestamp> /*time*/) override
    {
        return write(paths, attribute, values);
    }

    /** @brief Hands each column to the function, as a single write, stopping at the first refusal. */
    Result<void> writeInputBatch(const std::vector<AttributeWrite>& writes, std::optional<Timestamp> /*time*/) override
    {
        ++batches;
        for (const auto& column : writes)
        {
            if (auto taken = write(column.paths, column.attribute, column.values); !taken)
            {
                return taken;
            }
        }
        return {};
    }

    Result<isaacsim::usd::ovstage::RunLease> acquire() override
    {
        return isaacsim::usd::ovstage::RunLease(nullptr, false);
    }

    Write write;
    /** @brief The number of writeInputBatch() calls. */
    size_t batches = 0;
};

/** @brief Stands for the Python interpreter lock, which waitWithoutModelLock() releases around a wait. */
std::mutex g_modelLock;

/** @brief Blocking-wait hook that releases g_modelLock around the wait, as the Python bindings' hook does the GIL. */
void waitWithoutModelLock(void* state, void (*wait)(void* state))
{
    g_modelLock.unlock();
    wait(state);
    g_modelLock.lock();
}

/** @brief Installs waitWithoutModelLock() for one test and removes it, also on a failed check. */
struct ModelLockHook
{
    ModelLockHook()
    {
        REQUIRE(isaacsim::usd::ovstage::exchangeBlockingWaitHook(nullptr, &waitWithoutModelLock));
    }
    ~ModelLockHook()
    {
        isaacsim::usd::ovstage::exchangeBlockingWaitHook(&waitWithoutModelLock, nullptr);
    }
    ModelLockHook(const ModelLockHook&) = delete;
    ModelLockHook& operator=(const ModelLockHook&) = delete;
};

} // namespace

TEST_SUITE("UsdContext")
{

    TEST_CASE("IContext is the first base class, as the Python binding requires")
    {
        // Python binds the context with IContext as its base and converts to it without a pointer adjustment.
        const auto context = makeUsdContext();
        const void* object = context.get();
        CHECK_UNARY(static_cast<const void*>(static_cast<IContext*>(context.get())) == object);
    }

    TEST_CASE("A running stage supplies rigid-body mass through its input and published state")
    {
        auto stage = makeUsdContext(Backend::eOvStage);
        REQUIRE(stage->create());
        const Query paths("/A");
        REQUIRE(stage->definePrim(paths, "Cube"));
        auto world = isaacsim::usd::ovstage::WorldState::create(stage->getStageId());
        REQUIRE(world);
        const auto floor = world.getValue()->getWriteFloor();
        REQUIRE(floor);
        const auto next = floor.getValue() + 1;
        auto registered = isaacsim::usd::ovstage::registerRunAccess(
            *world.getValue(),
            std::make_shared<FunctionRunAccess>(
                [&](const Query& targets, std::string_view name, const Values& values) -> Result<void>
                {
                    CHECK(name == "physics:mass");
                    CHECK(values.getTypeName() == std::optional<std::string>("float"));
                    auto written = world.getValue()->write(targets, name, values, next);
                    if (!written)
                    {
                        return written;
                    }
                    return world.getValue()->advanceWriteFloor(next);
                }),
            nullptr);
        REQUIRE(registered);
        REQUIRE(world.getValue()->beginExclusiveUse());
        auto written = stage->write(paths, "rigid-body:masses", array::Array(4.0f));
        REQUIRE_MESSAGE(written.hasValue(), (written ? "" : written.getError().message));
        auto inverse = stage->read(paths, "rigid-body:inv-masses");
        REQUIRE(inverse);
        CHECK(std::get<array::Array>(inverse.getValue().getStorage()).flatten().get<std::vector<float>>().front() ==
              0.25f);
        world.getValue()->endExclusiveUse();
        CHECK_FALSE(stage->hasApi(paths, "PhysicsMassAPI").getValue().front());
    }

    TEST_CASE("Attributes that a write converts or refuses while a simulation runs over an OVStage stage are known")
    {
        for (const std::string_view name :
             { "rigid-body:masses", "rigid-body:densities", "rigid-body:transforms", "articulation:root-transforms",
               "articulation:dof-limits", "xform:local:translation", "xform:world:position", "xform:op-order:reset" })
        {
            CAPTURE(name);
            CHECK_UNARY(isaacsim::context::usd::details::isConvertedForRun(name));
        }
        // The stored transform attributes go to a run as written, as do the attributes that are not generated.
        for (const std::string_view name : { "omni:xform", "omni:resetXformStack", "omni:fabric:worldMatrix",
                                             "usd-parent", "xform:custom", "rigid-body:velocities", "weight" })
        {
            CAPTURE(name);
            CHECK_UNARY_FALSE(isaacsim::context::usd::details::isConvertedForRun(name));
            CHECK_UNARY_FALSE(isaacsim::context::usd::details::isGeneratedTransform(name));
        }
        // Of those, the generated transforms are the `xform:` names.
        for (const std::string_view name : { "xform:local:translation", "xform:world:position", "xform:op-order:reset" })
        {
            CAPTURE(name);
            CHECK_UNARY(isaacsim::context::usd::details::isGeneratedTransform(name));
        }
        for (const std::string_view name : { "rigid-body:masses", "rigid-body:transforms", "articulation:dof-limits" })
        {
            CAPTURE(name);
            CHECK_UNARY_FALSE(isaacsim::context::usd::details::isGeneratedTransform(name));
        }
    }

    TEST_CASE("Stage predicates select readable context fields")
    {
        for (const auto backend : { Backend::eOpenUsd, Backend::eOvStage })
        {
            auto stage = makeUsdContext(backend);
            REQUIRE(stage
                        ->create(SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER R"(def Scope "Other" {}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI", "PhysicsRigidBodyAPI"]) {
    float radius = 3
    def PhysicsPrismaticJoint "Slide" {
        float physics:lowerLimit = -1
        float physics:upperLimit = 1
    }
}
)",
                                                std::nullopt })
                        .hasValue());
            for (const auto* field : { "articulation:prim-paths", "articulation:dof-limits", "rigid-body:transforms" })
            {
                const auto selected = Query().has(field);
                const auto paths = stage->read(selected, "usd-path");
                REQUIRE(paths.hasValue());
                CHECK(std::get<Values::StringList>(paths.getValue().getStorage()) == Values::StringList{ "/Robot" });
                const auto radius = stage->read(selected, "radius");
                REQUIRE(radius.hasValue());
                CHECK(std::get<array::Array>(radius.getValue().getStorage()).flatten().item<float>() == 3.f);
            }
            const auto repeated = stage->read(Query({ "/Robot", "/Robot" }), "articulation:prim-paths");
            REQUIRE(repeated.hasValue());
            CHECK(std::get<Values::StringList>(repeated.getValue().getStorage()) ==
                  Values::StringList{ "/Robot", "/Robot" });
            auto none = stage->read(Query().has("articulation:dof-limits:masked"), "usd-path");
            REQUIRE(none.hasValue());
            CHECK(std::get<Values::StringList>(none.getValue().getStorage()).empty());
            for (const auto* field : { "rigid-body:masses", "rigid-body:inv-masses", "rigid-body:densities" })
            {
                const auto selected = Query().in("usd-path", { "/Robot", "/Missing" }).has(field);
                const auto paths = stage->read(selected, "usd-path");
                REQUIRE(paths.hasValue());
                CHECK(std::get<Values::StringList>(paths.getValue().getStorage()) == Values::StringList{ "/Robot" });
            }
            // Presence queries do not author the MassAPI on the tested prim.
            CHECK_FALSE(stage->hasApi(Query("/Robot"), "PhysicsMassAPI").getValue().front());
        }
    }

    TEST_CASE("A companion articulation read fills joints that its provider lacks with schema defaults")
    {
        auto stage = makeUsdContext(Backend::eOvStage);
        REQUIRE(stage->create(SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER
                                             R"(def Xform "A" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def PhysicsRevoluteJoint "Hinge" (prepend apiSchemas = ["PhysicsDriveAPI:angular"]) {
        float drive:angular:physics:stiffness = 2
    }
    def PhysicsPrismaticJoint "Slide" (prepend apiSchemas = ["PhysicsDriveAPI:linear"]) {
        float drive:linear:physics:stiffness = 3
    }
}
def Xform "B" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def PhysicsRevoluteJoint "Hinge" {}
    def PhysicsPrismaticJoint "Slide" (prepend apiSchemas = ["PhysicsDriveAPI:linear"]) {
        float drive:linear:physics:stiffness = 5
    }
}
)",
                                             std::nullopt }));
        const auto names = stage->read(Query({ "/B", "/A" }), "articulation:dof-names");
        REQUIRE(names.hasValue());
        const auto& order = std::get<Values::NestedStringList>(names.getValue().getStorage()).front();
        const auto hinge = std::find(order.begin(), order.end(), "Hinge") - order.begin();
        const auto slide = 1 - hinge;
        const auto read = isaacsim::context::usd::details::readCompanionArticulationAttribute(
            stage->getStageId(), *stage, { "/B", "/A" }, "articulation:dof-stiffnesses", std::nullopt);
        REQUIRE_MESSAGE(read.hasValue(), (read ? "" : read.getError().message));
        const auto stiffnesses = getDoubles(read.getValue());
        REQUIRE(stiffnesses.size() == 2);
        // /B/Hinge has no drive and reads the default; an angular stiffness converts from per degree to per radian.
        CHECK(stiffnesses[0][hinge] == 0.0);
        CHECK(stiffnesses[0][slide] == doctest::Approx(5.0));
        CHECK(stiffnesses[1][hinge] == doctest::Approx(2.0 * 57.29577951308).epsilon(1e-5));
        CHECK(stiffnesses[1][slide] == doctest::Approx(3.0));
    }

    TEST_CASE("A generated articulation write reaches the stage owner's input handler")
    {
        auto stage = makeUsdContext(Backend::eOvStage);
        REQUIRE(stage->create(SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER
                                             R"(def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def PhysicsPrismaticJoint "Slide" {
    }
})",
                                             std::nullopt }));
        auto world = isaacsim::usd::ovstage::WorldState::create(stage->getStageId());
        REQUIRE(world);
        std::vector<std::pair<std::string, float>> calls;
        auto access = std::make_shared<FunctionRunAccess>(
            [&](const Query&, std::string_view name, const Values& values) -> Result<void>
            {
                CHECK(values.getTypeName() == std::optional<std::string>("float"));
                calls.emplace_back(name, std::get<array::Array>(values.getStorage()).flatten().item<float>());
                return {};
            });
        auto registered = isaacsim::usd::ovstage::registerRunAccess(*world.getValue(), access, nullptr);
        REQUIRE(registered);
        REQUIRE(world.getValue()->beginExclusiveUse());
        // Both limits of the joint are one input.
        const auto limits = array::Array(std::vector<float>{ -1.f, 2.f }).reshape(array::Shape({ 1, 1, 2 }));
        REQUIRE(stage->write(Query("/Robot"), "articulation:dof-limits", limits));
        CHECK(access->batches == 1);
        CHECK(calls == std::vector<std::pair<std::string, float>>{ { "physics:lowerLimit", -1.f },
                                                                   { "physics:upperLimit", 2.f } });
        calls.clear();
        REQUIRE(stage->write(Query("/Robot"), "articulation:dof-stiffnesses", Values(array::Array(7.f))));
        CHECK(access->batches == 1);
        CHECK(calls == std::vector<std::pair<std::string, float>>{ { "drive:linear:physics:stiffness", 7.f } });
        world.getValue()->endExclusiveUse();
        CHECK_FALSE(stage->hasApi(Query("/Robot/Slide"), "PhysicsDriveAPI", "linear").getValue().front());
    }

    TEST_CASE("An articulation write converts to the joint attributes it changes, authoring nothing")
    {
        auto stage = makeUsdContext(Backend::eOvStage);
        REQUIRE(stage->create(SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER
                                             R"(def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Xform "End" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def PhysicsPrismaticJoint "Slide" {
        rel physics:body0 = </Robot/Base>
        rel physics:body1 = </Robot/Link>
    }
    def PhysicsPrismaticJoint "Push" {
        rel physics:body0 = </Robot/Link>
        rel physics:body1 = </Robot/End>
    }
})",
                                             std::nullopt }));
        using isaacsim::context::usd::details::convertArticulationWrite;
        using isaacsim::context::usd::details::isConvertedArticulationWrite;
        CHECK(isConvertedArticulationWrite("articulation:dof-stiffnesses"));
        CHECK(isConvertedArticulationWrite("articulation:dof-stiffnesses:masked"));
        CHECK_FALSE(isConvertedArticulationWrite("articulation:inv-masses"));
        CHECK_FALSE(isConvertedArticulationWrite("articulation:inv-masses:masked"));
        CHECK_FALSE(isConvertedArticulationWrite("articulation:dof-stiffnesses:shape"));
        CHECK_FALSE(isConvertedArticulationWrite("articulation:prim-paths"));
        CHECK_FALSE(isConvertedArticulationWrite("rigid-body:masses"));
        // Each converted write's value by joint, which the stage orders by its topology.
        const auto byJoint = [](const Result<std::vector<AttributeWrite>>& converted)
        {
            REQUIRE(converted);
            std::vector<std::pair<std::string, float>> values;
            for (const auto& write : converted.getValue())
            {
                CHECK(write.attribute == "drive:linear:physics:stiffness");
                const auto& paths = *isaacsim::common::interfaces::details::QueryAccess::pathList(write.paths);
                const auto numbers =
                    std::get<array::Array>(write.values.getStorage()).flatten().get<std::vector<float>>();
                REQUIRE(numbers.size() == paths.size());
                for (size_t index = 0; index < paths.size(); ++index)
                {
                    values.emplace_back(paths[index], numbers[index]);
                }
            }
            std::sort(values.begin(), values.end());
            return values;
        };
        const auto names = std::get<std::vector<std::vector<std::string>>>(
            stage->read(Query("/Robot"), "articulation:dof-names").getValue().getStorage());
        REQUIRE(names.size() == 1);
        REQUIRE(names[0].size() == 2);
        const auto joint = [&](size_t dof) { return "/Robot/" + names[0][dof]; };
        const auto whole = convertArticulationWrite(
            stage->getStageId(), { "/Robot" }, "articulation:dof-stiffnesses",
            Values(array::Array(std::vector<float>{ 3.f, 4.f }).reshape(array::Shape({ 1, 2 }))));
        auto expected = std::vector<std::pair<std::string, float>>{ { joint(0), 3.f }, { joint(1), 4.f } };
        std::sort(expected.begin(), expected.end());
        CHECK(byJoint(whole) == expected);
        // A mask converts only the flagged element, and a mask that flags none converts to no write.
        const auto masked = convertArticulationWrite(
            stage->getStageId(), { "/Robot" }, "articulation:dof-stiffnesses:masked",
            Values(array::Array(std::vector<float>{ 0.f, 0.f, 9.f, 1.f }).reshape(array::Shape({ 1, 2, 2 }))));
        CHECK(byJoint(masked) == std::vector<std::pair<std::string, float>>{ { joint(1), 9.f } });
        const auto none = convertArticulationWrite(
            stage->getStageId(), { "/Robot" }, "articulation:dof-stiffnesses:masked",
            Values(array::Array(std::vector<float>{ 5.f, 0.f, 9.f, 0.f }).reshape(array::Shape({ 1, 2, 2 }))));
        REQUIRE(none);
        CHECK(none.getValue().empty());
        // A mask must pair a value and a flag with every element.
        CHECK(getStatusCode(convertArticulationWrite(
                  stage->getStageId(), { "/Robot" }, "articulation:dof-stiffnesses:masked",
                  Values(array::Array(std::vector<float>{ 5.f, 1.f }).reshape(array::Shape({ 1, 1, 2 }))))) ==
              StatusCode::eInvalidArgument);
        // No paths take no values, and refuse some.
        const auto empty = convertArticulationWrite(
            stage->getStageId(), {}, "articulation:dof-stiffnesses", Values(array::Array(std::vector<float>{})));
        REQUIRE(empty);
        CHECK(empty.getValue().empty());
        CHECK(getStatusCode(convertArticulationWrite(stage->getStageId(), {}, "articulation:dof-stiffnesses",
                                                     Values(array::Array(std::vector<float>{ 1.f })))) ==
              StatusCode::eInvalidArgument);
        // A prim that is no articulation is refused, and nothing is authored on the stage.
        CHECK(getStatusCode(convertArticulationWrite(
                  stage->getStageId(), { "/Robot/Base" }, "articulation:dof-stiffnesses",
                  Values(array::Array(std::vector<float>{ 1.f })))) == StatusCode::eInvalidArgument);
        CHECK_FALSE(stage->hasApi(Query("/Robot/Slide"), "PhysicsDriveAPI", "linear").getValue().front());
    }

    TEST_CASE("A write handed to the run does not hold the context while the run waits for a publication")
    {
        // A writer from Python waits for the publication without the interpreter lock, which a thread that takes the
        // context exclusively may hold while the publication needs it. The thread here lets the publication end only
        // once it has taken the context exclusively, so a writer that kept the context while it waits never returns.
        using namespace std::chrono_literals;
        const auto robot =
            ISAACSIM_TEST_STAGE_HEADER R"(def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def PhysicsPrismaticJoint "Slide" {
    }
})";
        const std::vector<std::pair<std::string, Values>> writes{
            { "mass", Values(array::Array(std::vector<float>{ 2.f })) },
            { "samples", Values(Values::ArrayList{ array::Array(std::vector<float>{ 1.f, 2.f }) }) },
            { "articulation:dof-stiffnesses", Values(array::Array(7.f)) },
        };
        for (const auto& [attribute, values] : writes)
        {
            CAPTURE(attribute);
            auto stage = makeUsdContext(Backend::eOvStage);
            REQUIRE(stage->create(SerializedUsd{ robot, std::nullopt }));
            auto world = isaacsim::usd::ovstage::WorldState::create(stage->getStageId());
            REQUIRE(world);
            std::mutex mutex;
            std::condition_variable changed;
            bool waiting = false;
            bool published = false;
            auto registered = isaacsim::usd::ovstage::registerRunAccess(
                *world.getValue(),
                std::make_shared<FunctionRunAccess>(
                    [&](const Query&, std::string_view, const Values&) -> Result<void>
                    {
                        {
                            std::lock_guard<std::mutex> lock(mutex);
                            waiting = true;
                        }
                        changed.notify_all();
                        // As a simulation waits for a publication in progress.
                        isaacsim::usd::ovstage::blockingWait(
                            [&]
                            {
                                std::unique_lock<std::mutex> lock(mutex);
                                changed.wait(lock, [&] { return published; });
                            });
                        return {};
                    }),
                nullptr);
            REQUIRE(registered);
            REQUIRE(world.getValue()->beginExclusiveUse());
            const ModelLockHook hook;
            auto attached = makeUsdContext(Backend::eOvStage);
            REQUIRE(attached->attach(stage->getStageId()));
            auto writing = std::async(std::launch::async,
                                      [&]
                                      {
                                          const std::lock_guard<std::mutex> holds(g_modelLock);
                                          return attached->write(Query("/Robot"), attribute, values);
                                      });
            auto closing =
                std::async(std::launch::async,
                           [&]() -> Result<void>
                           {
                               {
                                   std::unique_lock<std::mutex> lock(mutex);
                                   if (!changed.wait_for(lock, 10s, [&] { return waiting; }))
                                   {
                                       return Unexpected(
                                           Status{ StatusCode::eInternalError, "The write never reached the run", {} });
                                   }
                               }
                               // The writer waits without the interpreter lock.
                               {
                                   const std::lock_guard<std::mutex> taken(g_modelLock);
                               }
                               auto closed = attached->close();
                               {
                                   std::lock_guard<std::mutex> lock(mutex);
                                   published = true;
                               }
                               changed.notify_all();
                               return closed;
                           });
            const bool closedInTime = closing.wait_for(20s) == std::future_status::ready;
            if (!closedInTime)
            {
                // End the publication, so the writer returns, releases the context and lets the close finish.
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    published = true;
                }
                changed.notify_all();
            }
            CHECK(closedInTime);
            const auto written = writing.get();
            CHECK_MESSAGE(written.hasValue(), (written ? "" : written.getError().message));
            CHECK(closing.get());
            world.getValue()->endExclusiveUse();
        }
    }

    TEST_CASE("A caller's release runs before each write the run takes, and not for a write that authors the stage")
    {
        auto stage = makeUsdContext(Backend::eOvStage);
        REQUIRE(stage->create(SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER
                                             R"(def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    float mass = 0
    def PhysicsPrismaticJoint "Slide" {
    }
})",
                                             std::nullopt }));
        size_t releases = 0;
        const isaacsim::context::usd::details::RunInputRelease release([&] { ++releases; });
        // Without a run, the write authors the stage under the caller's lock.
        REQUIRE(stage->write(Query("/Robot"), "mass", Values(array::Array(std::vector<float>{ 1.f }))));
        CHECK(releases == 0);
        auto world = isaacsim::usd::ovstage::WorldState::create(stage->getStageId());
        REQUIRE(world);
        std::vector<size_t> releasedBefore;
        auto registered = isaacsim::usd::ovstage::registerRunAccess(
            *world.getValue(),
            std::make_shared<FunctionRunAccess>(
                [&](const Query&, std::string_view, const Values&) -> Result<void>
                {
                    releasedBefore.push_back(releases);
                    return {};
                }),
            nullptr);
        REQUIRE(registered);
        REQUIRE(world.getValue()->beginExclusiveUse());
        // Each path that hands a write to the run releases first: a value, multi-arrays and an articulation field.
        REQUIRE(stage->write(Query("/Robot"), "mass", Values(array::Array(std::vector<float>{ 2.f }))));
        REQUIRE(stage->write(
            Query("/Robot"), "samples", Values(Values::ArrayList{ array::Array(std::vector<float>{ 1.f, 2.f }) })));
        REQUIRE(stage->write(Query("/Robot"), "articulation:dof-stiffnesses", Values(array::Array(7.f))));
        CHECK(releasedBefore == std::vector<size_t>{ 1, 2, 3 });
        // A refused write, which the run never takes, releases nothing.
        CHECK_FALSE(stage->write(
            Query("/Robot"), "xform:translate", Values(array::Array(std::vector<double>{ 1.0, 2.0, 3.0 }))));
        CHECK(releases == 3);
        world.getValue()->endExclusiveUse();
    }

    TEST_CASE("makeUsdContext | create")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeUsdContext(backend);
            CHECK_EQ(stage->getBackend(), backend);
            CHECK_EQ(stage->getStageId(), -1);

            // Content access requires a created stage
            CHECK(getStatusCode(stage->definePrim("/World", "Xform")) == StatusCode::ePreconditionFailed);
            CHECK(getStatusCode(stage->read("/World", "mass")) == StatusCode::ePreconditionFailed);
            CHECK(getStatusCode(stage->getParameter("stage", "up-axis")) == StatusCode::ePreconditionFailed);
            CHECK(getStatusCode(stage->save()) == StatusCode::ePreconditionFailed);

            CHECK_EQ(stage->getStagePointer(), nullptr);
            REQUIRE_UNARY(stage->create().hasValue());
            CHECK_NE(stage->getStageId(), -1);
            CHECK_NE(stage->getStagePointer(), nullptr);

            // A stage is created once and closed on destruction
            CHECK(getStatusCode(stage->create()) == StatusCode::ePreconditionFailed);
            CHECK(getStatusCode(stage->create(StageSource(getResourcePath("variant.usda")))) ==
                  StatusCode::ePreconditionFailed);
            const int64_t stageId = stage->getStageId();
            REQUIRE_UNARY(isStageValid(backend, stageId));
            stage.reset();
            CHECK_UNARY_FALSE(isStageValid(backend, stageId));
        }
    }

    TEST_CASE("finalize has no transition and can be called again")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeUsdContext(backend);
            CHECK_UNARY(stage->finalize().hasValue());
            REQUIRE_UNARY(stage->create().hasValue());
            CHECK_UNARY(stage->finalize().hasValue());
            CHECK_UNARY(stage->finalize().hasValue());
        }
    }

    TEST_CASE("relationship targets through the IPrim interface")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeUsdContext(backend);
            REQUIRE_UNARY(stage->create().hasValue());
            REQUIRE_UNARY(stage->definePrim({ "/A", "/B" }, "RenderProduct").hasValue());
            IPrim& primInterface = *stage;
            const std::vector<std::vector<std::string>> targets{ { "/Vars/Depth", "/Vars/Color" }, {} };
            REQUIRE_UNARY(primInterface.setPrimRelationshipTargets({ "/A", "/B" }, "orderedVars", targets).hasValue());
            const auto result = primInterface.getPrimRelationshipTargets({ "/A", "/B" }, "orderedVars");
            REQUIRE_UNARY(result.hasValue());
            CHECK(result.getValue() == targets);
            REQUIRE_UNARY(primInterface.setPrimRelationshipTargets({ "/A" }, "orderedVars", { {} }).hasValue());
            const auto cleared = primInterface.getPrimRelationshipTargets({ "/A" }, "orderedVars");
            REQUIRE_UNARY(cleared.hasValue());
            CHECK(cleared.getValue() == std::vector<std::vector<std::string>>{ {} });
            if (backend == Backend::eOpenUsd)
            {
                CHECK(getStatusCode(primInterface.setPrimRelationshipTargets({ "/A" }, "camera", { { "relative" } })) ==
                      StatusCode::eInvalidArgument);
            }
        }
    }

    TEST_CASE("property metadata through the IPrim interface")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeUsdContext(backend);
            REQUIRE_UNARY(stage->create().hasValue());
            REQUIRE_UNARY(stage->definePrim({ "/A", "/B" }, "Mesh").hasValue());
            REQUIRE_UNARY(stage->createPrimAttribute({ "/A", "/B" }, "normals", "normal3f[]").hasValue());
            IPrim& primInterface = *stage;

            REQUIRE_UNARY(
                primInterface
                    .setPrimPropertyMetadata({ "/A", "/B" }, "normals", "interpolation", { "vertex", "faceVarying" })
                    .hasValue());
            auto metadata = primInterface.getPrimPropertyMetadata({ "/B", "/A" }, "normals", "interpolation");
            REQUIRE_UNARY(metadata.hasValue());
            CHECK(std::get<Values::StringList>(metadata.getValue().getStorage()) ==
                  Values::StringList{ "faceVarying", "vertex" });

            REQUIRE_UNARY(primInterface
                              .setPrimPropertyMetadata({ "/A", "/B" }, "normals", "interpolation", std::string("constant"))
                              .hasValue());
            metadata = primInterface.getPrimPropertyMetadata({ "/A", "/B" }, "normals", "interpolation");
            REQUIRE_UNARY(metadata.hasValue());
            CHECK(std::get<Values::StringList>(metadata.getValue().getStorage()) ==
                  Values::StringList{ "constant", "constant" });

            // A single numeric value applies to every path and reads back with one row per path.
            REQUIRE_UNARY(primInterface
                              .setPrimPropertyMetadata(
                                  { "/A", "/B" }, "normals", "elementSize", array::Array(std::vector<int32_t>{ 3 }))
                              .hasValue());
            const auto sizes = primInterface.getPrimPropertyMetadata({ "/A", "/B" }, "normals", "elementSize");
            REQUIRE_UNARY(sizes.hasValue());
            CHECK(std::get<array::Array>(sizes.getValue().getStorage()).flatten().get<std::vector<int32_t>>() ==
                  std::vector<int32_t>{ 3, 3 });
            REQUIRE_UNARY(primInterface
                              .setPrimPropertyMetadata({ "/A", "/B" }, "normals", "allowedTokens",
                                                       Values::NestedStringList{ { "low", "high" } })
                              .hasValue());
            const auto tokens = primInterface.getPrimPropertyMetadata({ "/B" }, "normals", "allowedTokens");
            REQUIRE_UNARY(tokens.hasValue());
            CHECK(std::get<Values::NestedStringList>(tokens.getValue().getStorage()) ==
                  Values::NestedStringList{ { "low", "high" } });

            CHECK(getStatusCode(primInterface.setPrimPropertyMetadata(
                      { "/A", "/B" }, "normals", "interpolation", Values::StringList{ "a", "b", "c" })) ==
                  StatusCode::eInvalidArgument);
            CHECK(getStatusCode(primInterface.setPrimPropertyMetadata(
                      { "/A" }, "normals", "interpolation", array::Array(std::vector<float>{ 1.0f }))) ==
                  StatusCode::eInvalidArgument);
            CHECK(getStatusCode(primInterface.getPrimPropertyMetadata({ "/A" }, "missing", "interpolation")) ==
                  StatusCode::eNotFound);
            CHECK(getStatusCode(primInterface.setPrimPropertyMetadata(
                      { "/Missing" }, "normals", "interpolation", std::string("vertex"))) == StatusCode::eNotFound);
            if (backend == Backend::eOpenUsd)
            {
                CHECK(getStatusCode(primInterface.setPrimPropertyMetadata(
                          { "/A" }, "normals", "unknownField", std::string("value"))) == StatusCode::eInvalidArgument);
            }
        }
    }

    TEST_CASE("close")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeUsdContext(backend);
            CHECK(getStatusCode(stage->close()) == StatusCode::ePreconditionFailed);

            REQUIRE_UNARY(stage->create().hasValue());
            const int64_t stageId = stage->getStageId();
            REQUIRE_UNARY(stage->close().hasValue());
            CHECK_UNARY_FALSE(isStageValid(backend, stageId));
            CHECK_EQ(stage->getStageId(), -1);
            CHECK(getStatusCode(stage->definePrim("/World", "Xform")) == StatusCode::ePreconditionFailed);
            CHECK(getStatusCode(stage->close()) == StatusCode::ePreconditionFailed);

            // A closed stage can be created again
            REQUIRE_UNARY(stage->create().hasValue());
            CHECK_UNARY(stage->definePrim("/World", "Xform").hasValue());

            // Closing an attached stage only detaches it
            auto attached = makeUsdContext(backend);
            REQUIRE_UNARY(attached->attach(stage->getStageId()).hasValue());
            REQUIRE_UNARY(attached->close().hasValue());
            CHECK_UNARY(isStageValid(backend, stage->getStageId()));
        }
    }

    TEST_CASE("closeReleasingArrays hands the retained multi-array values to the caller")
    {
        // Declared first, so that it outlives values that a context still retains.
        int destroyed = 0;
        const auto counted = [&destroyed]
        {
            std::shared_ptr<std::byte[]> buffer(new std::byte[sizeof(int64_t)]{},
                                                [&destroyed](std::byte* data)
                                                {
                                                    delete[] data;
                                                    ++destroyed;
                                                });
            return Values(Values::ArrayList{
                array::Array::fromBuffer(std::move(buffer), sizeof(int64_t), { 1, 1 }, array::Dtype::Int64()) });
        };
        const std::vector<std::string> paths{ "/World/A" };
        auto owner = makeCreatedStage(Backend::eOvStage);
        REQUIRE_UNARY(owner->definePrim(paths, "Xform").hasValue());
        REQUIRE_UNARY(owner->write(paths, "image", counted()).hasValue());
        auto attached = makeUsdContext(Backend::eOvStage);
        REQUIRE_UNARY(attached->attach(owner->getStageId()).hasValue());
        REQUIRE_UNARY(attached->write(paths, "other", counted()).hasValue());

        // An attached context hands over only its own values, appended, and leaves the stage open.
        std::vector<Values::ArrayList> released(1);
        REQUIRE_UNARY(attached->closeReleasingArrays(released).hasValue());
        CHECK(released.size() == 2);
        CHECK(destroyed == 0);
        CHECK_UNARY(isStageValid(Backend::eOvStage, owner->getStageId()));
        released.resize(1);
        CHECK(destroyed == 1);

        // The owner hands over the values that remain and closes the stage.
        const int64_t stageId = owner->getStageId();
        REQUIRE_UNARY(owner->closeReleasingArrays(released).hasValue());
        CHECK(released.size() == 2);
        CHECK(destroyed == 1);
        CHECK_UNARY_FALSE(isStageValid(Backend::eOvStage, stageId));
        released.clear();
        CHECK(destroyed == 2);
        CHECK(getStatusCode(owner->closeReleasingArrays(released)) == StatusCode::ePreconditionFailed);
        CHECK(released.empty());
    }

    TEST_CASE("A stored table reads an OVStage context's prims as its reads of each prim alone, or declines")
    {
        auto stage = makeUsdContext(Backend::eOvStage);
        REQUIRE_UNARY(stage
                          ->create(SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER R"(def "A"
{
    custom float3[] points = [(1, 2, 3), (4, 5, 6)]
    custom double size = 2
    custom token kind = "left"
}
def "B"
{
    custom float3[] points = [(7, 8, 9)]
}
)" })
                          .hasValue());
        const int64_t stageId = stage->getStageId();
        const std::vector<std::string> paths{ "/B", "/A" };
        const std::vector<std::string> attributes{ "points", "size" };
        const auto read = isaacsim::context::usd::details::readStoredTable(*stage, stageId, paths, attributes, true);
        REQUIRE(read.has_value());
        REQUIRE_EQ(read->columns.size(), attributes.size());
        for (size_t column = 0; column < attributes.size(); ++column)
        {
            for (size_t row = 0; row < paths.size(); ++row)
            {
                CAPTURE(attributes[column]);
                CAPTURE(paths[row]);
                const auto alone = stage->read(Query(paths[row]), attributes[column]);
                const auto& cell = read->columns[column].rows[row];
                REQUIRE_EQ(cell.has_value(), alone.hasValue());
                if (cell)
                {
                    const auto expected = std::get<array::Array>(alone.getValue().getStorage()).at(0);
                    CHECK_EQ(cell->shape(), expected.shape());
                    CHECK_EQ(cell->dtype(), expected.dtype());
                    CHECK_EQ(cell->flatten().toDtype(array::Dtype::Float64()).get<std::vector<double>>(),
                             expected.flatten().toDtype(array::Dtype::Float64()).get<std::vector<double>>());
                }
            }
        }
        // /B has no size, so the read gives the prims' types and applied schemas, as the context reads them.
        REQUIRE(read->structure.has_value());
        for (size_t row = 0; row < paths.size(); ++row)
        {
            CAPTURE(paths[row]);
            const auto type = stage->read(Query(paths[row]), "usd-prim-type");
            REQUIRE_UNARY(type.hasValue());
            CHECK_EQ(read->structure->types[row], std::get<Values::StringList>(type.getValue().getStorage()).at(0));
            const auto schemas = stage->read(Query(paths[row]), "usd-schemas");
            REQUIRE_UNARY(schemas.hasValue());
            CHECK_EQ(read->structure->applied[row],
                     std::get<Values::NestedStringList>(schemas.getValue().getStorage()).at(0));
        }
        CHECK_FALSE(
            isaacsim::context::usd::details::readStoredTable(*stage, stageId, paths, { "points" }, true)->structure);
        // A caller that would not use the structure reads none.
        const auto unstructured =
            isaacsim::context::usd::details::readStoredTable(*stage, stageId, paths, attributes, false);
        REQUIRE(unstructured.has_value());
        CHECK_FALSE(unstructured->structure);
        // A context that attaches the stage reads it too.
        auto attached = makeUsdContext(Backend::eOvStage);
        REQUIRE_UNARY(attached->attach(stageId).hasValue());
        CHECK_UNARY(
            isaacsim::context::usd::details::readStoredTable(*attached, stageId, paths, attributes, true).has_value());
        // The World State's declines, such as text.
        CHECK_FALSE(
            isaacsim::context::usd::details::readStoredTable(*stage, stageId, paths, { "kind" }, true).has_value());
        // Another stage than the caller expects, a closed context and an OpenUSD context decline without reading.
        CHECK_FALSE(
            isaacsim::context::usd::details::readStoredTable(*stage, stageId + 1, paths, attributes, true).has_value());
        CHECK_FALSE(isaacsim::context::usd::details::readStoredTable(*stage, -1, paths, attributes, true).has_value());
        REQUIRE_UNARY(attached->close().hasValue());
        CHECK_FALSE(
            isaacsim::context::usd::details::readStoredTable(*attached, stageId, paths, attributes, true).has_value());
        CHECK_FALSE(isaacsim::context::usd::details::readStoredTable(*attached, -1, paths, attributes, true).has_value());
        auto openUsd = makeCreatedStage(Backend::eOpenUsd);
        REQUIRE_UNARY(openUsd->definePrim("/A", "Xform").hasValue());
        CHECK_FALSE(isaacsim::context::usd::details::readStoredTable(
                        *openUsd, openUsd->getStageId(), { "/A" }, { "xformOpOrder" }, true)
                        .has_value());
    }

    TEST_CASE("attach")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto owner = makeCreatedStage(backend);
            REQUIRE_UNARY(owner->definePrim("/World", "Xform").hasValue());
            const int64_t stageId = owner->getStageId();

            auto attached = makeUsdContext(backend);
            REQUIRE_UNARY(attached->attach(stageId).hasValue());
            CHECK_EQ(attached->getStageId(), stageId);
            CHECK_EQ(attached->getStagePointer(), owner->getStagePointer());
            const auto children = attached->read("/", "usd-children");
            REQUIRE_UNARY(children.hasValue());
            CHECK_EQ(std::get<Values::NestedStringList>(children.getValue().getStorage()),
                     Values::NestedStringList{ { "/World" } });
            CHECK(getStatusCode(attached->attach(stageId)) == StatusCode::ePreconditionFailed);
            CHECK(getStatusCode(attached->create()) == StatusCode::ePreconditionFailed);

            // Releasing an attached stage leaves the stage open for its owner
            attached.reset();
            CHECK_UNARY(isStageValid(backend, stageId));
            CHECK(getStatusCode(makeUsdContext(backend)->attach(-1)) == StatusCode::eNotFound);
            CHECK(getStatusCode(makeCreatedStage(backend)->attach(stageId)) == StatusCode::ePreconditionFailed);
        }
    }

    TEST_CASE("create from a source")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));

            SUBCASE("File")
            {
                auto stage = makeUsdContext(backend);
                REQUIRE_UNARY(stage->create(StageSource(getResourcePath("variant.usda"))).hasValue());
                CHECK_UNARY(isPrimValid(*stage, "/World/Sphere/Cube"));
            }

            SUBCASE("Missing file")
            {
                auto stage = makeUsdContext(backend);
                CHECK(getStatusCode(stage->create(StageSource(std::string("missing.usda")))) == StatusCode::eNotFound);
                CHECK(getStatusCode(stage->create(StageSource(std::string()))) == StatusCode::eInvalidArgument);
                CHECK_EQ(stage->getStageId(), -1);
            }

            SUBCASE("Serialized USD")
            {
                auto stage = makeUsdContext(backend);
                const std::string text =
                    ISAACSIM_TEST_STAGE_HEADER "def Xform \"World\"\n{\n    def Cube \"Cube\"\n    {\n    }\n}\n";
                REQUIRE_UNARY(stage->create(SerializedUsd{ text, std::nullopt }).hasValue());
                CHECK_UNARY(isPrimValid(*stage, "/World/Cube"));
            }

            SUBCASE("Invalid serialized USD")
            {
                auto stage = makeUsdContext(backend);
                CHECK(getStatusCode(stage->create(SerializedUsd{ "This is not USD", std::nullopt })) ==
                      StatusCode::eInvalidArgument);
                CHECK(getStatusCode(stage->create(SerializedUsd{
                          ISAACSIM_TEST_STAGE_HEADER, std::string("/assets/scene.usda") })) == StatusCode::eNotSupported);
                CHECK_EQ(stage->getStageId(), -1);
            }
        }
    }

    TEST_CASE("save")
    {
        SUBCASE("openusd")
        {
            const TemporaryDirectory temporary;
            const auto& directory = temporary.path;
            const auto sourcePath = (directory / "source.usda").string();
            const auto copyPath = (directory / "copy.usda").string();
            std::filesystem::copy_file(
                getResourcePath("reference.usda"), sourcePath, std::filesystem::copy_options::overwrite_existing);
            {
                auto stage = makeUsdContext(Backend::eOpenUsd);
                REQUIRE_UNARY(stage->create(StageSource(sourcePath)).hasValue());
                REQUIRE_UNARY(stage->definePrim("/Root/Added", "Xform").hasValue());

                // Save back to the source file, to another file and to a string
                CHECK_UNARY(stage->save().hasValue());
                CHECK_UNARY(stage->save(StageSink(copyPath)).hasValue());
                std::string text;
                CHECK_UNARY(stage->save(StageSink(std::ref(text))).hasValue());
                CHECK_NE(text.find("def Xform \"Added\""), std::string::npos);

                CHECK(getStatusCode(stage->save(StageSink(std::string()))) == StatusCode::eInvalidArgument);
                CHECK(getStatusCode(stage->save(StageSink((directory / "copy.json").string()))) ==
                      StatusCode::eInvalidArgument);
            }
            for (const auto& path : { sourcePath, copyPath })
            {
                CAPTURE(path);
                auto reopened = makeUsdContext(Backend::eOpenUsd);
                REQUIRE_UNARY(reopened->create(StageSource(path)).hasValue());
                CHECK_UNARY(isPrimValid(*reopened, "/Root/Added"));
            }
        }

        SUBCASE("Stage not created from a file")
        {
            auto stage = makeCreatedStage(Backend::eOpenUsd);
            CHECK(getStatusCode(stage->save()) == StatusCode::eNotSupported);
        }

        SUBCASE("ovstage")
        {
            auto stage = makeUsdContext(Backend::eOvStage);
            REQUIRE_UNARY(stage->create(StageSource(getResourcePath("reference.usda"))).hasValue());
            CHECK(getStatusCode(stage->save()) == StatusCode::eNotSupported);
            std::string text;
            CHECK(getStatusCode(stage->save(StageSink(std::ref(text)))) == StatusCode::eNotSupported);
        }
    }

    TEST_CASE("read | write")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeCreatedStage(backend);
            const std::vector<std::string> paths{ "/World/A", "/World/B" };
            REQUIRE_UNARY(stage->definePrim(paths, "Cube").hasValue());
            REQUIRE_UNARY(stage->createPrimAttribute(paths, "mass", "double").hasValue());

            SUBCASE("Round trip")
            {
                REQUIRE_UNARY(stage->write(paths, "mass", array::Array(std::vector<double>{ 1.0, 2.0 })).hasValue());
                const auto values = stage->read(paths, "mass");
                REQUIRE_UNARY(values.hasValue());
                CHECK_EQ(getDoubles(values.getValue()), std::vector<std::vector<double>>{ { 1.0 }, { 2.0 } });

                // A single path and repeated read paths
                const auto single = stage->read("/World/B", "mass");
                REQUIRE_UNARY(single.hasValue());
                CHECK_EQ(getDoubles(single.getValue()), std::vector<std::vector<double>>{ { 2.0 } });
                const auto repeated = stage->read(std::vector<std::string>{ "/World/B", "/World/B" }, "mass");
                REQUIRE_UNARY(repeated.hasValue());
                CHECK_EQ(getDoubles(repeated.getValue()), std::vector<std::vector<double>>{ { 2.0 }, { 2.0 } });
            }

            SUBCASE("Single 0-D value")
            {
                REQUIRE_UNARY(stage->write("/World/A", "mass", array::Array(3.0)).hasValue());
                const auto values = stage->read("/World/A", "mass");
                REQUIRE_UNARY(values.hasValue());
                CHECK_EQ(getDoubles(values.getValue()), std::vector<std::vector<double>>{ { 3.0 } });
            }

            SUBCASE("A name reserved for simulation input is refused, on either backend")
            {
                const auto refused =
                    stage->write(paths, "isaacsim:input:x", array::Array(std::vector<double>{ 1.0, 2.0 }));
                REQUIRE_FALSE(refused);
                CHECK_EQ(refused.getError().code, StatusCode::eInvalidArgument);
                CHECK_UNARY(refused.getError().message.find("reserved for simulation input") != std::string::npos);
            }

            SUBCASE("Empty batch")
            {
                const auto values = stage->read(std::vector<std::string>{}, "mass");
                REQUIRE_UNARY(values.hasValue());
                CHECK_EQ(values.getValue().getBatchSize(), 0);
                CHECK_UNARY(stage->write(std::vector<std::string>{}, "mass", Values::StringList{}).hasValue());
            }

            SUBCASE("String values")
            {
                REQUIRE_UNARY(stage->createPrimAttribute(paths, "label", "string").hasValue());
                REQUIRE_UNARY(stage->write(paths, "label", Values{ "first", "second" }).hasValue());
                REQUIRE_UNARY(stage->write("/World/B", "label", Values(std::string("third"))).hasValue());
                const auto values = stage->read(paths, "label");
                REQUIRE_UNARY(values.hasValue());
                CHECK_EQ(std::get<Values::StringList>(values.getValue().getStorage()),
                         Values::StringList{ "first", "third" });
            }

            SUBCASE("Failures")
            {
                const array::Array two(std::vector<double>{ 1.0, 2.0 });
                CHECK(getStatusCode(stage->read(paths, "mass", Timestamp{ 0 })) == StatusCode::eNotSupported);
                CHECK(getStatusCode(stage->write(paths, "mass", two, Timestamp{ 0 })) == StatusCode::eNotSupported);
                CHECK(getStatusCode(stage->read("/World/Missing", "mass")) == StatusCode::eInvalidArgument);
                // A write does not create a missing prim.
                CHECK(getStatusCode(stage->write(std::vector<std::string>{ "/World/A", "/World/Missing" }, "mass", two)) ==
                      StatusCode::eNotSupported);
                CHECK(getStatusCode(stage->write("/World/A", "mass", two)) == StatusCode::eInvalidArgument);
                CHECK(getStatusCode(stage->write(std::vector<std::string>{ "/World/A", "/World/A" }, "mass", two)) ==
                      StatusCode::eWriteConflict);
                CHECK(getStatusCode(stage->read(paths, "missing")) == StatusCode::eInvalidArgument);
                CHECK(getStatusCode(stage->write(paths, "mass", Values::ArrayList{ two, two })) ==
                      StatusCode::eInvalidArgument);
            }
        }
    }

    TEST_CASE("A read of arrays of different lengths fails instead of padding them")
    {
        const std::string text = ISAACSIM_TEST_STAGE_HEADER R"usd(def Mesh "A" {
    point3f[] points = [(1, 2, 3), (4, 5, 6), (7, 8, 9)]
}
def Mesh "B" {
    point3f[] points = [(10, 11, 12), (13, 14, 15)]
}
def Mesh "C" {
    point3f[] points = [(16, 17, 18), (19, 20, 21)]
}
def Mesh "One" {
    point3f[] points = [(22, 23, 24)]
}
)usd";
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeUsdContext(backend);
            REQUIRE_UNARY(stage->create(SerializedUsd{ text, std::nullopt }).hasValue());

            // A single point beside longer arrays is refused too, rather than broadcast to their length.
            for (const std::vector<std::string> paths :
                 { std::vector<std::string>{ "/A", "/B" }, std::vector<std::string>{ "/B", "/A" },
                   std::vector<std::string>{ "/B", "/One" }, std::vector<std::string>{ "/One", "/B" } })
            {
                CAPTURE(paths.front());
                CAPTURE(paths.back());
                const auto uneven = stage->read(paths, "points");
                REQUIRE(getStatusCode(uneven) == StatusCode::eInvalidArgument);
                CHECK_UNARY(isaacsim::common::interfaces::details::isIncompatibleRows(uneven.getError()));
                CHECK(std::get<std::string>(uneven.getError().details.at("attribute")) == "points");
            }

            const auto same = stage->read(std::vector<std::string>{ "/B", "/C" }, "points");
            REQUIRE_UNARY(same.hasValue());
            const auto& rows = std::get<array::Array>(same.getValue().getStorage());
            CHECK(rows.shape().shape() == std::vector<int64_t>{ 2, 2, 3 });
            CHECK(rows.flatten().get<std::vector<float>>() ==
                  std::vector<float>{ 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21 });
            const auto single = stage->read("/A", "points");
            REQUIRE_UNARY(single.hasValue());
            CHECK(std::get<array::Array>(single.getValue().getStorage()).flatten().get<std::vector<float>>() ==
                  std::vector<float>{ 1, 2, 3, 4, 5, 6, 7, 8, 9 });
        }
    }

    TEST_CASE("On OVStage, a read of values stored in different types fails instead of reinterpreting them")
    {
        const std::string text = ISAACSIM_TEST_STAGE_HEADER R"usd(def Xform "Float" {
    custom float v = 1
    custom float3[] a = [(1, 2, 3)]
}
def Xform "Float3" {
    custom float3 v = (1, 2, 3)
}
def Xform "Double3" {
    custom double3 v = (4, 5, 6)
    custom double3[] a = [(4, 5, 6)]
}
)usd";
        auto stage = makeUsdContext(Backend::eOvStage);
        REQUIRE_UNARY(stage->create(SerializedUsd{ text, std::nullopt }).hasValue());
        const std::pair<const char*, std::vector<std::string>> reads[] = {
            { "v", { "/Float3", "/Double3" } }, { "v", { "/Double3", "/Float3" } }, { "v", { "/Float3", "/Float" } },
            { "v", { "/Float", "/Float3" } },   { "a", { "/Float", "/Double3" } },  { "a", { "/Double3", "/Float" } },
        };
        for (const auto& [attribute, paths] : reads)
        {
            CAPTURE(attribute);
            CAPTURE(paths.front());
            const auto mixed = stage->read(paths, attribute);
            REQUIRE(getStatusCode(mixed) == StatusCode::eInvalidArgument);
            // Unlike arrays of one type and different lengths, values of different types are not one array per prim.
            CHECK_FALSE(isaacsim::common::interfaces::details::isIncompatibleRows(mixed.getError()));
            CHECK(std::get<std::string>(mixed.getError().details.at("attribute")) == attribute);
        }
    }

    TEST_CASE("A text read names the type that every prim stores, and refuses different types only in a one-type scope")
    {
        using isaacsim::common::exceptions::details::OneTypeScope;
        const std::string text = ISAACSIM_TEST_STAGE_HEADER R"usd(def Xform "T1" {
    custom token label = "a"
    custom asset file = @a.usd@
    custom token[] tags = ["x", "y"]
    custom token[] none = []
    custom float3 v = (1, 2, 3)
}
def Xform "T2" {
    custom token label = "b"
}
def Xform "S" {
    custom string label = "c"
}
def Xform "X" {
    custom token sourceName = "t"
}
def RenderVar "Var" {
}
)usd";
        const auto typeOf = [](const Result<Values>& read)
        {
            REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
            return read.getValue().getTypeName();
        };
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeUsdContext(backend);
            REQUIRE_UNARY(stage->create(SerializedUsd{ text, std::nullopt }).hasValue());
            CHECK_EQ(typeOf(stage->read(std::vector<std::string>{ "/T1", "/T2" }, "label")), "token");
            CHECK_EQ(typeOf(stage->read(std::string("/T1"), "file")), "asset");
            CHECK_EQ(typeOf(stage->read(std::string("/T1"), "tags")), "token_array");
            CHECK_EQ(typeOf(stage->read(std::string("/T1"), "none")), "token_array");
            CHECK_FALSE(typeOf(stage->read(std::string("/T1"), "v")).has_value());
            for (const auto& paths : { std::vector<std::string>{ "/T1", "/S" }, std::vector<std::string>{ "/S", "/T1" } })
            {
                CAPTURE(paths.front());
                const auto plain = stage->read(paths, "label");
                if (backend == Backend::eOvStage)
                {
                    // OVStage stores a populated string as a token and names it so (the strings known issue): no mix.
                    CHECK_EQ(typeOf(plain), "token");
                    const OneTypeScope scope;
                    CHECK_EQ(typeOf(stage->read(paths, "label")), "token");
                    continue;
                }
                // Outside a one-type scope, prims of different text types read unnamed.
                CHECK_FALSE(typeOf(plain).has_value());
                CHECK_EQ(std::get<Values::StringList>(plain.getValue().getStorage()).size(), size_t{ 2 });
                const OneTypeScope scope;
                const auto refused = stage->read(paths, "label");
                REQUIRE(getStatusCode(refused) == StatusCode::eInvalidArgument);
                CHECK_UNARY(isaacsim::common::interfaces::details::isIncompatibleRows(refused.getError()));
                CHECK(std::get<std::string>(refused.getError().details.at("attribute")) == "label");
                CHECK_NE(refused.getError().message.find("token on /T1"), std::string::npos);
                CHECK_NE(refused.getError().message.find("string on /S"), std::string::npos);
            }
            {
                const OneTypeScope scope;
                CHECK_EQ(typeOf(stage->read(std::vector<std::string>{ "/T1", "/T2" }, "label")), "token");
            }
            // OpenUSD names an unauthored attribute by its schema declaration: RenderVar's string fallback is a string
            // beside the token. OVStage stores no value for it, so the read fails as absent.
            const std::vector<std::string> withFallback{ "/X", "/Var" };
            if (backend == Backend::eOpenUsd)
            {
                CHECK_FALSE(typeOf(stage->read(withFallback, "sourceName")).has_value());
                const OneTypeScope scope;
                const auto refused = stage->read(withFallback, "sourceName");
                REQUIRE(getStatusCode(refused) == StatusCode::eInvalidArgument);
                CHECK_UNARY(isaacsim::common::interfaces::details::isIncompatibleRows(refused.getError()));
            }
            else
            {
                CHECK(getStatusCode(stage->read(withFallback, "sourceName")) == StatusCode::eInvalidArgument);
            }
            // On OVStage, a token stored after finalize under the name of the string that RenderVar's schema declares.
            REQUIRE_UNARY(stage->finalize().hasValue());
            if (backend == Backend::eOpenUsd)
            {
                REQUIRE_UNARY(stage->close().hasValue());
                continue;
            }
            // B2's /RT fixture: a prim defined after finalize stores no value for its schema's string.
            isaacsim::usd::ovstage::definePrim(stage->getStageId(), "/RT", "RenderVar");
            REQUIRE_UNARY(stage->createPrimAttribute(std::string("/RT"), "sourceName", "token").hasValue());
            Values hello(Values::StringList{ "hello" });
            hello.setTypeName("token");
            REQUIRE_UNARY(stage->write(std::string("/RT"), "sourceName", hello).hasValue());
            CHECK_EQ(typeOf(stage->read(std::string("/RT"), "sourceName")), "token");
            REQUIRE_UNARY(stage->close().hasValue());
        }
    }

    TEST_CASE("A write of arrays stores one row per prim and refuses rows that are not whole elements")
    {
        const std::string text = ISAACSIM_TEST_STAGE_HEADER R"usd(def Mesh "A" {
    point3f[] points = [(1, 2, 3)]
}
def Points "B" {
    point3f[] points = [(4, 5, 6)]
}
)usd";
        const std::vector<std::string> paths{ "/B", "/A" };
        const auto range = [](int64_t count)
        {
            std::vector<float> values(static_cast<size_t>(count));
            std::iota(values.begin(), values.end(), 10.0f);
            return array::Array(values);
        };
        const auto readPrim = [](UsdContext& stage, const std::string& path)
        {
            const auto values = stage.read(path, "points");
            REQUIRE_UNARY(values.hasValue());
            return std::get<array::Array>(values.getValue().getStorage()).flatten().get<std::vector<float>>();
        };
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeUsdContext(backend);
            REQUIRE_UNARY(stage->create(SerializedUsd{ text, std::nullopt }).hasValue());

            const auto points = range(12).reshape(array::Shape{ 2, 2, 3 });
            REQUIRE_UNARY(stage->write(paths, "points", points).hasValue());
            CHECK(readPrim(*stage, "/B") == std::vector<float>{ 10, 11, 12, 13, 14, 15 });
            CHECK(readPrim(*stage, "/A") == std::vector<float>{ 16, 17, 18, 19, 20, 21 });

            for (const auto& shape :
                 { array::Shape{ 2, 5 }, array::Shape{ 2, 4 }, array::Shape{ 2, 2, 2 }, array::Shape{ 2, 3, 2 } })
            {
                CAPTURE(shape.toString());
                CHECK(getStatusCode(
                          stage->write(paths, "points", range(static_cast<int64_t>(shape.size())).reshape(shape))) ==
                      StatusCode::eInvalidArgument);
            }
            CHECK(readPrim(*stage, "/B") == std::vector<float>{ 10, 11, 12, 13, 14, 15 });
            CHECK(readPrim(*stage, "/A") == std::vector<float>{ 16, 17, 18, 19, 20, 21 });

            // OVStage also takes each prim's points flattened into one row; OpenUSD takes a flat row of one point only.
            const auto flat = stage->write(paths, "points", range(12).reshape(array::Shape{ 2, 6 }));
            if (backend == Backend::eOvStage)
            {
                REQUIRE_UNARY(flat.hasValue());
                CHECK(readPrim(*stage, "/A") == std::vector<float>{ 16, 17, 18, 19, 20, 21 });
            }
            else
            {
                CHECK(getStatusCode(flat) == StatusCode::eInvalidArgument);
            }
        }
    }

    TEST_CASE("definePrim | removePrim")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeCreatedStage(backend);
            REQUIRE_UNARY(stage->definePrim(std::vector<std::string>{ "/World/A", "/World/B" }, "Xform").hasValue());
            CHECK_UNARY(isPrimValid(*stage, "/World/A"));
            CHECK_UNARY(isPrimValid(*stage, "/World/B"));
            CHECK(getStatusCode(stage->definePrim("not a path", "Xform")) == StatusCode::eInvalidArgument);
            CHECK_UNARY(stage->definePrim("/World/A", "Xform").hasValue());
            CHECK(getStatusCode(stage->definePrim("/World/A", "Cube")) == StatusCode::eAlreadyExists);

            REQUIRE_UNARY(stage->definePrim("/World/A/Child", "Xform").hasValue());
            REQUIRE_UNARY(stage->removePrim("/World/A").hasValue());
            // Descendants are removed with their ancestor on every backend
            CHECK_UNARY_FALSE(isPrimValid(*stage, "/World/A/Child"));
            CHECK_UNARY_FALSE(isPrimValid(*stage, "/World/A"));
            CHECK_UNARY(isPrimValid(*stage, "/World/B"));
            CHECK(getStatusCode(stage->removePrim("/World/A")) == StatusCode::eNotFound);
        }
    }

    TEST_CASE("movePrim")
    {
        SUBCASE("openusd")
        {
            auto stage = makeCreatedStage(Backend::eOpenUsd);
            REQUIRE_UNARY(stage->definePrim(std::vector<std::string>{ "/World/A", "/World/B" }, "Xform").hasValue());

            REQUIRE_UNARY(stage->movePrim("/World/A", "/World/C").hasValue());
            CHECK_UNARY_FALSE(isPrimValid(*stage, "/World/A"));
            CHECK_UNARY(isPrimValid(*stage, "/World/C"));

            CHECK(getStatusCode(stage->movePrim("/World/C", "/World/B")) == StatusCode::eAlreadyExists);
            CHECK(getStatusCode(stage->movePrim("/World/Missing", "/World/D")) == StatusCode::eNotFound);
            CHECK(getStatusCode(stage->movePrim("/World/C", "/Missing/D")) == StatusCode::eInvalidArgument);
        }

        SUBCASE("ovstage")
        {
            auto stage = makeCreatedStage(Backend::eOvStage);
            REQUIRE_UNARY(stage->definePrim("/World/A", "Xform").hasValue());
            CHECK(getStatusCode(stage->movePrim("/World/A", "/World/C")) == StatusCode::eNotSupported);
        }
    }

    TEST_CASE("createPrimAttribute | removePrimAttribute")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeCreatedStage(backend);
            REQUIRE_UNARY(stage->definePrim("/World/A", "Xform").hasValue());

            REQUIRE_UNARY(stage->createPrimAttribute("/World/A", "mass", "float").hasValue());
            CHECK_UNARY(stage->createPrimAttribute("/World/A", "mass", "float").hasValue());
            CHECK(getStatusCode(stage->createPrimAttribute("/World/A", "mass", "double")) == StatusCode::eInvalidArgument);
            CHECK(getStatusCode(stage->createPrimAttribute("/World/A", "other", "unknownType")) ==
                  StatusCode::eInvalidArgument);
            CHECK(getStatusCode(stage->createPrimAttribute("/World/Missing", "mass", "float")) == StatusCode::eNotFound);

            REQUIRE_UNARY(stage->removePrimAttribute("/World/A", "mass").hasValue());
            CHECK(getStatusCode(stage->removePrimAttribute("/World/A", "mass")) == StatusCode::eNotFound);
        }
    }

    TEST_CASE("getPrimAttributeConnections | setPrimAttributeConnections")
    {
        SUBCASE("OpenUSD")
        {
            auto stage = makeCreatedStage(Backend::eOpenUsd);
            const std::vector<std::string> materials{ "/World/A", "/World/B" };
            const std::vector<std::string> shaders{ "/World/A/Shader", "/World/B/Shader" };
            REQUIRE_UNARY(stage->definePrim(materials, "Material").hasValue());
            REQUIRE_UNARY(stage->definePrim(shaders, "Shader").hasValue());
            REQUIRE_UNARY(stage->createPrimAttribute(shaders, "outputs:surface", "token").hasValue());

            const std::vector<AttributeConnections> sources{ { "/World/A/Shader.outputs:surface" },
                                                             { "/World/B/Shader.outputs:surface" } };
            REQUIRE_UNARY(stage->setPrimAttributeConnections(materials, "outputs:surface", sources).hasValue());
            const auto connections = stage->getPrimAttributeConnections(materials, "outputs:surface");
            REQUIRE_UNARY(connections.hasValue());
            CHECK_EQ(connections.getValue(), sources);
            // A missing attribute has no connection sources
            const auto missing = stage->getPrimAttributeConnections("/World/A", "outputs:missing");
            REQUIRE_UNARY(missing.hasValue());
            CHECK_EQ(missing.getValue(), std::vector<AttributeConnections>{ {} });

            CHECK(getStatusCode(stage->setPrimAttributeConnections(materials, "outputs:surface", { sources[0] })) ==
                  StatusCode::eInvalidArgument);
            CHECK(getStatusCode(stage->setPrimAttributeConnections("/World/A", "outputs:surface", { { "/World/A" } })) ==
                  StatusCode::eInvalidArgument);
            CHECK(getStatusCode(stage->setPrimAttributeConnections("/World/A", "outputs:missing", { {} })) ==
                  StatusCode::eNotFound);
            CHECK(getStatusCode(stage->getPrimAttributeConnections("/World/Missing", "outputs:surface")) ==
                  StatusCode::eNotFound);
        }

        SUBCASE("ovstage")
        {
            auto stage = makeCreatedStage(Backend::eOvStage);
            REQUIRE_UNARY(stage->definePrim("/World/A", "Material").hasValue());
            CHECK(getStatusCode(stage->getPrimAttributeConnections("/World/A", "outputs:surface")) ==
                  StatusCode::eNotSupported);
            CHECK(getStatusCode(stage->setPrimAttributeConnections("/World/A", "outputs:surface", { {} })) ==
                  StatusCode::eNotSupported);
        }

        SUBCASE("Uncreated stage")
        {
            auto stage = makeUsdContext(Backend::eOpenUsd);
            CHECK(getStatusCode(stage->getPrimAttributeConnections("/World/A", "outputs:surface")) ==
                  StatusCode::ePreconditionFailed);
            CHECK(getStatusCode(stage->setPrimAttributeConnections("/World/A", "outputs:surface", { {} })) ==
                  StatusCode::ePreconditionFailed);
        }
    }

    TEST_CASE("applyApi | removeApi")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeCreatedStage(backend);
            const std::vector<std::string> paths{ "/World/A", "/World/B" };
            REQUIRE_UNARY(stage->definePrim(paths, "Xform").hasValue());

            const auto applied = stage->applyApi(paths, "PhysicsRigidBodyAPI");
            REQUIRE_UNARY(applied.hasValue());
            CHECK_EQ(applied.getValue(), std::vector<bool>{ true, true });
            // Applying twice succeeds
            const auto reapplied = stage->applyApi("/World/A", "PhysicsRigidBodyAPI");
            REQUIRE_UNARY(reapplied.hasValue());
            CHECK_EQ(reapplied.getValue(), std::vector<bool>{ true });
            const auto appliedInstance = stage->applyApi("/World/A", "PhysicsDriveAPI", "angular");
            REQUIRE_UNARY(appliedInstance.hasValue());
            CHECK_EQ(appliedInstance.getValue(), std::vector<bool>{ true });

            const auto removed = stage->removeApi(paths, "PhysicsRigidBodyAPI");
            REQUIRE_UNARY(removed.hasValue());
            CHECK_EQ(removed.getValue(), std::vector<bool>{ true, true });
            // Removing a schema that is not applied succeeds
            const auto removedAgain = stage->removeApi("/World/A", "PhysicsRigidBodyAPI");
            REQUIRE_UNARY(removedAgain.hasValue());
            CHECK_EQ(removedAgain.getValue(), std::vector<bool>{ true });

            CHECK(getStatusCode(stage->removeApi("/World/Missing", "PhysicsRigidBodyAPI")) == StatusCode::eNotFound);
            if (backend == Backend::eOpenUsd)
            {
                CHECK(getStatusCode(stage->applyApi(paths, "UnknownAPI")) == StatusCode::eInvalidArgument);
            }
        }
    }

    TEST_CASE("Variants")
    {
        SUBCASE("openusd")
        {
            auto stage = makeUsdContext(Backend::eOpenUsd);
            REQUIRE_UNARY(stage->create(StageSource(getResourcePath("variant.usda"))).hasValue());
            const std::string path = "/World/Sphere";

            const auto sets = stage->getVariantSets(path);
            REQUIRE_UNARY(sets.hasValue());
            REQUIRE_EQ(sets.getValue().size(), 1);
            CHECK_EQ(sets.getValue()[0].at("color"), std::vector<std::string>{ "blue", "red" });
            CHECK_EQ(sets.getValue()[0].at("radius"), std::vector<std::string>{ "large", "small" });

            const auto initial = stage->getVariantSelection(path);
            REQUIRE_UNARY(initial.hasValue());
            CHECK_EQ(initial.getValue()[0], VariantSelection{ { "color", "red" }, { "radius", "small" } });

            REQUIRE_UNARY(stage->setVariantSelection(path, { { "color", "blue" } }).hasValue());
            const auto selected = stage->getVariantSelection(std::vector<std::string>{ path, "/World" });
            REQUIRE_UNARY(selected.hasValue());
            CHECK_EQ(selected.getValue()[0], VariantSelection{ { "color", "blue" }, { "radius", "small" } });
            CHECK_UNARY(selected.getValue()[1].empty());

            CHECK(getStatusCode(stage->setVariantSelection(path, { { "color", "green" } })) ==
                  StatusCode::eInvalidArgument);
            CHECK(getStatusCode(stage->setVariantSelection(path, { { "shape", "round" } })) ==
                  StatusCode::eInvalidArgument);
        }

        SUBCASE("ovstage")
        {
            auto stage = makeUsdContext(Backend::eOvStage);
            REQUIRE_UNARY(stage->create(StageSource(getResourcePath("variant.usda"))).hasValue());
            CHECK(getStatusCode(stage->getVariantSets("/World/Sphere")) == StatusCode::eNotSupported);
            CHECK(getStatusCode(stage->setVariantSelection("/World/Sphere", { { "color", "blue" } })) ==
                  StatusCode::eNotSupported);
        }
    }

    TEST_CASE("addReferenceToStage")
    {
        auto stage = makeCreatedStage(Backend::eOpenUsd);
        const std::string usdPath = getResourcePath("reference.usda");

        REQUIRE_UNARY(stage->addReferenceToStage(usdPath, std::vector<std::string>{ "/A", "/B" }, "Xform").hasValue());
        CHECK_UNARY(isPrimValid(*stage, "/A/Child"));
        CHECK_UNARY(isPrimValid(*stage, "/B/Child"));

        CHECK(getStatusCode(stage->addReferenceToStage("", "/C", "Xform")) == StatusCode::eInvalidArgument);
        // A reference that cannot be opened is reported by the backend as a generic failure
        CHECK(getStatusCode(stage->addReferenceToStage("missing.usda", "/C", "Xform")) == StatusCode::eInternalError);

        auto ovStage = makeCreatedStage(Backend::eOvStage);
        CHECK(getStatusCode(ovStage->addReferenceToStage(usdPath, "/A", "Xform")) == StatusCode::eNotSupported);
    }

    TEST_CASE("setParameter | getParameter")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeCreatedStage(backend);

            const std::vector<std::pair<std::string, Parameter>> parameters{
                { "up-axis", std::string("Z") },        { "meters-per-unit", 1.0 },
                { "kilograms-per-unit", int64_t{ 1 } }, { "start-time-code", 10.0 },
                { "end-time-code", int64_t{ 100 } },    { "time-codes-per-second", 30.0 },
            };
            for (const auto& [name, value] : parameters)
            {
                CAPTURE(name);
                if (backend == Backend::eOvStage)
                {
                    // OVStage stores no stage metadata
                    CHECK(getStatusCode(stage->setParameter("stage", name, value)) == StatusCode::eNotSupported);
                    CHECK(getStatusCode(stage->getParameter("stage", name)) == StatusCode::eNotSupported);
                    continue;
                }
                REQUIRE_UNARY(stage->setParameter("stage", name, value).hasValue());
                const auto stored = stage->getParameter("stage", name);
                REQUIRE_UNARY(stored.hasValue());
                if (const auto* integer = std::get_if<int64_t>(&value))
                {
                    CHECK_EQ(std::get<double>(stored.getValue()), static_cast<double>(*integer));
                }
                else
                {
                    CHECK_EQ(stored.getValue(), value);
                }
            }
            if (backend == Backend::eOpenUsd)
            {
                // Numeric parameters are stored in single precision
                REQUIRE_UNARY(stage->setParameter("stage", "start-time-code", 0.01).hasValue());
                CHECK_EQ(std::get<double>(stage->getParameter("stage", "start-time-code").getValue()),
                         doctest::Approx(0.01).epsilon(1e-6));

                // The up axis is case-insensitive
                REQUIRE_UNARY(stage->setParameter("stage", "up-axis", std::string("z")).hasValue());
                CHECK_EQ(std::get<std::string>(stage->getParameter("stage", "up-axis").getValue()), "Z");
            }

            // The up axis and units accept only the simulation stage convention, before the backend is asked
            for (const auto& [name, value] :
                 std::vector<std::pair<std::string, Parameter>>{ { "up-axis", std::string("Y") },
                                                                 { "up-axis", std::string("X") },
                                                                 { "meters-per-unit", 0.01 },
                                                                 { "meters-per-unit", 1.00001 },
                                                                 { "kilograms-per-unit", int64_t{ 2 } } })
            {
                CAPTURE(name);
                CHECK(getStatusCode(stage->setParameter("stage", name, value)) == StatusCode::eInvalidArgument);
            }
            // The refusal gives the value required and the value given.
            for (const auto& [name, value, message] : std::vector<std::tuple<std::string, Parameter, std::string>>{
                     { "up-axis", std::string("Y"),
                       "Parameter 'up-axis' must be \"Z\" (simulation stages are Z-up); got \"Y\"" },
                     { "meters-per-unit", 2.0,
                       "Parameter 'meters-per-unit' must be 1 (simulation stages are in meters); got 2" },
                     { "kilograms-per-unit", 0.001,
                       "Parameter 'kilograms-per-unit' must be 1 (simulation stages are in kilograms); got 0.001" },
                     // Units are compared as stored, in single precision: 0.99999901 stores as 0.99999899, outside
                     // 1e-6.
                     { "meters-per-unit", 0.99999901,
                       "Parameter 'meters-per-unit' must be 1 (simulation stages are in meters); got 0.99999901" } })
            {
                CAPTURE(name);
                const auto refused = stage->setParameter("stage", name, value);
                REQUIRE_UNARY_FALSE(refused.hasValue());
                CHECK_EQ(refused.getError().code, StatusCode::eInvalidArgument);
                CHECK_EQ(refused.getError().message, message);
            }
            if (backend == Backend::eOpenUsd)
            {
                REQUIRE_UNARY(stage->setParameter("stage", "meters-per-unit", 1.0000005).hasValue());
                REQUIRE_UNARY(stage->setParameter("stage", "kilograms-per-unit", 0.9999995).hasValue());
                CHECK_EQ(std::get<std::string>(stage->getParameter("stage", "up-axis").getValue()), "Z");
                CHECK_EQ(std::get<double>(stage->getParameter("stage", "meters-per-unit").getValue()),
                         doctest::Approx(1.0).epsilon(1e-6));
            }

            CHECK(getStatusCode(stage->setParameter("stage", "up-axis", 1.0)) == StatusCode::eInvalidArgument);
            CHECK(getStatusCode(stage->setParameter("stage", "meters-per-unit", true)) == StatusCode::eInvalidArgument);
            CHECK(getStatusCode(stage->setParameter("stage", "unknown", 1.0)) == StatusCode::eInvalidArgument);
            CHECK(getStatusCode(stage->setParameter("physics", "meters-per-unit", 1.0)) == StatusCode::eInvalidArgument);
            CHECK(getStatusCode(stage->getParameter("stage", "unknown")) == StatusCode::eNotFound);
            CHECK(getStatusCode(stage->getParameter("physics", "meters-per-unit")) == StatusCode::eNotFound);
        }
    }

    TEST_CASE("create() authors the simulation stage convention")
    {
        auto openUsd = makeCreatedStage(Backend::eOpenUsd);
        CHECK_EQ(std::get<std::string>(openUsd->getParameter("stage", "up-axis").getValue()), "Z");
        CHECK_EQ(std::get<double>(openUsd->getParameter("stage", "meters-per-unit").getValue()), 1.0);
        CHECK_EQ(std::get<double>(openUsd->getParameter("stage", "kilograms-per-unit").getValue()), 1.0);

        auto ovStage = makeCreatedStage(Backend::eOvStage);
        auto axis = ovStage->read(std::vector<std::string>{ "/" }, "usd-metadata:upAxis");
        REQUIRE_UNARY(axis.hasValue());
        CHECK_EQ(std::get<Values::StringList>(axis.getValue().getStorage()), Values::StringList{ "Z" });
        for (const std::string field : { "metersPerUnit", "kilogramsPerUnit" })
        {
            CAPTURE(field);
            auto units = ovStage->read(std::vector<std::string>{ "/" }, "usd-metadata:" + field);
            REQUIRE_UNARY(units.hasValue());
            CHECK_EQ(getDoubles(units.getValue()), std::vector<std::vector<double>>{ { 1.0 } });
        }
        auto attached = makeUsdContext(Backend::eOvStage);
        CHECK_UNARY(attached->attach(ovStage->getStageId()).hasValue());
    }

    TEST_CASE("OVStage create(source) refuses a stage outside the simulation stage convention")
    {
        TemporaryDirectory directory;
        struct Departure
        {
            std::string name;
            std::string metadata;
            std::string found;
            std::string toAuthor;
        };
        // OVStage reads unauthored metadata as USD's fallbacks: Y up, 0.01 meters per unit and 1 kilogram per unit.
        const std::vector<Departure> departures{
            { "Y up", "upAxis = \"Y\"\n    metersPerUnit = 1\n    kilogramsPerUnit = 1",
              "it has upAxis = \"Y\", metersPerUnit = 1, kilogramsPerUnit = 1", "Author upAxis = \"Z\" in" },
            { "centimeters", "upAxis = \"Z\"\n    metersPerUnit = 0.01\n    kilogramsPerUnit = 1",
              "metersPerUnit = 0.01", "Author metersPerUnit = 1 in" },
            { "grams", "upAxis = \"Z\"\n    metersPerUnit = 1\n    kilogramsPerUnit = 0.001",
              "kilogramsPerUnit = 0.001", "Author kilogramsPerUnit = 1 in" },
            { "outside the tolerance", "upAxis = \"Z\"\n    metersPerUnit = 1.000002\n    kilogramsPerUnit = 1",
              "metersPerUnit = 1.000002", "Author metersPerUnit = 1 in" },
            { "unauthored", "", "it has upAxis = \"Y\", metersPerUnit = 0.01, kilogramsPerUnit = 1",
              "Author upAxis = \"Z\", metersPerUnit = 1 in" },
        };
        for (const auto& departure : departures)
        {
            CAPTURE(departure.name);
            const std::string text = "#usda 1.0\n(\n    " + departure.metadata + "\n)\ndef Xform \"World\"\n{\n}\n";
            const auto path = (directory.path / "stage.usda").string();
            {
                std::ofstream(path) << text;
            }
            auto stage = makeUsdContext(Backend::eOvStage);
            for (const StageSource& source : { StageSource(SerializedUsd{ text, std::nullopt }), StageSource(path) })
            {
                // Stage identifiers increase, so the stages opened between these two are the ones create() opened.
                const int64_t before = isaacsim::usd::ovstage::createStage();
                REQUIRE_UNARY(isaacsim::usd::ovstage::closeStage(before));
                const auto created = stage->create(source);
                const int64_t after = isaacsim::usd::ovstage::createStage();
                REQUIRE_UNARY(isaacsim::usd::ovstage::closeStage(after));
                CHECK_GT(after, before + 1);
                for (int64_t opened = before + 1; opened < after; ++opened)
                {
                    CHECK_UNARY_FALSE(isaacsim::usd::ovstage::isStageValid(opened));
                }
                REQUIRE_UNARY_FALSE(created.hasValue());
                CHECK_EQ(created.getError().code, StatusCode::eInvalidArgument);
                const auto& message = created.getError().message;
                CHECK_NE(message.find(departure.found), std::string::npos);
                CHECK_NE(message.find("simulation stages require upAxis = \"Z\", metersPerUnit = 1, "
                                      "kilogramsPerUnit = 1 (within 1e-06)"),
                         std::string::npos);
                CHECK_NE(message.find(departure.toAuthor), std::string::npos);
                // The refused stage is closed, and the object stays uncreated.
                CHECK_EQ(stage->getStageId(), -1);
                CHECK_EQ(stage->getStagePointer(), nullptr);
            }
            CHECK_NE(stage->create(path).getError().message.find("Stage '" + path + "'"), std::string::npos);

            // OpenUSD opens it, for inspection or conversion.
            auto authoring = makeUsdContext(Backend::eOpenUsd);
            CHECK_UNARY(authoring->create(path).hasValue());
        }

        // Within the tolerance, and with referenced layers that depart from the convention, the stage is accepted.
        const auto referenced = (directory.path / "referenced.usda").string();
        {
            std::ofstream(referenced) << "#usda 1.0\n(\n    upAxis = \"Y\"\n    metersPerUnit = 0.01\n)\n"
                                         "def Xform \"Asset\"\n{\n}\n";
        }
        auto stage = makeUsdContext(Backend::eOvStage);
        REQUIRE_UNARY(stage
                          ->create(SerializedUsd{ "#usda 1.0\n(\n    upAxis = \"Z\"\n    metersPerUnit = 1.0000009\n"
                                                  "    kilogramsPerUnit = 0.9999991\n)\ndef Xform \"World\" (\n"
                                                  "    references = @" +
                                                      referenced + "@</Asset>\n)\n{\n}\n",
                                                  std::nullopt })
                          .hasValue());
        CHECK_UNARY(isPrimValid(*stage, "/World"));

        // USD reads stage metadata from the root layer only, so a sublayer's metadata neither fixes nor breaks a stage.
        const auto zUp = (directory.path / "zup.usda").string();
        {
            std::ofstream(zUp) << ISAACSIM_TEST_STAGE_HEADER;
        }
        auto sublayered = makeUsdContext(Backend::eOvStage);
        const auto onlySublayers =
            sublayered->create(SerializedUsd{ "#usda 1.0\n(\n    subLayers = [@" + zUp + "@]\n)\n", std::nullopt });
        REQUIRE_UNARY_FALSE(onlySublayers.hasValue());
        CHECK_NE(onlySublayers.getError().message.find("it has upAxis = \"Y\", metersPerUnit = 0.01"), std::string::npos);
        CHECK_UNARY(
            sublayered
                ->create(SerializedUsd{ "#usda 1.0\n(\n    upAxis = \"Z\"\n    metersPerUnit = 1\n    subLayers = [@" +
                                            referenced + "@]\n)\n",
                                        std::nullopt })
                .hasValue());
    }

    TEST_CASE("OVStage attach() refuses a stage outside the simulation stage convention")
    {
        namespace ovstage = isaacsim::usd::ovstage;
        const int64_t yUp = ovstage::importStageFromString("#usda 1.0\n(\n    upAxis = \"Y\"\n)\n");
        REQUIRE_NE(yUp, -1);
        auto stage = makeUsdContext(Backend::eOvStage);
        const auto attached = stage->attach(yUp);
        REQUIRE_UNARY_FALSE(attached.hasValue());
        CHECK_EQ(attached.getError().code, StatusCode::eInvalidArgument);
        CHECK_NE(attached.getError().message.find("OVStage stage " + std::to_string(yUp) +
                                                  " is not a simulation stage: it has upAxis = \"Y\""),
                 std::string::npos);
        CHECK_EQ(stage->getStageId(), -1);
        // The refused stage stays open for its owner.
        CHECK_UNARY(ovstage::isStageValid(yUp));
        CHECK_UNARY(ovstage::closeStage(yUp));

        // A stage without the metadata at all, as a native one that was not populated from USD, names the fields to
        // add.
        const int64_t native = ovstage::createStage();
        REQUIRE_NE(native, -1);
        const auto bare = stage->attach(native);
        REQUIRE_UNARY_FALSE(bare.hasValue());
        CHECK_NE(bare.getError().message.find(
                     "it has upAxis unauthored, metersPerUnit unauthored, kilogramsPerUnit unauthored"),
                 std::string::npos);
        // An unauthored kilogramsPerUnit reads as its fallback, 1, so only the axis and meters are named, with the
        // remedy for a native stage.
        CHECK_NE(bare.getError().message.find("Create the stage with createSimulationStage() in C++ or "
                                              "make_usd_context(Backend.OVSTAGE).create() without a source in "
                                              "Python, or write \"Z\" to usd-metadata:upAxis and 1 to "
                                              "usd-metadata:metersPerUnit on its root prim."),
                 std::string::npos);
        CHECK_EQ(stage->getStageId(), -1);
        CHECK_UNARY(ovstage::closeStage(native));

        // A native stage that holds the axis and meters, but no kilogramsPerUnit, is attached, as a USD stage that does
        // not author kilogramsPerUnit is.
        const int64_t withoutMass = ovstage::createSimulationStage();
        REQUIRE_UNARY(ovstage::removePrimAttribute(withoutMass, "/", "usd-metadata:kilogramsPerUnit"));
        CHECK_UNARY(stage->attach(withoutMass).hasValue());
        CHECK_UNARY(stage->close().hasValue());
        CHECK_UNARY(ovstage::closeStage(withoutMass));

        // OpenUSD attaches any stage.
        const int64_t openUsdStage =
            isaacsim::usd::openusd::importStageFromString("#usda 1.0\n(\n    upAxis = \"Y\"\n)\n");
        auto openUsd = makeUsdContext(Backend::eOpenUsd);
        CHECK_UNARY(openUsd->attach(openUsdStage).hasValue());
        CHECK_UNARY(openUsd->close().hasValue());
        isaacsim::usd::openusd::closeStage(openUsdStage);
    }

    TEST_CASE("isA | hasApi")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeCreatedStage(backend);
            const std::vector<std::string> paths{ "/World/Cube", "/World/Group" };
            REQUIRE_UNARY(stage->definePrim("/World/Cube", "Cube").hasValue());
            REQUIRE_UNARY(stage->definePrim("/World/Group", "Xform").hasValue());

            const auto cubes = stage->isA(paths, "Cube");
            REQUIRE_UNARY(cubes.hasValue());
            CHECK_EQ(cubes.getValue(), std::vector<bool>{ true, false });

            REQUIRE_UNARY(stage->applyApi("/World/Cube", "PhysicsRigidBodyAPI").hasValue());
            const auto applied = stage->hasApi(paths, "PhysicsRigidBodyAPI");
            REQUIRE_UNARY(applied.hasValue());
            CHECK_EQ(applied.getValue(), std::vector<bool>{ true, false });

            CHECK(getStatusCode(stage->isA("/World/Missing", "Cube")) == StatusCode::eNotFound);
            // Schema inheritance is resolved for every backend
            const auto xformables = stage->isA(paths, "Xformable");
            REQUIRE_UNARY(xformables.hasValue());
            CHECK_EQ(xformables.getValue(), std::vector<bool>{ true, true });
            const auto gprims = stage->isA(paths, "Gprim");
            REQUIRE_UNARY(gprims.hasValue());
            CHECK_EQ(gprims.getValue(), std::vector<bool>{ true, false });
            if (backend == Backend::eOpenUsd)
            {
                // Schema type names are validated by OpenUSD only
                CHECK(getStatusCode(stage->isA(paths, "UnknownType")) == StatusCode::eInvalidArgument);
                CHECK(getStatusCode(stage->hasApi(paths, "UnknownAPI")) == StatusCode::eInvalidArgument);
            }
        }
    }

    TEST_CASE("Generated hierarchy attributes")
    {
        for (const auto backend : g_kBackends)
        {
            CAPTURE(getBackendName(backend));
            auto stage = makeCreatedStage(backend);
            REQUIRE_UNARY(stage->definePrim(std::vector<std::string>{ "/World/A", "/World/B" }, "Xform").hasValue());
            REQUIRE_UNARY(stage->applyApi("/World/A", "PhysicsRigidBodyAPI").hasValue());

            const auto types = stage->read(std::vector<std::string>{ "/World/A", "/" }, "usd-prim-type");
            REQUIRE_UNARY(types.hasValue());
            CHECK_EQ(std::get<Values::StringList>(types.getValue().getStorage()), Values::StringList{ "Xform", "" });

            const auto parents = stage->read(std::vector<std::string>{ "/World/A", "/" }, "usd-parent");
            REQUIRE_UNARY(parents.hasValue());
            CHECK_EQ(std::get<Values::StringList>(parents.getValue().getStorage()), Values::StringList{ "/World", "" });

            const auto children = stage->read(std::vector<std::string>{ "/", "/World", "/World/A" }, "usd-children");
            REQUIRE_UNARY(children.hasValue());
            auto childLists = std::get<Values::NestedStringList>(children.getValue().getStorage());
            REQUIRE_EQ(childLists.size(), 3);
            std::sort(childLists[1].begin(), childLists[1].end());
            CHECK_EQ(childLists[0], Values::StringList{ "/World" });
            CHECK_EQ(childLists[1], Values::StringList{ "/World/A", "/World/B" });
            CHECK_UNARY(childLists[2].empty());

            const auto schemas = stage->read(std::vector<std::string>{ "/World/A", "/World/B" }, "usd-schemas");
            REQUIRE_UNARY(schemas.hasValue());
            CHECK_EQ(std::get<Values::NestedStringList>(schemas.getValue().getStorage()),
                     Values::NestedStringList{ { "PhysicsRigidBodyAPI" }, {} });

            // Hierarchy attributes are read-only, and missing prims fail as for any read
            CHECK(getStatusCode(stage->write("/World/A", "usd-prim-type", Values(std::string("Cube")))) ==
                  StatusCode::eInvalidArgument);
            CHECK(getStatusCode(stage->read("/World/Missing", "usd-children")) == StatusCode::eInvalidArgument);
        }
    }

    TEST_CASE("Generated transform attributes")
    {
        auto stage = makeCreatedStage(Backend::eOpenUsd);
        const std::vector<std::string> paths{ "/World", "/World/A" };
        REQUIRE_UNARY(stage->definePrim(paths, "Xform").hasValue());
        REQUIRE_UNARY(stage->write(paths, "xform:op-order:reset", Values(std::string("reset"))).hasValue());

        // A single row is broadcast to every path
        REQUIRE_UNARY(
            stage->write(paths, "xform:local:translation", array::Array(std::vector<double>{ 1.0, 2.0, 3.0 })).hasValue());
        const auto translations = stage->read(paths, "xform:local:translation");
        REQUIRE_UNARY(translations.hasValue());
        CHECK_EQ(getDoubles(translations.getValue()),
                 std::vector<std::vector<double>>{ { 1.0, 2.0, 3.0 }, { 1.0, 2.0, 3.0 } });

        const auto positions = stage->read("/World/A", "xform:world:position");
        REQUIRE_UNARY(positions.hasValue());
        CHECK_EQ(getDoubles(positions.getValue()), std::vector<std::vector<double>>{ { 2.0, 4.0, 6.0 } });

        REQUIRE_UNARY(
            stage->write("/World/A", "xform:local:scale", array::Array(std::vector<double>{ 2.0, 2.0, 2.0 })).hasValue());
        const auto scales = stage->read("/World/A", "xform:local:scale");
        REQUIRE_UNARY(scales.hasValue());
        CHECK_EQ(getDoubles(scales.getValue()), std::vector<std::vector<double>>{ { 2.0, 2.0, 2.0 } });

        const auto orientations = stage->read(paths, "xform:world:orientation");
        REQUIRE_UNARY(orientations.hasValue());
        CHECK_EQ(getDoubles(orientations.getValue()),
                 std::vector<std::vector<double>>{ { 0.0, 0.0, 0.0, 1.0 }, { 0.0, 0.0, 0.0, 1.0 } });

        CHECK(getStatusCode(stage->read(paths, "xform:op-order:reset")) == StatusCode::eInvalidArgument);
        CHECK(getStatusCode(stage->write(paths, "xform:local:translation", Values(std::string("x")))) ==
              StatusCode::eInvalidArgument);
        CHECK(getStatusCode(stage->write(paths, "xform:local:translation",
                                         array::Array(std::vector<double>{ 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0,
                                                                           9.0 }))) == StatusCode::eInvalidArgument);
    }

    TEST_CASE("Generated OVStage transform attributes on OpenUSD")
    {
        auto stage = makeCreatedStage(Backend::eOpenUsd);
        const std::vector<std::string> paths{ "/World", "/World/A" };
        REQUIRE_UNARY(stage->definePrim(paths, "Xform").hasValue());
        REQUIRE_UNARY(stage->definePrim("/World/Scope", "Scope").hasValue());
        REQUIRE_UNARY(stage->write(paths, "xform:op-order:reset", Values(std::string("reset"))).hasValue());

        // A single matrix, translating by (1, 2, 3), is broadcast to every path
        std::vector<double> translation{ 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0, 2.0, 3.0, 1.0 };
        REQUIRE_UNARY(stage->write(paths, "omni:xform", array::Array(translation)).hasValue());
        const auto locals = stage->read(paths, "omni:xform");
        REQUIRE_UNARY(locals.hasValue());
        CHECK_EQ(getDoubles(locals.getValue()), std::vector<std::vector<double>>{ translation, translation });
        CHECK_EQ(getDoubles(stage->read("/World/A", "xform:local:translation").getValue()),
                 std::vector<std::vector<double>>{ { 1.0, 2.0, 3.0 } });

        // World matrices compose the ancestors; a prim that is not Xformable, and the pseudo-root, read the world
        // transform they pass on.
        const auto worlds =
            stage->read(std::vector<std::string>{ "/World/A", "/World/Scope", "/" }, "omni:fabric:worldMatrix");
        REQUIRE_UNARY(worlds.hasValue());
        const auto worldRows = getDoubles(worlds.getValue());
        REQUIRE(worldRows.size() == 3);
        CHECK_EQ(std::vector<double>(worldRows[0].begin() + 12, worldRows[0].end()),
                 std::vector<double>{ 2.0, 4.0, 6.0, 1.0 });
        CHECK_EQ(std::vector<double>(worldRows[1].begin() + 12, worldRows[1].end()),
                 std::vector<double>{ 1.0, 2.0, 3.0, 1.0 });
        CHECK_EQ(std::vector<double>(worldRows[2].begin() + 12, worldRows[2].end()),
                 std::vector<double>{ 0.0, 0.0, 0.0, 1.0 });

        const auto resets = stage->read(paths, "omni:resetXformStack");
        REQUIRE_UNARY(resets.hasValue());
        const auto& flags = std::get<array::Array>(resets.getValue().getStorage());
        CHECK(flags.shape()[0] == 2);
        CHECK(flags.shape()[1] == 1);
        CHECK(flags.flatten().get<std::vector<bool>>() == std::vector<bool>{ false, false });

        // Reset flags are writable: one adds `!resetXformStack!` to the prim's operation order.
        REQUIRE_UNARY(
            stage->write(paths, "omni:resetXformStack", array::Array(std::vector<bool>{ false, true })).hasValue());
        CHECK(std::get<array::Array>(stage->read(paths, "omni:resetXformStack").getValue().getStorage())
                  .flatten()
                  .get<std::vector<bool>>() == std::vector<bool>{ false, true });
        CHECK(isaacsim::usd::openusd::getXformResetXformStacks(stage->getStageId(), { "/World/A" }) ==
              std::vector<bool>{ true });
        // A single flag is broadcast to every path.
        REQUIRE_UNARY(stage->write(paths, "omni:resetXformStack", array::Array(true)).hasValue());
        CHECK(std::get<array::Array>(stage->read(paths, "omni:resetXformStack").getValue().getStorage())
                  .flatten()
                  .get<std::vector<bool>>() == std::vector<bool>{ true, true });
        REQUIRE_UNARY(stage->write(paths, "omni:resetXformStack", array::Array(false)).hasValue());
        CHECK(std::get<array::Array>(stage->read(paths, "omni:resetXformStack").getValue().getStorage())
                  .flatten()
                  .get<std::vector<bool>>() == std::vector<bool>{ false, false });
        // A prim that is not Xformable cannot reset, and another flag count fails.
        CHECK(getStatusCode(stage->write("/World/Scope", "omni:resetXformStack",
                                         array::Array(std::vector<bool>{ true }))) == StatusCode::eInvalidArgument);
        CHECK(getStatusCode(
                  stage->write(paths, "omni:resetXformStack", array::Array(std::vector<bool>{ true, true, true }))) ==
              StatusCode::eInvalidArgument);
        // World matrices are read-only, and local matrices need an Xformable prim
        CHECK(getStatusCode(stage->write(paths, "omni:fabric:worldMatrix", array::Array(translation))) ==
              StatusCode::eInvalidArgument);
        CHECK(getStatusCode(stage->read("/World/Scope", "omni:xform")) == StatusCode::eInvalidArgument);
        CHECK(getStatusCode(stage->read("/World/Missing", "omni:xform")) == StatusCode::eInvalidArgument);
    }

    TEST_CASE("Both backends refuse a local matrix that is not a finite affine transform")
    {
        const std::vector<double> translation{ 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                                               0.0, 0.0, 1.0, 0.0, 1.0, 2.0, 3.0, 1.0 };
        auto nonFinite = translation;
        nonFinite[0] = std::nan("");
        auto projective = translation;
        projective[3] = 0.5;
        for (const auto backend : { Backend::eOpenUsd, Backend::eOvStage })
        {
            CAPTURE(static_cast<int>(backend));
            auto stage = makeCreatedStage(backend);
            const std::vector<std::string> paths{ "/World", "/World/A" };
            REQUIRE_UNARY(stage->definePrim(paths, "Xform").hasValue());
            if (backend == Backend::eOpenUsd)
            {
                REQUIRE_UNARY(stage->write(paths, "xform:op-order:reset", Values(std::string("reset"))).hasValue());
            }
            Values typed{ array::Array(std::vector<std::vector<double>>{ translation, translation }) };
            typed.setTypeName("matrix4d");
            REQUIRE_UNARY(stage->write(paths, "omni:xform", typed).hasValue());

            for (const auto& invalid : { nonFinite, projective })
            {
                Values values{ array::Array(std::vector<std::vector<double>>{ translation, invalid }) };
                values.setTypeName("matrix4d");
                CHECK(getStatusCode(stage->write(paths, "omni:xform", values)) == StatusCode::eInvalidArgument);
            }
            const auto locals = stage->read(paths, "omni:xform");
            REQUIRE_UNARY(locals.hasValue());
            CHECK_EQ(getDoubles(locals.getValue()), std::vector<std::vector<double>>{ translation, translation });

            // A singular matrix, a zero scale, cannot be factored into ops on OpenUSD; OVStage stores it.
            auto zeroScale = translation;
            zeroScale[0] = 0.0;
            Values singular{ array::Array(std::vector<std::vector<double>>{ zeroScale }) };
            singular.setTypeName("matrix4d");
            const auto written = stage->write(std::vector<std::string>{ "/World/A" }, "omni:xform", singular);
            if (backend == Backend::eOpenUsd)
            {
                CHECK(getStatusCode(written) == StatusCode::eInvalidArgument);
            }
            else
            {
                REQUIRE_UNARY(written.hasValue());
                CHECK_EQ(getDoubles(stage->read("/World/A", "omni:xform").getValue()),
                         std::vector<std::vector<double>>{ zeroScale });
            }
        }
    }

    TEST_CASE("A typed write creates the attribute on OVStage prims that lack it")
    {
        auto stage = makeCreatedStage(Backend::eOvStage);
        const std::vector<std::string> paths{ "/World", "/World/A" };
        REQUIRE_UNARY(stage->definePrim(paths, "Xform").hasValue());
        std::vector<double> translation{ 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0, 2.0, 3.0, 1.0 };

        // Without a type, the values do not say what to create
        CHECK(getStatusCode(stage->write(paths, "omni:xform", array::Array(translation))) == StatusCode::eNotFound);

        Values typed{ array::Array(translation) };
        typed.setTypeName("matrix4d");
        REQUIRE_UNARY(stage->write(paths, "omni:xform", typed).hasValue());
        const auto locals = stage->read(paths, "omni:xform");
        REQUIRE_UNARY(locals.hasValue());
        CHECK_EQ(getDoubles(locals.getValue()), std::vector<std::vector<double>>{ translation, translation });

        // An array type name is created as its USD array type
        Values samples{ array::Array(std::vector<std::vector<float>>{ { 1.f, 2.f }, { 3.f, 4.f } }) };
        samples.setTypeName("float_array");
        REQUIRE_UNARY(stage->write(paths, "samples", samples).hasValue());
        CHECK(isaacsim::usd::ovstage::getPrimAttributeTypeName(stage->getStageId(), "/World/A", "samples") == "float[]");
        CHECK(isaacsim::usd::ovstage::getPrimAttributeTypeName(stage->getStageId(), "/World/A", "omni:xform") ==
              "matrix4d");

        // A single typed string written to several prims is broadcast with its type, so it creates the attribute.
        Values token{ std::string("guide") };
        token.setTypeName("token");
        REQUIRE_UNARY(stage->write(paths, "purposeHint", token).hasValue());
        for (const auto* prim : { "/World", "/World/A" })
        {
            CHECK(isaacsim::usd::ovstage::getPrimAttributeTypeName(stage->getStageId(), prim, "purposeHint") == "token");
        }

        // An attribute that exists with another type is not recreated: the write fails as for untyped values.
        Values mismatched{ array::Array(std::vector<double>{ 1.0, 2.0, 3.0 }) };
        mismatched.setTypeName("double3");
        CHECK_FALSE(stage->write(paths, "samples", mismatched).hasValue());
        CHECK(isaacsim::usd::ovstage::getPrimAttributeTypeName(stage->getStageId(), "/World/A", "samples") == "float[]");
    }

    TEST_CASE("An OVStage multi-array write keeps the publication times of older values exact")
    {
        auto stage = makeCreatedStage(Backend::eOvStage);
        const std::vector<std::string> paths{ "/World/A", "/World/B" };
        REQUIRE_UNARY(stage->definePrim(paths, "Xform").hasValue());
        auto created = isaacsim::usd::ovstage::WorldState::create(stage->getStageId());
        REQUIRE_UNARY(created.hasValue());
        auto& state = *created.getValue();
        const auto mass = [&](const std::string& path)
        {
            const auto ordinal = state.getWriteFloor().getValue() + 1;
            REQUIRE_UNARY(
                state.write(Paths{ path }, "mass", Values(array::Array(std::vector<double>{ 1.0 })), ordinal).hasValue());
            REQUIRE_UNARY(
                state.advanceWriteFloor(ordinal, isaacsim::usd::ovstage::SealedWrites::eWorldStateOnly).hasValue());
            return ordinal;
        };
        const auto written = mass("/World/A");
        // Both prims hold the multi-array attribute, so they share their native columns.
        const array::Array row(std::vector<float>{ 1.f, 2.f });
        REQUIRE_UNARY(stage->write(paths, "samples", Values::ArrayList{ row, row }).hasValue());
        // B's later write changes the column, so only the multi-array publication's writers keep A exact.
        const auto later = mass("/World/B");
        std::vector<uint64_t> ordinals;
        REQUIRE_UNARY(state.read(Query(std::vector<std::string>{ "/World/A" }), "mass", later, &ordinals).hasValue());
        CHECK_EQ(ordinals, std::vector<uint64_t>{ written });
    }

    TEST_CASE("write broadcasts by declared type")
    {
        auto stage = makeCreatedStage(Backend::eOpenUsd);
        const std::vector<std::string> paths{ "/World/A", "/World/B" };
        REQUIRE_UNARY(stage->definePrim(paths, "Xform").hasValue());
        REQUIRE_UNARY(stage->createPrimAttribute(paths, "mass", "double").hasValue());
        REQUIRE_UNARY(stage->createPrimAttribute(paths, "offset", "double3").hasValue());
        REQUIRE_UNARY(stage->createPrimAttribute(paths, "samples", "double[]").hasValue());

        REQUIRE_UNARY(stage->write(paths, "mass", array::Array(4.0)).hasValue());
        CHECK_EQ(getDoubles(stage->read(paths, "mass").getValue()), std::vector<std::vector<double>>{ { 4.0 }, { 4.0 } });

        REQUIRE_UNARY(stage->write(paths, "offset", array::Array(std::vector<double>{ 1.0, 2.0, 3.0 })).hasValue());
        CHECK_EQ(getDoubles(stage->read(paths, "offset").getValue()),
                 std::vector<std::vector<double>>{ { 1.0, 2.0, 3.0 }, { 1.0, 2.0, 3.0 } });

        // Flat values are split into rows of the declared element count
        REQUIRE_UNARY(
            stage->write(paths, "offset", array::Array(std::vector<double>{ 1.0, 2.0, 3.0, 4.0, 5.0, 6.0 })).hasValue());
        CHECK_EQ(getDoubles(stage->read(paths, "offset").getValue()),
                 std::vector<std::vector<double>>{ { 1.0, 2.0, 3.0 }, { 4.0, 5.0, 6.0 } });

        // Array attribute types are not broadcast
        CHECK(getStatusCode(
                  stage->write(paths, "samples", array::Array(std::vector<std::vector<double>>{ { 1.0, 2.0 } }))) ==
              StatusCode::eInvalidArgument);
    }

    TEST_CASE("write broadcasts a single string")
    {
        auto stage = makeCreatedStage(Backend::eOpenUsd);
        const std::vector<std::string> paths{ "/World/A", "/World/B" };
        REQUIRE_UNARY(stage->definePrim(paths, "Xform").hasValue());
        REQUIRE_UNARY(stage->createPrimAttribute(paths, "label", "string").hasValue());
        REQUIRE_UNARY(stage->createPrimAttribute(paths, "tags", "token[]").hasValue());

        REQUIRE_UNARY(stage->write(paths, "purpose", Values(std::string("guide"))).hasValue());
        CHECK_EQ(std::get<Values::StringList>(stage->read(paths, "purpose").getValue().getStorage()),
                 Values::StringList{ "guide", "guide" });

        REQUIRE_UNARY(stage->write(paths, "label", Values::StringList{ "same" }).hasValue());
        CHECK_EQ(std::get<Values::StringList>(stage->read(paths, "label").getValue().getStorage()),
                 Values::StringList{ "same", "same" });

        // Other count mismatches still fail, and string-array values are not broadcast
        CHECK(getStatusCode(stage->write(paths, "purpose", Values::StringList{ "guide", "proxy", "render" })) ==
              StatusCode::eInvalidArgument);
        CHECK(getStatusCode(stage->write(paths, "tags", Values::NestedStringList{ { "a", "b" } })) ==
              StatusCode::eInvalidArgument);
    }
}


TEST_CASE("Schema inspection uses only the selected backend")
{
    for (auto backend : g_kBackends)
    {
        auto context = makeUsdContext(backend);
        REQUIRE(context->create().hasValue());
        const auto attributes = context->getSchemaAttributes("OmniLidar", { "OmniSensorGenericLidarWpmAPI" });
        const auto applicable = context->canApplyApiSchema("OmniLidar", "OmniSensorGenericLidarWpmAPI");
        if (backend == Backend::eOvStage)
        {
            REQUIRE_FALSE(attributes.hasValue());
            CHECK(attributes.getError().code == StatusCode::eNotSupported);
            REQUIRE_FALSE(applicable.hasValue());
            CHECK(applicable.getError().code == StatusCode::eNotSupported);
        }
        else
        {
            REQUIRE(attributes.hasValue());
            const auto& definitions = attributes.getValue();
            const auto rate =
                std::find_if(definitions.begin(), definitions.end(),
                             [](const auto& attribute) { return attribute.name == "omni:sensor:frameRate"; });
            REQUIRE(rate != definitions.end());
            CHECK(rate->typeName == "double2");
            REQUIRE(rate->fallback.has_value());
            CHECK(std::get<array::Array>(*rate->fallback).flatten().get<std::vector<double>>() ==
                  std::vector<double>{ 10, 1 });
            REQUIRE(applicable.hasValue());
            CHECK(applicable.getValue());
            CHECK_FALSE(context->canApplyApiSchema("Camera", "OmniSensorGenericLidarWpmAPI").getValue());
        }
    }
}

static_assert(std::is_same_v<isaacsim::usd::openusd::SchemaAttribute, isaacsim::usd::ovstage::SchemaAttribute>);
static_assert(std::is_same_v<decltype(&isaacsim::usd::openusd::hasPrimAttributeValue),
                             decltype(&isaacsim::usd::ovstage::hasPrimAttributeValue)>);
static_assert(std::is_same_v<decltype(&isaacsim::usd::openusd::getPrimTypeHierarchy),
                             decltype(&isaacsim::usd::ovstage::getPrimTypeHierarchy)>);
static_assert(std::is_same_v<decltype(&isaacsim::usd::openusd::getSchemaHierarchy),
                             decltype(&isaacsim::usd::ovstage::getSchemaHierarchy)>);
static_assert(std::is_same_v<decltype(&isaacsim::usd::openusd::canApplyApiSchema),
                             decltype(&isaacsim::usd::ovstage::canApplyApiSchema)>);
static_assert(std::is_same_v<decltype(&isaacsim::usd::openusd::getSchemaAttributes),
                             decltype(&isaacsim::usd::ovstage::getSchemaAttributes)>);
