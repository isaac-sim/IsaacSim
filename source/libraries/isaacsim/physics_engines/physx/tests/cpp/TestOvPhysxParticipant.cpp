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

// Physics participant tests: the OVPhysX engine attached to an OVStage stage, driven directly through its native
// participant entry points and through an isaacsim::simulation Simulation.

#include "OvPhysxEntityTypeResolver.hpp"
#include "OvPhysxOutputWrites.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/prims/physics/RigidBody.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/StageInputWatermarks.hpp>
#include <isaacsim/common/ovstage/TransformJournal.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/physics/manager/PhysicsSimulation.hpp>
#include <isaacsim/physics/registration/EngineExecution.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>

#if defined(__linux__)
#    include <ovphysx/ovphysx.h>
#    include <ovphysx/ovphysx_export.h>
#    include <ovphysx/ovphysx_types.h>

#    include <dlfcn.h>
#endif

#include <IsaacSimTest.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#if defined(__linux__)
namespace
{
std::atomic<size_t> g_kinematicDiscoveryQueries{ 0 };
} // namespace

// Interpose only in the Linux test executable; production still calls the real SDK without a test hook.
// Discovery queries all rigid actors even when none of them is kinematic, unlike transform publication.
extern "C" OVPHYSX_API ovphysx_enqueue_result_t ovphysx_query(ovphysx_instance_handle_t handle,
                                                              ovphysx_query_target_t target,
                                                              ovphysx_object_scope_t scope,
                                                              ovphysx_query_handle_t* query,
                                                              ovstage_query_result_t* summary)
{
    static const auto s_kOriginal = reinterpret_cast<decltype(&ovphysx_query)>(dlsym(RTLD_NEXT, "ovphysx_query"));
    REQUIRE(s_kOriginal != nullptr);
    if (target == OVPHYSX_QUERY_TARGET_RIGID_ACTOR && scope == OVPHYSX_SCOPE_ALL)
    {
        ++g_kinematicDiscoveryQueries;
    }
    return s_kOriginal(handle, target, scope, query, summary);
}
#endif

namespace
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace client = isaacsim::client;
namespace manager = isaacsim::physics::manager;
namespace physics = isaacsim::context::physics;
namespace runtime = isaacsim::simulation;
namespace ovstage = isaacsim::usd::ovstage;
using isaacsim::common::ovstage::NativeActivation;
using isaacsim::common::ovstage::NativeInitialization;
using isaacsim::common::ovstage::NativeOutputWrites;
using isaacsim::common::ovstage::NativeStage;

std::atomic<ovstage_instance_t*> g_hierarchyFaultStage{ nullptr };
std::atomic<ovstage_hierarchy_computation_model_id_t> g_failedHierarchyModel{ OVSTAGE_HIERARCHY_COMPUTATION_MODEL_INVALID };
std::atomic<bool> g_hideGpuHierarchy{ false };
std::atomic<size_t> g_hierarchyDiscoveries{ 0 };
std::atomic<size_t> g_cpuHierarchyAttempts{ 0 };
std::atomic<size_t> g_gpuHierarchyAttempts{ 0 };
std::atomic<ovstage_ordinal_t> g_failedHierarchyInput{ 0 };
std::atomic<ovstage_ordinal_t> g_failedHierarchyOutput{ 0 };

// SDK calls still running when a fault ends keep reaching the SDK's own vtable, so it is never reset to null.
std::atomic<const ovstage_hierarchy_vtable_t*> g_originalHierarchy{ nullptr };
ovstage_hierarchy_vtable_t g_faultHierarchy{};

ovstage_api_status_t faultHierarchyModels(ovstage_hierarchy_context_t* context,
                                          const ovstage_hierarchy_computation_model_desc_t** models,
                                          size_t* count)
{
    const auto faultStage = g_hierarchyFaultStage.load();
    if (faultStage && context == faultStage->ext_instances.hierarchy.context && models && count)
    {
        ++g_hierarchyDiscoveries;
        static const ovstage_hierarchy_computation_model_desc_t s_kOffered[] = {
            { OVSTAGE_HIERARCHY_COMPUTATION_MODEL_CPU_INCREMENTAL, { "cpu", 3 }, { "CPU test model", 14 } },
            { OVSTAGE_HIERARCHY_COMPUTATION_MODEL_GPU_INCREMENTAL, { "gpu", 3 }, { "GPU test model", 14 } },
        };
        if (g_hideGpuHierarchy || g_failedHierarchyModel == OVSTAGE_HIERARCHY_COMPUTATION_MODEL_GPU_INCREMENTAL)
        {
            *models = s_kOffered;
            *count = g_hideGpuHierarchy ? 1 : 2;
            return OVSTAGE_OK;
        }
    }
    return g_originalHierarchy.load()->get_hierarchy_computation_models(context, models, count);
}

ovstage_enqueue_result_t faultComputeHierarchy(ovstage_hierarchy_context_t* context,
                                               ovstage_hierarchy_computation_model_id_t model,
                                               ovstage_ordinal_t input,
                                               ovstage_ordinal_t output)
{
    const auto faultStage = g_hierarchyFaultStage.load();
    if (faultStage && context == faultStage->ext_instances.hierarchy.context)
    {
        if (model == OVSTAGE_HIERARCHY_COMPUTATION_MODEL_CPU_INCREMENTAL)
        {
            ++g_cpuHierarchyAttempts;
        }
        else if (model == OVSTAGE_HIERARCHY_COMPUTATION_MODEL_GPU_INCREMENTAL)
        {
            ++g_gpuHierarchyAttempts;
        }
        if (model == g_failedHierarchyModel)
        {
            g_failedHierarchyInput = input;
            g_failedHierarchyOutput = output;
            return { OVSTAGE_ERROR_INTERNAL, OVSTAGE_INVALID_OP_ID };
        }
    }
    return g_originalHierarchy.load()->compute_hierarchy(context, model, input, output);
}

/** @brief Limits SDK hierarchy faults to one stage and restores normal calls before the stage closes. */
class HierarchyFault
{
public:
    HierarchyFault(const NativeStage& stage, ovstage_hierarchy_computation_model_id_t failedModel, bool hideGpu = false)
    {
        REQUIRE(g_hierarchyFaultStage.load() == nullptr);
        g_failedHierarchyModel = failedModel;
        g_hideGpuHierarchy = hideGpu;
        g_hierarchyDiscoveries = 0;
        g_cpuHierarchyAttempts = 0;
        g_gpuHierarchyAttempts = 0;
        g_failedHierarchyInput = 0;
        g_failedHierarchyOutput = 0;
        auto* instance = static_cast<ovstage_instance_t*>(stage.stage);
        g_originalHierarchy = instance->ext_instances.hierarchy.vtable;
        g_faultHierarchy = *g_originalHierarchy.load();
        g_faultHierarchy.get_hierarchy_computation_models = faultHierarchyModels;
        g_faultHierarchy.compute_hierarchy = faultComputeHierarchy;
        instance->ext_instances.hierarchy.vtable = &g_faultHierarchy;
        g_hierarchyFaultStage = instance;
    }

    ~HierarchyFault()
    {
        g_hierarchyFaultStage.load()->ext_instances.hierarchy.vtable = g_originalHierarchy.load();
        g_hierarchyFaultStage = nullptr;
    }

    HierarchyFault(const HierarchyFault&) = delete;
    HierarchyFault& operator=(const HierarchyFault&) = delete;
};

// Records, for one stage, the paths of every exact-path query that reads world matrices, and whether any batch write
// writes stack resets.
std::atomic<ovstage_instance_t*> g_worldReadStage{ nullptr };
std::atomic<const ovstage_data_plane_vtable_t*> g_originalDataPlane{ nullptr };
ovstage_data_plane_vtable_t g_recordingDataPlane{};
std::mutex g_worldReadMutex;
std::map<ovstage_query_handle_t, std::vector<ovx_primpath_t>> g_queryPaths;
std::vector<ovx_primpath_t> g_worldReadPaths;
ovx_token_t g_worldMatrixToken{};
ovx_token_t g_resetXformStackToken{};
bool g_resetsWritten = false;
std::vector<std::vector<ovx_primpath_t>> g_createdQueries;

bool isRecordedStage(ovstage_data_plane_context_t* context)
{
    const auto stage = g_worldReadStage.load();
    return stage && context == stage->data_plane.context;
}

ovstage_api_status_t recordQueryFromPathList(ovstage_data_plane_context_t* context,
                                             ovx_primpath_list_t list,
                                             ovstage_query_handle_t* query)
{
    const auto status = g_originalDataPlane.load()->query_from_path_list(context, list, query);
    if (status == OVSTAGE_OK && query && isRecordedStage(context))
    {
        auto* dictionary = ovstage_get_path_dictionary(g_worldReadStage.load());
        size_t count = 0;
        std::vector<ovx_primpath_t> paths;
        if (path_dictionary_get_num_paths_from_path_list(dictionary, list, &count).status == OVX_API_SUCCESS)
        {
            paths.resize(count);
            size_t returned = 0;
            static_cast<void>(
                path_dictionary_get_paths_from_path_list(dictionary, list, 0, count, paths.data(), &returned));
            paths.resize(returned);
        }
        const std::lock_guard<std::mutex> lock(g_worldReadMutex);
        g_createdQueries.push_back(paths);
        g_queryPaths[*query] = std::move(paths);
    }
    return status;
}

ovstage_enqueue_result_t recordReleaseQuery(ovstage_data_plane_context_t* context, ovstage_query_handle_t query)
{
    if (isRecordedStage(context))
    {
        const std::lock_guard<std::mutex> lock(g_worldReadMutex);
        g_queryPaths.erase(query);
    }
    return g_originalDataPlane.load()->release_query(context, query);
}

ovstage_enqueue_result_t recordReadAttributes(ovstage_data_plane_context_t* context,
                                              ovstage_query_handle_t query,
                                              const ovx_token_t* attributes,
                                              size_t attributeCount,
                                              ovstage_ordinal_range_t range,
                                              ovstage_read_handle_t* read)
{
    if (isRecordedStage(context) &&
        std::any_of(attributes, attributes + attributeCount,
                    [](const ovx_token_t& attribute) { return attribute == g_worldMatrixToken; }))
    {
        const std::lock_guard<std::mutex> lock(g_worldReadMutex);
        const auto paths = g_queryPaths.find(query);
        if (paths != g_queryPaths.end())
        {
            g_worldReadPaths.insert(g_worldReadPaths.end(), paths->second.begin(), paths->second.end());
        }
    }
    return g_originalDataPlane.load()->read_attributes(context, query, attributes, attributeCount, range, read);
}

ovstage_enqueue_result_t recordWriteAttributes(ovstage_data_plane_context_t* context,
                                               ovstage_query_handle_t query,
                                               const ovstage_attribute_write_t* writes,
                                               size_t writeCount,
                                               ovstage_ordinal_t ordinal,
                                               ovstage_prim_mode_t mode)
{
    if (isRecordedStage(context))
    {
        constexpr std::string_view name("omni:resetXformStack");
        const bool resets = std::any_of(
            writes, writes + writeCount,
            [&](const ovstage_attribute_write_t& write)
            {
                const auto& attribute = write.attribute;
                return attribute.string.ptr ? std::string_view(attribute.string.ptr, attribute.string.length) == name :
                                              attribute.token == g_resetXformStackToken;
            });
        const std::lock_guard<std::mutex> lock(g_worldReadMutex);
        g_resetsWritten = g_resetsWritten || resets;
    }
    return g_originalDataPlane.load()->write_attributes(context, query, writes, writeCount, ordinal, mode);
}

/**
 * @brief Records, on one stage until destroyed, which prims world-matrix reads of exact-path queries cover and whether
 * a batch write wrote stack resets.
 */
class WorldMatrixReads
{
public:
    explicit WorldMatrixReads(const NativeStage& stage)
    {
        REQUIRE(g_worldReadStage.load() == nullptr);
        auto* instance = static_cast<ovstage_instance_t*>(stage.stage);
        const ovx_string_t names[] = { { "omni:fabric:worldMatrix", std::strlen("omni:fabric:worldMatrix") },
                                       { "omni:resetXformStack", std::strlen("omni:resetXformStack") } };
        ovx_token_t tokens[2]{};
        REQUIRE(path_dictionary_create_tokens_from_strings(ovstage_get_path_dictionary(instance), names, 2, tokens).status ==
                OVX_API_SUCCESS);
        g_worldMatrixToken = tokens[0];
        g_resetXformStackToken = tokens[1];
        clear();
        g_originalDataPlane = instance->data_plane.vtable;
        g_recordingDataPlane = *g_originalDataPlane.load();
        g_recordingDataPlane.query_from_path_list = recordQueryFromPathList;
        g_recordingDataPlane.release_query = recordReleaseQuery;
        g_recordingDataPlane.read_attributes = recordReadAttributes;
        g_recordingDataPlane.write_attributes = recordWriteAttributes;
        instance->data_plane.vtable = &g_recordingDataPlane;
        g_worldReadStage = instance;
    }

    ~WorldMatrixReads()
    {
        g_worldReadStage.load()->data_plane.vtable = g_originalDataPlane.load();
        g_worldReadStage = nullptr;
        const std::lock_guard<std::mutex> lock(g_worldReadMutex);
        g_queryPaths.clear();
    }

    /** @brief Forgets the reads and writes recorded so far. */
    void clear()
    {
        const std::lock_guard<std::mutex> lock(g_worldReadMutex);
        g_worldReadPaths.clear();
        g_resetsWritten = false;
        g_createdQueries.clear();
    }

    /** @brief Returns how many exact-path queries created since the last clear() name any of these prims. */
    size_t queriesCreated(const std::vector<std::string>& prims) const
    {
        std::vector<ovx_primpath_t> wanted;
        for (const auto& prim : prims)
        {
            const ovx_string_t text{ prim.c_str(), prim.size() };
            ovx_primpath_t path{};
            REQUIRE(path_dictionary_create_paths_from_strings(
                        ovstage_get_path_dictionary(g_worldReadStage.load()), &text, 1, &path)
                        .status == OVX_API_SUCCESS);
            wanted.push_back(path);
        }
        const std::lock_guard<std::mutex> lock(g_worldReadMutex);
        return static_cast<size_t>(std::count_if(
            g_createdQueries.begin(), g_createdQueries.end(),
            [&](const std::vector<ovx_primpath_t>& paths)
            {
                return std::any_of(paths.begin(), paths.end(),
                                   [&](ovx_primpath_t path)
                                   { return std::find(wanted.begin(), wanted.end(), path) != wanted.end(); });
            }));
    }

    /** @brief Returns whether a batch write since the last clear() wrote stack resets. */
    bool resetsWritten() const
    {
        const std::lock_guard<std::mutex> lock(g_worldReadMutex);
        return g_resetsWritten;
    }

    /** @brief Returns whether a recorded world-matrix read covered the prim at this path. */
    bool covered(const char* path) const
    {
        const ovx_string_t text{ path, std::strlen(path) };
        ovx_primpath_t prim{};
        REQUIRE(path_dictionary_create_paths_from_strings(
                    ovstage_get_path_dictionary(g_worldReadStage.load()), &text, 1, &prim)
                    .status == OVX_API_SUCCESS);
        const std::lock_guard<std::mutex> lock(g_worldReadMutex);
        return std::find(g_worldReadPaths.begin(), g_worldReadPaths.end(), prim) != g_worldReadPaths.end();
    }

    WorldMatrixReads(const WorldMatrixReads&) = delete;
    WorldMatrixReads& operator=(const WorldMatrixReads&) = delete;
};

constexpr char g_kCubes[] = ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene"
{
    float physics:gravityMagnitude = 0
}
def Cube "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    float physics:mass = 2
}
def Cube "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    float physics:mass = 4
}
)usda";

/** @brief Activates the engine and an imported stage, and releases both even when a test fails. */
class World
{
public:
    explicit World(const char* usda = g_kCubes)
    {
        REQUIRE(isaacsim::physics_engines::physx::activate());
        stageId = ovstage::importStageFromString(usda);
        REQUIRE(stageId >= 0);
        auto created = ovstage::WorldState::create(stageId);
        REQUIRE(created);
        state = std::move(created.getValue());
    }

    ~World()
    {
        state.reset();
        if (simulation)
        {
            static_cast<void>(simulation->close());
        }
        simulation.reset();
        if (stageId >= 0)
        {
            ovstage::closeStage(stageId);
        }
        isaacsim::physics_engines::physx::shutdown();
    }

    NativeStage native() const
    {
        return NativeStage{ ovstage::getStagePtr(stageId), stageId };
    }

    uint64_t floor() const
    {
        return state->getWriteFloor().getValue();
    }

    void seal(uint64_t ordinal)
    {
        REQUIRE(state->advanceWriteFloor(ordinal));
    }

    std::vector<float> read(const std::vector<std::string>& paths, const char* attribute, uint64_t ordinal) const
    {
        auto values = state->read(paths, attribute, ordinal);
        REQUIRE_MESSAGE(values, (values ? std::string() : values.getError().message));
        auto data = std::get<array::Array>(values.getValue().getStorage());
        return data.reshape({ static_cast<int64_t>(data.size()) }).toDtype(array::Dtype::Float32()).get<std::vector<float>>();
    }

    int64_t stageId = -1;
    std::unique_ptr<ovstage::WorldState> state;
    std::shared_ptr<runtime::Simulation> simulation;
};

} // namespace


TEST_SUITE("OVPhysX Physics participant")
{
    TEST_CASE("explicit GPU hierarchy fails without sealing when the model is unavailable")
    {
        World world;
        world.simulation = runtime::makeSimulation(world.stageId).getValue();
        auto& simulation = *world.simulation;
        REQUIRE(simulation.create());
        manager::PhysicsConfig config;
        config.hierarchyComputationModel = isaacsim::physics::registration::HierarchyComputationModel::eGpu;
        REQUIRE(simulation.attachParticipant("physics", manager::makePhysics(config).getValue(), 1));
        const auto floor = world.floor();
        HierarchyFault fault(world.native(), OVSTAGE_HIERARCHY_COMPUTATION_MODEL_INVALID, true);

        CHECK_FALSE(simulation.stepTo(1));
        CHECK(world.floor() == floor);
        CHECK(g_hierarchyDiscoveries.load() > 0);
        CHECK(g_gpuHierarchyAttempts.load() == 0);
        auto timing = simulation.inspectTiming();
        REQUIRE(timing);
        CHECK(timing.getValue().failure.has_value());
    }

    TEST_CASE("explicit hierarchy computation failure stops initialization without sealing")
    {
        using Model = isaacsim::physics::registration::HierarchyComputationModel;
        for (const auto model : { Model::eCpu, Model::eGpu })
        {
            CAPTURE(static_cast<int>(model));
            World world;
            world.simulation = runtime::makeSimulation(world.stageId).getValue();
            auto& simulation = *world.simulation;
            REQUIRE(simulation.create());
            manager::PhysicsConfig config;
            config.hierarchyComputationModel = model;
            REQUIRE(simulation.attachParticipant("physics", manager::makePhysics(config).getValue(), 1));
            const auto floor = world.floor();
            const auto failed = model == Model::eCpu ? OVSTAGE_HIERARCHY_COMPUTATION_MODEL_CPU_INCREMENTAL :
                                                       OVSTAGE_HIERARCHY_COMPUTATION_MODEL_GPU_INCREMENTAL;
            HierarchyFault fault(world.native(), failed);

            CHECK_FALSE(simulation.stepTo(1));
            CHECK(world.floor() == floor);
            CHECK(g_cpuHierarchyAttempts.load() == (model == Model::eCpu ? 1 : 0));
            CHECK(g_gpuHierarchyAttempts.load() == (model == Model::eGpu ? 1 : 0));
            CHECK_FALSE(simulation.stepTo(1));
            CHECK(g_cpuHierarchyAttempts.load() + g_gpuHierarchyAttempts.load() == 1);
            auto timing = simulation.inspectTiming();
            REQUIRE(timing);
            CHECK(timing.getValue().failure.has_value());
        }
    }

    TEST_CASE("explicit CPU hierarchy failure stops a later publication without sealing")
    {
        World world;
        world.simulation = runtime::makeSimulation(world.stageId).getValue();
        auto& simulation = *world.simulation;
        REQUIRE(simulation.create());
        manager::PhysicsConfig config;
        config.hierarchyComputationModel = isaacsim::physics::registration::HierarchyComputationModel::eCpu;
        REQUIRE(simulation.attachParticipant("physics", manager::makePhysics(config).getValue(), 1));
        REQUIRE(simulation.stepTo(1));
        HierarchyFault fault(world.native(), OVSTAGE_HIERARCHY_COMPUTATION_MODEL_CPU_INCREMENTAL);

        CHECK_FALSE(simulation.stepTo(16'666'667));
        // The host seals the activation's input before running physics, but must not seal its failed output.
        CHECK(world.floor() == g_failedHierarchyInput.load());
        CHECK(world.floor() < g_failedHierarchyOutput.load());
        CHECK(g_cpuHierarchyAttempts.load() == 1);
        CHECK(g_gpuHierarchyAttempts.load() == 0);
    }

    TEST_CASE("automatic hierarchy failure falls back and stops retrying the GPU model")
    {
        World world;
        world.simulation = runtime::makeSimulation(world.stageId).getValue();
        auto& simulation = *world.simulation;
        REQUIRE(simulation.create());
        REQUIRE(simulation.attachParticipant("physics", manager::makePhysics().getValue(), 1));
        const auto floor = world.floor();
        HierarchyFault fault(world.native(), OVSTAGE_HIERARCHY_COMPUTATION_MODEL_GPU_INCREMENTAL);

        REQUIRE(simulation.stepTo(1));
        CHECK(world.floor() > floor);
        CHECK(g_gpuHierarchyAttempts.load() == 1);
        REQUIRE(simulation.stepTo(250'000'000));
        CHECK(g_gpuHierarchyAttempts.load() == 1);
        const auto matrices = world.read({ "/A", "/B" }, "omni:fabric:worldMatrix", world.floor());
        REQUIRE(matrices.size() == 32);
        CHECK(matrices[0] == doctest::Approx(1));
        CHECK(matrices[16] == doctest::Approx(1));
    }

    TEST_CASE("first step initializes and controls falling physics without a simulation context")
    {
        // Repeating the session proves close releases the engine for another stage and resets its clock.
        for (int session = 0; session != 2; ++session)
        {
            World world(ISAACSIM_TEST_STAGE_HEADER
                        R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "Child"
    {
        double3 xformOp:translate = (0, 3, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Cube "Pinned"
    {
        double3 xformOp:translate = (0, 0, 5)
        uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
    }
}
)usda");
            world.simulation = runtime::makeSimulation(world.stageId).getValue();
            auto& simulation = *world.simulation;
            interfaces::ISimulation& lifecycle = simulation;
            interfaces::ISimulationControl& control = simulation;
            REQUIRE(lifecycle.create());
            auto physics = manager::makePhysics();
            REQUIRE(physics);
            REQUIRE(simulation.attachParticipant("physics", physics.getValue(), 1));
            const auto initialTiming = control.inspectTiming();
            REQUIRE(initialTiming);
            CHECK(initialTiming.getValue().state == interfaces::SimulationState::ePaused);
            CHECK(initialTiming.getValue().currentTime == 0);
            CHECK_FALSE(initialTiming.getValue().activeTarget);
            CHECK_FALSE(initialTiming.getValue().failure);
            // A context over the stage reads what the simulation publishes.
            const auto context =
                isaacsim::context::local::makeLocalContext(world.stageId, isaacsim::context::usd::Backend::eOvStage)
                    .getValue();
            const auto height = [&]()
            {
                auto values = context->read(
                    { "/Cube", "/Cube/Child", "/Cube/Pinned" }, "omni:fabric:worldMatrix", simulation.getCurrentTime());
                REQUIRE(values);
                const auto& data = std::get<array::Array>(values.getValue().getStorage());
                const auto matrix = data.reshape({ 48 }).toDtype(array::Dtype::Float32()).get<std::vector<float>>();
                CHECK(matrix[30] == doctest::Approx(matrix[14]));
                CHECK(matrix[29] == doctest::Approx(3));
                CHECK(matrix[46] == doctest::Approx(5));
                return matrix[14];
            };
            // The first bounded step attaches physics and advances it at the participant's own cadence.
            REQUIRE(control.stepTo(250'000'000));
            const auto firstHeight = height();
            CHECK(firstHeight < 2.0f);
            REQUIRE(control.stepTo(500'000'000));
            CHECK(height() < firstHeight);
            CHECK(height() == doctest::Approx(2.0 - 0.5 * 9.81 * 0.5 * 0.5).epsilon(0.08));
            const auto steppedTiming = control.inspectTiming();
            REQUIRE(steppedTiming);
            CHECK(steppedTiming.getValue().currentTime == 500'000'000);
            CHECK(steppedTiming.getValue().state == interfaces::SimulationState::ePaused);
            CHECK_FALSE(steppedTiming.getValue().activeTarget);

            lifecycle.stop();
            CHECK(lifecycle.getState() == interfaces::SimulationState::eCompleted);
            CHECK_FALSE(control.stepTo(750'000'000));
            REQUIRE(lifecycle.close());
            REQUIRE(lifecycle.close());
        }
    }

    TEST_CASE("publishes body world transforms at its ordinals without sealing")
    {
        World world;
        auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        const auto input = world.floor();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
        // The engine writes its initial transforms but leaves sealing to the host.
        CHECK(world.floor() == input);
        world.seal(input + 1);
        const auto initial = world.read({ "/A", "/B" }, "omni:fabric:worldMatrix", input + 1);
        REQUIRE(initial.size() == 32);
        for (const size_t body : { size_t{ 0 }, size_t{ 16 } })
        {
            for (const size_t diagonal : { 0, 5, 10, 15 })
            {
                CHECK(initial[body + diagonal] == doctest::Approx(1));
            }
            for (const size_t translation : { 12, 13, 14 })
            {
                CHECK(initial[body + translation] == doctest::Approx(0));
            }
        }
        // While the participant owns the engine, the legacy manager cannot take it over.
        auto& legacy = manager::PhysicsManager::getInstance();
        CHECK_FALSE(legacy.initialize(ovstage::getStagePtr(world.stageId), world.stageId));

        auto zero =
            physics->executeNative(NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } });
        REQUIRE(zero);
        CHECK(zero.getValue());
        CHECK(world.floor() == input + 1);
        world.seal(input + 2);
        CHECK(physics->getNextActivationTime().getValue() == 16'666'667);
        CHECK(physics
                  ->executeNative(
                      NativeActivation{ input + 3, input + 2, 1000, 16'666'667, interfaces::Duration{ 16'666'667 } })
                  .getValue());
        CHECK(world.floor() == input + 2);
        world.seal(1000);
        REQUIRE(physics->close());
    }

    TEST_CASE("declares every attribute it writes at its output ordinals")
    {
        // Bodies under a moved parent that fall under gravity, one with a child that is not a body.
        constexpr char nested[] = ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene"
{
}
def Xform "Group"
{
    double3 xformOp:translate = (0, 0, 5)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        float physics:mass = 2
        def Cube "Marker"
        {
        }
    }
    def Cube "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        float physics:mass = 4
        double3 xformOp:translate = (3, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
)usda";
        for (const char* scene : { g_kCubes, nested })
        {
            World world(scene);
            auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
            const auto input = world.floor();
            REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
            const auto declared = physics->getNativeOutputs();
            REQUIRE(declared);
            // The world matrices OVStage derives and the journal stay in the engine's process.
            // The attributes a joined process keeps to itself whether or not outputs are declared.
            const std::vector<std::string> derived{ "omni:fabric:worldMatrix", "omni:isaac:transformJournal" };
            // Reading only the declared attributes finds every changed attribute, under the same name, with the same
            // rows and values, as the step write a joined process sends must be the same either way.
            const auto checkWindow = [&](uint64_t after, uint64_t through)
            {
                world.seal(through);
                auto changes = world.state->readChanges(after, through, derived);
                auto named = world.state->readChanges(after, through, derived, declared);
                REQUIRE_MESSAGE(changes, (changes ? std::string() : changes.getError().message));
                REQUIRE_MESSAGE(named, (named ? std::string() : named.getError().message));
                REQUIRE_FALSE(changes.getValue().empty());
                REQUIRE_EQ(named.getValue().size(), changes.getValue().size());
                for (size_t index = 0; index < changes.getValue().size(); ++index)
                {
                    const auto& all = changes.getValue()[index];
                    const auto& only = named.getValue()[index];
                    CAPTURE(all.attribute);
                    CHECK(std::find(declared->begin(), declared->end(), all.attribute) != declared->end());
                    CHECK_EQ(only.attribute, all.attribute);
                    CHECK(only.paths == all.paths);
                    CHECK(only.removedFrom == all.removedFrom);
                    const auto& allValues = std::get<array::Array>(all.values.getStorage());
                    const auto& onlyValues = std::get<array::Array>(only.values.getStorage());
                    REQUIRE(onlyValues.nbytes() == allValues.nbytes());
                    CHECK(std::memcmp(onlyValues.data(), allValues.data(), allValues.nbytes()) == 0);
                }
            };
            checkWindow(input, input + 1);
            REQUIRE(physics->executeNative(
                NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
            checkWindow(input + 1, input + 2);
            for (uint64_t step = 1; step <= 2; ++step)
            {
                const auto output = input + 2 + step;
                const auto time = static_cast<interfaces::Timestamp>(step) * 16'666'667;
                REQUIRE(physics->executeNative(
                    NativeActivation{ output - 1, output - 1, output, time, interfaces::Duration{ 16'666'667 } }));
                checkWindow(output - 1, output);
            }
            REQUIRE(physics->close());
        }
    }

    TEST_CASE("kinematic entity poses reach descendants and replay through declared outputs")
    {
        constexpr char scene[] =
            ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Xform "Parent"
{
    double3 xformOp:translate = (5, 0, 0)
    float xformOp:rotateZ = 90
    double3 xformOp:scale = (2, 2, 2)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZ", "xformOp:scale"]
    def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        bool physics:kinematicEnabled = true
        float physics:mass = 1
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "Child"
        {
            double3 xformOp:translate = (0, 1, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
    }
}
)usda";
        World world(scene);
        World mirror(scene);
        auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        const auto input = world.floor();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
        const auto declared = physics->getNativeOutputs();
        REQUIRE(declared);
        uint64_t copiedThrough = input;
        const auto replay = [&](uint64_t output)
        {
            world.seal(output);
            // Match the joined participant's transport: derived matrices and stage-local journal ids are omitted.
            const auto changes = world.state->readChanges(
                copiedThrough, output, { "omni:fabric:worldMatrix", "omni:isaac:transformJournal" }, declared);
            REQUIRE(changes);
            const auto mirrored = mirror.floor() + 1;
            for (const auto& change : changes.getValue())
            {
                REQUIRE(mirror.state->write(change.paths, change.attribute, change.values, mirrored));
            }
            mirror.seal(mirrored);
            copiedThrough = output;
            const auto actual = world.read({ "/Parent/Body", "/Parent/Body/Child" }, "omni:fabric:worldMatrix", output);
            const auto received =
                mirror.read({ "/Parent/Body", "/Parent/Body/Child" }, "omni:fabric:worldMatrix", mirrored);
            REQUIRE(actual.size() == received.size());
            for (size_t index = 0; index < actual.size(); ++index)
            {
                CHECK(received[index] == doctest::Approx(actual[index]));
            }
        };
        replay(input + 1);
        REQUIRE(physics->executeNative(NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
        replay(input + 2);
        client::prims::physics::RigidBody body(physics::makePhysicsContext(), "/Parent/Body");
        body.setWorldPoses(array::Array(std::vector<float>{ 8, 3, 0 }).reshape({ 1, 3 }));
        REQUIRE(physics->executeNative(
            NativeActivation{ input + 3, input + 2, input + 3, 16'666'667, interfaces::Duration{ 16'666'667 } }));
        replay(input + 3);
        const auto moved = world.read({ "/Parent/Body", "/Parent/Body/Child" }, "omni:fabric:worldMatrix", input + 3);
        CHECK(moved[12] == doctest::Approx(8));
        CHECK(moved[13] == doctest::Approx(3));
        CHECK(moved[28] == doctest::Approx(6));
        CHECK(moved[29] == doctest::Approx(3));
        REQUIRE(physics->close());
    }

    TEST_CASE("reset bodies publish without reading world matrices, beside kinematic bodies under scaled parents")
    {
        std::string scene =
            ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Xform "Parent"
{
    double3 xformOp:translate = (5, 0, 0)
    float xformOp:rotateZ = 90
    double3 xformOp:scale = (2, 2, 2)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZ", "xformOp:scale"]
    def Cube "Kinematic" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        bool physics:kinematicEnabled = true
        float physics:mass = 1
        double3 xformOp:translate = (1, 0, 0)
        double3 xformOp:scale = (1.5, 1.5, 1.5)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }
    def Cube "Scaled" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        float physics:mass = 1
        double3 xformOp:translate = (0, 10, 0)
        double3 xformOp:scale = (0.5, 1, 1.5)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }
}
def Cube "Free" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 40)
    double3 xformOp:scale = (3, 3, 3)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
}
def Xform "Ahead"
{
    double3 xformOp:translate = (0, 60, 0)
    double3 xformOp:scale = (3, 3, 3)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    def Cube "Kinematic" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        bool physics:kinematicEnabled = true
        float physics:mass = 1
        double3 xformOp:translate = (2, 0, 0)
        double3 xformOp:scale = (0.5, 0.5, 0.5)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }
}
)usda";
        // The two kinematic bodies have different world scales and dynamic bodies between them, so publication reads
        // the world matrices of non-adjacent rows and has to give each row its own scale.
        std::vector<std::string> bodies{ "/Parent/Kinematic", "/Parent/Scaled", "/Free", "/Ahead/Kinematic" };
        const std::vector<bool> kinematic{ true, false, false, true };
        // Authored local first-axis scale and x translation of each kinematic body, which it keeps.
        const std::vector<std::array<float, 2>> kinematicLocals{ { 1.5f, 1 }, {}, {}, { 0.5f, 2 } };
        // World positions and per-axis world scales the stage authors; without gravity or contacts nothing moves.
        std::vector<std::array<float, 3>> positions{ { 5, 2, 0 }, { -15, 0, 0 }, { 0, 0, 40 }, { 6, 60, 0 } };
        std::vector<std::array<float, 3>> scales{ { 3, 3, 3 }, { 1, 2, 3 }, { 3, 3, 3 }, { 1.5f, 1.5f, 1.5f } };
        bool legacy = false;
        bool articulation = false;
        SUBCASE("rigid bodies alone")
        {
        }
        SUBCASE("rigid bodies with an articulation link")
        {
            articulation = true;
        }
        SUBCASE("rigid bodies with an articulation link, through legacy publication")
        {
            articulation = legacy = true;
        }
        if (articulation)
        {
            // Rigid bodies and links come from separate OVPhysX outputs, which publication writes apart or together.
            scene +=
                R"usda(def Cube "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysicsArticulationRootAPI"])
{
    float physics:mass = 1
    double3 xformOp:translate = (0, -40, 0)
    double3 xformOp:scale = (2, 2, 2)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
}
)usda";
            bodies.push_back("/Link");
            positions.push_back({ 0, -40, 0 });
            scales.push_back({ 2, 2, 2 });
        }
        World world(scene.c_str());
        WorldMatrixReads reads(world.native());
        const auto checkPoses = [&](uint64_t ordinal)
        {
            const auto worlds = world.read(bodies, "omni:fabric:worldMatrix", ordinal);
            const auto locals = world.read(bodies, "omni:xform", ordinal);
            REQUIRE(worlds.size() == bodies.size() * 16);
            REQUIRE(locals.size() == worlds.size());
            for (size_t body = 0; body < bodies.size(); ++body)
            {
                CAPTURE(bodies[body]);
                const float* matrix = worlds.data() + body * 16;
                for (size_t axis = 0; axis < 3; ++axis)
                {
                    CAPTURE(axis);
                    const float* row = matrix + axis * 4;
                    CHECK(std::sqrt(row[0] * row[0] + row[1] * row[1] + row[2] * row[2]) ==
                          doctest::Approx(scales[body][axis]).epsilon(1e-4));
                    CHECK(matrix[12 + axis] == doctest::Approx(positions[body][axis]).epsilon(1e-4));
                }
            }
            // Kinematic bodies keep their authored local transforms under their parents; reset bodies hold world poses.
            for (size_t body = 0; body < bodies.size(); ++body)
            {
                CAPTURE(bodies[body]);
                const float* local = locals.data() + body * 16;
                if (body < kinematic.size() && kinematic[body])
                {
                    CHECK(local[0] == doctest::Approx(kinematicLocals[body][0]).epsilon(1e-4));
                    CHECK(local[12] == doctest::Approx(kinematicLocals[body][1]).epsilon(1e-4));
                    continue;
                }
                for (size_t index = 0; index < 16; ++index)
                {
                    CHECK(local[index] == doctest::Approx(worlds[body * 16 + index]).epsilon(1e-4));
                }
            }
        };
        // The change journal lists every published body with its world matrix, kinematic bodies included.
        const auto checkJournal = [&](uint64_t ordinal)
        {
            namespace journal = isaacsim::common::ovstage;
            auto read = world.state->read(interfaces::Paths{ journal::g_kTransformJournalPrimPath },
                                          journal::g_kTransformJournalAttribute, ordinal);
            REQUIRE(read);
            const auto bytes = std::get<array::Array>(read.getValue().getStorage()).flatten().get<std::vector<uint8_t>>();
            journal::TransformJournalHeader header;
            REQUIRE(bytes.size() >= sizeof(header));
            std::memcpy(&header, bytes.data(), sizeof(header));
            CHECK(header.ordinal == ordinal);
            REQUIRE(bytes.size() == sizeof(header) + header.entryCount * sizeof(journal::TransformJournalEntry));
            auto* dictionary = ovstage_get_path_dictionary(static_cast<ovstage_instance_t*>(world.native().stage));
            for (size_t body = 0; body < bodies.size(); ++body)
            {
                CAPTURE(bodies[body]);
                const ovx_string_t text{ bodies[body].c_str(), bodies[body].size() };
                ovx_primpath_t path{};
                REQUIRE(path_dictionary_create_paths_from_strings(dictionary, &text, 1, &path).status == OVX_API_SUCCESS);
                bool listed = false;
                for (size_t index = 0; index < header.entryCount; ++index)
                {
                    journal::TransformJournalEntry entry;
                    std::memcpy(&entry, bytes.data() + sizeof(header) + index * sizeof(entry), sizeof(entry));
                    if (entry.primPath != path.raw_id)
                    {
                        continue;
                    }
                    listed = true;
                    for (size_t axis = 0; axis < 3; ++axis)
                    {
                        CAPTURE(axis);
                        const double* row = entry.worldMatrix + axis * 4;
                        CHECK(std::sqrt(row[0] * row[0] + row[1] * row[1] + row[2] * row[2]) ==
                              doctest::Approx(scales[body][axis]).epsilon(1e-4));
                        CHECK(entry.worldMatrix[12 + axis] == doctest::Approx(positions[body][axis]).epsilon(1e-4));
                    }
                }
                CHECK(listed);
            }
        };
        const auto checkReads = [&](bool first)
        {
            // Only the first publication resets the dynamic bodies' stacks; later ones do not write resets again.
            CHECK(reads.resetsWritten() == first);
            // The first publication reads the authored world scales of the dynamic bodies it resets; later ones read
            // the reset bodies' scales from their local transforms.
            for (size_t body = 0; body < bodies.size(); ++body)
            {
                if (body < kinematic.size() && kinematic[body])
                {
                    continue;
                }
                CAPTURE(bodies[body]);
                CHECK(reads.covered(bodies[body].c_str()) == first);
            }
        };

        if (legacy)
        {
            REQUIRE(manager::initialize(ovstage::getStagePtr(world.stageId), std::to_string(world.stageId).c_str()) ==
                    manager::InitializeResult::eOk);
            for (int frame = 0; frame < 4; ++frame)
            {
                CAPTURE(frame);
                reads.clear();
                manager::simulate(1.0f / 60.0f, 0.0f);
                REQUIRE(manager::publishTransformsToStage());
                checkReads(frame == 0);
                // Once the row sets have settled, publication reuses its queries over the bodies instead of building
                // them. (The change journal's own query is not the adapter's.)
                if (frame >= 2)
                {
                    CHECK(reads.queriesCreated(bodies) == 0);
                }
                checkPoses(world.floor());
            }
            CHECK(manager::close());
            return;
        }
        auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        const auto input = world.floor();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
        checkReads(true);
        world.seal(input + 1);
        checkPoses(input + 1);
        checkJournal(input + 1);
        uint64_t ordinal = input + 1;
        for (int frame = 0; frame < 4; ++frame)
        {
            CAPTURE(frame);
            const interfaces::Duration elapsed{ frame ? 16'666'667 : 0 };
            reads.clear();
            REQUIRE(physics->executeNative(
                NativeActivation{ ordinal + 1, ordinal, ordinal + 1, frame * 16'666'667, elapsed }));
            checkReads(false);
            // Once the row sets have settled, publication and kinematic input reuse their stage queries.
            if (frame >= 1)
            {
                CHECK(reads.queriesCreated(bodies) == 0);
            }
            world.seal(++ordinal);
            checkPoses(ordinal);
            checkJournal(ordinal);
        }
        REQUIRE(physics->close());
    }

    TEST_CASE("publication queries of one attachment do not reach the next stage")
    {
        // Two stages with the same body paths and different poses. Publication caches its stage queries per attachment;
        // each attachment must write its own stage.
        const std::string scene =
            ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Xform "Parent"
{
    double3 xformOp:translate = (5, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "Kinematic" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        bool physics:kinematicEnabled = true
        float physics:mass = 1
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
def Cube "Dynamic" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    float physics:mass = 1
    double3 xformOp:translate = (0, 10, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda";
        auto moved = scene;
        const std::string pose = "double3 xformOp:translate = (0, 10, 0)";
        moved.replace(moved.find(pose), pose.size(), "double3 xformOp:translate = (0, 20, 0)");
        World first(scene.c_str());
        World second(moved.c_str());
        for (auto* world : { &first, &second, &first, &second })
        {
            CAPTURE(world == &first ? "first" : "second");
            REQUIRE(manager::initialize(ovstage::getStagePtr(world->stageId), std::to_string(world->stageId).c_str()) ==
                    manager::InitializeResult::eOk);
            for (size_t publication = 0; publication < 3; ++publication)
            {
                CAPTURE(publication);
                manager::simulate(1.0f / 60.0f, 0.0f);
                REQUIRE(manager::publishTransformsToStage());
                // The publication reached this stage: the dynamic body holds its own pose below a reset stack.
                const auto local = world->read({ "/Dynamic" }, "omni:xform", world->floor());
                CHECK(local[13] == doctest::Approx(world == &first ? 10 : 20));
                CHECK(world->read({ "/Dynamic" }, "omni:resetXformStack", world->floor()).at(0) == 1);
                CHECK(world->read({ "/Parent/Kinematic" }, "omni:fabric:worldMatrix", world->floor())[12] ==
                      doctest::Approx(6));
            }
        }
        CHECK(manager::close());
    }

    TEST_CASE("an output continues its transform journal until the bodies it lists change")
    {
        constexpr char scene[] =
            ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Cube "Dynamic" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    float physics:mass = 1
}
def Cube "Kinematic" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    bool physics:kinematicEnabled = true
    float physics:mass = 1
    double3 xformOp:translate = (3, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda";
        World world(scene);
        auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        const auto input = world.floor();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
        // A host treats an initialization output as structure without asking. The engine's own report agrees: the first
        // publication of an attachment gives its bodies their poses and stack resets, and later reports compare with
        // it.
        CHECK(physics->lastOutputWrites() == NativeOutputWrites::eStructure);
        world.seal(input + 1);
        uint64_t ordinal = input + 1;
        interfaces::Timestamp time = 0;
        // Run one activation and report what its output wrote.
        const auto step = [&]
        {
            const interfaces::Duration elapsed{ time ? 16'666'667 : 0 };
            const auto produced =
                physics->executeNative(NativeActivation{ ordinal + 1, ordinal, ordinal + 1, time, elapsed });
            REQUIRE(produced);
            CHECK(produced.getValue());
            world.seal(++ordinal);
            time += 16'666'667;
            return physics->lastOutputWrites();
        };
        // The first activation continues the journal that initialization published for the same bodies.
        CHECK(step() == NativeOutputWrites::eContinuedTransformJournal);
        CHECK(step() == NativeOutputWrites::eContinuedTransformJournal);
        // Disabling a kinematic body through its view writes no stage, but drops it from the next journal. The output
        // writes fewer bodies than the one before it.
        client::prims::physics::RigidBody kinematic(physics::makePhysicsContext(), "/Kinematic");
        kinematic.setEnabledRigidBodies(array::Array(std::vector<bool>{ false }));
        CHECK(step() == NativeOutputWrites::eExistingValues);
        CHECK(step() == NativeOutputWrites::eContinuedTransformJournal);
        // Enabling it again writes a body the previous output did not.
        kinematic.setEnabledRigidBodies(array::Array(std::vector<bool>{ true }));
        CHECK(step() == NativeOutputWrites::eStructure);
        CHECK(step() == NativeOutputWrites::eContinuedTransformJournal);
        REQUIRE(physics->close());
    }

    TEST_CASE("an output that writes no body reports nothing written, and the next is compared with the last write")
    {
        // The only body is kinematic, so disabling it leaves the publication without rows to write.
        constexpr char scene[] =
            ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Cube "Kinematic" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    bool physics:kinematicEnabled = true
    float physics:mass = 1
    double3 xformOp:translate = (3, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda";
        World world(scene);
        auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        const auto input = world.floor();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
        CHECK(physics->lastOutputWrites() == NativeOutputWrites::eStructure);
        world.seal(input + 1);
        uint64_t ordinal = input + 1;
        interfaces::Timestamp time = 0;
        const auto step = [&]
        {
            const interfaces::Duration elapsed{ time ? 16'666'667 : 0 };
            const auto produced =
                physics->executeNative(NativeActivation{ ordinal + 1, ordinal, ordinal + 1, time, elapsed });
            REQUIRE(produced);
            // The publication still counts as an output, so its report is asked for.
            CHECK(produced.getValue());
            world.seal(++ordinal);
            time += 16'666'667;
            return physics->lastOutputWrites();
        };
        CHECK(step() == NativeOutputWrites::eContinuedTransformJournal);
        const auto pose = world.read({ "/Kinematic" }, "omni:xform", ordinal);
        client::prims::physics::RigidBody kinematic(physics::makePhysicsContext(), "/Kinematic");
        kinematic.setEnabledRigidBodies(array::Array(std::vector<bool>{ false }));
        for (int frame = 0; frame < 3; ++frame)
        {
            CAPTURE(frame);
            CHECK(step() == NativeOutputWrites::eNone);
            CHECK(world.read({ "/Kinematic" }, "omni:xform", ordinal) == pose);
        }
        // The first enabled output writes the body that the last output with rows wrote.
        kinematic.setEnabledRigidBodies(array::Array(std::vector<bool>{ true }));
        CHECK(step() == NativeOutputWrites::eExistingValues);
        CHECK(step() == NativeOutputWrites::eContinuedTransformJournal);
        REQUIRE(physics->close());

        // A new run on the same stage writes the same body. A host does not ask after initialization, but the engine
        // compares later outputs with this publication, not with the previous run's, so it records structure.
        physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), ordinal, ordinal + 1 }));
        CHECK(physics->lastOutputWrites() == NativeOutputWrites::eStructure);
        world.seal(++ordinal);
        time = 0;
        CHECK(step() == NativeOutputWrites::eContinuedTransformJournal);
        REQUIRE(physics->close());
    }

    TEST_CASE("each execution keeps its own report when another one later uses the engine")
    {
        World first;
        auto continuing = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        const auto input = first.floor();
        REQUIRE(continuing->initializeNative(NativeInitialization{ first.native(), input, input + 1 }));
        first.seal(input + 1);
        REQUIRE(continuing->executeNative(
            NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
        first.seal(input + 2);
        REQUIRE(continuing->lastOutputWrites() == NativeOutputWrites::eContinuedTransformJournal);
        REQUIRE(continuing->close());

        // The engine is shared, but a second participant that publishes nothing does not change the first's report.
        World second;
        manager::PhysicsConfig config{ "physx", { 60, 1 } };
        config.publishTransforms = false;
        auto silent = manager::makePhysics(config).getValue();
        CHECK(silent->lastOutputWrites() == NativeOutputWrites::eNone);
        const auto start = second.floor();
        REQUIRE(silent->initializeNative(NativeInitialization{ second.native(), start, start + 1 }));
        second.seal(start + 1);
        REQUIRE(silent->executeNative(NativeActivation{ start + 2, start + 1, start + 2, 0, interfaces::Duration{ 0 } }));
        second.seal(start + 2);
        CHECK(silent->lastOutputWrites() == NativeOutputWrites::eNone);
        CHECK(continuing->lastOutputWrites() == NativeOutputWrites::eContinuedTransformJournal);
        REQUIRE(silent->close());
    }

    TEST_CASE("each activation reports only its own output")
    {
        World world;
        auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        const auto input = world.floor();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
        world.seal(input + 1);
        REQUIRE(physics->executeNative(NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
        CHECK(physics->lastOutputWrites() == NativeOutputWrites::eContinuedTransformJournal);
        world.seal(input + 2);
        // An activation between scheduled outputs writes nothing, whatever the output before it wrote.
        NativeActivation skipped{ input + 3, input + 2, input + 3, 16'666'667, interfaces::Duration{ 16'666'667 } };
        skipped.publishesOutput = false;
        const auto silent = physics->executeNative(skipped);
        REQUIRE(silent);
        CHECK_FALSE(silent.getValue());
        CHECK(physics->lastOutputWrites() == NativeOutputWrites::eNone);
        world.seal(input + 3);
        // The next output lists the same bodies as the last journal, so it continues it.
        const auto resumed = physics->executeNative(
            NativeActivation{ input + 4, input + 3, input + 4, 33'333'333, interfaces::Duration{ 16'666'666 } });
        REQUIRE(resumed);
        CHECK(resumed.getValue());
        CHECK(physics->lastOutputWrites() == NativeOutputWrites::eContinuedTransformJournal);
        world.seal(input + 4);
        REQUIRE(physics->close());
    }

    TEST_CASE("integrates body state that entity views change between steps")
    {
        World world;
        auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        const auto input = world.floor();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
        world.seal(input + 1);
        REQUIRE(physics->executeNative(NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
        world.seal(input + 2);
        // Between activations, another participant sets a velocity through the engine's rigid-body view.
        client::prims::physics::RigidBody cube(physics::makePhysicsContext(), "/A");
        cube.setVelocities(array::Array(std::vector<float>{ 3.0f, 0.0f, 0.0f }).reshape({ 1, 3 }));
        REQUIRE(physics->executeNative(
            NativeActivation{ input + 3, input + 2, input + 3, 16'666'667, interfaces::Duration{ 16'666'667 } }));
        world.seal(input + 3);
        const auto moved = world.read({ "/A" }, "omni:fabric:worldMatrix", input + 3);
        REQUIRE(moved.size() == 16);
        // Row-major USD matrix: the translation is the last row.
        CHECK(moved[12] == doctest::Approx(3.0 / 60.0).epsilon(1e-3));
        CHECK(moved[13] == doctest::Approx(0.0));
        const auto [linear, angular] = cube.getVelocities();
        CHECK(linear.toDtype(array::Dtype::Float32()).reshape({ 3 }).get<std::vector<float>>()[0] ==
              doctest::Approx(3.0f));
        NativeActivation skipped{ input + 4, input + 3, input + 4, 33'333'333, interfaces::Duration{ 16'666'666 } };
        skipped.publishesOutput = false;
        const auto silent = physics->executeNative(skipped);
        REQUIRE(silent);
        CHECK_FALSE(silent.getValue());
        world.seal(input + 4);
        CHECK(world.read({ "/A" }, "omni:fabric:worldMatrix", input + 4) == moved);
        const auto [position, orientation] = cube.getWorldPoses();
        CHECK(position.toDtype(array::Dtype::Float32()).reshape({ 3 }).get<std::vector<float>>()[0] ==
              doctest::Approx(6.0 / 60.0).epsilon(1e-3));
        const auto resumed = physics->executeNative(
            NativeActivation{ input + 5, input + 4, input + 5, 50'000'000, interfaces::Duration{ 16'666'667 } });
        REQUIRE(resumed);
        CHECK(resumed.getValue());
        world.seal(input + 5);
        CHECK(world.read({ "/A" }, "omni:fabric:worldMatrix", input + 5)[12] == doctest::Approx(9.0 / 60.0).epsilon(1e-3));
        REQUIRE(physics->close());
    }

    TEST_CASE("disabled transform publication solves without writing to the stage")
    {
        World world;
        manager::PhysicsConfig config{ "physx", { 60, 1 } };
        config.publishTransforms = false;
        auto physics = manager::makePhysics(config).getValue();
        const auto input = world.floor();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
        const auto declared = physics->getNativeOutputs();
        REQUIRE(declared);
        CHECK(declared->empty());
        world.seal(input + 1);
        auto initial =
            physics->executeNative(NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } });
        // Nothing is written, but each step with a scheduled output still triggers reactive participants.
        REQUIRE(initial);
        CHECK(initial.getValue());
        world.seal(input + 2);
        client::prims::physics::RigidBody cube(physics::makePhysicsContext(), "/A");
        cube.setVelocities(array::Array(std::vector<float>{ 3.0f, 0.0f, 0.0f }).reshape({ 1, 3 }));
        auto stepped = physics->executeNative(
            NativeActivation{ input + 3, input + 2, input + 3, 16'666'667, interfaces::Duration{ 16'666'667 } });
        REQUIRE(stepped);
        CHECK(stepped.getValue());
        world.seal(input + 3);
        const auto changes = world.state->readChanges(
            input, input + 3, {},
            std::vector<std::string>{ "omni:xform", "omni:resetXformStack", "omni:fabric:worldMatrix",
                                      "omni:isaac:transformJournal" });
        REQUIRE(changes);
        CHECK(changes.getValue().empty());
        // The stage keeps the authored pose while the engine integrates the body.
        const auto published = world.read({ "/A" }, "omni:fabric:worldMatrix", input + 3);
        REQUIRE(published.size() == 16);
        CHECK(published[12] == doctest::Approx(0.0));
        const auto [positions, orientations] = cube.getWorldPoses();
        CHECK(positions.toDtype(array::Dtype::Float32()).reshape({ 3 }).get<std::vector<float>>()[0] ==
              doctest::Approx(3.0 / 60.0).epsilon(1e-3));
        REQUIRE(physics->close());
    }

    TEST_CASE("disabled transform publication follows kinematic scene poses without evaluating the hierarchy")
    {
        World world(ISAACSIM_TEST_STAGE_HEADER
                    R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Xform "Parent"
{
    double3 xformOp:translate = (5, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "Kinematic" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        bool physics:kinematicEnabled = true
        float physics:mass = 1
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
)usda");
        manager::PhysicsConfig config{ "physx", { 60, 1 } };
        config.publishTransforms = false;
        // An explicit GPU request would fail on this stage if publication evaluated the hierarchy.
        config.hierarchyComputationModel = isaacsim::physics::registration::HierarchyComputationModel::eGpu;
        HierarchyFault fault(world.native(), OVSTAGE_HIERARCHY_COMPUTATION_MODEL_INVALID, true);
        auto physics = manager::makePhysics(config).getValue();
        const auto input = world.floor();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
        world.seal(input + 1);
        REQUIRE(physics->executeNative(NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
        world.seal(input + 2);

        auto parent = world.read({ "/Parent" }, "omni:xform", input + 2);
        parent[12] = 10;
        REQUIRE(world.state->write(
            interfaces::Paths{ "/Parent" }, "omni:xform",
            interfaces::Values(array::Array(parent).toDtype(array::Dtype::Float64()).reshape({ 1, 4, 4 })), input + 3));
        world.seal(input + 3);
        auto stepped = physics->executeNative(
            NativeActivation{ input + 3, input + 3, input + 4, 16'666'667, interfaces::Duration{ 16'666'667 } });
        REQUIRE(stepped);
        CHECK(stepped.getValue());
        world.seal(input + 4);

        // The scene edit still becomes the kinematic target, so the engine body follows its parent.
        client::prims::physics::RigidBody body(physics::makePhysicsContext(), "/Parent/Kinematic");
        const auto [positions, orientations] = body.getWorldPoses();
        CHECK(positions.toDtype(array::Dtype::Float32()).reshape({ 3 }).get<std::vector<float>>()[0] ==
              doctest::Approx(11.0));
        // The explicit GPU request is unavailable here, so the successful calls above show no publication evaluated it.
        // Only the scene edit wrote a transform; physics wrote no pose, reset flag, or journal.
        const auto changes = world.state->readChanges(
            input, input + 4, {},
            std::vector<std::string>{ "omni:xform", "omni:resetXformStack", "omni:isaac:transformJournal" });
        REQUIRE(changes);
        REQUIRE(changes.getValue().size() == 1);
        CHECK(changes.getValue()[0].attribute == "omni:xform");
        CHECK(changes.getValue()[0].paths == std::vector<std::string>{ "/Parent" });
        REQUIRE(physics->close());
    }

    TEST_CASE("transform publication is configured only before the execution attaches")
    {
        World world;
        const auto* simulation = isaacsim::physics::registration::getSimulation(
            isaacsim::physics::registration::getActiveSimulationId("physx"));
        REQUIRE(simulation);
        REQUIRE(simulation->executionFactory);
        auto created = simulation->executionFactory();
        REQUIRE(created);
        auto execution = created.getValue();
        REQUIRE(execution->setPublishTransforms(false));
        const auto input = world.floor();
        REQUIRE(execution->initialize(NativeInitialization{ world.native(), input, input + 1 }));
        const auto rejected = execution->setPublishTransforms(true);
        REQUIRE_FALSE(rejected);
        CHECK(rejected.getError().code == interfaces::StatusCode::ePreconditionFailed);
        const auto outputs = execution->getOutputs();
        REQUIRE(outputs);
        CHECK(outputs->empty());
        REQUIRE(execution->close());
    }

    TEST_CASE("runs inside a simulation after an application participant")
    {
        World world;
        world.simulation = runtime::makeSimulation(world.stageId).getValue();
        auto& simulation = *world.simulation;
        REQUIRE(simulation.create());
        REQUIRE(simulation.attachParticipant("controller", false, 1));
        REQUIRE(simulation.attachParticipant("physics", manager::makePhysics({ "physx", { 60, 1 } }).getValue(), 2));
        auto controller = simulation.bindView(
            interfaces::SimulationViewContext{ "controller", isaacsim::common::interfaces::RationalRate{ 60, 1 } });
        REQUIRE(controller);
        auto view = controller.getValue();
        std::vector<float> seen;
        std::string failure;
        std::thread worker(
            [&]
            {
                try
                {
                    // Entity views are created and used only inside the participant's activations.
                    std::optional<client::prims::physics::RigidBody> cube;
                    for (auto active = view->step(); active && active.getValue(); active = view->step())
                    {
                        if (!cube)
                        {
                            cube.emplace(physics::makePhysicsContext(), "/A");
                        }
                        const auto [linear, angular] = cube->getVelocities();
                        seen.push_back(
                            linear.toDtype(array::Dtype::Float32()).reshape({ 3 }).get<std::vector<float>>()[0]);
                        if (seen.size() == 2)
                        {
                            cube->applyForces(array::Array(std::vector<float>{ 6.0f, 0.0f, 0.0f }).reshape({ 1, 3 }));
                        }
                    }
                }
                catch (const std::exception& error)
                {
                    failure = error.what();
                    simulation.stop();
                }
            });
        const auto stepped = simulation.step(interfaces::Duration{ 60'000'000 });
        simulation.stop();
        worker.join();
        REQUIRE_MESSAGE(failure.empty(), failure);
        REQUIRE(stepped);
        REQUIRE(seen.size() >= 4);
        // The force applied at 1/60 s acts in that physics step only: 6 N on 2 kg for 1/60 s.
        CHECK(seen[0] == 0.0f);
        CHECK(seen[1] == 0.0f);
        CHECK(seen[2] == doctest::Approx(6.0 / 2.0 / 60.0).epsilon(1e-4));
        CHECK(seen[3] == doctest::Approx(seen[2]).epsilon(1e-4));
        REQUIRE(simulation.close());
    }

    TEST_CASE("an output after a view removes a body counts as structure, which covers the body it writes again")
    {
        World world;
        world.simulation = runtime::makeSimulation(world.stageId).getValue();
        auto& simulation = *world.simulation;
        REQUIRE(simulation.create());
        REQUIRE(simulation.attachParticipant("controller", false, 1));
        REQUIRE(simulation.attachParticipant("physics", manager::makePhysics({ "physx", { 60, 1 } }).getValue(), 2));
        auto controller = simulation.bindView(
            interfaces::SimulationViewContext{ "controller", isaacsim::common::interfaces::RationalRate{ 60, 1 } });
        REQUIRE(controller);
        auto view = controller.getValue();
        // Read in the controller's activation after the removal, while physics waits for its output: the record of
        // the latest seal, the ordinal physics last wrote /B at, and whether /A holds a pose again.
        const auto& state = *world.state;
        std::vector<int64_t> record;
        std::vector<uint64_t> written;
        bool recreated = false;
        std::string failure;
        std::thread worker(
            [&]
            {
                try
                {
                    size_t steps = 0;
                    for (auto active = view->step(); active && active.getValue(); active = view->step())
                    {
                        ++steps;
                        if (steps == 3)
                        {
                            // The dynamic body leaves the stage, but stays in the engine, which writes its pose again.
                            if (auto removed = view->removePrim(std::string("/A")); !removed)
                            {
                                throw std::runtime_error(removed.getError().message);
                            }
                        }
                        else if (steps == 4)
                        {
                            const auto floor = state.getWriteFloor().getValue();
                            auto read = state.read(
                                interfaces::Paths{ isaacsim::common::ovstage::g_kStageInputWatermarksPrimPath },
                                isaacsim::common::ovstage::g_kStageInputWatermarksAttribute, floor);
                            if (!read)
                            {
                                throw std::runtime_error(read.getError().message);
                            }
                            record =
                                std::get<array::Array>(read.getValue().getStorage()).flatten().get<std::vector<int64_t>>();
                            if (auto body = state.read(interfaces::Query(interfaces::Paths{ "/B" }),
                                                       "omni:fabric:worldMatrix", floor, &written);
                                !body)
                            {
                                throw std::runtime_error(body.getError().message);
                            }
                            // The removal took every value of /A; the output gave it a local transform again.
                            recreated = state.read(interfaces::Paths{ "/A" }, "omni:xform", floor).hasValue() &&
                                        !state.read(interfaces::Paths{ "/A" }, "physics:mass", floor).hasValue();
                            simulation.stop();
                        }
                    }
                }
                catch (const std::exception& error)
                {
                    failure = error.what();
                    simulation.stop();
                }
            });
        static_cast<void>(simulation.step(interfaces::Duration{ 100'000'000 }));
        static_cast<void>(simulation.wait());
        worker.join();
        REQUIRE_MESSAGE(failure.empty(), failure);
        REQUIRE(record.size() == 5);
        REQUIRE(written.size() == 1);
        // Physics wrote /A again in the output that followed the removal.
        CHECK(recreated);
        // That output continued its journal, but its input window held the removal, so it counts as structure: the
        // newest pose and structure change of the stage, while change-range reads still miss none of its writes.
        const auto output = static_cast<int64_t>(written.front());
        CHECK(record[0] == 1);
        CHECK(record[1] >= output);
        CHECK(record[2] < output);
        CHECK(record[3] == output);
        CHECK(record[4] == output);
        REQUIRE(simulation.close());
    }

    TEST_CASE("forces add up until the next integrating step, which follows time zero")
    {
        // A force applied before the time-zero step waits for the first integrating step; one applied again before
        // that step adds to it.
        for (const bool again : { false, true })
        {
            World world;
            auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
            const auto input = world.floor();
            REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
            world.seal(input + 1);
            client::prims::physics::RigidBody cube(physics::makePhysicsContext(), "/A");
            const auto push = array::Array(std::vector<float>{ 6.0f, 0.0f, 0.0f }).reshape({ 1, 3 });
            cube.applyForces(push);
            CHECK(physics
                      ->executeNative(NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } })
                      .getValue());
            world.seal(input + 2);
            if (again)
            {
                cube.applyForces(push);
            }
            REQUIRE(physics->executeNative(
                NativeActivation{ input + 3, input + 2, input + 3, 16'666'667, interfaces::Duration{ 16'666'667 } }));
            world.seal(input + 3);
            const auto [linear, angular] = cube.getVelocities();
            const float expected = (again ? 2.0f : 1.0f) * 6.0f / 2.0f / 60.0f;
            CHECK(linear.toDtype(array::Dtype::Float32()).reshape({ 3 }).get<std::vector<float>>()[0] ==
                  doctest::Approx(expected).epsilon(1e-4));
            REQUIRE(physics->close());
        }
    }

    TEST_CASE("entity views follow the engine across participant runs")
    {
        // One data context outlives two runs: attaching and releasing the engine drops its cached views.
        auto context = physics::makePhysicsContext();
        for (int run = 0; run < 2; ++run)
        {
            World world;
            auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
            const auto input = world.floor();
            REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
            world.seal(input + 1);
            client::prims::physics::RigidBody cube(context, "/A");
            cube.setVelocities(array::Array(std::vector<float>{ 3.0f, 0.0f, 0.0f }).reshape({ 1, 3 }));
            REQUIRE(physics->executeNative(
                NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
            world.seal(input + 2);
            REQUIRE(physics->executeNative(
                NativeActivation{ input + 3, input + 2, input + 3, 16'666'667, interfaces::Duration{ 16'666'667 } }));
            world.seal(input + 3);
            CHECK(world.read({ "/A" }, "omni:fabric:worldMatrix", input + 3)[12] ==
                  doctest::Approx(3.0 / 60.0).epsilon(1e-3));
            REQUIRE(physics->close());
        }
    }

    TEST_CASE("reports a step that publishes nothing")
    {
        World world(ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene"
{
}
def Xform "Static"
{
}
)usda");
        auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        const auto input = world.floor();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
        world.seal(input + 1);
        const auto zero =
            physics->executeNative(NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } });
        REQUIRE(zero);
        CHECK_FALSE(zero.getValue());
        CHECK(physics->lastOutputWrites() == NativeOutputWrites::eNone);
        REQUIRE(physics->close());
    }

    TEST_CASE("rejects invalid kinematic scene transforms before simulation")
    {
        for (const float xScale : { -1.0f, 0.0f })
        {
            World world(ISAACSIM_TEST_STAGE_HEADER
                        R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Cube "Kinematic" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    bool physics:kinematicEnabled = true
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda");
            auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
            const auto input = world.floor();
            REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
            world.seal(input + 1);
            REQUIRE(physics->executeNative(
                NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
            world.seal(input + 2);

            auto matrix = world.read({ "/Kinematic" }, "omni:xform", input + 2);
            matrix[0] = xScale;
            matrix[12] = 2;
            REQUIRE(world.state->write(
                interfaces::Paths{ "/Kinematic" }, "omni:xform",
                interfaces::Values(array::Array(matrix).toDtype(array::Dtype::Float64()).reshape({ 1, 4, 4 })),
                input + 3));
            world.seal(input + 3);
            const auto result = physics->executeNative(
                NativeActivation{ input + 3, input + 3, input + 4, 16'666'666, interfaces::Duration{ 16'666'666 } });
            REQUIRE_FALSE(result);
            CHECK(result.getError().message.find(xScale < 0 ? "mirrored" : "zero scale") != std::string::npos);
            REQUIRE(physics->close());
        }
    }

    TEST_CASE("legacy publication preserves kinematic parent inheritance")
    {
        World world(ISAACSIM_TEST_STAGE_HEADER
                    R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Xform "Parent"
{
    double3 xformOp:translate = (5, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "Kinematic" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        bool physics:kinematicEnabled = true
        float physics:mass = 1
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Cube "Dynamic" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        float physics:mass = 1
        double3 xformOp:translate = (0, 2, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
)usda");
        REQUIRE(manager::initialize(ovstage::getStagePtr(world.stageId), std::to_string(world.stageId).c_str()) ==
                manager::InitializeResult::eOk);
        // Exercise the legacy entry point without constructing a native participant, which has its own discovery.
        manager::simulate(1.0f / 60.0f, 0.0f);
        REQUIRE(manager::publishTransformsToStage());
        REQUIRE(manager::publishTransformsToStage());
        CHECK(world.read({ "/Parent/Kinematic" }, "omni:xform", world.floor())[12] == doctest::Approx(1));
        CHECK(world.read({ "/Parent/Kinematic" }, "omni:fabric:worldMatrix", world.floor())[12] == doctest::Approx(6));

        auto parent = world.read({ "/Parent" }, "omni:xform", world.floor());
        parent[12] = 10;
        const auto edited = world.floor() + 1;
        REQUIRE(world.state->write(
            interfaces::Paths{ "/Parent" }, "omni:xform",
            interfaces::Values(array::Array(parent).toDtype(array::Dtype::Float64()).reshape({ 1, 4, 4 })), edited));
        world.seal(edited);
        // Editing the parent moves the scene-controlled body; the dynamic body keeps its simulated world pose.
        CHECK(world.read({ "/Parent/Kinematic" }, "omni:fabric:worldMatrix", edited)[12] == doctest::Approx(11));
        CHECK(world.read({ "/Parent/Dynamic" }, "omni:fabric:worldMatrix", edited)[12] == doctest::Approx(5));
        // A later legacy step must not publish the stale engine pose over the scene-derived kinematic pose.
        manager::simulate(1.0f / 60.0f, 0.0f);
        REQUIRE(manager::publishTransformsToStage());
        CHECK(world.read({ "/Parent/Kinematic" }, "omni:xform", world.floor())[12] == doctest::Approx(1));
        CHECK(world.read({ "/Parent/Kinematic" }, "omni:fabric:worldMatrix", world.floor())[12] == doctest::Approx(11));
        CHECK(world.read({ "/Parent/Dynamic" }, "omni:fabric:worldMatrix", world.floor())[12] == doctest::Approx(5));
        CHECK(manager::close());
    }

    TEST_CASE("legacy kinematic discovery follows attachment changes including empty results")
    {
        const std::string scene =
            ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Xform "Parent"
{
    double3 xformOp:translate = (5, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        bool physics:kinematicEnabled = true
        float physics:mass = 1
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
)usda";
        auto dynamicScene = scene;
        const std::string mode = "physics:kinematicEnabled = true";
        dynamicScene.replace(dynamicScene.find(mode), mode.size(), "physics:kinematicEnabled = false");
        World dynamicWorld(dynamicScene.c_str());
        World kinematicWorld(scene.c_str());

        // Keep the engine alive while alternating stages with the same paths and different body classifications.
        // The first attachment has no kinematic actors; a cached empty result must not hide later kinematics.
        for (auto* world : { &dynamicWorld, &kinematicWorld, &dynamicWorld, &kinematicWorld })
        {
            REQUIRE(manager::initialize(ovstage::getStagePtr(world->stageId), std::to_string(world->stageId).c_str()) ==
                    manager::InitializeResult::eOk);
            manager::simulate(1.0f / 60.0f, 0.0f);
#if defined(__linux__)
            const auto discoveriesBefore = g_kinematicDiscoveryQueries.load();
#endif
            for (size_t publication = 0; publication < 3; ++publication)
            {
                REQUIRE(manager::publishTransformsToStage());
#if defined(__linux__)
                // Exactly one discovery for this attachment, including a successfully cached empty result.
                CHECK(g_kinematicDiscoveryQueries.load() == discoveriesBefore + 1);
#endif
                CHECK(world->read({ "/Parent/Body" }, "omni:xform", world->floor())[12] ==
                      doctest::Approx(world == &kinematicWorld ? 1 : 6));
                CHECK(world->read({ "/Parent/Body" }, "omni:fabric:worldMatrix", world->floor())[12] ==
                      doctest::Approx(6));
            }
        }
        CHECK(manager::close());
    }

    TEST_CASE("a running participant owns the engine until it closes")
    {
        World world;
        auto physics = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        const auto input = world.floor();
        REQUIRE(physics->initializeNative(NativeInitialization{ world.native(), input, input + 1 }));
        // A second participant cannot use the same engine.
        auto second = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        CHECK(second->initializeNative(NativeInitialization{ world.native(), input, input + 1 }).getError().code ==
              interfaces::StatusCode::ePreconditionFailed);
        REQUIRE(second->close());
        // The legacy manager cannot detach, publish with, or step the engine.
        CHECK_FALSE(manager::close());
        CHECK_FALSE(manager::publishTransformsToStage());
        manager::simulate(1.0f / 60.0f, 0.0f);
        world.seal(input + 1);
        REQUIRE(physics->executeNative(NativeActivation{ input + 2, input + 1, input + 2, 0, interfaces::Duration{ 0 } }));
        REQUIRE(physics->close());
        // Once released, the legacy manager can attach the engine again.
        CHECK(manager::initialize(ovstage::getStagePtr(world.stageId), std::to_string(world.stageId).c_str()) ==
              manager::InitializeResult::eOk);
        CHECK(manager::close());
    }
}

TEST_CASE("An OVPhysX publication is classified by the bodies it wrote")
{
    using isaacsim::physics_engines::physx::details::classifyPublication;
    using Paths = std::optional<std::vector<uint64_t>>;
    const Paths previous = std::vector<uint64_t>{ 1, 2, 3 };
    // Masked rows: nothing reached the stage, whatever else is true.
    CHECK(classifyPublication(std::vector<uint64_t>{}, previous, false, false) == NativeOutputWrites::eNone);
    CHECK(classifyPublication(std::vector<uint64_t>{}, std::nullopt, false, true) == NativeOutputWrites::eNone);
    CHECK(classifyPublication(std::vector<uint64_t>{ 3, 1 }, previous, true, false) ==
          NativeOutputWrites::eContinuedTransformJournal);
    CHECK(classifyPublication(std::vector<uint64_t>{ 3, 1 }, previous, false, false) ==
          NativeOutputWrites::eExistingValues);
    // Bodies that could not be named, the first write since attachment, a body not written before, and a first stack
    // reset, as when a body written as kinematic becomes dynamic, each may give a prim an attribute's first value.
    CHECK(classifyPublication(std::nullopt, previous, false, false) == NativeOutputWrites::eStructure);
    CHECK(classifyPublication(std::vector<uint64_t>{ 1 }, std::nullopt, false, false) == NativeOutputWrites::eStructure);
    CHECK(classifyPublication(std::vector<uint64_t>{ 1, 4 }, previous, false, false) == NativeOutputWrites::eStructure);
    CHECK(classifyPublication(std::vector<uint64_t>{ 1, 2 }, previous, false, true) == NativeOutputWrites::eStructure);
    // A publication that wrote stack resets wrote more than its journal, so it never counts as continued.
    CHECK(classifyPublication(std::vector<uint64_t>{ 1, 2 }, previous, true, true) == NativeOutputWrites::eStructure);
}

TEST_CASE("An OVPhysX publication's bodies are within the previous ones exactly when a set comparison says so")
{
    using isaacsim::physics_engines::physx::details::pathsWithin;
    std::mt19937 random(20261129);
    for (int trial = 0; trial < 2000; ++trial)
    {
        // Draw two sets of distinct ids from a small range so that subsets, overlaps and equal sets all occur.
        const auto draw = [&]
        {
            std::vector<uint64_t> ids;
            for (uint64_t id = 0; id < 8; ++id)
            {
                if (random() % 2)
                {
                    ids.push_back(id);
                }
            }
            std::shuffle(ids.begin(), ids.end(), random);
            return ids;
        };
        const auto paths = draw();
        const auto previous = trial % 3 ? draw() : paths;
        const std::set<uint64_t> reference(previous.begin(), previous.end());
        const bool expected =
            std::all_of(paths.begin(), paths.end(), [&](uint64_t id) { return reference.count(id) != 0; });
        CAPTURE(trial);
        CHECK(pathsWithin(paths, previous) == expected);
    }
}

TEST_CASE("The PhysX entity-type resolver reads applied schemas as the OVStage stage functions do")
{
    const auto stageId = ovstage::importStageFromString(
        ISAACSIM_TEST_STAGE_HEADER
        R"usda(def Cube "Mixed" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI", "TotallyUnknownAPI"]) {}
def Cube "Registered" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
def Cube "RootOnly" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
def Cube "Edited" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {}
def Cube "Plain" {}
def "Typeless" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {}
)usda");
    REQUIRE(stageId >= 0);
    auto* stage = static_cast<ovstage_instance_t*>(ovstage::getStagePtr(stageId));
    const std::vector<std::string> paths{ "/Mixed", "/Registered", "/RootOnly", "/Edited", "/Plain", "/Typeless" };
    const auto checkAgreement = [&]
    {
        for (const auto& path : paths)
        {
            CAPTURE(path);
            const auto types = isaacsim::physics_engines::physx::resolveOvPhysxEntityTypes(stage, { path });
            const auto reports = [&](const char* type)
            { return std::find(types.begin(), types.end(), type) != types.end(); };
            CHECK(reports("articulation") == ovstage::hasApi(stageId, path, "PhysicsArticulationRootAPI"));
            CHECK(reports("rigid-body") == ovstage::hasApi(stageId, path, "PhysicsRigidBodyAPI"));
        }
        // Several prims report a type only when every one of them has its schemas.
        const auto shared = isaacsim::physics_engines::physx::resolveOvPhysxEntityTypes(stage, { "/Mixed", "/Edited" });
        const bool articulation = ovstage::hasApi(stageId, "/Mixed", "PhysicsArticulationRootAPI") &&
                                  ovstage::hasApi(stageId, "/Edited", "PhysicsArticulationRootAPI");
        CHECK((std::find(shared.begin(), shared.end(), "articulation") != shared.end()) == articulation);
    };
    SUBCASE("as imported")
    {
        CHECK(ovstage::hasApi(stageId, "/RootOnly", "PhysicsArticulationRootAPI"));
        CHECK(ovstage::hasApi(stageId, "/Typeless", "PhysicsArticulationRootAPI"));
        checkAgreement();
    }
    SUBCASE("after later whole-set edits")
    {
        REQUIRE(ovstage::removeApi(stageId, "/Edited", "PhysicsArticulationRootAPI"));
        REQUIRE(ovstage::applyApi(stageId, "/Plain", "PhysicsArticulationRootAPI"));
        REQUIRE(ovstage::removeApi(stageId, "/Mixed", "PhysicsRigidBodyAPI"));
        CHECK_FALSE(ovstage::hasApi(stageId, "/Edited", "PhysicsArticulationRootAPI"));
        CHECK(ovstage::hasApi(stageId, "/Plain", "PhysicsArticulationRootAPI"));
        CHECK_FALSE(ovstage::hasApi(stageId, "/Mixed", "PhysicsRigidBodyAPI"));
        checkAgreement();
    }
    ovstage::closeStage(stageId);
}
