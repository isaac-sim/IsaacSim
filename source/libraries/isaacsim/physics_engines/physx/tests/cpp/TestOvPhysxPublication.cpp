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

// PhysX publishes the engine state of a stage's publish set into the stage after its own outputs, while a local context
// over the stage is in the simulation phase.

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/local/details/PublishSet.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace local = isaacsim::context::local;
namespace manager = isaacsim::physics::manager;
namespace physics = isaacsim::context::physics;
namespace runtime = isaacsim::simulation;
namespace ovstage = isaacsim::usd::ovstage;
using interfaces::Values;
using isaacsim::common::ovstage::NativeActivation;
using isaacsim::common::ovstage::NativeInitialization;
using isaacsim::common::ovstage::NativeStage;

// Falling bodies with and without an authored velocity, a prim that is no body, and articulations of one and two DOFs.
// No body touches another.
constexpr char g_kScene[] = R"usda(#usda 1.0
(
    metersPerUnit = 1
    upAxis = "Z"
)
def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Cube "Authored" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    double size = 0.5
    float physics:mass = 2
    vector3f physics:velocity = (1, 0, 0)
    vector3f physics:angularVelocity = (0, 0, 30)
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Cube "Unauthored" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    double size = 0.5
    float physics:mass = 2
    double3 xformOp:translate = (3, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Cube "Kept" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    double size = 0.5
    float physics:mass = 2
    vector3f physics:velocity = (2, 0, 0)
    double3 xformOp:translate = (6, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "Plain"
{
    double3 xformOp:translate = (0, 5, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    double3 xformOp:translate = (0, -5, 1)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        float physics:mass = 1
    }
    def Cube "arm" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = (0, 0.5, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsFixedJoint "rootJoint"
    {
        rel physics:body1 = </Robot/base>
    }
    def PhysicsRevoluteJoint "hinge"
    {
        rel physics:body0 = </Robot/base>
        rel physics:body1 = </Robot/arm>
        uniform token physics:axis = "X"
        point3f physics:localPos1 = (0, -0.5, 0)
    }
}
def Xform "Arm" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    double3 xformOp:translate = (0, -10, 1)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        float physics:mass = 1
    }
    def Cube "upper" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = (0, 0.5, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Cube "lower" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = (0, 1, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsFixedJoint "rootJoint"
    {
        rel physics:body1 = </Arm/base>
    }
    def PhysicsRevoluteJoint "shoulder"
    {
        rel physics:body0 = </Arm/base>
        rel physics:body1 = </Arm/upper>
        uniform token physics:axis = "X"
        point3f physics:localPos1 = (0, -0.5, 0)
    }
    def PhysicsRevoluteJoint "elbow"
    {
        rel physics:body0 = </Arm/upper>
        rel physics:body1 = </Arm/lower>
        uniform token physics:axis = "X"
        point3f physics:localPos1 = (0, -0.5, 0)
    }
}
def Xform "Typed" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    double3 xformOp:translate = (0, -15, 1)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        float physics:mass = 1
    }
    def Cube "arm" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = (0, 0.5, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsFixedJoint "rootJoint"
    {
        rel physics:body1 = </Typed/base>
    }
    def PhysicsRevoluteJoint "hinge"
    {
        rel physics:body0 = </Typed/base>
        rel physics:body1 = </Typed/arm>
        uniform token physics:axis = "X"
        point3f physics:localPos1 = (0, -0.5, 0)
    }
}
)usda";

const int g_kDeclarer = 0;

/** @brief A run access that takes no input, for a run that the test drives by hand. */
class Inert final : public ovstage::IRunAccess
{
public:
    interfaces::Result<void> writeInput(const interfaces::Query&,
                                        std::string_view,
                                        const Values&,
                                        std::optional<interfaces::Timestamp>) override
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eNotSupported, "No input", {} });
    }

    interfaces::Result<void> writeInputBatch(const std::vector<interfaces::AttributeWrite>&,
                                             std::optional<interfaces::Timestamp>) override
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eNotSupported, "No input", {} });
    }

    interfaces::Result<ovstage::RunLease> acquire() override
    {
        return ovstage::RunLease(nullptr, false);
    }
};

/**
 * @brief PhysX driven by hand over the scene, with a local context over the stage and, unless none is given, a run
 * registered for the stage that publishes where given; the test seals each ordinal it publishes at.
 */
class Driven
{
public:
    explicit Driven(std::optional<ovstage::RunPublication> publication = ovstage::RunPublication::eStage)
    {
        REQUIRE(isaacsim::physics_engines::physx::activate());
        stageId = ovstage::importStageFromString(g_kScene);
        REQUIRE(stageId >= 0);
        world = std::move(ovstage::WorldState::create(stageId).getValue());
        if (publication)
        {
            auto registered = ovstage::registerRunAccess(*world, std::make_shared<Inert>(), nullptr, *publication);
            REQUIRE(registered);
            registration.emplace(std::move(registered.getValue()));
            REQUIRE(world->beginExclusiveUse());
        }
        context = local::makeLocalContext(stageId, isaacsim::context::usd::Backend::eOvStage).getValue();
        set = local::details::findPublishSet(stageId);
        REQUIRE(static_cast<bool>(set));
        participant = manager::makePhysics({ "physx", { 60, 1 } }).getValue();
        ordinal = world->getWriteFloor().getValue();
    }

    ~Driven()
    {
        static_cast<void>(participant->close());
        participant.reset();
        set.reset();
        context.reset();
        registration.reset();
        world.reset();
        ovstage::closeStage(stageId);
        isaacsim::physics_engines::physx::shutdown();
    }

    Driven(const Driven&) = delete;
    Driven& operator=(const Driven&) = delete;

    /** @brief Stores values before physics attaches, at the next ordinal, sealed. */
    void store(const std::string& path, const std::string& name, Values values)
    {
        REQUIRE(world->write(interfaces::Query(path), name, values, ordinal + 1));
        ++ordinal;
        REQUIRE(world->advanceWriteFloor(ordinal));
    }

    /** @brief Initializes physics at the next ordinals and seals its output; returns the output ordinal. */
    uint64_t initialize()
    {
        REQUIRE(participant->initializeNative(NativeInitialization{ native(), ordinal, ordinal + 1 }));
        ++ordinal;
        REQUIRE(world->advanceWriteFloor(ordinal));
        return ordinal;
    }

    /** @brief Steps physics at the next ordinals and seals its output; returns the step's result. */
    interfaces::Result<bool> step(bool output = true)
    {
        NativeActivation activation{ ordinal + 1, ordinal, ordinal + 1, time,
                                     interfaces::Duration{ time ? 16'666'667 : 0 } };
        activation.publishesOutput = output;
        auto stepped = participant->executeNative(activation);
        time += 16'666'667;
        ++ordinal;
        if (stepped)
        {
            REQUIRE(world->advanceWriteFloor(ordinal));
        }
        return stepped;
    }

    NativeStage native() const
    {
        return NativeStage{ ovstage::getStagePtr(stageId), stageId };
    }

    /** @brief What the stage stores for prims under a name, with each row's publication ordinal. */
    std::pair<Values, std::vector<uint64_t>> stored(const std::vector<std::string>& paths, const std::string& name) const
    {
        std::vector<uint64_t> ordinals;
        auto values = world->read(interfaces::Query(paths), name, world->getWriteFloor().getValue(), &ordinals);
        REQUIRE_MESSAGE(values, (values ? std::string() : values.getError().message));
        return { std::move(values.getValue()), std::move(ordinals) };
    }

    /** @brief Whether the set would serve the stored rows of prims under a name as physics' state now. */
    bool fresh(const std::vector<std::string>& paths, const std::string& name) const
    {
        std::vector<uint64_t> ordinals;
        if (!world->read(interfaces::Query(paths), name, world->getWriteFloor().getValue(), &ordinals))
        {
            return false;
        }
        return set->isFresh(name, paths, manager::details::engineGeneration(), ordinals);
    }

    int64_t stageId = -1;
    std::unique_ptr<ovstage::WorldState> world;
    std::optional<ovstage::RunAccessRegistration> registration;
    std::shared_ptr<local::LocalContext> context;
    std::shared_ptr<local::details::PublishSet> set;
    std::shared_ptr<manager::PhysicsParticipant> participant;
    uint64_t ordinal = 0;
    interfaces::Timestamp time = 0;
};

std::vector<float> numbers(const Values& values)
{
    return std::get<array::Array>(values.getStorage()).toDtype(array::Dtype::Float32()).flatten().get<std::vector<float>>();
}

/** @brief What the engine reads now for prims under a name. */
std::vector<float> engine(int64_t stageId, const std::vector<std::string>& paths, const std::string& name)
{
    const auto read = physics::makePhysicsContext(stageId)->read(interfaces::Query(paths), name);
    REQUIRE_MESSAGE(read, (read ? std::string() : read.getError().message));
    return numbers(read.getValue());
}

/** @brief Fails the stage's native writes of chosen attributes while it is alive. */
class WriteFault
{
public:
    WriteFault(const NativeStage& stage, const std::vector<std::string>& names)
    {
        auto* instance = static_cast<ovstage_instance_t*>(stage.stage);
        for (const auto& name : names)
        {
            const ovx_string_t text{ name.data(), name.size() };
            ovx_token_t token = OVX_INVALID_TOKEN;
            REQUIRE(path_dictionary_create_tokens_from_strings(ovstage_get_path_dictionary(instance), &text, 1, &token)
                        .status == OVX_API_SUCCESS);
            s_failed.push_back(token);
            s_names.push_back(name);
        }
        s_original = instance->data_plane.vtable;
        s_fault = *s_original;
        s_fault.write_attribute = &WriteFault::_write;
        s_fault.write_attributes = &WriteFault::_writes;
        instance->data_plane.vtable = &s_fault;
        m_instance = instance;
    }

    ~WriteFault()
    {
        m_instance->data_plane.vtable = s_original;
        s_failed.clear();
        s_names.clear();
    }

    WriteFault(const WriteFault&) = delete;
    WriteFault& operator=(const WriteFault&) = delete;

    static inline std::atomic<size_t> s_failures{ 0 };

private:
    static ovstage_enqueue_result_t _write(ovstage_data_plane_context_t* context,
                                           ovstage_query_handle_t handle,
                                           ovx_token_or_string_t attribute,
                                           ovstage_ordinal_t ordinal,
                                           ovstage_write_data_t data,
                                           ovstage_prim_mode_t mode)
    {
        if (_fails(attribute))
        {
            ++s_failures;
            return { OVSTAGE_ERROR_INTERNAL, OVSTAGE_INVALID_OP_ID };
        }
        return s_original->write_attribute(context, handle, attribute, ordinal, data, mode);
    }

    static ovstage_enqueue_result_t _writes(ovstage_data_plane_context_t* context,
                                            ovstage_query_handle_t handle,
                                            const ovstage_attribute_write_t* writes,
                                            size_t count,
                                            ovstage_ordinal_t ordinal,
                                            ovstage_prim_mode_t mode)
    {
        for (size_t index = 0; index < count; ++index)
        {
            if (_fails(writes[index].attribute))
            {
                ++s_failures;
                return { OVSTAGE_ERROR_INTERNAL, OVSTAGE_INVALID_OP_ID };
            }
        }
        return s_original->write_attributes(context, handle, writes, count, ordinal, mode);
    }

    /** @brief Whether a write of @p attribute, named by token or by string, fails. */
    static bool _fails(const ovx_token_or_string_t& attribute)
    {
        if (attribute.string.ptr)
        {
            const std::string_view name(attribute.string.ptr, attribute.string.length);
            return std::find(s_names.begin(), s_names.end(), name) != s_names.end();
        }
        return std::find(s_failed.begin(), s_failed.end(), attribute.token) != s_failed.end();
    }

    static inline const ovstage_data_plane_vtable_t* s_original = nullptr;
    static inline ovstage_data_plane_vtable_t s_fault{};
    static inline std::vector<ovx_token_t> s_failed;
    static inline std::vector<std::string> s_names;
    ovstage_instance_t* m_instance = nullptr;
};

} // namespace

TEST_SUITE("OVPhysX publishes the publish set")
{
    TEST_CASE("publishes declared entries when it attaches and at each output, at the output ordinal, as the engine reads")
    {
        Driven run;
        {
            // The local contexts over a stage share its publisher and set.
            const auto second = local::makeLocalContext(run.stageId, isaacsim::context::usd::Backend::eOvStage);
            REQUIRE(second);
            CHECK_UNARY(local::details::findPublishSet(run.stageId).get() == run.set.get());
        }
        const std::vector<std::string> bodies{ "/Authored", "/Unauthored" };
        run.set->declare(&g_kDeclarer, bodies, "physics:velocity");
        run.set->declare(&g_kDeclarer, { "/Authored" }, "physics:angularVelocity");

        const auto initialized = run.initialize();
        auto [velocities, ordinals] = run.stored(bodies, "physics:velocity");
        CHECK_EQ(ordinals, std::vector<uint64_t>{ initialized, initialized });
        CHECK_EQ(numbers(velocities), engine(run.stageId, bodies, "physics:velocity"));
        CHECK_EQ(numbers(velocities)[0], doctest::Approx(1.f));
        CHECK(run.fresh(bodies, "physics:velocity"));
        CHECK(run.fresh({ "/Authored" }, "physics:angularVelocity"));

        // Each output publishes at its output ordinal; the authored and the new row are both the schema type.
        for (int index = 0; index < 3; ++index)
        {
            const auto stepped = run.step();
            REQUIRE(stepped);
            CHECK(stepped.getValue());
            const auto [published, at] = run.stored(bodies, "physics:velocity");
            CHECK_EQ(at, std::vector<uint64_t>{ run.ordinal, run.ordinal });
            CHECK_EQ(numbers(published), engine(run.stageId, bodies, "physics:velocity"));
            CHECK_EQ(published.getTypeName(), std::optional<std::string>("vector3f"));
            CHECK(run.fresh(bodies, "physics:velocity"));
        }
        CHECK_LT(numbers(run.stored({ "/Authored" }, "physics:velocity").first)[2], -0.1f);

        // A step without an output publishes nothing, and what was published is no longer physics' state.
        const auto before = run.stored(bodies, "physics:velocity");
        const auto silent = run.step(false);
        REQUIRE(silent);
        CHECK_FALSE(silent.getValue());
        CHECK_EQ(run.stored(bodies, "physics:velocity").second, before.second);
        CHECK_FALSE(run.fresh(bodies, "physics:velocity"));

        // An engine write makes the publication stale until the next output.
        REQUIRE(run.step());
        CHECK(run.fresh(bodies, "physics:velocity"));
        REQUIRE(physics::makePhysicsContext(run.stageId)
                    ->write(interfaces::Query("/Unauthored"), "physics:velocity",
                            Values(array::Array(std::vector<float>{ 0.f, 4.f, 0.f }).reshape(array::Shape({ 1, 3 })))));
        CHECK_FALSE(run.fresh(bodies, "physics:velocity"));
        CHECK_FALSE(run.fresh({ "/Authored" }, "physics:velocity"));
        REQUIRE(run.step());
        CHECK(run.fresh(bodies, "physics:velocity"));

        // A pair that joins after the publication is not physics' state until an output publishes it.
        run.set->declare(&g_kDeclarer, { "/Kept" }, "physics:velocity");
        CHECK_FALSE(run.set->isFresh("physics:velocity", { "/Kept" }, manager::details::engineGeneration(),
                                     run.stored({ "/Kept" }, "physics:velocity").second));
        REQUIRE(run.participant->close());
        // Detached: no read joins the set.
        CHECK_FALSE(run.set->joinMiss(&g_kDeclarer, { "/Kept" }, "physics:velocity"));
        CHECK_FALSE(run.fresh(bodies, "physics:velocity"));
    }

    TEST_CASE("publishes each articulation's joint state as its own DOFs, and leaves out a pair the stage refuses")
    {
        Driven run;
        const std::vector<std::string> articulations{ "/Arm", "/Robot", "/Typed" };
        run.set->declare(&g_kDeclarer, articulations, "articulation:dof-positions");
        run.set->declare(&g_kDeclarer, { "/Arm", "/Robot" }, "articulation:dof-velocities");
        run.set->declare(&g_kDeclarer, { "/Robot" }, "articulation:root-velocities");
        // An integer row, which no float row can replace.
        Values integers(array::Array(std::vector<int32_t>{ 7 }).reshape(array::Shape({ 1, 1 })));
        integers.setTypeName(std::string("int[]"));
        run.store("/Typed", "articulation:dof-positions", integers);
        // The publication that meets the refusal stores the other pairs.
        const auto initialized = run.initialize();
        CHECK_EQ(run.stored({ "/Arm" }, "articulation:dof-positions").second, std::vector<uint64_t>{ initialized });
        CHECK(run.fresh({ "/Robot" }, "articulation:dof-positions"));
        REQUIRE(run.step());
        REQUIRE(run.step());
        const auto arm = run.stored({ "/Arm" }, "articulation:dof-positions").first;
        const auto robot = run.stored({ "/Robot" }, "articulation:dof-positions").first;
        CHECK_EQ(std::get<array::Array>(arm.getStorage()).size(), 2);
        CHECK_EQ(std::get<array::Array>(robot.getStorage()).size(), 1);
        CHECK_EQ(numbers(arm), engine(run.stageId, { "/Arm" }, "articulation:dof-positions"));
        CHECK_EQ(numbers(robot), engine(run.stageId, { "/Robot" }, "articulation:dof-positions"));
        CHECK_NE(numbers(robot)[0], 0.f);
        for (const char* path : { "/Arm", "/Robot" })
        {
            CHECK(run.fresh({ path }, "articulation:dof-positions"));
            CHECK(run.fresh({ path }, "articulation:dof-velocities"));
        }
        CHECK_EQ(
            std::get<array::Array>(run.stored({ "/Robot" }, "articulation:root-velocities").first.getStorage()).size(),
            6);
        CHECK(run.fresh({ "/Robot" }, "articulation:root-velocities"));
        // The stage keeps the integer row, and the pair is not physics' state.
        CHECK_EQ(numbers(run.stored({ "/Typed" }, "articulation:dof-positions").first), std::vector<float>{ 7.f });
        CHECK_FALSE(run.fresh({ "/Typed" }, "articulation:dof-positions"));
    }

    TEST_CASE("publishes the velocities of free bodies and articulation links listed together, row by row")
    {
        Driven run;
        // Links of two articulations between free bodies, in no sorted order.
        const std::vector<std::string> mixed{ "/Unauthored", "/Arm/lower", "/Authored", "/Robot/arm" };
        run.set->declare(&g_kDeclarer, mixed, "physics:velocity");
        run.set->declare(&g_kDeclarer, mixed, "physics:angularVelocity");
        run.initialize();
        for (int index = 0; index < 3; ++index)
        {
            REQUIRE(run.step());
        }
        for (const char* name : { "physics:velocity", "physics:angularVelocity" })
        {
            CAPTURE(name);
            CHECK(run.fresh(mixed, name));
            const auto published = numbers(run.stored(mixed, name).first);
            CHECK_EQ(published, engine(run.stageId, mixed, name));
            // Each row is its own prim's, as a read of that prim alone gives it.
            for (size_t row = 0; row < mixed.size(); ++row)
            {
                CAPTURE(mixed[row]);
                const auto alone = engine(run.stageId, { mixed[row] }, name);
                CHECK_EQ(std::vector<float>(published.begin() + 3 * row, published.begin() + 3 * (row + 1)), alone);
            }
        }
        // The swinging links move, so the rows compared are not all zero.
        CHECK_NE(engine(run.stageId, { "/Arm/lower" }, "physics:velocity"), std::vector<float>(3, 0.f));
    }

    TEST_CASE(
        "skips a group it cannot read and a publication it cannot store whole, and the step goes on; a partial "
        "store fails the step")
    {
        SUBCASE("an engine read failure skips the group, and the other groups are published")
        {
            Driven run;
            run.set->declare(&g_kDeclarer, { "/Authored", "/Plain" }, "physics:velocity");
            run.initialize();
            const auto stepped = run.step();
            REQUIRE(stepped);
            CHECK(stepped.getValue());
            CHECK_FALSE(run.fresh({ "/Authored" }, "physics:velocity"));
            CHECK_EQ(numbers(run.stored({ "/Authored" }, "physics:velocity").first), std::vector<float>{ 1.f, 0.f, 0.f });
            // A group of its own is published while the failing group stays.
            run.set->declare(&g_kDeclarer, { "/Unauthored" }, "physics:angularVelocity");
            REQUIRE(run.step());
            CHECK(run.fresh({ "/Unauthored" }, "physics:angularVelocity"));
            CHECK_FALSE(run.fresh({ "/Authored" }, "physics:velocity"));
        }
        SUBCASE("a store failure before anything was stored")
        {
            Driven run;
            run.set->declare(&g_kDeclarer, { "/Authored" }, "physics:velocity");
            run.set->declare(&g_kDeclarer, { "/Authored" }, "physics:angularVelocity");
            run.initialize();
            {
                // The columns are written in name order, so the first one fails.
                const WriteFault fault(run.native(), { "physics:angularVelocity" });
                const auto stepped = run.step();
                REQUIRE(stepped);
                CHECK_GT(WriteFault::s_failures.load(), 0);
                CHECK_FALSE(run.fresh({ "/Authored" }, "physics:velocity"));
                CHECK_FALSE(run.fresh({ "/Authored" }, "physics:angularVelocity"));
            }
            REQUIRE(run.step());
            CHECK(run.fresh({ "/Authored" }, "physics:velocity"));
        }
        SUBCASE("a store failure after part of it was stored")
        {
            Driven run;
            run.set->declare(&g_kDeclarer, { "/Authored" }, "physics:velocity");
            run.set->declare(&g_kDeclarer, { "/Authored" }, "physics:angularVelocity");
            run.initialize();
            const WriteFault fault(run.native(), { "physics:velocity" });
            const auto floor = run.world->getWriteFloor().getValue();
            const auto stepped = run.step();
            REQUIRE_FALSE(stepped);
            CHECK_FALSE(run.fresh({ "/Authored" }, "physics:angularVelocity"));
            // Nothing is sealed after it.
            CHECK_FALSE(run.world->advanceWriteFloor(run.ordinal));
            CHECK_EQ(run.world->getWriteFloor().getValue(), floor);
        }
    }

    TEST_CASE("publishes nothing without a run in this process that publishes into the stage")
    {
        for (const auto publication :
             { std::optional<ovstage::RunPublication>{}, std::optional(ovstage::RunPublication::eElsewhere) })
        {
            Driven run(publication);
            run.set->declare(&g_kDeclarer, { "/Authored" }, "physics:velocity");
            run.initialize();
            REQUIRE(run.step());
            // Detached: no read joins the set.
            CHECK_FALSE(run.set->joinMiss(&g_kDeclarer, { "/Kept" }, "physics:velocity"));
            CHECK_EQ(numbers(run.stored({ "/Authored" }, "physics:velocity").first), std::vector<float>{ 1.f, 0.f, 0.f });
        }
    }

    TEST_CASE("after a run, the stage holds the last published velocity, which a setup read and the next attach see")
    {
        REQUIRE(isaacsim::physics_engines::physx::activate());
        const auto stageId = ovstage::importStageFromString(g_kScene);
        REQUIRE(stageId >= 0);
        {
            auto context = local::makeLocalContext(stageId, isaacsim::context::usd::Backend::eOvStage).getValue();
            const auto set = local::details::findPublishSet(stageId);
            REQUIRE(static_cast<bool>(set));
            set->declare(&g_kDeclarer, { "/Authored" }, "physics:velocity");
            const auto velocity = [&](const char* path)
            {
                const auto read = context->read(interfaces::Query(path), "physics:velocity");
                REQUIRE_MESSAGE(read, (read ? std::string() : read.getError().message));
                return numbers(read.getValue());
            };
            std::vector<float> published;
            {
                auto simulation = runtime::makeSimulation(stageId).getValue();
                REQUIRE(simulation->create());
                REQUIRE(simulation->attachParticipant(
                    "physics", manager::makePhysics({ "physx", { 60, 1 } }).getValue(), 1));
                REQUIRE(simulation->stepTo(100'000'000));
                published = engine(stageId, { "/Authored" }, "physics:velocity");
                CHECK_LT(published[2], -0.5f);
                // The engine's velocity changes after the last output, which publishes nothing more.
                REQUIRE(physics::makePhysicsContext(stageId)->write(
                    interfaces::Query("/Authored"), "physics:velocity",
                    Values(array::Array(std::vector<float>{ 0.f, 9.f, 0.f }).reshape(array::Shape({ 1, 3 })))));
                simulation->stop();
                REQUIRE(simulation->close());
            }
            CHECK_EQ(velocity("/Authored"), published);
            // A body that was not published keeps its authored velocity.
            CHECK_EQ(velocity("/Kept"), std::vector<float>{ 2.f, 0.f, 0.f });
            auto second = runtime::makeSimulation(stageId).getValue();
            REQUIRE(second->create());
            REQUIRE(second->attachParticipant("physics", manager::makePhysics({ "physx", { 60, 1 } }).getValue(), 1));
            // The step at time zero does not integrate, so the engine still holds what it attached with.
            const auto started = second->stepTo(1);
            REQUIRE_MESSAGE(started, (started ? std::string() : started.getError().message));
            const auto attached = engine(stageId, { "/Authored" }, "physics:velocity");
            REQUIRE_EQ(attached.size(), 3);
            for (size_t axis = 0; axis < 3; ++axis)
            {
                CHECK_EQ(attached[axis], doctest::Approx(published[axis]));
            }
            CHECK_EQ(engine(stageId, { "/Kept" }, "physics:velocity")[0], doctest::Approx(2.f));
            second->stop();
            REQUIRE(second->close());
        }
        ovstage::closeStage(stageId);
        isaacsim::physics_engines::physx::shutdown();
    }
    TEST_CASE(
        "published rows are not physics' state before the output is sealed, after a failed step, or under a "
        "timed input written before attach")
    {
        const std::vector<std::string> body{ "/Authored" };
        SUBCASE("before the output is sealed")
        {
            Driven run;
            run.set->declare(&g_kDeclarer, body, "physics:velocity");
            run.initialize();
            REQUIRE(run.step());
            REQUIRE(run.fresh(body, "physics:velocity"));
            // The step publishes at its output ordinal, above the floor until the run seals it.
            NativeActivation activation{ run.ordinal + 1, run.ordinal, run.ordinal + 1, run.time,
                                         interfaces::Duration{ 16'666'667 } };
            REQUIRE(run.participant->executeNative(activation));
            CHECK_FALSE(run.fresh(body, "physics:velocity"));
            ++run.ordinal;
            run.time += 16'666'667;
            REQUIRE(run.world->advanceWriteFloor(run.ordinal));
            CHECK(run.fresh(body, "physics:velocity"));
        }
        SUBCASE("after a failed step")
        {
            Driven run;
            run.set->declare(&g_kDeclarer, body, "physics:velocity");
            run.initialize();
            REQUIRE(run.step());
            REQUIRE(run.fresh(body, "physics:velocity"));
            // The engine steps, then fails to store its transforms: the step fails, and nothing is sealed.
            const WriteFault fault(run.native(), { "omni:xform" });
            const auto floor = run.world->getWriteFloor().getValue();
            REQUIRE_FALSE(run.step());
            CHECK_EQ(run.world->getWriteFloor().getValue(), floor);
            CHECK_FALSE(run.fresh(body, "physics:velocity"));
        }
        SUBCASE("under a timed input written before attach")
        {
            Driven run;
            run.set->declare(&g_kDeclarer, body, "physics:velocity");
            run.initialize();
            REQUIRE(run.fresh(body, "physics:velocity"));
            // A write queued before physics attached keeps the name itself; the run stores it at its input position,
            // after physics' last output.
            run.store(body.front(), "physics:velocity",
                      Values(array::Array(std::vector<float>{ 7.f, 8.f, 9.f }).reshape(array::Shape({ 1, 3 }))));
            CHECK_EQ(numbers(run.stored(body, "physics:velocity").first), std::vector<float>{ 7.f, 8.f, 9.f });
            CHECK_FALSE(run.fresh(body, "physics:velocity"));
            // Physics' next output is its state again.
            REQUIRE(run.step());
            CHECK(run.fresh(body, "physics:velocity"));
        }
    }

    TEST_CASE("a read with hits disabled is the engine's read, which a fresh hit equals, and enabling them serves hits")
    {
        namespace calls = isaacsim::common::exceptions::details;
        REQUIRE(isaacsim::physics_engines::physx::activate());
        const auto stageId = ovstage::importStageFromString(g_kScene);
        REQUIRE(stageId >= 0);
        {
            auto context = local::makeLocalContext(stageId, isaacsim::context::usd::Backend::eOvStage).getValue();
            auto simulation = runtime::makeSimulation(stageId).getValue();
            REQUIRE(simulation->create());
            REQUIRE(simulation->attachParticipant("physics", manager::makePhysics({ "physx", { 60, 1 } }).getValue(), 1));
            // A participant after physics whose activations the test holds, so physics does not step during the reads.
            REQUIRE(simulation->attachParticipant("holder", false, 2));
            interfaces::SimulationViewContext holder;
            holder.identity = "holder";
            holder.rate = interfaces::RationalRate{ 60, 1 };
            auto view = simulation->bindView(holder).getValue();
            REQUIRE(simulation->play());
            REQUIRE(view->step().getValue());
            const auto set = local::details::findPublishSet(stageId);
            REQUIRE(static_cast<bool>(set));
            const std::vector<std::string> bodies{ "/Authored", "/Unauthored" };
            const std::vector<std::string> names{ "physics:velocity", "physics:angularVelocity" };
            struct Reads
            {
                Values values;
                bool servedLive = false;
                interfaces::AttributeTable table;
            };
            // A server's reads: outside the activation, on another thread, naming stored types.
            const auto read = [&]
            {
                return std::async(
                           std::launch::async,
                           [&]
                           {
                               calls::CallScopeReads scoped;
                               scoped.nameStoredTypes = true;
                               const auto scope = calls::enterCallScope(std::nullopt, nullptr, std::nullopt, scoped);
                               auto values = context->read(interfaces::Query(bodies), "physics:velocity");
                               auto table = context->readAttributes(interfaces::Query(bodies), names);
                               REQUIRE(values);
                               REQUIRE(table);
                               return Reads{ std::move(values.getValue()), calls::currentCallScope()->reads.servedLive,
                                             std::move(table.getValue()) };
                           })
                    .get();
            };
            read();
            // Physics steps and publishes the selections the engine served.
            REQUIRE(view->step().getValue());
            const auto before = set->statistics();
            set->setHitsEnabled(false);
            const auto live = read();
            CHECK_EQ(set->statistics().hits, before.hits);
            set->setHitsEnabled(true);
            const auto hit = read();
            CHECK_EQ(set->statistics().hits, before.hits + 1 + names.size());
            CHECK(live.servedLive);
            CHECK(hit.servedLive);
            CHECK_EQ(hit.values.getTypeName(), live.values.getTypeName());
            const auto& hitNumbers = std::get<array::Array>(hit.values.getStorage());
            const auto& liveNumbers = std::get<array::Array>(live.values.getStorage());
            CHECK_EQ(hitNumbers.shape(), liveNumbers.shape());
            CHECK(hitNumbers.dtype() == liveNumbers.dtype());
            CHECK_EQ(numbers(hit.values), numbers(live.values));
            CHECK_EQ(hit.table.time, live.table.time);
            CHECK_GT(hit.table.time, 0);
            CHECK_EQ(hit.table.paths, live.table.paths);
            REQUIRE_EQ(hit.table.columns.size(), live.table.columns.size());
            for (size_t column = 0; column < names.size(); ++column)
            {
                CHECK_EQ(hit.table.columns[column].attribute, live.table.columns[column].attribute);
                CHECK_EQ(hit.table.columns[column].typeName, live.table.columns[column].typeName);
                for (size_t row = 0; row < bodies.size(); ++row)
                {
                    CHECK_EQ(hit.table.columns[column].rows[row]->get<std::vector<float>>(),
                             live.table.columns[column].rows[row]->get<std::vector<float>>());
                }
            }
            std::thread drain(
                [&]
                {
                    for (auto stepped = view->step(); stepped && stepped.getValue(); stepped = view->step())
                    {
                    }
                });
            simulation->stop();
            drain.join();
            REQUIRE(simulation->close());
        }
        ovstage::closeStage(stageId);
        isaacsim::physics_engines::physx::shutdown();
    }
}
