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

// Physics population tests: the OVPhysX engine registers its population description on activation, and stages
// imported for a simulation hold the physics data the engine reads, whether populated at import or at start.

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <ovstage/ovstage_population.h>
#include <ovstage/ovstage_population_expression.h>

#include <IsaacSimTest.hpp>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace
{

namespace array = isaacsim::common::array;
namespace local = isaacsim::context::local;
namespace manager = isaacsim::physics::manager;
namespace ovstage = isaacsim::usd::ovstage;
namespace runtime = isaacsim::simulation;
using Names = std::vector<std::string>;

/** @brief Activates the engine for a test and shuts it down even when the test fails. */
class Engine
{
public:
    Engine()
    {
        REQUIRE(isaacsim::physics_engines::physx::activate());
    }

    ~Engine()
    {
        isaacsim::physics_engines::physx::shutdown();
    }

    Engine(const Engine&) = delete;
    Engine& operator=(const Engine&) = delete;
};

/** @brief A stage imported from USDA, closed even when the test fails. */
class Stage
{
public:
    explicit Stage(const std::string& usda) : id(ovstage::importStageFromString(usda))
    {
        REQUIRE(id >= 0);
    }

    ~Stage()
    {
        if (simulation)
        {
            static_cast<void>(simulation->close());
        }
        simulation.reset();
        context.reset();
        ovstage::closeStage(id);
    }

    Stage(const Stage&) = delete;
    Stage& operator=(const Stage&) = delete;

    /** @brief Attach a PhysX participant and run its time-zero step, with a context that reads what it publishes. */
    void start()
    {
        context = local::makeLocalContext(id, isaacsim::context::usd::Backend::eOvStage).getValue();
        simulation = runtime::makeSimulation(id).getValue();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("physics", manager::makePhysics().getValue(), 1));
        REQUIRE(simulation->stepTo(1));
    }

    /** @brief Height of a prim's world transform, as the simulation publishes it. */
    double height(const std::string& path) const
    {
        auto values =
            context->read(std::vector<std::string>{ path }, "omni:fabric:worldMatrix", simulation->getCurrentTime());
        REQUIRE_MESSAGE(values, (values ? std::string() : values.getError().message));
        return std::get<array::Array>(values.getValue().getStorage())
            .flatten()
            .toDtype(array::Dtype::Float64())
            .get<std::vector<double>>()
            .at(14);
    }

    std::vector<float> read(const std::vector<std::string>& paths, const std::string& attribute) const
    {
        return std::get<array::Array>(ovstage::getPrimAttributeValues(id, paths, attribute))
            .flatten()
            .toDtype(array::Dtype::Float32())
            .get<std::vector<float>>();
    }

    void write(const std::vector<std::string>& paths, const std::string& attribute, std::vector<float> values)
    {
        REQUIRE(ovstage::setPrimAttributeValues(id, paths, attribute, array::Array(std::move(values))).front());
    }

    int64_t id;
    std::shared_ptr<local::LocalContext> context;
    std::shared_ptr<runtime::Simulation> simulation;
};

/** @brief Registers a second population, deriving test:decoy on every prim, for the scope of a test. */
class Decoy
{
public:
    Decoy() : m_value(ovstage_population_expression_number(1.0))
    {
        m_derived.name = { "test:decoy", 10 };
        m_derived.dtype = { kDLFloat, 32, 1 };
        m_derived.value = &m_value;
        m_selector.prim_predicate = ovstage_population_prim_predicate_all();
        m_selector.property_predicate = ovstage_population_property_predicate_none();
        m_selector.derived_properties = &m_derived;
        m_selector.derived_property_count = 1;
        m_description.selectors = &m_selector;
        m_description.selector_count = 1;
        ovstage::registerPopulation("decoy", &m_description, 1);
    }

    ~Decoy()
    {
        ovstage::unregisterPopulation("decoy");
    }

    Decoy(const Decoy&) = delete;
    Decoy& operator=(const Decoy&) = delete;

private:
    ovstage_population_expression_t m_value;
    ovstage_population_derived_property_t m_derived{};
    ovstage_population_selector_t m_selector{};
    ovstage_population_desc_t m_description{};
};

// Stages that a simulation runs on are Z-up and in meters, so a context can borrow them.
constexpr char g_kScene[] = ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene"
{
    float physics:gravityMagnitude = 0
}
def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"])
{
}
def Cube "Authored" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysxRigidBodyAPI"])
{
    float physxRigidBody:sleepThreshold = 0.5
}
def PhysicsCollisionGroup "Group" (prepend apiSchemas = ["CollectionAPI:colliders"])
{
    rel collection:colliders:includes = </Body>
}
def SphereLight "Light"
{
    float inputs:intensity = 10
}
)usda";

constexpr char g_kFallingCube[] = ISAACSIM_TEST_STAGE_HEADER R"usda(def PhysicsScene "physicsScene"
{
}
def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"])
{
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
)usda";

} // namespace

TEST_SUITE("OVPhysX physics population")
{
    TEST_CASE("activation registers the engine population and shutdown removes it")
    {
        {
            Engine engine;
            Stage stage(g_kScene);
            CHECK(ovstage::getAppliedPopulations(stage.id) == Names{ "physx" });
        }
        Stage stage(g_kScene);
        CHECK(ovstage::getAppliedPopulations(stage.id).empty());
        CHECK_FALSE(ovstage::hasPrimAttributeValue(stage.id, "/Body", "physxRigidBody:sleepThreshold"));
    }

    TEST_CASE("physics scene gravity defaults follow stage units and preserve authored values")
    {
        Engine engine;
        for (const std::string upAxis : { "Y", "Z" })
        {
            CAPTURE(upAxis);
            Stage stage("#usda 1.0\n(metersPerUnit = 0.01\nupAxis = \"" + upAxis +
                        "\")\ndef PhysicsScene \"Default\" {}\n"
                        "def PhysicsScene \"Authored\" {\nfloat physics:gravityMagnitude = 0\n"
                        "vector3f physics:gravityDirection = (1, 0, 0)\n}\n");
            const auto magnitudes = stage.read({ "/Default", "/Authored" }, "physics:gravityMagnitude");
            REQUIRE(magnitudes.size() == 2);
            CHECK(magnitudes[0] == doctest::Approx(981.f));
            CHECK(magnitudes[1] == 0.f);
            CHECK(stage.read({ "/Default", "/Authored" }, "physics:gravityDirection") ==
                  (upAxis == "Y" ? std::vector<float>{ 0, -1, 0, 1, 0, 0 } : std::vector<float>{ 0, 0, -1, 1, 0, 0 }));
        }
    }

    TEST_CASE("physics scene friction defaults use stage units and preserve authored values")
    {
        Engine engine;
        for (const double metersPerUnit : { 1.0, 0.01 })
        {
            CAPTURE(metersPerUnit);
            Stage stage("#usda 1.0\n(metersPerUnit = " + std::to_string(metersPerUnit) +
                        ")\n"
                        "def PhysicsScene \"Default\" (prepend apiSchemas = [\"PhysxSceneAPI\"]) {}\n"
                        "def PhysicsScene \"Authored\" (prepend apiSchemas = [\"PhysxSceneAPI\"]) {\n"
                        "float physxScene:frictionOffsetThreshold = 0.3\n"
                        "float physxScene:frictionCorrelationDistance = 0.2\n}\n");
            for (const auto& [attribute, fallback, authored] :
                 { std::make_tuple("physxScene:frictionOffsetThreshold", 0.04, 0.3),
                   std::make_tuple("physxScene:frictionCorrelationDistance", 0.025, 0.2) })
            {
                CAPTURE(attribute);
                const auto values = stage.read({ "/Default", "/Authored" }, attribute);
                REQUIRE(values.size() == 2);
                CHECK(values[0] == doctest::Approx(fallback / metersPerUnit));
                CHECK(values[1] == doctest::Approx(authored));
            }
        }
    }

    TEST_CASE("physics material population resolves inheritance and binding strength")
    {
        Engine engine;
        for (const bool strongerAncestor : { false, true })
        {
            CAPTURE(strongerAncestor);
            Stage stage(std::string("#usda 1.0\ndef Xform \"World\" (prepend apiSchemas = [\"MaterialBindingAPI\"]) {\n") +
                        "rel material:binding:physics = </World/ParentMaterial>" +
                        (strongerAncestor ? " (bindMaterialAs = \"strongerThanDescendants\")\n" : "\n") +
                        "def Material \"ParentMaterial\" (prepend apiSchemas = [\"PhysicsMaterialAPI\"]) {}\n"
                        "def Material \"ChildMaterial\" (prepend apiSchemas = [\"PhysicsMaterialAPI\"]) {}\n"
                        "def Cube \"Inherited\" (prepend apiSchemas = [\"PhysicsCollisionAPI\"]) {}\n"
                        "def Cube \"Direct\" (prepend apiSchemas = [\"PhysicsCollisionAPI\", \"MaterialBindingAPI\"]) {\n"
                        "rel material:binding:physics = </World/ChildMaterial>\n}\n}\n");
            CHECK(ovstage::getPrimRelationshipTargets(stage.id, "/World/Inherited", "material:binding:physics") ==
                  std::vector<std::string>{ "/World/ParentMaterial" });
            CHECK(ovstage::getPrimRelationshipTargets(stage.id, "/World/Direct", "material:binding:physics") ==
                  std::vector<std::string>{ strongerAncestor ? "/World/ParentMaterial" : "/World/ChildMaterial" });
        }
    }

    TEST_CASE("all-purpose bindings supply only physical materials to colliders")
    {
        Engine engine;
        Stage stage(
            "#usda 1.0\ndef Xform \"World\" {\n"
            "def Material \"Physical\" (prepend apiSchemas = [\"PhysicsMaterialAPI\"]) {}\n"
            "def Material \"Visual\" {}\n"
            "def Cube \"PhysicalBox\" (prepend apiSchemas = [\"PhysicsCollisionAPI\", \"MaterialBindingAPI\"]) {\n"
            "rel material:binding = </World/Physical>\n}\n"
            "def Cube \"VisualBox\" (prepend apiSchemas = [\"PhysicsCollisionAPI\", \"MaterialBindingAPI\"]) {\n"
            "rel material:binding = </World/Visual>\n}\n}\n");
        CHECK(ovstage::getPrimRelationshipTargets(stage.id, "/World/PhysicalBox", "material:binding:physics") ==
              std::vector<std::string>{ "/World/Physical" });
        CHECK(ovstage::getPrimRelationshipTargets(stage.id, "/World/VisualBox", "material:binding:physics").empty());
        CHECK(ovstage::getPrimRelationshipTargets(stage.id, "/World/VisualBox", "material:binding") ==
              std::vector<std::string>{ "/World/Visual" });
    }

    TEST_CASE("a stage imported while engines are registered holds their data and is not repopulated at start")
    {
        Engine engine;
        Decoy decoy;
        Stage stage(g_kScene);
        REQUIRE(ovstage::getAppliedPopulations(stage.id) == Names{ "physx", "decoy" });
        // Unit-scaled: 5e-5 * (10 / metersPerUnit)^2.
        CHECK(stage.read({ "/Body" }, "physxRigidBody:sleepThreshold").at(0) == doctest::Approx(5e-3f));
        CHECK(ovstage::getPrimRelationshipTargets(stage.id, "/Group", "collection:colliders") ==
              std::vector<std::string>{ "/Body" });
        CHECK(stage.read({ "/Body" }, "test:decoy") == std::vector<float>{ 1.f });
        // A physics attribute written directly before start keeps its value, since start populates nothing.
        stage.write({ "/Body" }, "physxRigidBody:sleepThreshold", { 7.f });
        stage.start();
        CHECK(stage.read({ "/Body" }, "physxRigidBody:sleepThreshold") == std::vector<float>{ 7.f });
        CHECK(ovstage::getAppliedPopulations(stage.id) == Names{ "physx", "decoy" });
    }

    TEST_CASE("an engine registered after import is populated at start, and only it")
    {
        // The engine outlives the stage, which closes the simulation that drives it.
        std::optional<Engine> engine;
        std::optional<Decoy> decoy;
        Stage stage(g_kScene);
        REQUIRE(ovstage::getAppliedPopulations(stage.id).empty());
        // Both register after the import; the participant names only the engine.
        engine.emplace();
        decoy.emplace();
        CHECK(ovstage::getPrimRelationshipTargets(stage.id, "/Group", "collection:colliders").empty());
        // Rendering data and an authored physics attribute written directly after import.
        stage.write({ "/Light" }, "inputs:intensity", { 20.f });
        stage.write({ "/Authored" }, "physxRigidBody:sleepThreshold", { 7.f });

        stage.start();
        CHECK(ovstage::getAppliedPopulations(stage.id) == Names{ "physx" });
        CHECK(ovstage::getPrimRelationshipTargets(stage.id, "/Group", "collection:colliders") ==
              std::vector<std::string>{ "/Body" });
        CHECK_FALSE(ovstage::hasPrimAttributeValue(stage.id, "/Body", "test:decoy"));
        // Physics data is reread from USD, which resets the direct write; rendering data keeps it.
        const auto sleep = stage.read({ "/Body", "/Authored" }, "physxRigidBody:sleepThreshold");
        REQUIRE(sleep.size() == 2);
        CHECK(sleep[0] == doctest::Approx(5e-3f));
        CHECK(sleep[1] == doctest::Approx(0.5f));
        CHECK(stage.read({ "/Light" }, "inputs:intensity") == std::vector<float>{ 20.f });
    }

    TEST_CASE("an engine registered after import simulates with the data populated at start")
    {
        // The engine outlives the stage, which closes the simulation that drives it.
        std::optional<Engine> engine;
        std::optional<Decoy> decoy;
        Stage stage(g_kFallingCube);
        engine.emplace();
        decoy.emplace();
        stage.start();
        REQUIRE(stage.simulation->stepTo(1'000'000'000));
        // Unauthored gravity is 9.81 m/s^2 only when the start-time population derived it.
        CHECK(stage.height("/Body") == doctest::Approx(2.0 - 0.5 * 9.81).epsilon(0.03));
    }
}
