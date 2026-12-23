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

#include "details/Population.hpp"

#include "details/DerivedColumns.hpp"
#include "details/PopulationStatus.hpp"

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_population.h>
#include <ovstage/ovstage_population_expression.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>
#include <ovx/string_types.h>

#include <IsaacSimTest.hpp>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

using namespace isaacsim::usd::ovstage;
using isaacsim::common::array::Array;

namespace
{

constexpr char g_kScene[] = R"usda(#usda 1.0
def Cube "A"
{
    double size = 2
}
def Cube "B"
{
    double size = 3
}
def Sphere "Ball"
{
    double radius = 1
}
)usda";

/**
 * @brief A population description that derives one float column on cubes, and optionally rereads their size.
 * @details Owns everything its description points at, so a registration can hold it as its owner.
 */
struct Description
{
    Description(const std::string& column, float value, bool selectSize, const std::string& schemaFamily = {})
        : name(column), family(schemaFamily), number(ovstage_population_expression_number(value))
    {
        cube = ovstage_population_prim_predicate_has_type(&cubeType, 1);
        derived.name = { name.c_str(), name.size() };
        derived.multi_apply_schema_family = { family.c_str(), family.size() };
        derived.dtype = { kDLFloat, 32, 1 };
        derived.value = &number;
        selector.prim_predicate = cube;
        selector.property_predicate = selectSize ? ovstage_population_property_predicate_has_name(&sizeName, 1) :
                                                   ovstage_population_property_predicate_none();
        selector.derived_properties = &derived;
        selector.derived_property_count = 1;
        description.selectors = &selector;
        description.selector_count = 1;
    }
    Description(const Description&) = delete;
    Description& operator=(const Description&) = delete;

    std::string name;
    std::string family;
    ovx_string_t cubeType{ "Cube", 4 };
    ovx_string_t sizeName{ "size", 4 };
    ovx_string_t apiSchemas{ "apiSchemas", 10 };
    ovstage_population_expression_t number;
    ovstage_population_prim_predicate_t cube{};
    ovstage_population_derived_property_t derived{};
    ovstage_population_selector_t selector{};
    ovstage_population_desc_t description{};
};

/** @brief A population description that derives one column with a rule per prim type, as OvPhysX does. */
struct PerTypeDescription
{
    PerTypeDescription()
        : cubeValue(ovstage_population_expression_number(1.0)), sphereValue(ovstage_population_expression_number(2.0))
    {
        for (size_t index = 0; index < 2; ++index)
        {
            rules[index].name = { "test:per-type", 13 };
            rules[index].dtype = { kDLFloat, 32, 1 };
            rules[index].value = index == 0 ? &cubeValue : &sphereValue;
            selectors[index].prim_predicate = ovstage_population_prim_predicate_has_type(&types[index], 1);
            selectors[index].property_predicate = ovstage_population_property_predicate_none();
            selectors[index].derived_properties = &rules[index];
            selectors[index].derived_property_count = 1;
        }
        description.selectors = selectors;
        description.selector_count = 2;
    }
    PerTypeDescription(const PerTypeDescription&) = delete;
    PerTypeDescription& operator=(const PerTypeDescription&) = delete;

    ovx_string_t types[2]{ { "Cube", 4 }, { "Sphere", 6 } };
    ovstage_population_expression_t cubeValue;
    ovstage_population_expression_t sphereValue;
    ovstage_population_derived_property_t rules[2]{};
    ovstage_population_selector_t selectors[2]{};
    ovstage_population_desc_t description{};
};

/** @brief Registers a description under a name for the scope of a test. */
class Registration
{
public:
    Registration(const std::string& registeredName,
                 const std::string& column,
                 float value,
                 bool selectSize = false,
                 const std::string& family = {})
        : m_name(registeredName)
    {
        auto description = std::make_shared<Description>(column, value, selectSize, family);
        registerPopulation(m_name, &description->description, 1, description);
    }

    ~Registration()
    {
        unregisterPopulation(m_name);
    }

    Registration(const Registration&) = delete;
    Registration& operator=(const Registration&) = delete;

private:
    std::string m_name;
};

std::vector<float> readFloats(int64_t stage, const std::vector<std::string>& paths, const std::string& attribute)
{
    return std::get<Array>(getPrimAttributeValues(stage, paths, attribute))
        .flatten()
        .toDtype(isaacsim::common::array::Dtype::Float32())
        .get<std::vector<float>>();
}

} // namespace

TEST_SUITE("OVStage population registry")
{
    using Names = std::vector<std::string>;

    TEST_CASE("A stage without a USD source needs no population, registered or not")
    {
        const auto stage = createStage();
        REQUIRE(stage >= 0);
        CHECK_FALSE(applyPopulation(stage, "unregistered"));
        Registration registration("Engine", "test:engine", 1.f);
        CHECK_FALSE(applyPopulation(stage, "Engine"));
        CHECK(getAppliedPopulations(stage).empty());
        closeStage(stage);
    }

    TEST_CASE("A population registered after import is derived once, on every selected prim")
    {
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        CHECK(getAppliedPopulations(stage).empty());
        Registration registration("Engine", "test:engine", 7.f);
        CHECK_FALSE(hasPrimAttributeValue(stage, "/A", "test:engine"));

        CHECK(applyPopulation(stage, "ENGINE"));
        CHECK(getAppliedPopulations(stage) == Names{ "engine" });
        CHECK(readFloats(stage, { "/A", "/B" }, "test:engine") == std::vector<float>{ 7.f, 7.f });
        CHECK_FALSE(hasPrimAttributeValue(stage, "/Ball", "test:engine"));
        // Applied already: nothing is rewritten, so the stage needs no new ordinal.
        auto state = WorldState::create(stage);
        REQUIRE(state);
        const auto floor = state.getValue()->getWriteFloor().getValue();
        CHECK_FALSE(applyPopulation(stage, "engine"));
        CHECK(state.getValue()->getWriteFloor().getValue() == floor);
        state.getValue().reset();
        closeStage(stage);
    }

    TEST_CASE("Populations registered before import are populated at import")
    {
        Registration registration("Engine", "test:engine", 4.f);
        for (const bool fromFile : { false, true })
        {
            CAPTURE(fromFile);
            const auto stage =
                fromFile ? openStage(isaacsim::common::test::resolveResourcePath("isaacsim.usd.ovstage", "scene.usda")) :
                           importStageFromString(g_kScene);
            REQUIRE(stage >= 0);
            CHECK(getAppliedPopulations(stage) == Names{ "engine" });
            if (!fromFile)
            {
                CHECK(readFloats(stage, { "/A", "/B" }, "test:engine") == std::vector<float>{ 4.f, 4.f });
            }
            CHECK_FALSE(applyPopulation(stage, "Engine"));
            closeStage(stage);
        }
    }

    TEST_CASE("Several populations registered before import are populated together, the first deriving shared columns")
    {
        // Registration order, not name order, decides which description derives a shared column.
        Registration first("Zeta", "test:shared", 1.f);
        Registration second("Alpha", "test:shared", 2.f);
        Registration third("Own", "test:own", 3.f);
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        CHECK(getAppliedPopulations(stage) == Names{ "zeta", "alpha", "own" });
        CHECK(readFloats(stage, { "/A", "/B" }, "test:shared") == std::vector<float>{ 1.f, 1.f });
        CHECK(readFloats(stage, { "/A", "/B" }, "test:own") == std::vector<float>{ 3.f, 3.f });
        for (const auto* name : { "zeta", "alpha", "own" })
        {
            CHECK_FALSE(applyPopulation(stage, name));
        }
        closeStage(stage);
    }

    TEST_CASE("A registration that derives one column with several rules keeps every rule beside other registrations")
    {
        Registration earlier("Earlier", "test:other", 5.f);
        const auto perType = std::make_shared<PerTypeDescription>();
        registerPopulation("PerType", &perType->description, 1, perType);
        const auto stage = importStageFromString(g_kScene);
        unregisterPopulation("PerType");
        REQUIRE(stage >= 0);
        CHECK(readFloats(stage, { "/A", "/B", "/Ball" }, "test:per-type") == std::vector<float>{ 1.f, 1.f, 2.f });
        CHECK(readFloats(stage, { "/A", "/B" }, "test:other") == std::vector<float>{ 5.f, 5.f });
        closeStage(stage);
    }

    TEST_CASE("A population applied after others keeps their data and derives the columns it shares")
    {
        Registration first("First", "test:shared", 1.f);
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        Registration second("Second", "test:shared", 2.f);
        Registration own("Own", "test:own", 3.f);

        CHECK(applyPopulation(stage, "Second"));
        CHECK(getAppliedPopulations(stage) == Names{ "first", "second" });
        CHECK(readFloats(stage, { "/A", "/B" }, "test:shared") == std::vector<float>{ 2.f, 2.f });
        CHECK_FALSE(hasPrimAttributeValue(stage, "/A", "test:own"));
        CHECK(applyPopulation(stage, "own"));
        CHECK(getAppliedPopulations(stage) == Names{ "first", "second", "own" });
        CHECK(readFloats(stage, { "/A" }, "test:own") == std::vector<float>{ 3.f });
        CHECK(readFloats(stage, { "/A" }, "test:shared") == std::vector<float>{ 2.f });
        closeStage(stage);
    }

    TEST_CASE("Applying a population rereads only the attributes it selects")
    {
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        REQUIRE(setPrimAttributeValues(stage, { "/A", "/B" }, "size", Array(std::vector<double>{ 5.0, 6.0 })).front());
        REQUIRE(setPrimAttributeValues(stage, { "/Ball" }, "radius", Array(std::vector<double>{ 9.0 })).front());

        Registration derivedOnly("DerivedOnly", "test:derived", 1.f);
        CHECK(applyPopulation(stage, "DerivedOnly"));
        CHECK(readFloats(stage, { "/A", "/B" }, "size") == std::vector<float>{ 5.f, 6.f });

        Registration rereadsSize("RereadsSize", "test:size", 1.f, /*selectSize=*/true);
        CHECK(applyPopulation(stage, "RereadsSize"));
        CHECK(readFloats(stage, { "/A", "/B" }, "size") == std::vector<float>{ 2.f, 3.f });
        // A prim the description does not select keeps its direct edit.
        CHECK(readFloats(stage, { "/Ball" }, "radius") == std::vector<float>{ 9.f });
        closeStage(stage);
    }

    TEST_CASE("A population OVStage rejects is refused at registration and cannot fail later imports")
    {
        for (const bool missingValue : { true, false })
        {
            CAPTURE(missingValue);
            // A derived column without a value, or with whitespace in its name, is malformed.
            auto broken = std::make_shared<Description>(missingValue ? "test:broken" : "test broken", 1.f, false);
            if (missingValue)
            {
                broken->derived.value = nullptr;
            }
            CHECK_THROWS_AS(registerPopulation("Broken", &broken->description, 1, broken), std::invalid_argument);
            CHECK_FALSE(unregisterPopulation("Broken"));
            const auto stage = importStageFromString(g_kScene);
            REQUIRE(stage >= 0);
            CHECK(getAppliedPopulations(stage).empty());
            closeStage(stage);
        }
    }

    TEST_CASE("Columns registrations derive alike or that a template expands to are derived by the first registered")
    {
        // A rule for every instance of a multiple-apply family can name the plain column a later registration derives.
        Registration family("Family", "test:axis:__INSTANCE_NAME__", 1.f, false, "PhysxJointAxisAPI");
        Registration plain("Plain", "test:axis:rotX", 2.f);
        // An identical rule under another name derives the same values.
        Registration first("First", "test:same", 3.f);
        Registration second("Second", "test:same", 3.f);
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        CHECK(getAppliedPopulations(stage) == Names{ "family", "plain", "first", "second" });
        // Without an applied PhysxJointAxisAPI instance, the family derives nothing; the plain rule was dropped.
        CHECK_FALSE(hasPrimAttributeValue(stage, "/A", "test:axis:rotX"));
        CHECK(readFloats(stage, { "/A", "/B" }, "test:same") == std::vector<float>{ 3.f, 3.f });
        closeStage(stage);
    }

    TEST_CASE("Registrations deriving one column are combined as OVStage judges a conflict, warning on different rules")
    {
        namespace details = isaacsim::usd::ovstage::details;
        const auto registered = [](const char* name, const Description& description) {
            return details::RegisteredPopulation{ name, { description.description }, nullptr, 0 };
        };
        const Description same("test:same", 3.f, false);
        const Description sameAgain("test:same", 3.f, false);
        const Description other("test:same", 4.f, false);
        const Description distinct("test:distinct", 3.f, false);
        const Description family("test:axis:__INSTANCE_NAME__", 1.f, false, "PhysxJointAxisAPI");
        const Description plain("test:axis:rotX", 2.f, false);
        const Description nested("test:axis:x:__INSTANCE_NAME__", 1.f, false, "PhysxTendonAxisAPI");
        const Description apart("test:apart:__INSTANCE_NAME__", 1.f, false, "PhysxTendonAxisAPI");
        const std::vector<details::RegisteredPopulation> populations{
            registered("a", same),   registered("b", sameAgain), registered("c", other),  registered("d", distinct),
            registered("e", family), registered("f", plain),     registered("g", nested), registered("h", apart),
        };
        std::vector<const details::RegisteredPopulation*> order;
        for (const auto& population : populations)
        {
            order.push_back(&population);
        }
        std::vector<details::ColumnConflict> conflicts;
        const auto dropped = details::planDerivedColumns(order, conflicts);
        REQUIRE(conflicts.size() == 4);
        // Identical rules are dropped silently; different values, or a template naming another column, warn.
        CHECK((conflicts[0].column == "test:same" && conflicts[0].kept == "a" && conflicts[0].dropped == "b"));
        CHECK(conflicts[0].equivalent);
        CHECK((conflicts[1].column == "test:same" && conflicts[1].kept == "a" && conflicts[1].dropped == "c"));
        CHECK_FALSE(conflicts[1].equivalent);
        CHECK((conflicts[2].column == "test:axis:rotX" && conflicts[2].kept == "e" && conflicts[2].dropped == "f"));
        CHECK_FALSE(conflicts[2].equivalent);
        // Two templates collide when some instance names fill them alike; ones with different prefixes do not.
        CHECK((conflicts[3].column == "test:axis:x:__INSTANCE_NAME__" && conflicts[3].kept == "e" &&
               conflicts[3].dropped == "g"));
        CHECK(dropped[0].empty());
        CHECK(dropped[3].empty());
        CHECK(dropped[7].empty());
        CHECK(dropped[1].count("test:same"));
    }

    TEST_CASE("A start-time population keeps applied schemas edited natively after the import")
    {
        const auto stage = importStageFromString(
            "#usda 1.0\ndef Cube \"Body\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\", \"IsaacRobotAPI\"])\n{\n}\n"
            "def Cube \"Other\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\"])\n{\n}\n"
            "def Cube \"Stripped\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\", \"IsaacRobotAPI\"])\n{\n}\n"
            "def Cube \"RewrittenAtRuntime\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\"])\n{\n}\n");
        REQUIRE(stage >= 0);
        // Population reports registered schemas and composed apiSchemas metadata; edit both kinds.
        REQUIRE(removeApi(stage, "/Body", "IsaacRobotAPI"));
        REQUIRE(removeApi(stage, "/Body", "PhysicsRigidBodyAPI"));
        REQUIRE(applyApi(stage, "/Body", "PhysicsCollisionAPI"));
        // Removing the schema columns removes every applied schema.
        REQUIRE(removePrimAttribute(stage, "/Stripped", "usd-schemas"));
        REQUIRE(getAppliedSchemas(stage, "/Stripped").empty());
        // A world state write of the authored names, as a context write makes, adds to the set.
        {
            auto state = WorldState::create(stage);
            REQUIRE(state);
            const auto floor = state.getValue()->getWriteFloor().getValue();
            const auto written = state.getValue()->write(
                std::vector<std::string>{ "/RewrittenAtRuntime" }, "usd-metadata:apiSchemas",
                isaacsim::common::interfaces::Values(isaacsim::common::interfaces::Values::NestedStringList{
                    { "PhysicsRigidBodyAPI", "PhysicsCollisionAPI" } }),
                floor + 1);
            REQUIRE_MESSAGE(written, (written ? std::string() : written.getError().message));
            REQUIRE(state.getValue()->advanceWriteFloor(floor + 1));
        }
        REQUIRE(hasApi(stage, "/RewrittenAtRuntime", "PhysicsCollisionAPI"));
        // Registered after the import, so applying it repopulates the cubes, applied schemas included, and their
        // composed apiSchemas metadata, which it selects as engines that read unregistered names do.
        auto description = std::make_shared<Description>("test:engine", 1.f, false);
        description->selector.prim_metadata_paths = &description->apiSchemas;
        description->selector.prim_metadata_path_count = 1;
        registerPopulation("Engine", &description->description, 1, description);
        description.reset();
        const struct Unregister
        {
            ~Unregister()
            {
                unregisterPopulation("Engine");
            }
        } unregister;
        CHECK(applyPopulation(stage, "Engine"));
        CHECK_FALSE(hasApi(stage, "/Body", "IsaacRobotAPI"));
        CHECK(hasApi(stage, "/Body", "PhysicsCollisionAPI"));
        CHECK_FALSE(hasApi(stage, "/Body", "PhysicsRigidBodyAPI"));
        CHECK(getAppliedSchemas(stage, "/Other") == std::vector<std::string>{ "PhysicsRigidBodyAPI" });
        CHECK(getAppliedSchemas(stage, "/Stripped").empty());
        CHECK(hasApi(stage, "/RewrittenAtRuntime", "PhysicsCollisionAPI"));
        CHECK(hasApi(stage, "/RewrittenAtRuntime", "PhysicsRigidBodyAPI"));
        CHECK(readFloats(stage, { "/Body", "/Other" }, "test:engine") == std::vector<float>{ 1.f, 1.f });
        closeStage(stage);
    }

    TEST_CASE("A start-time population removes again what was removed natively after the import")
    {
        const auto stage = importStageFromString(R"usda(#usda 1.0
def Cube "Removed"
{
    double size = 2
}
def Cube "RemovedAtRuntime"
{
    double size = 2
}
def Cube "Redefined"
{
    double size = 2
}
def Cube "Unsized"
{
    double size = 2
}
def Cube "Resized"
{
    double size = 2
}
)usda");
        REQUIRE(stage >= 0);
        REQUIRE(removePrim(stage, "/Removed"));
        {
            auto state = WorldState::create(stage);
            REQUIRE(state);
            const auto floor = state.getValue()->getWriteFloor().getValue();
            REQUIRE(state.getValue()->removePrims({ "/RemovedAtRuntime" }, floor + 1));
            REQUIRE(state.getValue()->advanceWriteFloor(floor + 1));
        }
        REQUIRE(removePrim(stage, "/Redefined"));
        definePrim(stage, "/Redefined", "Cube");
        REQUIRE(removePrimAttribute(stage, "/Unsized", "size"));
        REQUIRE(removePrimAttribute(stage, "/Resized", "size"));
        REQUIRE(createPrimAttribute(stage, "/Resized", "size", "double"));
        REQUIRE(setPrimAttributeValues(stage, { "/Resized" }, "size", Array(std::vector<double>{ 7.0 })).front());
        // Moving a prim is not supported, so it cannot leave a prim for population to bring back.
        CHECK_THROWS_AS(movePrim(stage, "/Resized", "/Moved"), std::logic_error);

        // Registered after the import: applying it rewrites every cube and its size from USD.
        Registration registration("Engine", "test:engine", 1.f, /*selectSize=*/true);
        auto state = WorldState::create(stage);
        REQUIRE(state);
        const auto before = state.getValue()->getWriteFloor().getValue();
        CHECK(applyPopulation(stage, "Engine"));
        // The removals land at the population's own ordinal, so even a read at exactly that ordinal never sees what
        // population brought back.
        const auto after = state.getValue()->getWriteFloor().getValue();
        CHECK(after == before + 1);
        CHECK_FALSE(state.getValue()->read(std::vector<std::string>{ "/Unsized" }, "size", after));
        CHECK_FALSE(state.getValue()->read(std::vector<std::string>{ "/Removed" }, "size", after));
        CHECK(state.getValue()->read(std::vector<std::string>{ "/Resized" }, "size", after));
        state.getValue().reset();
        CHECK_FALSE(isPrimValid(stage, "/Removed"));
        CHECK_FALSE(isPrimValid(stage, "/RemovedAtRuntime"));
        REQUIRE(isPrimValid(stage, "/Redefined"));
        CHECK(readFloats(stage, { "/Redefined" }, "test:engine") == std::vector<float>{ 1.f });
        REQUIRE(isPrimValid(stage, "/Unsized"));
        CHECK_FALSE(hasPrimAttributeValue(stage, "/Unsized", "size"));
        CHECK(readFloats(stage, { "/Unsized" }, "test:engine") == std::vector<float>{ 1.f });
        // Written again after its removal, the attribute stays, with the value population rereads from USD.
        CHECK(readFloats(stage, { "/Resized" }, "size") == std::vector<float>{ 2.f });
        closeStage(stage);
    }

    TEST_CASE("After a start-time population, USD time updates follow only that population's descriptions")
    {
        // Pins an OVStage limitation: repopulation replaces the scope that later USD time and change updates use.
        const char* scene = R"usda(#usda 1.0
(
    timeCodesPerSecond = 1
)
def Sphere "Ball"
{
    double radius.timeSamples = {
        0: 1,
        1: 5,
    }
}
)usda";
        const auto advance = [](int64_t stage)
        {
            auto state = WorldState::create(stage);
            REQUIRE(state);
            const auto ordinal = state.getValue()->getWriteFloor().getValue() + 1;
            auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stage));
            const auto enqueued =
                ovstage_population_apply_usd_time(instance, static_cast<ovstage_ordinal_t>(ordinal), 1.0);
            REQUIRE(enqueued.status == OVSTAGE_OK);
            REQUIRE(ovstage_population_wait_op(instance, enqueued.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) ==
                    OVSTAGE_OK);
            REQUIRE(state.getValue()->advanceWriteFloor(ordinal));
        };
        const auto unchanged = importStageFromString(scene);
        REQUIRE(unchanged >= 0);
        advance(unchanged);
        CHECK(readFloats(unchanged, { "/Ball" }, "radius") == std::vector<float>{ 5.f });
        closeStage(unchanged);

        const auto populated = importStageFromString(scene);
        REQUIRE(populated >= 0);
        Registration registration("Engine", "test:engine", 1.f);
        CHECK(applyPopulation(populated, "Engine"));
        advance(populated);
        CHECK(readFloats(populated, { "/Ball" }, "radius") == std::vector<float>{ 1.f });
        closeStage(populated);
    }

    TEST_CASE("Removing a registration in use waits for the use to end, then releases the owner on its own thread")
    {
        // Imports on another thread use the registration while it is removed; the owner records the releasing thread.
        std::thread::id releasedOn;
        std::atomic<bool> released{ false };
        auto description = std::make_shared<Description>("test:owned", 6.f, false);
        std::shared_ptr<const void> owner(description.get(),
                                          [&, description](const void*) mutable
                                          {
                                              releasedOn = std::this_thread::get_id();
                                              released = true;
                                              description.reset();
                                          });
        registerPopulation("Owned", &description->description, 1, owner);
        owner.reset();
        std::atomic<bool> stop{ false };
        std::atomic<int> imports{ 0 };
        std::atomic<int> failures{ 0 };
        std::thread importer(
            [&]
            {
                while (!stop)
                {
                    const auto stage = importStageFromString(g_kScene);
                    if (stage < 0)
                    {
                        ++failures;
                        continue;
                    }
                    ++imports;
                    closeStage(stage);
                }
            });
        while (imports < 3)
        {
            std::this_thread::yield();
        }
        CHECK(unregisterPopulation("Owned"));
        stop = true;
        importer.join();
        CHECK(failures == 0);
        REQUIRE(released);
        CHECK(releasedOn == std::this_thread::get_id());
    }

    TEST_CASE("Hosts get population failures as statuses")
    {
        namespace details = isaacsim::usd::ovstage::details;
        using isaacsim::common::interfaces::Status;
        using isaacsim::common::interfaces::StatusCode;
        const auto code = [](auto&& apply)
        {
            const auto result = details::toPopulationStatus(apply);
            return result ? std::optional<StatusCode>() : std::optional<StatusCode>(result.getError().code);
        };
        CHECK_FALSE(code([] {}));
        CHECK(code([] { throw std::invalid_argument("not open"); }) == StatusCode::eNotFound);
        CHECK(code([] { throw std::logic_error("exclusive"); }) == StatusCode::ePreconditionFailed);
        CHECK(code([] { throw std::runtime_error("failed"); }) == StatusCode::eInternalError);
        // A structured failure keeps its own code, whether thrown bare or as a StatusError.
        CHECK(code([] { throw Status{ StatusCode::eWriteConflict, "sealed", {} }; }) == StatusCode::eWriteConflict);
        CHECK(code(
                  [] {
                      throw isaacsim::common::interfaces::StatusError(Status{ StatusCode::eUnavailable, "", {} });
                  }) == StatusCode::eUnavailable);

        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        CHECK(ensureStagePopulation(stage, "unregistered").getError().code == StatusCode::eNotFound);
        Registration registration("Engine", "test:engine", 1.f);
        {
            auto state = WorldState::create(stage);
            REQUIRE(state);
            REQUIRE(state.getValue()->beginExclusiveUse());
            CHECK(ensureStagePopulation(stage, "Engine").getError().code == StatusCode::ePreconditionFailed);
            state.getValue()->endExclusiveUse();
        }
        CHECK(ensureStagePopulation(stage, "Engine"));
        CHECK(getAppliedPopulations(stage) == Names{ "engine" });
        closeStage(stage);
        CHECK(ensureStagePopulation(stage, "Engine").getError().code == StatusCode::eNotFound);
    }

    TEST_CASE("The physics manager's check refuses a stage imported before the population registered")
    {
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        Registration registration("Engine", "test:engine", 1.f);
        CHECK_THROWS_AS(applyPopulation(stage, "Engine", /*allowRepopulation=*/false), std::runtime_error);
        CHECK(getAppliedPopulations(stage).empty());
        CHECK(applyPopulation(stage, "Engine"));
        CHECK_FALSE(applyPopulation(stage, "Engine", /*allowRepopulation=*/false));
        closeStage(stage);
    }

    TEST_CASE("Applying an unregistered population or to a closed stage fails")
    {
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        CHECK_THROWS_AS(applyPopulation(stage, "unregistered"), std::invalid_argument);
        CHECK(getAppliedPopulations(stage).empty());
        closeStage(stage);
        CHECK_THROWS_AS(applyPopulation(stage, "unregistered"), std::invalid_argument);
        CHECK(getAppliedPopulations(stage).empty());
    }

    TEST_CASE("Applying a population fails while a simulation has exclusive use of the stage")
    {
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        Registration registration("Engine", "test:engine", 1.f);
        {
            auto state = WorldState::create(stage);
            REQUIRE(state);
            REQUIRE(state.getValue()->beginExclusiveUse());
            CHECK_THROWS_AS(applyPopulation(stage, "Engine"), std::logic_error);
            CHECK(getAppliedPopulations(stage).empty());
            state.getValue()->endExclusiveUse();
        }
        CHECK(applyPopulation(stage, "Engine"));
        closeStage(stage);
    }

    TEST_CASE("A registration holds its owner until it is replaced or removed")
    {
        CHECK_THROWS_AS(registerPopulation("", nullptr, 0), std::invalid_argument);
        auto description = std::make_shared<Description>("test:owned", 1.f, false);
        CHECK_THROWS_AS(registerPopulation("Owned", &description->description, 0), std::invalid_argument);
        CHECK_THROWS_AS(registerPopulation("", &description->description, 1), std::invalid_argument);

        std::weak_ptr<Description> first = description;
        registerPopulation("Owned", &description->description, 1, description);
        description.reset();
        REQUIRE_FALSE(first.expired());

        auto replacement = std::make_shared<Description>("test:replacement", 3.f, false);
        std::weak_ptr<Description> second = replacement;
        registerPopulation("OWNED", &replacement->description, 1, replacement);
        replacement.reset();
        CHECK(first.expired());
        REQUIRE_FALSE(second.expired());

        // The replacement is what the name now populates.
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        CHECK(getAppliedPopulations(stage) == Names{ "owned" });
        CHECK(readFloats(stage, { "/A" }, "test:replacement") == std::vector<float>{ 3.f });
        CHECK_FALSE(hasPrimAttributeValue(stage, "/A", "test:owned"));
        closeStage(stage);

        CHECK(unregisterPopulation("owned"));
        CHECK(second.expired());
        CHECK_FALSE(unregisterPopulation("owned"));
    }

    TEST_CASE("A write after a native removal keeps the attribute from being removed again, whichever writer makes it")
    {
        // Transform columns are absent: OVStage keeps a prim's omni:xform and omni:resetXformStack when they are
        // removed, so neither their removal nor its replay changes them.
        const auto stage = importStageFromString(R"usda(#usda 1.0
def Cube "Documented"
{
    double size = 2
}
def Cube "Linked"
{
    rel test:target = </Documented>
}
def Cube "Runtime"
{
    custom double test:value = 1
}
)usda");
        REQUIRE(stage >= 0);
        using Write = std::function<void()>;
        const std::vector<std::tuple<std::string, std::string, Write>> writers{
            { "/Documented", "size:usd-metadata:documentation",
              [&]
              {
                  REQUIRE(setPrimPropertyMetadata(
                      stage, { "/Documented" }, "size", "documentation", std::vector<std::string>{ "Edge length" }));
              } },
            { "/Linked", "test:target",
              [&] { REQUIRE(setPrimRelationshipTargets(stage, "/Linked", "test:target", { "/Runtime" })); } },
            { "/Runtime", "test:value",
              [&]
              {
                  auto state = WorldState::create(stage);
                  REQUIRE(state);
                  const auto floor = state.getValue()->getWriteFloor().getValue();
                  REQUIRE(state.getValue()->write(std::vector<std::string>{ "/Runtime" }, "test:value",
                                                  isaacsim::common::interfaces::Values(Array(std::vector<double>{ 5 })),
                                                  floor + 1));
                  REQUIRE(state.getValue()->advanceWriteFloor(floor + 1));
              } },
        };
        for (const auto& [path, attribute, write] : writers)
        {
            CAPTURE(path);
            write();
            REQUIRE(removePrimAttribute(stage, path, attribute));
            write();
        }
        // Registered after the import: applying it replays the removals not written since.
        Registration registration("Engine", "test:engine", 1.f);
        CHECK(applyPopulation(stage, "Engine"));
        CHECK(hasPrimAttributeValue(stage, "/Documented", "size:usd-metadata:documentation"));
        CHECK(getPrimRelationshipTargets(stage, "/Linked", "test:target") == std::vector<std::string>{ "/Runtime" });
        CHECK(readFloats(stage, { "/Runtime" }, "test:value") == std::vector<float>{ 5.f });
        closeStage(stage);
    }

    TEST_CASE("A population that fails after writing still has the native edits made again before its seal")
    {
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        REQUIRE(removePrim(stage, "/A"));
        Registration registration("Engine", "test:engine", 1.f, /*selectSize=*/true);
        // Fail the wait of the repopulation after it ran, as a failure reported by the wait can follow writes.
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stage));
        auto& population = instance->ext_instances.population;
        static const ovstage_population_vtable_t* s_original = nullptr;
        s_original = population.vtable;
        static ovstage_population_vtable_t s_failing{};
        s_failing = *s_original;
        s_failing.wait_op = [](ovstage_population_context_t* context, ovstage_population_op_id_t op,
                               ovstage_timeout_ns_t timeout, ovstage_population_op_wait_result_t* result)
        {
            s_original->wait_op(context, op, timeout, result);
            return OVSTAGE_ERROR_INTERNAL;
        };
        auto state = WorldState::create(stage);
        REQUIRE(state);
        const auto before = state.getValue()->getWriteFloor().getValue();
        population.vtable = &s_failing;
        CHECK_THROWS_AS(applyPopulation(stage, "Engine"), std::runtime_error);
        population.vtable = s_original;
        // The removal lands at the population's own ordinal, so even a read at exactly that ordinal never sees /A.
        const auto after = state.getValue()->getWriteFloor().getValue();
        CHECK(after == before + 1);
        CHECK_FALSE(state.getValue()->read(std::vector<std::string>{ "/A" }, "size", after));
        CHECK(state.getValue()->read(std::vector<std::string>{ "/B" }, "size", after));
        state.getValue().reset();
        CHECK_FALSE(isPrimValid(stage, "/A"));
        CHECK(isPrimValid(stage, "/B"));
        CHECK(getAppliedPopulations(stage).empty());
        closeStage(stage);
    }

    TEST_CASE("Applied schemas a failed population could not restore are restored by the next one")
    {
        const auto stage = importStageFromString(R"usda(#usda 1.0
def Cube "Body" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI"]
)
{
}
def Cube "Edited" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI"]
)
{
}
def Cube "Redefined" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI"]
)
{
    def Cube "Child" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI"]
    )
    {
    }
}
)usda");
        REQUIRE(stage >= 0);
        REQUIRE(removeApi(stage, "/Body", "PhysicsRigidBodyAPI"));
        REQUIRE(applyApi(stage, "/Body", "PhysicsCollisionAPI"));
        REQUIRE(applyApi(stage, "/Edited", "PhysicsCollisionAPI"));
        REQUIRE(applyApi(stage, "/Redefined", "PhysicsCollisionAPI"));
        REQUIRE(applyApi(stage, "/Redefined/Child", "PhysicsCollisionAPI"));
        // Selects the apiSchemas metadata, so the population rewrites both schema columns from USD.
        auto description = std::make_shared<Description>("test:engine", 1.f, false);
        description->selector.prim_metadata_paths = &description->apiSchemas;
        description->selector.prim_metadata_path_count = 1;
        registerPopulation("Engine", &description->description, 1, description);
        description.reset();
        const struct Unregister
        {
            ~Unregister()
            {
                unregisterPopulation("Engine");
            }
        } unregister;
        // Fail the wait of the repopulation after it ran, and every native write, so the restore fails too.
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stage));
        auto& population = instance->ext_instances.population;
        static const ovstage_population_vtable_t* s_original = nullptr;
        s_original = population.vtable;
        static ovstage_population_vtable_t s_failing{};
        s_failing = *s_original;
        s_failing.wait_op = [](ovstage_population_context_t* context, ovstage_population_op_id_t op,
                               ovstage_timeout_ns_t timeout, ovstage_population_op_wait_result_t* result)
        {
            s_original->wait_op(context, op, timeout, result);
            return OVSTAGE_ERROR_INTERNAL;
        };
        const auto* data = instance->data_plane.vtable;
        ovstage_data_plane_vtable_t failingData = *data;
        failingData.write_attributes = [](ovstage_data_plane_context_t*, ovstage_query_handle_t,
                                          const ovstage_attribute_write_t*, size_t, ovstage_ordinal_t,
                                          ovstage_prim_mode_t) {
            return ovstage_enqueue_result_t{ OVSTAGE_ERROR_INTERNAL, OVSTAGE_INVALID_OP_ID };
        };
        population.vtable = &s_failing;
        instance->data_plane.vtable = &failingData;
        std::string message;
        try
        {
            applyPopulation(stage, "Engine");
        }
        catch (const std::runtime_error& error)
        {
            message = error.what();
        }
        instance->data_plane.vtable = data;
        population.vtable = s_original;
        CHECK(message.find("making native edits again also failed") != std::string::npos);
        // The failed restore left the schemas from USD.
        REQUIRE(hasApi(stage, "/Body", "PhysicsRigidBodyAPI"));
        // A native edit made since replaces the kept set: it was made to the set the stage holds.
        REQUIRE(applyApi(stage, "/Edited", "PhysicsArticulationRootAPI"));
        // A prim defined again does not take the schemas of the prim removed before it, nor do its descendants; the
        // removal records only the removed prim.
        REQUIRE(removePrim(stage, "/Redefined"));
        definePrim(stage, "/Redefined", "Cube");
        definePrim(stage, "/Redefined/Child", "Cube");

        CHECK(applyPopulation(stage, "Engine"));
        CHECK(hasApi(stage, "/Body", "PhysicsCollisionAPI"));
        CHECK_FALSE(hasApi(stage, "/Body", "PhysicsRigidBodyAPI"));
        CHECK(hasApi(stage, "/Edited", "PhysicsArticulationRootAPI"));
        CHECK_FALSE(hasApi(stage, "/Redefined", "PhysicsCollisionAPI"));
        CHECK_FALSE(hasApi(stage, "/Redefined/Child", "PhysicsCollisionAPI"));
        closeStage(stage);
    }

    TEST_CASE("Applying a population again retries making native edits again after they failed once it landed")
    {
        const auto stage = importStageFromString(R"usda(#usda 1.0
def Cube "Body" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI"]
)
{
}
)usda");
        REQUIRE(stage >= 0);
        REQUIRE(removeApi(stage, "/Body", "PhysicsRigidBodyAPI"));
        REQUIRE(applyApi(stage, "/Body", "PhysicsCollisionAPI"));
        // Selects the apiSchemas metadata, so the population rewrites both schema columns from USD.
        auto description = std::make_shared<Description>("test:engine", 1.f, false);
        description->selector.prim_metadata_paths = &description->apiSchemas;
        description->selector.prim_metadata_path_count = 1;
        registerPopulation("Engine", &description->description, 1, description);
        description.reset();
        const struct Unregister
        {
            ~Unregister()
            {
                unregisterPopulation("Engine");
            }
        } unregister;
        // The population succeeds, but every native write fails, so making the schema edit again fails.
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stage));
        const auto* data = instance->data_plane.vtable;
        ovstage_data_plane_vtable_t failingData = *data;
        failingData.write_attributes = [](ovstage_data_plane_context_t*, ovstage_query_handle_t,
                                          const ovstage_attribute_write_t*, size_t, ovstage_ordinal_t,
                                          ovstage_prim_mode_t) {
            return ovstage_enqueue_result_t{ OVSTAGE_ERROR_INTERNAL, OVSTAGE_INVALID_OP_ID };
        };
        instance->data_plane.vtable = &failingData;
        CHECK_THROWS_AS(applyPopulation(stage, "Engine"), std::runtime_error);
        CHECK(getAppliedPopulations(stage).size() == 1);
        REQUIRE(hasApi(stage, "/Body", "PhysicsRigidBodyAPI"));
        auto state = WorldState::create(stage);
        REQUIRE(state);
        const auto floor = [&] { return state.getValue()->getWriteFloor().getValue(); };

        // A check that the stage holds the data, as the physics manager makes, does not write.
        auto before = floor();
        CHECK_FALSE(applyPopulation(stage, "Engine", /*allowRepopulation=*/false));
        CHECK(floor() == before);
        // A retry that fails again is reported, and still seals its ordinal.
        CHECK_THROWS_AS(applyPopulation(stage, "Engine"), std::runtime_error);
        CHECK(floor() == before + 1);
        instance->data_plane.vtable = data;

        // Applying it again does not repopulate, but makes the edit again at one sealed ordinal of its own.
        before = floor();
        CHECK_FALSE(applyPopulation(stage, "Engine"));
        CHECK(floor() == before + 1);
        CHECK(hasApi(stage, "/Body", "PhysicsCollisionAPI"));
        CHECK_FALSE(hasApi(stage, "/Body", "PhysicsRigidBodyAPI"));
        // Once it succeeded, there is nothing left to do.
        CHECK_FALSE(applyPopulation(stage, "Engine"));
        CHECK(floor() == before + 1);
        state.getValue().reset();
        closeStage(stage);
    }
    TEST_CASE("A population fails before writing when an edited applied-schema set cannot be read, and retries later")
    {
        const auto stage = importStageFromString(R"usda(#usda 1.0
def Cube "Body" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI"]
)
{
}
def Cube "Other"
{
}
)usda");
        REQUIRE(stage >= 0);
        REQUIRE(applyApi(stage, "/Body", "PhysicsCollisionAPI"));
        // Selects the apiSchemas metadata, so the population rewrites both schema columns from USD.
        auto description = std::make_shared<Description>("test:engine", 1.f, false);
        description->selector.prim_metadata_paths = &description->apiSchemas;
        description->selector.prim_metadata_path_count = 1;
        registerPopulation("Engine", &description->description, 1, description);
        description.reset();
        const struct Unregister
        {
            ~Unregister()
            {
                unregisterPopulation("Engine");
            }
        } unregister;
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stage));
        auto* dictionary = ovstage_get_path_dictionary(instance);
        static ovx_token_t s_authored{};
        const ovx_string_t authored{ "usd-metadata:apiSchemas", 23 };
        REQUIRE(path_dictionary_create_tokens_from_strings(dictionary, &authored, 1, &s_authored).status ==
                OVX_API_SUCCESS);
        static const ovstage_data_plane_vtable_t* s_data = nullptr;
        s_data = instance->data_plane.vtable;
        // Reads of the applied-schema columns fail; everything else works.
        ovstage_data_plane_vtable_t unreadable = *s_data;
        unreadable.read_attributes = [](ovstage_data_plane_context_t* context, ovstage_query_handle_t query,
                                        const ovx_token_t* attributes, size_t count, ovstage_ordinal_range_t range,
                                        ovstage_read_handle_t* read)
        {
            for (size_t index = 0; index < count; ++index)
            {
                if (attributes[index] == s_authored)
                {
                    return ovstage_enqueue_result_t{ OVSTAGE_ERROR_INTERNAL, OVSTAGE_INVALID_OP_ID };
                }
            }
            return s_data->read_attributes(context, query, attributes, count, range, read);
        };
        // Native writes fail, so a landed population cannot make the edits again.
        ovstage_data_plane_vtable_t unwritable = *s_data;
        unwritable.write_attributes = [](ovstage_data_plane_context_t*, ovstage_query_handle_t,
                                         const ovstage_attribute_write_t*, size_t, ovstage_ordinal_t,
                                         ovstage_prim_mode_t) {
            return ovstage_enqueue_result_t{ OVSTAGE_ERROR_INTERNAL, OVSTAGE_INVALID_OP_ID };
        };
        auto state = WorldState::create(stage);
        REQUIRE(state);
        const auto floor = [&] { return state.getValue()->getWriteFloor().getValue(); };

        // The first application reads the edited set before it writes anything, so it fails without populating.
        auto before = floor();
        instance->data_plane.vtable = &unreadable;
        CHECK_THROWS_AS(applyPopulation(stage, "Engine"), std::runtime_error);
        instance->data_plane.vtable = s_data;
        CHECK(floor() == before);
        CHECK(getAppliedPopulations(stage).empty());
        CHECK(hasApi(stage, "/Body", "PhysicsCollisionAPI"));
        // Whether an edited prim exists is read too; a failed read is not taken for a removed prim.
        static ovx_token_t s_path{};
        const ovx_string_t pathName{ "usd-path", 8 };
        const auto interned = path_dictionary_create_tokens_from_strings(dictionary, &pathName, 1, &s_path);
        REQUIRE(interned.status == OVX_API_SUCCESS);
        ovstage_data_plane_vtable_t unlisted = *s_data;
        unlisted.read_attributes = [](ovstage_data_plane_context_t* context, ovstage_query_handle_t query,
                                      const ovx_token_t* attributes, size_t count, ovstage_ordinal_range_t range,
                                      ovstage_read_handle_t* read)
        {
            for (size_t index = 0; index < count; ++index)
            {
                if (attributes[index] == s_path)
                {
                    return ovstage_enqueue_result_t{ OVSTAGE_ERROR_INTERNAL, OVSTAGE_INVALID_OP_ID };
                }
            }
            return s_data->read_attributes(context, query, attributes, count, range, read);
        };
        instance->data_plane.vtable = &unlisted;
        std::string unlistedMessage;
        try
        {
            applyPopulation(stage, "Engine");
        }
        catch (const std::runtime_error& error)
        {
            unlistedMessage = error.what();
        }
        instance->data_plane.vtable = s_data;
        // The failure names the prim and the stage, and says that a later application retries.
        CHECK(unlistedMessage.find("'/Body'") != std::string::npos);
        CHECK(unlistedMessage.find("stage " + std::to_string(stage)) != std::string::npos);
        CHECK(unlistedMessage.find("retries") != std::string::npos);
        CHECK(floor() == before);
        CHECK(getAppliedPopulations(stage).empty());

        // The population lands but cannot make the edit again, which leaves a retry pending.
        instance->data_plane.vtable = &unwritable;
        CHECK_THROWS_AS(applyPopulation(stage, "Engine"), std::runtime_error);
        instance->data_plane.vtable = s_data;
        CHECK(getAppliedPopulations(stage).size() == 1);
        // An edit after that is read by the retry, which then fails before writing, and stays pending.
        REQUIRE(applyApi(stage, "/Other", "PhysicsCollisionAPI"));
        before = floor();
        instance->data_plane.vtable = &unreadable;
        CHECK_THROWS_AS(applyPopulation(stage, "Engine"), std::runtime_error);
        instance->data_plane.vtable = s_data;
        CHECK(floor() == before);

        // A later retry makes both edits again.
        CHECK_FALSE(applyPopulation(stage, "Engine"));
        CHECK(floor() == before + 1);
        CHECK(hasApi(stage, "/Body", "PhysicsCollisionAPI"));
        CHECK(hasApi(stage, "/Other", "PhysicsCollisionAPI"));
        state.getValue().reset();
        closeStage(stage);
    }

    TEST_CASE("A population bounds the publication ordinals of older values, as change reads may miss its writes")
    {
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        Registration registration("Engine", "test:engine", 7.f);
        auto created = WorldState::create(stage);
        REQUIRE(created);
        auto& state = created.getValue();
        // The ball, which the population does not select, holds a value of the column the population derives.
        const auto written = state->getWriteFloor().getValue() + 1;
        REQUIRE(state->write(isaacsim::common::interfaces::Query(std::vector<std::string>{ "/Ball" }), "test:engine",
                             isaacsim::common::interfaces::Values(Array(std::vector<float>{ 5.f })), written));
        REQUIRE(state->advanceWriteFloor(written, SealedWrites::eWorldStateOnly));
        // The population takes and seals an ordinal of its own, recorded as one whose writes change reads may miss.
        REQUIRE(applyPopulation(stage, "Engine"));
        const auto end = state->getWriteFloor().getValue();
        REQUIRE(end > written);
        std::vector<uint64_t> ordinals;
        REQUIRE(state->read(isaacsim::common::interfaces::Query(std::vector<std::string>{ "/Ball", "/A" }),
                            "test:engine", end, &ordinals));
        CHECK(ordinals[0] > written);
        CHECK(ordinals[0] <= end);
        CHECK(ordinals[1] == end);
        state.reset();
        closeStage(stage);
    }

    TEST_CASE("A population before the first WorldState bounds the publication ordinals of older values")
    {
        const auto stage = importStageFromString(g_kScene);
        REQUIRE(stage >= 0);
        Registration registration("Engine", "test:engine", 7.f);
        // The ball, which the population does not select, holds a value of the column the population derives, authored
        // before it.
        REQUIRE(createPrimAttribute(stage, "/Ball", "test:engine", "float"));
        REQUIRE(setPrimAttributeValues(stage, { "/Ball" }, "test:engine", Array(std::vector<float>{ 5.f })) ==
                std::vector<bool>{ true });
        REQUIRE(applyPopulation(stage, "Engine"));
        auto created = WorldState::create(stage);
        REQUIRE(created);
        auto& state = created.getValue();
        const auto end = state->getWriteFloor().getValue();
        std::vector<uint64_t> ordinals;
        REQUIRE(state->read(isaacsim::common::interfaces::Query(std::vector<std::string>{ "/Ball", "/A" }),
                            "test:engine", end, &ordinals));
        // The population may have written the ball's value too, unseen by change reads.
        CHECK(ordinals[0] == end);
        CHECK(ordinals[1] == end);
        state.reset();
        closeStage(stage);
    }
}
