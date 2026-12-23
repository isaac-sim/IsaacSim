// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/AppliedSchemas.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <isaacsim/usd/ovstage/Schemas.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovstage/ovstage.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using namespace isaacsim::usd::ovstage;
namespace interfaces = isaacsim::common::interfaces;

TEST_CASE("Registry schema inspection explicitly reports unsupported operations")
{
    CHECK_THROWS_WITH_AS(canApplyApiSchema("Camera", "OmniSensorAPI"),
                         "OVStage does not expose API applicability inspection", std::logic_error);
    CHECK_THROWS_WITH_AS(
        getSchemaAttributes("Camera"), "OVStage does not expose schema attribute definitions", std::logic_error);
    CHECK_THROWS_WITH_AS(getDeclaredAttributeTypes("physics:mass"), "OVStage does not expose declared attribute types",
                         std::logic_error);
    CHECK_THROWS_WITH_AS(getPrimTypeHierarchy("Camera"),
                         "OVStage does not expose a type hierarchy registry; query ancestry on a prim with isA",
                         std::logic_error);
    CHECK_THROWS_WITH_AS(getSchemaHierarchy({ "PhysicsDriveAPI:angular" }),
                         "OVStage does not expose API schema hierarchy inspection", std::logic_error);
    CHECK_THROWS_AS(getSchemaHierarchy({}), std::logic_error);
}

TEST_CASE("Schema edits replace imported schemas and preserve unrelated unregistered names")
{
    const auto stage = importStageFromString(
        "#usda 1.0\ndef Cube \"Body\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\", \"IsaacRobotAPI\"]) {}\n");
    REQUIRE(stage >= 0);
    CHECK(hasApi(stage, "/Body", "PhysicsRigidBodyAPI"));
    CHECK(hasApi(stage, "/Body", "IsaacRobotAPI"));
    CHECK(removeApi(stage, "/Body", "PhysicsRigidBodyAPI"));
    CHECK_FALSE(hasApi(stage, "/Body", "PhysicsRigidBodyAPI"));
    CHECK(hasApi(stage, "/Body", "IsaacRobotAPI"));
    CHECK(removeApi(stage, "/Body", "IsaacRobotAPI"));
    CHECK_FALSE(hasApi(stage, "/Body", "IsaacRobotAPI"));
    CHECK(applyApi(stage, "/Body", "PhysicsRigidBodyAPI"));
    CHECK(hasApi(stage, "/Body", "PhysicsRigidBodyAPI"));
    CHECK_FALSE(hasApi(stage, "/Body", "IsaacRobotAPI"));
    closeStage(stage);
}

namespace
{

using SchemaSets = std::map<std::string, std::set<std::string>>;

/** @brief Read every prim's applied schemas through each WorldState reader and compare them with the stage function. */
void checkSchemaReadersAgree(int64_t stage, const std::vector<std::string>& paths)
{
    SchemaSets expected;
    for (const auto& path : paths)
    {
        const auto schemas = getAppliedSchemas(stage, path);
        expected[path] = { schemas.begin(), schemas.end() };
        // Duplicates would make the readers' set comparisons below hide a difference.
        CHECK(expected[path].size() == schemas.size());
        for (const auto& schema : schemas)
        {
            CHECK(hasApi(stage, path, schema));
        }
    }
    auto created = WorldState::create(stage);
    REQUIRE(created);
    const auto& state = *created.getValue();
    const auto floor = state.getWriteFloor().getValue();

    // A prim without schemas may hold no schema value, which a single-attribute read reports as absent.
    std::vector<std::string> applied;
    for (const auto& path : paths)
    {
        if (!expected[path].empty())
        {
            applied.push_back(path);
        }
    }
    const auto withoutEmpty = [](SchemaSets sets)
    {
        for (auto entry = sets.begin(); entry != sets.end();)
        {
            entry = entry->second.empty() ? sets.erase(entry) : std::next(entry);
        }
        return sets;
    };
    auto values = state.read(interfaces::PrimPaths(applied), "usd-schemas", floor);
    REQUIRE(values);
    const auto& rows = std::get<interfaces::Values::NestedStringList>(values.getValue().getStorage());
    REQUIRE(rows.size() == applied.size());
    SchemaSets read;
    for (size_t index = 0; index < applied.size(); ++index)
    {
        read[applied[index]] = { rows[index].begin(), rows[index].end() };
    }
    CHECK(read == withoutEmpty(expected));

    auto together = state.readAttributes(paths, { "usd-prim-type", "usd-schemas" }, floor);
    REQUIRE(together);
    const auto& schemaRows = together.getValue()[1];
    const auto& nested = std::get<interfaces::Values::NestedStringList>(schemaRows.values.getStorage());
    REQUIRE(nested.size() == schemaRows.paths.size());
    SchemaSets batched;
    for (size_t index = 0; index < nested.size(); ++index)
    {
        batched[schemaRows.paths[index]] = { nested[index].begin(), nested[index].end() };
    }
    CHECK(withoutEmpty(batched) == withoutEmpty(expected));

    std::set<std::string> names;
    for (const auto& [path, schemas] : expected)
    {
        names.insert(schemas.begin(), schemas.end());
    }
    names.insert("NeverAppliedAPI");
    for (const auto& name : names)
    {
        CAPTURE(name);
        auto selected = state.read(interfaces::Query().contains("usd-schemas", name), "usd-path", floor);
        REQUIRE(selected);
        const auto& selectedPaths = std::get<interfaces::Values::StringList>(selected.getValue().getStorage());
        std::set<std::string> matching;
        for (const auto& path : selectedPaths)
        {
            if (expected.count(path))
            {
                matching.insert(path);
            }
        }
        std::set<std::string> holders;
        for (const auto& [path, schemas] : expected)
        {
            if (schemas.count(name))
            {
                holders.insert(path);
            }
        }
        CHECK(matching == holders);

        // Type predicates combine with schema predicates; prims without a type match none.
        auto cubes = state.read(
            interfaces::Query().contains("usd-prim-type", "Cube").contains("usd-schemas", name), "usd-path", floor);
        REQUIRE(cubes);
        const auto& cubePaths = std::get<interfaces::Values::StringList>(cubes.getValue().getStorage());
        std::set<std::string> cubeHolders;
        for (const auto& path : holders)
        {
            if (path.rfind("/Typeless", 0) != 0)
            {
                cubeHolders.insert(path);
            }
        }
        CHECK(std::set<std::string>(cubePaths.begin(), cubePaths.end()) == cubeHolders);

        // A native predicate narrows the candidates that schema membership is evaluated on.
        auto prefixed = state.read(
            interfaces::Query().prefix("usd-path", "/Typeless").contains("usd-schemas", name), "usd-path", floor);
        REQUIRE(prefixed);
        const auto& prefixedPaths = std::get<interfaces::Values::StringList>(prefixed.getValue().getStorage());
        std::set<std::string> prefixedHolders;
        for (const auto& path : holders)
        {
            if (path.rfind("/Typeless", 0) == 0)
            {
                prefixedHolders.insert(path);
            }
        }
        CHECK(std::set<std::string>(prefixedPaths.begin(), prefixedPaths.end()) == prefixedHolders);

        // Several schema predicates need every name, wherever each prim's column records it.
        for (const auto& other : names)
        {
            CAPTURE(other);
            auto both = state.read(
                interfaces::Query().contains("usd-schemas", name).contains("usd-schemas", other), "usd-path", floor);
            REQUIRE(both);
            const auto& bothPaths = std::get<interfaces::Values::StringList>(both.getValue().getStorage());
            std::set<std::string> bothHolders;
            for (const auto& [path, schemas] : expected)
            {
                if (schemas.count(name) && schemas.count(other))
                {
                    bothHolders.insert(path);
                }
            }
            std::set<std::string> bothMatching;
            for (const auto& path : bothPaths)
            {
                if (expected.count(path))
                {
                    bothMatching.insert(path);
                }
            }
            CHECK(bothMatching == bothHolders);
        }
    }

    // Membership of more names than one evaluation tracks is refused rather than misreported.
    interfaces::Query many;
    for (int index = 0; index < 65; ++index)
    {
        many.contains("usd-schemas", "Schema" + std::to_string(index) + "API");
    }
    auto refused = state.read(many, "usd-path", floor);
    REQUIRE_FALSE(refused);
    CHECK(refused.getError().code == interfaces::StatusCode::eNotSupported);
}

} // namespace

TEST_CASE("Every applied-schema reader merges registered and imported unregistered schemas the same way")
{
    const auto stage = importStageFromString(R"usda(#usda 1.0
def Cube "Mixed" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "IsaacRobotAPI", "TotallyUnknownAPI"]) {}
def Cube "Registered" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
def Cube "Unregistered" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
def Cube "Edited" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "IsaacRobotAPI"]) {}
def Cube "Plain" {}
def "Typeless" (prepend apiSchemas = ["IsaacRobotAPI", "PhysicsRigidBodyAPI"]) {}
def "TypelessUnregistered" (prepend apiSchemas = ["TotallyUnknownAPI"]) {}
)usda");
    REQUIRE(stage >= 0);
    const std::vector<std::string> paths{ "/Mixed", "/Registered", "/Unregistered",        "/Edited",
                                          "/Plain", "/Typeless",   "/TypelessUnregistered" };
    CHECK(hasApi(stage, "/Mixed", "IsaacRobotAPI"));
    CHECK(hasApi(stage, "/Mixed", "TotallyUnknownAPI"));
    CHECK(hasApi(stage, "/Unregistered", "IsaacRobotAPI"));
    CHECK_FALSE(hasApi(stage, "/Plain", "IsaacRobotAPI"));
    CHECK(hasApi(stage, "/Typeless", "IsaacRobotAPI"));
    CHECK(hasApi(stage, "/TypelessUnregistered", "TotallyUnknownAPI"));
    SUBCASE("as imported")
    {
        checkSchemaReadersAgree(stage, paths);
    }
    SUBCASE("selections select typeless prims, which read an empty type")
    {
        auto created = WorldState::create(stage);
        REQUIRE(created);
        const auto& state = *created.getValue();
        const auto floor = state.getWriteFloor().getValue();
        auto prefixed = state.read(interfaces::Query().prefix("usd-path", "/Typeless"), "usd-path", floor);
        REQUIRE(prefixed);
        auto typeless = std::get<interfaces::Values::StringList>(prefixed.getValue().getStorage());
        std::sort(typeless.begin(), typeless.end());
        CHECK(typeless == interfaces::Values::StringList{ "/Typeless", "/TypelessUnregistered" });
        auto robots = state.read(interfaces::Query().contains("usd-schemas", "IsaacRobotAPI"), "usd-path", floor);
        REQUIRE(robots);
        const auto& robotPaths = std::get<interfaces::Values::StringList>(robots.getValue().getStorage());
        const auto typelessRow = std::find(robotPaths.begin(), robotPaths.end(), "/Typeless");
        REQUIRE(typelessRow != robotPaths.end());
        // Reading a type through that selection reports the typeless prim's type as empty.
        auto types = state.read(interfaces::Query().contains("usd-schemas", "IsaacRobotAPI"), "usd-prim-type", floor);
        REQUIRE(types);
        const auto& typeNames = std::get<interfaces::Values::StringList>(types.getValue().getStorage());
        REQUIRE_EQ(typeNames.size(), robotPaths.size());
        CHECK(typeNames[static_cast<size_t>(typelessRow - robotPaths.begin())].empty());
    }
    SUBCASE("after later whole-set edits")
    {
        REQUIRE(removeApi(stage, "/Edited", "IsaacRobotAPI"));
        REQUIRE(applyApi(stage, "/Plain", "IsaacRobotAPI"));
        // An edit of other prims keeps the imported schemas of the prims it does not edit.
        CHECK(hasApi(stage, "/Mixed", "TotallyUnknownAPI"));
        CHECK(hasApi(stage, "/Unregistered", "IsaacRobotAPI"));
        REQUIRE(removeApi(stage, "/Mixed", "PhysicsRigidBodyAPI"));
        CHECK_FALSE(hasApi(stage, "/Edited", "IsaacRobotAPI"));
        CHECK(hasApi(stage, "/Edited", "PhysicsRigidBodyAPI"));
        CHECK(hasApi(stage, "/Plain", "IsaacRobotAPI"));
        CHECK(hasApi(stage, "/Mixed", "TotallyUnknownAPI"));
        checkSchemaReadersAgree(stage, paths);
    }
    SUBCASE("changes report each edited prim's whole set")
    {
        auto created = WorldState::create(stage);
        REQUIRE(created);
        const auto before = created.getValue()->getWriteFloor().getValue();
        REQUIRE(removeApi(stage, "/Mixed", "PhysicsRigidBodyAPI"));
        const auto after = created.getValue()->getWriteFloor().getValue();
        auto changes = created.getValue()->readAttributes(paths, { "usd-schemas" }, after, before);
        REQUIRE(changes);
        const auto& rows = changes.getValue()[0];
        REQUIRE(rows.paths == std::vector<std::string>{ "/Mixed" });
        const auto& sets = std::get<interfaces::Values::NestedStringList>(rows.values.getStorage());
        const auto expected = getAppliedSchemas(stage, "/Mixed");
        CHECK(std::set<std::string>(sets[0].begin(), sets[0].end()) ==
              std::set<std::string>(expected.begin(), expected.end()));
        CHECK(std::find(sets[0].begin(), sets[0].end(), "TotallyUnknownAPI") != sets[0].end());
    }
    closeStage(stage);
}

TEST_CASE("Removing the applied-schema attribute removes imported unregistered schemas too")
{
    const auto stage = importStageFromString(
        "#usda 1.0\ndef Cube \"Body\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\", \"IsaacRobotAPI\"]) {}\n"
        "def Cube \"Other\" (prepend apiSchemas = [\"IsaacRobotAPI\"]) {}\n");
    REQUIRE(stage >= 0);
    REQUIRE(hasApi(stage, "/Body", "IsaacRobotAPI"));
    CHECK(removePrimAttribute(stage, "/Body", "usd-schemas"));
    CHECK_FALSE(hasPrimAttributeValue(stage, "/Body", "usd-schemas"));
    CHECK(getAppliedSchemas(stage, "/Body").empty());
    CHECK(hasApi(stage, "/Other", "IsaacRobotAPI"));
    checkSchemaReadersAgree(stage, { "/Body", "/Other" });
    closeStage(stage);
}

TEST_CASE("Schema selections use current membership, and older schema reads refuse only prims edited since")
{
    const auto stage = importStageFromString(R"usda(#usda 1.0
def Cube "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "IsaacRobotAPI", "TotallyUnknownAPI"]) {}
def Cube "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
def Cube "C" {}
def "Typeless" (prepend apiSchemas = ["IsaacRobotAPI"]) {}
)usda");
    REQUIRE(stage >= 0);
    auto created = WorldState::create(stage);
    REQUIRE(created);
    const auto& state = *created.getValue();
    const auto before = state.getWriteFloor().getValue();
    REQUIRE(applyApi(stage, "/C", "IsaacRobotAPI"));
    REQUIRE(removeApi(stage, "/B", "PhysicsRigidBodyAPI"));
    REQUIRE(state.getWriteFloor().getValue() > before);
    const auto select = [&](const interfaces::Query& query, uint64_t ordinal)
    {
        auto selected = state.read(query, "usd-path", ordinal);
        REQUIRE(selected);
        const auto& paths = std::get<interfaces::Values::StringList>(selected.getValue().getStorage());
        return std::set<std::string>(paths.begin(), paths.end());
    };
    // Selections at an ordinal before the edits select by current membership, as native queries do.
    CHECK(select(interfaces::Query().contains("usd-schemas", "IsaacRobotAPI"), before) ==
          std::set<std::string>{ "/A", "/C", "/Typeless" });
    CHECK(select(interfaces::Query().contains("usd-schemas", "PhysicsRigidBodyAPI"), before) ==
          std::set<std::string>{ "/A" });
    CHECK(select(interfaces::Query().contains("usd-prim-type", "Cube").contains("usd-schemas", "IsaacRobotAPI"),
                 before) == std::set<std::string>{ "/A", "/C" });
    // Any applied-schema value selects a prim, including one without a type whose names are all unregistered.
    CHECK(select(interfaces::Query().has("usd-schemas"), before).count("/Typeless") == 1);

    // A prim whose schemas did not change since reads its value at the older ordinal; an edited prim refuses it,
    // since OVStage retains only its latest value.
    auto unchanged = state.read(interfaces::PrimPaths({ "/A" }), "usd-schemas", before);
    REQUIRE(unchanged);
    const auto& rows = std::get<interfaces::Values::NestedStringList>(unchanged.getValue().getStorage());
    CHECK(std::set<std::string>(rows[0].begin(), rows[0].end()).count("IsaacRobotAPI") == 1);
    auto edited = state.read(interfaces::PrimPaths({ "/B" }), "usd-schemas", before);
    REQUIRE_FALSE(edited);
    CHECK(edited.getError().code == interfaces::StatusCode::eOutOfRange);

    // A change of one column changes a prim's whole set: removing only /A's imported names leaves its registered ones,
    // including IsaacRobotAPI, and the change read reports that union, not a removal.
    {
        const auto afterApply = state.getWriteFloor().getValue();
        REQUIRE(removePrimAttribute(stage, "/A", "usd-metadata:apiSchemas"));
        auto changes = state.readAttributes(
            { "/A", "/B", "/C", "/Typeless" }, { "usd-schemas" }, state.getWriteFloor().getValue(), afterApply);
        REQUIRE(changes);
        const auto& rows = changes.getValue()[0];
        REQUIRE(rows.paths == std::vector<std::string>{ "/A" });
        CHECK(rows.removedFrom.empty());
        const auto& sets = std::get<interfaces::Values::NestedStringList>(rows.values.getStorage());
        const auto expected = getAppliedSchemas(stage, "/A");
        CHECK(std::set<std::string>(sets[0].begin(), sets[0].end()) ==
              std::set<std::string>(expected.begin(), expected.end()));
        CHECK(std::find(expected.begin(), expected.end(), "PhysicsRigidBodyAPI") != expected.end());
        CHECK(std::find(expected.begin(), expected.end(), "IsaacRobotAPI") != expected.end());
        CHECK(std::find(expected.begin(), expected.end(), "TotallyUnknownAPI") == expected.end());
    }
    // An edit that writes both columns reports the edited set alone.
    {
        const auto afterWrite = state.getWriteFloor().getValue();
        REQUIRE(applyApi(stage, "/C", "TotallyUnknownAPI"));
        auto changes = state.readAttributes(
            { "/A", "/B", "/C", "/Typeless" }, { "usd-schemas" }, state.getWriteFloor().getValue(), afterWrite);
        REQUIRE(changes);
        const auto& rows = changes.getValue()[0];
        REQUIRE(rows.paths == std::vector<std::string>{ "/C" });
        const auto& sets = std::get<interfaces::Values::NestedStringList>(rows.values.getStorage());
        const auto expected = getAppliedSchemas(stage, "/C");
        CHECK(std::set<std::string>(sets[0].begin(), sets[0].end()) ==
              std::set<std::string>(expected.begin(), expected.end()));
        CHECK(std::set<std::string>(sets[0].begin(), sets[0].end()).count("IsaacRobotAPI") == 1);
        CHECK(std::set<std::string>(sets[0].begin(), sets[0].end()).count("TotallyUnknownAPI") == 1);
    }

    // A change read reports each edited prim's whole set, and a prim whose schemas were removed as removed.
    const auto afterEdits = state.getWriteFloor().getValue();
    REQUIRE(removePrimAttribute(stage, "/A", "usd-schemas"));
    auto changes = state.readAttributes(
        { "/A", "/B", "/C", "/Typeless" }, { "usd-schemas" }, state.getWriteFloor().getValue(), afterEdits);
    REQUIRE(changes);
    CHECK(changes.getValue()[0].paths.empty());
    CHECK(changes.getValue()[0].removedFrom == std::vector<std::string>{ "/A" });
    closeStage(stage);
}

TEST_CASE("A failed native schema edit is reported and still seals its ordinal")
{
    const auto stage = importStageFromString("#usda 1.0\ndef Cube \"Body\" {}\n");
    REQUIRE(stage >= 0);
    auto created = WorldState::create(stage);
    REQUIRE(created);
    const auto before = created.getValue()->getWriteFloor().getValue();
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stage));
    REQUIRE(instance != nullptr);
    const auto* original = instance->data_plane.vtable;
    ovstage_data_plane_vtable_t failing = *original;
    failing.write_attributes = [](ovstage_data_plane_context_t*, ovstage_query_handle_t,
                                  const ovstage_attribute_write_t*, size_t, ovstage_ordinal_t, ovstage_prim_mode_t) {
        return ovstage_enqueue_result_t{ OVSTAGE_ERROR_INTERNAL, OVSTAGE_INVALID_OP_ID };
    };
    instance->data_plane.vtable = &failing;
    CHECK_THROWS_AS(applyApi(stage, "/Body", "PhysicsRigidBodyAPI"), isaacsim::common::interfaces::StatusError);
    instance->data_plane.vtable = original;
    // The reserved ordinal is sealed, so the floor does not stall below it, and the edit left no schema.
    CHECK(created.getValue()->getWriteFloor().getValue() > before);
    CHECK_FALSE(hasApi(stage, "/Body", "PhysicsRigidBodyAPI"));
    // Later edits still apply.
    CHECK(applyApi(stage, "/Body", "PhysicsRigidBodyAPI"));
    CHECK(hasApi(stage, "/Body", "PhysicsRigidBodyAPI"));
    closeStage(stage);
}

namespace
{

/** @brief Names that a prim's native `usd-schemas` column records itself, as readers outside this library see them. */
std::set<std::string> recordedSchemas(int64_t stage, const std::string& path)
{
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stage));
    auto* dictionary = ovstage_get_path_dictionary(instance);
    const ovx_string_t pathString{ path.data(), path.size() };
    isaacsim::common::ovstage::PathListLease list(dictionary);
    REQUIRE(path_dictionary_create_path_list_from_strings(dictionary, &pathString, 1, list.getHandleSlot()).status ==
            OVX_API_SUCCESS);
    isaacsim::common::ovstage::QueryLease query(instance);
    REQUIRE(ovstage_query_from_path_list(instance, list.get(), query.getHandleSlot()) == OVSTAGE_OK);
    const ovx_string_t attributeName{ "usd-schemas", 11 };
    ovx_token_t attribute{};
    REQUIRE(path_dictionary_create_tokens_from_strings(dictionary, &attributeName, 1, &attribute).status ==
            OVX_API_SUCCESS);
    ovstage_ordinal_range_t range{};
    range.end_ordinal = OVSTAGE_ORDINAL_MAX;
    isaacsim::common::ovstage::ReadLease read(instance);
    const auto enqueued = ovstage_read_attributes(instance, query.get(), &attribute, 1, range, read.getHandleSlot());
    REQUIRE(enqueued.status == OVSTAGE_OK);
    isaacsim::common::ovstage::waitAndReleaseOperation(instance, enqueued);
    std::set<std::string> names;
    isaacsim::common::ovstage::ReadGroupLease group;
    for (;;)
    {
        const auto status = read.fetch(group);
        if (status == OVSTAGE_ERROR_END_OF_ITERATION)
        {
            break;
        }
        REQUIRE(status == OVSTAGE_OK);
        const auto column = isaacsim::common::ovstage::readColumnView(group.get(), group->columns[0]);
        for (size_t row = 0; row < group->prims.count; ++row)
        {
            isaacsim::common::ovstage::forEachAppliedSchema(
                column, row,
                [&](ovx_token_t token)
                {
                    ovx_string_t name{};
                    REQUIRE(path_dictionary_get_strings_from_tokens(dictionary, &token, 1, &name).status ==
                            OVX_API_SUCCESS);
                    names.emplace(name.ptr, name.length);
                });
        }
    }
    return names;
}

} // namespace

TEST_CASE("Applying a schema imported only as authored metadata records the whole set in usd-schemas")
{
    // Readers outside this library, such as sensor providers, see only usd-schemas.
    const auto stage = importStageFromString(
        "#usda 1.0\ndef Camera \"Counter\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\", \"TestCounterAPI\", "
        "\"TestOtherAPI\"]) {}\n");
    REQUIRE(stage >= 0);
    auto created = WorldState::create(stage);
    REQUIRE(created);
    const auto& state = *created.getValue();
    const auto applied = [&]
    {
        const auto names = getAppliedSchemas(stage, "/Counter");
        return std::set<std::string>(names.begin(), names.end());
    };
    REQUIRE(hasApi(stage, "/Counter", "TestCounterAPI"));
    REQUIRE(hasApi(stage, "/Counter", "TestOtherAPI"));
    CHECK(recordedSchemas(stage, "/Counter").count("PhysicsRigidBodyAPI") == 1);
    CHECK(recordedSchemas(stage, "/Counter").count("TestCounterAPI") == 0);
    const auto imported = applied();

    CHECK(applyApi(stage, "/Counter", "TestCounterAPI"));
    // The write records the whole union, including the imported name it was not asked to apply.
    CHECK(recordedSchemas(stage, "/Counter") == imported);
    CHECK(applied() == imported);

    // Once recorded, applying it again writes nothing.
    const auto floor = state.getWriteFloor().getValue();
    CHECK(applyApi(stage, "/Counter", "TestCounterAPI"));
    CHECK(applyApi(stage, "/Counter", "TestOtherAPI"));
    CHECK(state.getWriteFloor().getValue() == floor);

    // A new name on a prim whose other names were only imported keeps them, in both columns.
    const auto plain = importStageFromString(
        "#usda 1.0\ndef Camera \"Imported\" (prepend apiSchemas = [\"TestCounterAPI\", \"TestOtherAPI\"]) {}\n");
    REQUIRE(plain >= 0);
    const auto before = getAppliedSchemas(plain, "/Imported");
    CHECK(applyApi(plain, "/Imported", "BrandNewAPI"));
    std::set<std::string> expected(before.begin(), before.end());
    expected.insert("BrandNewAPI");
    const auto after = getAppliedSchemas(plain, "/Imported");
    CHECK(std::set<std::string>(after.begin(), after.end()) == expected);
    CHECK(recordedSchemas(plain, "/Imported") == expected);
    closeStage(plain);
    closeStage(stage);
}

namespace
{
const ovstage_data_plane_vtable_t* g_readingSchemas = nullptr;
ovx_token_t g_authoredSchemas{};
// Op of the last read of the applied-schema columns, which the failing wait reports as failed.
ovstage_op_id_t g_schemaRead = OVSTAGE_INVALID_OP_ID;
bool g_failEnqueue = false;

bool readsSchemas(const ovx_token_t* attributes, size_t count)
{
    return std::find(attributes, attributes + count, g_authoredSchemas) != attributes + count;
}
} // namespace

TEST_CASE("Schema edits whose current set cannot be read write nothing")
{
    const auto stage = importStageFromString(
        "#usda 1.0\ndef Cube \"Body\" (prepend apiSchemas = [\"PhysicsRigidBodyAPI\", \"TestCounterAPI\"]) {}\n");
    REQUIRE(stage >= 0);
    auto created = WorldState::create(stage);
    REQUIRE(created);
    const auto floor = created.getValue()->getWriteFloor().getValue();
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stage));
    auto* dictionary = ovstage_get_path_dictionary(instance);
    const ovx_string_t authored{ "usd-metadata:apiSchemas", 23 };
    REQUIRE(path_dictionary_create_tokens_from_strings(dictionary, &authored, 1, &g_authoredSchemas).status ==
            OVX_API_SUCCESS);
    g_readingSchemas = instance->data_plane.vtable;
    g_schemaRead = OVSTAGE_INVALID_OP_ID;
    ovstage_data_plane_vtable_t failing = *g_readingSchemas;
    // Only reads of the applied-schema columns fail; prim validation and other reads keep working.
    failing.read_attributes = [](ovstage_data_plane_context_t* context, ovstage_query_handle_t query,
                                 const ovx_token_t* attributes, size_t count, ovstage_ordinal_range_t range,
                                 ovstage_read_handle_t* read)
    {
        if (readsSchemas(attributes, count) && g_failEnqueue)
        {
            return ovstage_enqueue_result_t{ OVSTAGE_ERROR_INTERNAL, OVSTAGE_INVALID_OP_ID };
        }
        const auto enqueued = g_readingSchemas->read_attributes(context, query, attributes, count, range, read);
        if (readsSchemas(attributes, count))
        {
            g_schemaRead = enqueued.op_index;
        }
        return enqueued;
    };
    // An enqueued read that fails while it runs is reported by its wait, among the failed ops.
    failing.wait_op = [](ovstage_data_plane_context_t* context, ovstage_op_id_t op, ovstage_timeout_ns_t timeout,
                         ovstage_op_wait_result_t* result)
    {
        const auto status = g_readingSchemas->wait_op(context, op, timeout, result);
        if (result && op == g_schemaRead)
        {
            static ovstage_op_id_t s_failed;
            s_failed = op;
            result->error_op_ids = &s_failed;
            result->error_op_id_count = 1;
        }
        return status;
    };
    SUBCASE("the read is refused")
    {
        g_failEnqueue = true;
    }
    SUBCASE("the read fails while it runs")
    {
        g_failEnqueue = false;
    }
    instance->data_plane.vtable = &failing;
    const bool appliedWithoutRead = applyApi(stage, "/Body", "IsaacRobotAPI");
    const bool removedWithoutRead = removeApi(stage, "/Body", "PhysicsRigidBodyAPI");
    // Every reader reports an unreadable set as empty, which is why the edits must not write it back.
    const bool unreadEmpty = getAppliedSchemas(stage, "/Body").empty();
    instance->data_plane.vtable = g_readingSchemas;
    CHECK_FALSE(appliedWithoutRead);
    CHECK_FALSE(removedWithoutRead);
    CHECK(unreadEmpty);
    // Nothing was written, so the prim keeps every schema and the floor did not move.
    CHECK(created.getValue()->getWriteFloor().getValue() == floor);
    const auto names = getAppliedSchemas(stage, "/Body");
    CHECK(std::set<std::string>(names.begin(), names.end()).count("PhysicsRigidBodyAPI") == 1);
    CHECK(std::set<std::string>(names.begin(), names.end()).count("TestCounterAPI") == 1);
    CHECK_FALSE(hasApi(stage, "/Body", "IsaacRobotAPI"));
    closeStage(stage);
}

namespace
{
const ovstage_data_plane_vtable_t* g_typeReads = nullptr;
ovx_token_t g_failedAttribute{};
// Reads of prim types seen while failing, and the one to fail; zero fails every read.
size_t g_typeReadCount = 0;
size_t g_failedTypeRead = 0;
} // namespace

TEST_CASE("Prim type writes fail without writing when a current prim type cannot be read")
{
    const auto stage = importStageFromString("#usda 1.0\ndef Xform \"World\" {}\ndef Cube \"Body\" {}\n");
    REQUIRE(stage >= 0);
    auto created = WorldState::create(stage);
    REQUIRE(created);
    const auto floor = [&] { return created.getValue()->getWriteFloor().getValue(); };
    const auto before = floor();
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stage));
    auto* dictionary = ovstage_get_path_dictionary(instance);
    const ovx_string_t primType{ "usd-prim-type", 13 };
    REQUIRE(path_dictionary_create_tokens_from_strings(dictionary, &primType, 1, &g_failedAttribute).status ==
            OVX_API_SUCCESS);
    g_typeReads = instance->data_plane.vtable;
    ovstage_data_plane_vtable_t failing = *g_typeReads;
    // Reads of prim types fail; prim existence and every other read keep working.
    failing.read_attributes = [](ovstage_data_plane_context_t* context, ovstage_query_handle_t query,
                                 const ovx_token_t* attributes, size_t count, ovstage_ordinal_range_t range,
                                 ovstage_read_handle_t* read)
    {
        if (std::find(attributes, attributes + count, g_failedAttribute) != attributes + count)
        {
            ++g_typeReadCount;
            if (g_failedTypeRead == 0 || g_typeReadCount == g_failedTypeRead)
            {
                return ovstage_enqueue_result_t{ OVSTAGE_ERROR_INTERNAL, OVSTAGE_INVALID_OP_ID };
            }
        }
        return g_typeReads->read_attributes(context, query, attributes, count, range, read);
    };

    // definePrim reads the new prim's type, which succeeds and finds none, then its ancestors' types. Failing only
    // /World's read must stop it before it reserves an ordinal: otherwise /World would look missing and be overwritten
    // as an untyped ancestor.
    g_typeReadCount = 0;
    g_failedTypeRead = 2;
    instance->data_plane.vtable = &failing;
    CHECK_THROWS_AS(definePrim(stage, "/World/Child", "Cube"), isaacsim::common::interfaces::StatusError);
    instance->data_plane.vtable = g_typeReads;
    CHECK(g_typeReadCount == 2);
    CHECK(floor() == before);

    g_typeReadCount = 0;
    g_failedTypeRead = 0;
    instance->data_plane.vtable = &failing;
    CHECK_THROWS_AS(setPrimAttributeValues(stage, { "/Body" }, "usd-prim-type", std::vector<std::string>{ "Sphere" }),
                    isaacsim::common::interfaces::StatusError);
    instance->data_plane.vtable = g_typeReads;
    CHECK(floor() == before);
    CHECK(getTypeName(stage, "/World") == "Xform");
    CHECK(getTypeName(stage, "/Body") == "Cube");
    CHECK_FALSE(isPrimValid(stage, "/World/Child"));
    closeStage(stage);
}
