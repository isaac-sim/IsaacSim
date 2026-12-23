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
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <ovstage/ovstage.h>

#include <IsaacSimTest.hpp>
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <future>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <variant>
#include <vector>

using namespace isaacsim::usd::ovstage;

TEST_SUITE("Stage")
{

    TEST_CASE("createStage | closeStage | isStageValid")
    {
        // Create and close a stage
        int64_t stageId = createStage();
        REQUIRE_NE(stageId, -1);
        REQUIRE_UNARY(isStageValid(stageId));
        REQUIRE_UNARY(closeStage(stageId));
        // Check that the stage is not valid after closing it
        REQUIRE_UNARY_FALSE(isStageValid(stageId));
        REQUIRE_UNARY_FALSE(closeStage(stageId));
    }

    TEST_CASE("createSimulationStage authors the stage convention, and a USD source's units and axis are populated")
    {
        const auto readUnit = [](int64_t stageId, const std::string& field)
        {
            const auto values = getPrimAttributeValues(stageId, { "/" }, "usd-metadata:" + field);
            return std::get<isaacsim::common::array::Array>(values).item<double>();
        };
        const auto readAxis = [](int64_t stageId)
        { return std::get<std::vector<std::string>>(getPrimAttributeValues(stageId, { "/" }, "usd-metadata:upAxis")); };

        const int64_t created = createSimulationStage();
        REQUIRE_NE(created, -1);
        CHECK_EQ(readAxis(created), std::vector<std::string>{ "Z" });
        CHECK_EQ(readUnit(created, "metersPerUnit"), 1.0);
        CHECK_EQ(readUnit(created, "kilogramsPerUnit"), 1.0);
        CHECK_UNARY(getChildren(created, "/").empty());
        REQUIRE_UNARY(closeStage(created));

        // A stage from createStage() holds no metadata.
        const int64_t empty = createStage();
        REQUIRE_NE(empty, -1);
        CHECK_UNARY_FALSE(hasPrimAttributeValue(empty, "/", "usd-metadata:upAxis"));
        REQUIRE_UNARY(closeStage(empty));

        const int64_t imported = importStageFromString(
            "#usda 1.0\n(\n    upAxis = \"Y\"\n    metersPerUnit = 0.01\n    kilogramsPerUnit = "
            "0.001\n)\n");
        REQUIRE_NE(imported, -1);
        CHECK_EQ(readAxis(imported), std::vector<std::string>{ "Y" });
        CHECK_EQ(readUnit(imported, "metersPerUnit"), 0.01);
        CHECK_EQ(readUnit(imported, "kilogramsPerUnit"), 0.001);
        REQUIRE_UNARY(closeStage(imported));

        // Unauthored metadata is populated as USD's fallbacks.
        const int64_t unauthored = importStageFromString("#usda 1.0\n");
        REQUIRE_NE(unauthored, -1);
        CHECK_EQ(readAxis(unauthored), std::vector<std::string>{ "Y" });
        CHECK_EQ(readUnit(unauthored, "metersPerUnit"), 0.01);
        CHECK_EQ(readUnit(unauthored, "kilogramsPerUnit"), 1.0);
        REQUIRE_UNARY(closeStage(unauthored));
    }

    TEST_CASE("checkSimulationStage reads unauthored metadata as USD's fallbacks and refuses unreadable metadata")
    {
        namespace interfaces = isaacsim::common::interfaces;
        const auto checkImported = [](const std::string& metadata)
        {
            const int64_t stage = importStageFromString("#usda 1.0\n(\n" + metadata + "\n)\n");
            REQUIRE_NE(stage, -1);
            auto checked = checkSimulationStage(stage, "The stage");
            REQUIRE_UNARY(closeStage(stage));
            return checked;
        };
        CHECK(checkImported("upAxis = \"Z\"\nmetersPerUnit = 1\nkilogramsPerUnit = 1").hasValue());
        // An unauthored kilogramsPerUnit is 1 kilogram, and units within the tolerance pass.
        CHECK(checkImported("upAxis = \"Z\"\nmetersPerUnit = 1.0000009").hasValue());
        CHECK_FALSE(checkImported("upAxis = \"Z\"\nmetersPerUnit = 1.000002\nkilogramsPerUnit = 1").hasValue());
        const auto grams = checkImported("upAxis = \"Z\"\nmetersPerUnit = 1\nkilogramsPerUnit = 0.001");
        REQUIRE_FALSE(grams.hasValue());
        CHECK_EQ(grams.getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK_NE(grams.getError().message.find("Author kilogramsPerUnit = 1 in the stage's root layer metadata"),
                 std::string::npos);

        // Population holds USD's fallbacks for a source without metadata, and the remedy is the USD one.
        const auto unauthored = checkImported("");
        REQUIRE_FALSE(unauthored.hasValue());
        CHECK_NE(unauthored.getError().message.find("it has upAxis = \"Y\", metersPerUnit = 0.01, kilogramsPerUnit = 1"),
                 std::string::npos);
        CHECK_NE(unauthored.getError().message.find("Author upAxis = \"Z\", metersPerUnit = 1 in the stage's root "
                                                    "layer metadata"),
                 std::string::npos);

        // A native stage without the attributes reads them as unauthored, with the native remedy.
        const int64_t native = createStage();
        const auto bare = checkSimulationStage(native, "N");
        REQUIRE_FALSE(bare.hasValue());
        CHECK_EQ(bare.getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(bare.getError().message,
                 "N is not a simulation stage: it has upAxis unauthored, metersPerUnit unauthored, kilogramsPerUnit "
                 "unauthored, and simulation stages require upAxis = \"Z\", metersPerUnit = 1, kilogramsPerUnit = 1 "
                 "(within 1e-06). Create the stage with createSimulationStage() in C++ or "
                 "make_usd_context(Backend.OVSTAGE).create() without a source in Python, or write \"Z\" to "
                 "usd-metadata:upAxis and 1 to usd-metadata:metersPerUnit on its root prim.");
        REQUIRE_UNARY(closeStage(native));
        CHECK_EQ(checkSimulationStage(native, "Closed").getError().code, interfaces::StatusCode::eInvalidArgument);

        const int64_t simulation = createSimulationStage();
        REQUIRE_NE(simulation, -1);
        CHECK(checkSimulationStage(simulation, "S").hasValue());
        // Without kilogramsPerUnit, a native stage follows the convention, as a USD source that does not author it.
        REQUIRE_UNARY(removePrimAttribute(simulation, "/", "usd-metadata:kilogramsPerUnit"));
        CHECK(checkSimulationStage(simulation, "S").hasValue());
        // A kilogramsPerUnit that is not one number is unreadable, not unauthored, and is refused.
        setPrimAttributeValues(simulation, { "/" }, "usd-metadata:kilogramsPerUnit", std::vector<std::string>{ "heavy" });
        REQUIRE_UNARY(hasPrimAttributeValue(simulation, "/", "usd-metadata:kilogramsPerUnit"));
        const auto unreadable = checkSimulationStage(simulation, "S");
        REQUIRE_FALSE(unreadable.hasValue());
        CHECK_EQ(unreadable.getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK_NE(unreadable.getError().message.find(
                     "it has upAxis = \"Z\", metersPerUnit = 1, kilogramsPerUnit unreadable (its root prim attribute "
                     "usd-metadata:kilogramsPerUnit does not hold one number)"),
                 std::string::npos);
        CHECK_NE(unreadable.getError().message.find("or write 1 to usd-metadata:kilogramsPerUnit on its root prim."),
                 std::string::npos);
        // A unit that a native writer stores in single precision reads at that precision: 0.01, not 0.0099999998.
        REQUIRE_UNARY(removePrimAttribute(simulation, "/", "usd-metadata:kilogramsPerUnit"));
        REQUIRE_UNARY(removePrimAttribute(simulation, "/", "usd-metadata:metersPerUnit"));
        REQUIRE_UNARY(createPrimAttribute(simulation, "/", "usd-metadata:metersPerUnit", "float"));
        setPrimAttributeValues(simulation, { "/" }, "usd-metadata:metersPerUnit",
                               isaacsim::common::array::Array(std::vector<float>{ 0.01f }));
        const auto centimeters = checkSimulationStage(simulation, "S");
        REQUIRE_FALSE(centimeters.hasValue());
        CHECK_NE(centimeters.getError().message.find(
                     "it has upAxis = \"Z\", metersPerUnit = 0.01, kilogramsPerUnit unauthored"),
                 std::string::npos);
        // A double value reads in its shortest form too.
        const auto tenth = checkImported("upAxis = \"Z\"\nmetersPerUnit = 0.0001");
        REQUIRE_FALSE(tenth.hasValue());
        CHECK_NE(tenth.getError().message.find("metersPerUnit = 1e-04"), std::string::npos);
        REQUIRE_UNARY(closeStage(simulation));
    }

    TEST_CASE("checkStageParameter compares the convention's parameters as a context stores them")
    {
        namespace interfaces = isaacsim::common::interfaces;
        const auto refusal = [](std::string_view name, const interfaces::Parameter& value)
        {
            const auto checked = checkStageParameter(name, value);
            REQUIRE_FALSE(checked.hasValue());
            CHECK_EQ(checked.getError().code, interfaces::StatusCode::eInvalidArgument);
            return checked.getError().message;
        };
        CHECK(checkStageParameter("up-axis", std::string("Z")).hasValue());
        // The up axis is stored in upper case.
        CHECK(checkStageParameter("up-axis", std::string("z")).hasValue());
        CHECK(checkStageParameter("meters-per-unit", 1.0 - 9e-7).hasValue());
        CHECK(checkStageParameter("kilograms-per-unit", std::int64_t{ 1 }).hasValue());
        // Parameters outside the convention are not checked.
        CHECK(checkStageParameter("time-codes-per-second", 24.0).hasValue());
        CHECK_EQ(refusal("up-axis", std::string("Y")),
                 "Parameter 'up-axis' must be \"Z\" (simulation stages are Z-up); got \"Y\"");
        CHECK_EQ(refusal("meters-per-unit", std::int64_t{ 2 }),
                 "Parameter 'meters-per-unit' must be 1 (simulation stages are in meters); got 2");
        CHECK_EQ(refusal("kilograms-per-unit", 0.001),
                 "Parameter 'kilograms-per-unit' must be 1 (simulation stages are in kilograms); got 0.001");
        // A unit is stored in single precision: 0.99999901 stores as 0.99999899, outside 1e-6, and is given as given.
        CHECK_EQ(refusal("meters-per-unit", 0.99999901),
                 "Parameter 'meters-per-unit' must be 1 (simulation stages are in meters); got 0.99999901");
        CHECK_FALSE(checkStageParameter("meters-per-unit", std::numeric_limits<double>::quiet_NaN()).hasValue());
        CHECK_FALSE(checkStageParameter("up-axis", 1.0).hasValue());
        CHECK_FALSE(checkStageParameter("meters-per-unit", std::string("1")).hasValue());
    }

    TEST_CASE("retained native stages remain usable after public closure")
    {
        const auto stageId = createStage();
        REQUIRE(stageId != -1);
        auto retained = retainStage(stageId);
        REQUIRE(retained);
        CHECK(retained.get() == getStagePtr(stageId));
        const std::weak_ptr<void> lifetime = retained;

        REQUIRE(closeStage(stageId));
        CHECK_FALSE(isStageValid(stageId));
        CHECK(getStagePtr(stageId) == nullptr);
        CHECK_FALSE(retainStage(stageId));
        CHECK_FALSE(closeStage(stageId));
        CHECK_FALSE(lifetime.expired());

        auto* instance = static_cast<ovstage_instance_t*>(retained.get());
        ovstage_write_floor_desc_t description{};
        description.ordinal = 50;
        description.scope = OVSTAGE_SCOPE_ALL;
        const auto operation = ovstage_advance_write_floor(instance, &description);
        REQUIRE(operation.status == OVSTAGE_OK);
        CHECK(ovstage_wait_op(instance, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK);
        ovstage_release_op(instance, operation.op_index);

        retained.reset();
        CHECK(lifetime.expired());
    }

    TEST_CASE("native stage retention and public closure are atomic")
    {
        for (int attempt = 0; attempt != 8; ++attempt)
        {
            const auto stageId = createStage();
            REQUIRE(stageId != -1);
            std::promise<void> start;
            auto ready = start.get_future();
            std::shared_ptr<void> retained;
            std::thread reader(
                [&]
                {
                    ready.wait();
                    retained = retainStage(stageId);
                });
            start.set_value();
            const bool closed = closeStage(stageId);
            reader.join();
            REQUIRE(closed);
            CHECK_FALSE(isStageValid(stageId));
            CHECK_FALSE(retainStage(stageId));
            if (retained)
            {
                auto* instance = static_cast<ovstage_instance_t*>(retained.get());
                CHECK(ovstage_get_path_dictionary(instance) != nullptr);
            }
        }
    }

    TEST_CASE("openStage | closeStage")
    {
        std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.usd.ovstage", "scene.usda");
        // Open the stage
        int64_t stageId = openStage(usdPath);
        REQUIRE_NE(stageId, -1);
        REQUIRE_UNARY(isStageValid(stageId));
        REQUIRE_UNARY(closeStage(stageId));
        // Check that the stage is not valid after closing it
        REQUIRE_UNARY_FALSE(isStageValid(stageId));
        REQUIRE_UNARY_FALSE(closeStage(stageId));
    }

    TEST_CASE("saveStage" * doctest::skip())
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/Cube", "Cube");
        const std::string savePath = "isaacsim_usd_ovstage_test.usda";

        SUBCASE("Saved stage content to a file and can be reopened")
        {
            CHECK_UNARY(saveStage(stageId, savePath));

            int64_t reopenedStageId = openStage(savePath);
            REQUIRE_NE(reopenedStageId, -1);
            CHECK_UNARY(isPrimValid(reopenedStageId, "/World/Cube"));
            closeStage(reopenedStageId);
            std::remove(savePath.c_str());
        }

        SUBCASE("Exceptions")
        {
            CHECK_THROWS_AS(saveStage(-1, savePath), std::invalid_argument);
            CHECK_THROWS_AS(saveStage(stageId, "test.json"), std::invalid_argument);
        }

        closeStage(stageId);
    }

    TEST_CASE("exportStageToString | importStageFromString")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/Cube", "Cube");

        SUBCASE("Non-empty USDA content")
        {
            // std::string usdaString = exportStageToString(stageId);
            // CHECK_UNARY_FALSE(usdaString.empty());
            // CHECK_UNARY(usdaString.find("def Cube \"Cube\"") != std::string::npos);
        }

        SUBCASE("Round-trip stage content")
        {
            // std::string usdaString = exportStageToString(stageId);
            std::string usdaString =
                "#usda 1.0\n"
                "(\n"
                "upAxis = \"Z\"\n"
                ")\n\n"
                "def \"World\"\n"
                "{\n"
                "def Cube \"Cube\"\n"
                "{\n"
                "}\n"
                "}\n";
            int64_t newStageId = importStageFromString(usdaString);
            REQUIRE_NE(newStageId, -1);
            CHECK_UNARY(isStageValid(newStageId));
            CHECK_UNARY(isPrimValid(newStageId, "/World/Cube"));
            closeStage(newStageId);
        }

        SUBCASE("Invalid USDA")
        {
            CHECK_EQ(importStageFromString("This is not valid USDA"), -1);
        }

        SUBCASE("Exceptions")
        {
            // CHECK_THROWS_AS(exportStageToString(-1), std::invalid_argument);
        }

        closeStage(stageId);
    }

    TEST_CASE("getStagePtr")
    {
        int64_t stageId = createStage();
        CHECK_NE(getStagePtr(stageId), nullptr);
        closeStage(stageId);
        CHECK_EQ(getStagePtr(stageId), nullptr);
        CHECK_EQ(getStagePtr(-1), nullptr);
    }

    TEST_CASE("definePrim")
    {
        int64_t stageId = createStage();

        // Define prims of various types and verify path and type name
        const std::vector<std::string> typeNames = {
            "Camera",    "Capsule",      "Cone",      "Cube",      "Cylinder",    "Mesh",
            "Plane",     "Points",       "Scope",     "Sphere",    "Xform",       "CylinderLight",
            "DiskLight", "DistantLight", "DomeLight", "RectLight", "SphereLight", "PhysicsScene",
        };
        for (const auto& typeName : typeNames)
        {
            const std::string path = "/" + typeName;
            REQUIRE_NOTHROW(definePrim(stageId, path, typeName));
            CHECK_UNARY(isPrimValid(stageId, path));
            CHECK_EQ(getTypeName(stageId, path), typeName);
        }

        // Idempotent: re-defining with the same type does not throw
        REQUIRE_NOTHROW(definePrim(stageId, "/Sphere", "Sphere"));

        // Exceptions
        // - Non-absolute path
        CHECK_THROWS_AS(definePrim(stageId, "World", "Xform"), isaacsim::common::exceptions::PrimPathStringError);
        // - Non-valid path (trailing slash makes it invalid)
        CHECK_THROWS_AS(definePrim(stageId, "/World/", "Xform"), isaacsim::common::exceptions::PrimPathStringError);
        // - Prim already exists with a different type
        CHECK_THROWS_AS(definePrim(stageId, "/Sphere", "Cube"), std::runtime_error);

        closeStage(stageId);
    }

    TEST_CASE("Foundation writes continue after an external writer advances the OVStage floor")
    {
        const int64_t stageId = createStage();
        definePrim(stageId, "/Before", "Xform");

        auto* stage = static_cast<ovstage_instance_t*>(getStagePtr(stageId));
        REQUIRE(stage != nullptr);
        ovstage_write_floor_desc_t description{};
        description.ordinal = 50;
        description.scope = OVSTAGE_SCOPE_ALL;
        const ovstage_enqueue_result_t enqueue = ovstage_advance_write_floor(stage, &description);
        REQUIRE(enqueue.status == OVSTAGE_OK);
        REQUIRE(ovstage_wait_op(stage, enqueue.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK);
        ovstage_release_op(stage, enqueue.op_index);

        definePrim(stageId, "/After", "Xform");
        CHECK_UNARY(isPrimValid(stageId, "/After"));
        closeStage(stageId);
    }

    TEST_CASE("traversePrim")
    {
        int64_t stageId = createStage();

        std::vector<std::string> visited;
        definePrim(stageId, "/World/A", "");
        definePrim(stageId, "/World/A/B", "");
        definePrim(stageId, "/World/A/B/C", "");

        SUBCASE("traversePrim (from root prim)")
        {
            traversePrim(stageId, "/",
                         [&](const std::string& path)
                         {
                             visited.push_back(path);
                             return true;
                         });
            CHECK_EQ(visited, (std::vector<std::string>{ "/", "/World", "/World/A", "/World/A/B", "/World/A/B/C" }));
        }

        SUBCASE("traversePrim")
        {
            traversePrim(stageId, "/World/A",
                         [&](const std::string& path)
                         {
                             visited.push_back(path);
                             return true;
                         });
            CHECK_EQ(visited, (std::vector<std::string>{ "/World/A", "/World/A/B", "/World/A/B/C" }));
        }

        SUBCASE("traversePrim: early exit")
        {
            traversePrim(stageId, "/World/A",
                         [&](const std::string& path)
                         {
                             visited.push_back(path);
                             return false;
                         });
            CHECK_EQ(visited, std::vector<std::string>{ "/World/A" });
        }

        closeStage(stageId);
    }

    TEST_CASE("getStageUnits | setStageUnits" * doctest::skip())
    {
        int64_t stageId = createStage();

        SUBCASE("getStageUnits")
        {
            auto [metersPerUnit, kilogramsPerUnit] = getStageUnits(stageId);
            CHECK_EQ(metersPerUnit, 1.0f);
            CHECK_EQ(kilogramsPerUnit, 1.0f);
        }

        SUBCASE("setStageUnits(metersPerUnit)")
        {
            setStageUnits(stageId, 0.01f, std::nullopt);
            auto [metersPerUnit, kilogramsPerUnit] = getStageUnits(stageId);
            CHECK_EQ(doctest::Approx(metersPerUnit), 0.01f);
            CHECK_EQ(doctest::Approx(kilogramsPerUnit), 1.0f);
        }

        SUBCASE("setStageUnits(kilogramsPerUnit)")
        {
            setStageUnits(stageId, std::nullopt, 0.001f);
            auto [metersPerUnit, kilogramsPerUnit] = getStageUnits(stageId);
            CHECK_EQ(doctest::Approx(metersPerUnit), 1.0f);
            CHECK_EQ(doctest::Approx(kilogramsPerUnit), 0.001f);
        }

        SUBCASE("setStageUnits(metersPerUnit, kilogramsPerUnit)")
        {
            setStageUnits(stageId, 0.0254f, 0.4536f);
            auto [metersPerUnit, kilogramsPerUnit] = getStageUnits(stageId);
            CHECK_EQ(doctest::Approx(metersPerUnit), 0.0254f);
            CHECK_EQ(doctest::Approx(kilogramsPerUnit), 0.4536f);
        }

        closeStage(stageId);
    }

    TEST_CASE("getStageUpAxis | setStageUpAxis" * doctest::skip())
    {
        int64_t stageId = createStage();

        SUBCASE("getStageUpAxis")
        {
            CHECK_EQ(getStageUpAxis(stageId), "Z");
        }

        SUBCASE("setStageUpAxis")
        {
            for (const auto& upAxis : std::vector<std::string>{ "Y", "Z", "y", "z" })
            {
                REQUIRE_NOTHROW(setStageUpAxis(stageId, upAxis));
                std::string result = getStageUpAxis(stageId);
                std::string expectedUpAxis = upAxis;
                std::transform(expectedUpAxis.begin(), expectedUpAxis.end(), expectedUpAxis.begin(),
                               [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
                CHECK_EQ(result, expectedUpAxis);
            }
        }

        SUBCASE("setStageUpAxis: invalid up axis")
        {
            CHECK_THROWS_AS(setStageUpAxis(stageId, "X"), std::invalid_argument);
            CHECK_THROWS_AS(setStageUpAxis(stageId, ""), std::invalid_argument);
        }

        closeStage(stageId);
    }

    TEST_CASE("getStageTimeCode | setStageTimeCode" * doctest::skip())
    {
        int64_t stageId = createStage();

        SUBCASE("getStageTimeCode")
        {
            auto [startTimeCode, endTimeCode, timeCodesPerSecond] = getStageTimeCode(stageId);
            CHECK_EQ(startTimeCode, 0.0f);
            CHECK_EQ(endTimeCode, 1000000.0f);
            CHECK_EQ(timeCodesPerSecond, 60.0f);
        }

        SUBCASE("setStageTimeCode(startTimeCode)")
        {
            setStageTimeCode(stageId, 10.0f, std::nullopt, std::nullopt);
            auto [startTimeCode, endTimeCode, timeCodesPerSecond] = getStageTimeCode(stageId);
            CHECK_EQ(startTimeCode, 10.0f);
            CHECK_EQ(endTimeCode, 1000000.0f);
            CHECK_EQ(timeCodesPerSecond, 60.0f);
        }

        SUBCASE("setStageTimeCode(endTimeCode)")
        {
            setStageTimeCode(stageId, std::nullopt, 200.0f, std::nullopt);
            auto [startTimeCode, endTimeCode, timeCodesPerSecond] = getStageTimeCode(stageId);
            CHECK_EQ(startTimeCode, 0.0f);
            CHECK_EQ(endTimeCode, 200.0f);
            CHECK_EQ(timeCodesPerSecond, 60.0f);
        }

        SUBCASE("setStageTimeCode(timeCodesPerSecond)")
        {
            setStageTimeCode(stageId, std::nullopt, std::nullopt, 30.0f);
            auto [startTimeCode, endTimeCode, timeCodesPerSecond] = getStageTimeCode(stageId);
            CHECK_EQ(startTimeCode, 0.0f);
            CHECK_EQ(endTimeCode, 1000000.0f);
            CHECK_EQ(timeCodesPerSecond, 30.0f);
        }

        SUBCASE("setStageTimeCode(startTimeCode, endTimeCode, timeCodesPerSecond)")
        {
            setStageTimeCode(stageId, 20.0f, 300.0f, 40.0f);
            auto [startTimeCode, endTimeCode, timeCodesPerSecond] = getStageTimeCode(stageId);
            CHECK_EQ(startTimeCode, 20.0f);
            CHECK_EQ(endTimeCode, 300.0f);
            CHECK_EQ(timeCodesPerSecond, 40.0f);
        }

        closeStage(stageId);
    }

    TEST_CASE("removePrim")
    {
        int64_t stageId = createStage();

        SUBCASE("Delete a locally defined prim")
        {
            definePrim(stageId, "/World/A", "Xform");
            CHECK_UNARY(removePrim(stageId, "/World/A"));
            CHECK_UNARY_FALSE(isPrimValid(stageId, "/World/A"));
        }

        SUBCASE("Delete an ancestral prim (defined inside the reference)")
        {
            // std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.usd.ovstage",
            // "variant.usda"); addReferenceToStage(stageId, "/World/Reference", usdPath);
            // CHECK_UNARY_FALSE(removePrim(stageId, "/World/Reference/Cube"));
            // CHECK_UNARY(removePrim(stageId, "/World/Reference"));
            // CHECK_UNARY_FALSE(isPrimValid(stageId, "/World/Reference"));
        }

        SUBCASE("Delete non-existent prim")
        {
            CHECK_THROWS_AS(removePrim(stageId, "/NonExistent"), isaacsim::common::exceptions::PrimPathError);
        }

        closeStage(stageId);
    }

    TEST_CASE("movePrim" * doctest::skip())
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/A", "Xform");
        definePrim(stageId, "/World/B", "Xform");

        SUBCASE("movePrim")
        {
            std::tuple<bool, std::string> result;

            // Move A into B
            result = movePrim(stageId, "/World/A", "/World/B");
            CHECK_UNARY(std::get<0>(result));
            CHECK_EQ(std::get<1>(result), "/World/B/A");
            CHECK_UNARY(isPrimValid(stageId, std::get<1>(result)));
            CHECK_UNARY_FALSE(isPrimValid(stageId, "/World/A"));

            // Move A next to B
            result = movePrim(stageId, "/World/B/A", "/World");
            CHECK_UNARY(std::get<0>(result));
            CHECK_EQ(std::get<1>(result), "/World/A");
            CHECK_UNARY(isPrimValid(stageId, std::get<1>(result)));
            CHECK_UNARY_FALSE(isPrimValid(stageId, "/World/B/A"));

            // Move A to root
            result = movePrim(stageId, "/World/A", "/");
            CHECK_UNARY(std::get<0>(result));
            CHECK_EQ(std::get<1>(result), "/A");
            CHECK_UNARY(isPrimValid(stageId, std::get<1>(result)));
            CHECK_UNARY_FALSE(isPrimValid(stageId, "/World/A"));

            // Move A to an unexisting path
            result = movePrim(stageId, "/A", "/World/C");
            CHECK_UNARY(std::get<0>(result));
            CHECK_EQ(std::get<1>(result), "/World/C");
            CHECK_UNARY(isPrimValid(stageId, std::get<1>(result)));
            CHECK_UNARY_FALSE(isPrimValid(stageId, "/A"));
        }

        SUBCASE("Exceptions")
        {
            CHECK_THROWS_AS(movePrim(stageId, "/NonExistent", "/"), isaacsim::common::exceptions::PrimPathError);
            CHECK_THROWS_AS(movePrim(stageId, "/World/B", "?"), isaacsim::common::exceptions::PrimPathStringError);
            CHECK_THROWS_AS(movePrim(stageId, "/World/B", "/World/X/Y"), std::invalid_argument);
        }

        closeStage(stageId);
    }

    TEST_CASE("addReferenceToStage" * doctest::skip())
    {
        std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.usd.ovstage", "variant.usda");

        SUBCASE("Add reference")
        {
            int64_t stageId = createStage();
            REQUIRE_NOTHROW(addReferenceToStage(stageId, "/World/Reference", usdPath));
            CHECK_UNARY(isPrimValid(stageId, "/World/Reference"));
            closeStage(stageId);
        }

        SUBCASE("Invalid prim path")
        {
            int64_t stageId = createStage();
            CHECK_THROWS_AS(
                addReferenceToStage(stageId, "/World/", usdPath), isaacsim::common::exceptions::PrimPathStringError);
            closeStage(stageId);
        }

        SUBCASE("Non-existent USD file")
        {
            int64_t stageId = createStage();
            CHECK_THROWS_AS(addReferenceToStage(stageId, "/World/Reference", "/unknown/file.usda"), std::runtime_error);
            closeStage(stageId);
        }
    }

    TEST_CASE("findMatchingPrimPaths")
    {
        int64_t stageId = createStage();

        // Build the prim hierarchy for the test case:
        //   / ()
        //   ├─ World ()
        //   │  ├─ A (Xform)
        //   │  ├─ A0 (Xform)
        //   │  │  ├─ B (Xform)
        //   │  │  ├─ B0 (Xform)
        //   │  │  │  ├─ C (Xform)
        //   │  │  ├─ B1 (Xform)
        //   │  │  │  ├─ C (Xform)
        //   │  │  ├─ B2 (Xform)
        //   │  │  │  ├─ C (Xform)
        //   │  ├─ A1 (Xform)
        //   │  │  ├─ B (Xform)
        //   │  │  ├─ B0 (Xform)
        //   │  │  │  ├─ C (Xform)
        //   │  │  ├─ B1 (Xform)
        //   │  │  │  ├─ C (Xform)
        //   │  │  ├─ B2 (Xform)
        //   │  │  │  ├─ C (Xform)
        definePrim(stageId, "/World/A", "");
        for (int i = 0; i < 2; ++i)
        {
            definePrim(stageId, "/World/A" + std::to_string(i), "");
            definePrim(stageId, "/World/A" + std::to_string(i) + "/B", "");
            for (int j = 0; j < 3; ++j)
            {
                definePrim(stageId, "/World/A" + std::to_string(i) + "/B" + std::to_string(j), "");
                definePrim(stageId, "/World/A" + std::to_string(i) + "/B" + std::to_string(j) + "/C", "");
            }
        }

        // Valid prim path
        CHECK_EQ(findMatchingPrimPaths(stageId, "/World/A0/B0"), std::vector<std::string>{ "/World/A0/B0" });
        CHECK_EQ(findMatchingPrimPaths(stageId, "/World/A0/B0", true),
                 (std::vector<std::string>{ "/World/A0/B0", "/World/A0/B0/C" }));
        // Regex
        // --
        CHECK_EQ(findMatchingPrimPaths(stageId, "/World/A0/B[0-9]"),
                 (std::vector<std::string>{ "/World/A0/B0", "/World/A0/B1", "/World/A0/B2" }));
        CHECK_EQ(findMatchingPrimPaths(stageId, "/World/A0/B[0-9]", true), (std::vector<std::string>{
                                                                               "/World/A0/B0",
                                                                               "/World/A0/B0/C",
                                                                               "/World/A0/B1",
                                                                               "/World/A0/B1/C",
                                                                               "/World/A0/B2",
                                                                               "/World/A0/B2/C",
                                                                           }));
        // --
        CHECK_EQ(findMatchingPrimPaths(stageId, "/World/.*/.*[1,2]"),
                 (std::vector<std::string>{ "/World/A0/B1", "/World/A0/B2", "/World/A1/B1", "/World/A1/B2" }));
        CHECK_EQ(findMatchingPrimPaths(stageId, "/World/.*/.*[1,2]", true), (std::vector<std::string>{
                                                                                "/World/A0/B1",
                                                                                "/World/A0/B1/C",
                                                                                "/World/A0/B2",
                                                                                "/World/A0/B2/C",
                                                                                "/World/A1/B1",
                                                                                "/World/A1/B1/C",
                                                                                "/World/A1/B2",
                                                                                "/World/A1/B2/C",
                                                                            }));
        // --
        CHECK_EQ(findMatchingPrimPaths(stageId, ".*C.*"), std::vector<std::string>{});
        CHECK_EQ(findMatchingPrimPaths(stageId, ".*C.*", true), (std::vector<std::string>{
                                                                    "/World/A0/B0/C",
                                                                    "/World/A0/B1/C",
                                                                    "/World/A0/B2/C",
                                                                    "/World/A1/B0/C",
                                                                    "/World/A1/B1/C",
                                                                    "/World/A1/B2/C",
                                                                }));

        closeStage(stageId);
    }
}

TEST_CASE("Sensor population resolves schemas, defaults, and multiple-apply properties")
{
    const auto path = isaacsim::common::test::resolveResourcePath("isaacsim.usd.ovstage", "sensors.usda");
    int64_t stage = -1;
    SUBCASE("file")
    {
        stage = openStage(path);
    }
    SUBCASE("string")
    {
        std::ifstream stream(path);
        REQUIRE(stream.good());
        const std::string source{ std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>() };
        stage = importStageFromString(source);
    }
    REQUIRE(stage >= 0);
    using isaacsim::common::array::Array;
    const auto rates = std::get<Array>(
        getPrimAttributeValues(stage, { "/Lidar", "/Radar", "/Acoustic", "/Camera" }, "omni:sensor:frameRate"));
    CHECK(rates.get<std::vector<std::vector<double>>>() ==
          std::vector<std::vector<double>>{ { 10, 1 }, { 25, 1 }, { 30, 1 }, { 30, 1 } });
    CHECK(hasApi(stage, "/Lidar", "OmniSensorAPI"));
    CHECK(hasApi(stage, "/Lidar", "OmniSensorGenericLidarWpmFiringPatternAPI", "custom"));
    const auto authored = std::get<Array>(
        getPrimAttributeValues(stage, { "/Lidar" }, "omni:sensor:LidarWpm:firingPattern:custom:azimuthDeg"));
    CHECK(authored.reshape({ 2 }).get<std::vector<float>>() == std::vector<float>{ 1, 2 });
    const auto fallback = std::get<Array>(
        getPrimAttributeValues(stage, { "/Lidar" }, "omni:sensor:LidarWpm:firingPattern:custom:channelId"));
    CHECK(fallback.size() == 128);
    const auto builtIn =
        std::get<Array>(getPrimAttributeValues(stage, { "/Lidar" }, "omni:sensor:LidarWpm:firingPattern:p001:channelId"));
    CHECK(builtIn.size() == 128);
    CHECK(hasApi(stage, "/DepthCamera", "OmniSensorGenericDepthSensorSingleViewAPI"));
    CHECK(hasApi(stage, "/Var", "RenderVarChannelsAPI"));
    const auto baselineValue = getPrimAttributeValues(stage, { "/DepthCamera" }, "omni:sensor:depthSensor:baselineMM");
    REQUIRE(std::holds_alternative<Array>(baselineValue));
    const auto baseline = std::get<Array>(baselineValue);
    CHECK(baseline.flatten().get<std::vector<float>>() == std::vector<float>{ 55 });
    const auto channels = getPrimAttributeValues(stage, { "/Var", "/EmptyVar" }, "channels");
    REQUIRE(std::holds_alternative<std::vector<std::vector<std::string>>>(channels));
    CHECK(std::get<std::vector<std::vector<std::string>>>(channels) ==
          std::vector<std::vector<std::string>>{ { "Coordinates", "Intensity" }, {} });
    CHECK(getPrimRelationshipTargets(stage, "/Product", "camera") == std::vector<std::string>{ "/Camera" });
    CHECK(getPrimRelationshipTargets(stage, "/Product", "orderedVars") == std::vector<std::string>{ "/Var", "/EmptyVar" });
    closeStage(stage);
}

TEST_CASE("OVRTX population resolves camera, lighting, and other bundled schemas")
{
    const auto path = isaacsim::common::test::resolveResourcePath("isaacsim.usd.ovstage", "ovrtx_schemas.usda");
    int64_t stage = -1;
    SUBCASE("file")
    {
        stage = openStage(path);
    }
    SUBCASE("string")
    {
        std::ifstream stream(path);
        REQUIRE(stream.good());
        stage = importStageFromString({ std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>() });
    }
    REQUIRE(stage >= 0);
    using isaacsim::common::array::Array;
    const auto checkFloat = [&](const std::string& prim, const std::string& attribute, float expected)
    {
        const auto value = getPrimAttributeValues(stage, { prim }, attribute);
        REQUIRE(std::holds_alternative<Array>(value));
        CHECK(std::get<Array>(value).flatten().get<std::vector<float>>() == std::vector<float>{ expected });
    };
    const auto checkToken = [&](const std::string& prim, const std::string& attribute, const std::string& expected)
    {
        const auto value = getPrimAttributeValues(stage, { prim }, attribute);
        REQUIRE(std::holds_alternative<std::vector<std::string>>(value));
        CHECK(std::get<std::vector<std::string>>(value) == std::vector<std::string>{ expected });
    };
    checkFloat("/Camera", "omni:lensdistortion:opencvPinhole:fx", 1234);
    checkFloat("/Camera", "omni:lensdistortion:opencvPinhole:fy", 800);
    const auto cameraAttributes = getPrimAttributeNames(stage, "/Camera");
    CHECK(std::find(cameraAttributes.begin(), cameraAttributes.end(), "omni:lensdistortion:opencvPinhole:fx") !=
          cameraAttributes.end());
    // The list agrees with value presence for the camera's exposure values, whether or not population stores them.
    for (const char* name : { "exposure:fStop", "exposure:iso", "exposure:responsivity", "exposure:time" })
    {
        CAPTURE(name);
        CHECK_EQ(std::find(cameraAttributes.begin(), cameraAttributes.end(), name) != cameraAttributes.end(),
                 hasPrimAttributeValue(stage, "/Camera", name));
    }
    checkFloat("/AuthoredExposure", "exposure:fStop", 8);
    checkFloat("/AuthoredExposure", "exposure:iso", 200);
    checkFloat("/AuthoredExposure", "exposure:responsivity", 0.9f);
    checkFloat("/AuthoredExposure", "exposure:time", 0.01f);
    checkFloat("/Dome", "omni:rtx:domeLight:radius", 100);
    checkFloat("/Dome", "photometric:illuminance", 10000);
    checkToken("/Dome", "physical:illuminant", "white");
    checkToken("/Light", "omni:rtx:shaping:forwardAxis", "-Z");
    checkToken("/Decal", "omni:projector:type", "cubic");
    checkToken("/Texture", "texture:format", "rgba8unorm");
    checkFloat("/Field", "omni:nurec:exposure", 0);
    checkFloat("/Playback", "inputs:omni:playback:clip:rate", 1);
    checkToken("/Playback", "semantic:label:params:semanticData", "vehicle");
    checkToken("/Product", "omni:rtx:rendermode", "RealTimePathTracing");
    CHECK(hasApi(stage, "/Playback", "SemanticsAPI", "label"));
    checkToken("/Particles", "sortingModeHint", "zDepth");
    const auto degree = getPrimAttributeValues(stage, { "/Particles" }, "radiance:sphericalHarmonicsDegree");
    REQUIRE(std::holds_alternative<Array>(degree));
    CHECK(std::get<Array>(degree).flatten().get<std::vector<int32_t>>() == std::vector<int32_t>{ 3 });
    CHECK(hasApi(stage, "/Particles", "ParticleFieldKernelGaussianEllipsoidAPI"));
    closeStage(stage);
}

// Known failure (follow-up FU-clz-1): population still stores the exposure:* fallbacks of a camera that authors none,
// so this case fails until all four are gone, and should_fail() then flags it. Its one check is the population
// expectation; the OVRTX case above checks that the stage opens and that the attribute list agrees with it.
TEST_CASE("Population does not opt cameras into physical exposure controls" * doctest::should_fail())
{
    const auto stage =
        openStage(isaacsim::common::test::resolveResourcePath("isaacsim.usd.ovstage", "ovrtx_schemas.usda"));
    // Auto-applied RTX schemas must not opt cameras into physical exposure controls.
    const std::vector<std::string> exposure{ "exposure:fStop", "exposure:iso", "exposure:responsivity", "exposure:time" };
    CHECK(std::none_of(exposure.begin(), exposure.end(),
                       [&](const std::string& name) { return hasPrimAttributeValue(stage, "/Camera", name); }));
    closeStage(stage);
}

TEST_CASE("Population keeps the authored properties of light and render settings prims")
{
    const auto stage = importStageFromString(R"(#usda 1.0
def DomeLight "Dome"
{
    float guideRadius = 3
    float inputs:intensity = 7
    custom float custom:value = 2
}
def DomeLight "Unauthored"
{
}
def SphereLight "Sphere"
{
    rel light:filters = </Filter>
}
def LightFilter "Filter"
{
}
def RenderProduct "Product"
{
    custom int custom:count = 4
}
)");
    REQUIRE(stage >= 0);
    using isaacsim::common::array::Array;
    const auto readFloat = [&](const std::string& prim, const std::string& attribute)
    {
        const auto value = getPrimAttributeValues(stage, { prim }, attribute);
        REQUIRE(std::holds_alternative<Array>(value));
        return std::get<Array>(value).flatten().get<std::vector<float>>();
    };
    // Properties the rendering domain does not populate, such as guideRadius, keep their authored values.
    CHECK(readFloat("/Dome", "guideRadius") == std::vector<float>{ 3 });
    CHECK(readFloat("/Dome", "custom:value") == std::vector<float>{ 2 });
    // The rendering domain still populates its built-in properties, with their fallbacks when unauthored.
    CHECK(readFloat("/Dome", "inputs:intensity") == std::vector<float>{ 7 });
    CHECK(readFloat("/Unauthored", "inputs:intensity") == std::vector<float>{ 1 });
    // An unauthored property that the rendering domain does not populate stays absent.
    const auto names = getPrimAttributeNames(stage, "/Unauthored");
    CHECK(std::find(names.begin(), names.end(), "inputs:intensity") != names.end());
    CHECK(std::find(names.begin(), names.end(), "guideRadius") == names.end());
    CHECK(getPrimRelationshipTargets(stage, "/Sphere", "light:filters") == std::vector<std::string>{ "/Filter" });
    const auto count = getPrimAttributeValues(stage, { "/Product" }, "custom:count");
    REQUIRE(std::holds_alternative<Array>(count));
    CHECK(std::get<Array>(count).flatten().get<std::vector<int32_t>>() == std::vector<int32_t>{ 4 });
    closeStage(stage);
}
