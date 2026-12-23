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

#include "TestContext.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/client/utils/Prim.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>

#include <IsaacSimTest.hpp>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <vector>

using namespace isaacsim::client::stage;
namespace utils = isaacsim::client::utils;

namespace
{

/**
 * @brief Data-only context without IPrim or IStage capabilities.
 */
class DataOnlyContext final : public interfaces::IContext, public interfaces::IData
{
public:
    interfaces::Result<interfaces::Values> read(const interfaces::Query& /*paths*/,
                                                std::string_view /*attribute*/,
                                                std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) const override
    {
        return interfaces::Values(interfaces::Values::StringList{ "value" });
    }

    interfaces::Result<void> write(const interfaces::Query& /*paths*/,
                                   std::string_view /*attribute*/,
                                   interfaces::Values /*values*/,
                                   std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) override
    {
        return {};
    }
};

/**
 * @brief Stage-only context that reports @c number for every numeric parameter and a number as its up axis.
 */
class MistypedParameterContext final : public interfaces::IContext, public interfaces::IStage
{
public:
    /** @brief Value reported for every parameter except the up axis; a string by default. */
    interfaces::Parameter number = std::string("1");

    interfaces::Result<void> create() override
    {
        return {};
    }

    interfaces::Result<void> create(const interfaces::StageSource& /*source*/) override
    {
        return {};
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    interfaces::Result<void> save() const override
    {
        return {};
    }

    interfaces::Result<void> save(const interfaces::StageSink& /*sink*/) const override
    {
        return {};
    }

    interfaces::Result<void> addReferenceToStage(std::string_view /*usdPath*/,
                                                 const interfaces::Query& /*paths*/,
                                                 std::string_view /*typeName*/) override
    {
        return {};
    }

    interfaces::Result<void> setParameter(std::string_view /*provider*/,
                                          std::string_view /*name*/,
                                          interfaces::Parameter /*value*/) override
    {
        return {};
    }

    interfaces::Result<interfaces::Parameter> getParameter(std::string_view /*provider*/,
                                                           std::string_view name) const override
    {
        if (name == "up-axis")
        {
            return interfaces::Parameter(1.0);
        }
        return number;
    }
};

bool isPrimDefined(const std::shared_ptr<interfaces::IContext>& context, const std::string& path)
{
    return utils::findMatchingPrimPaths(context, path).size() == 1;
}

} // namespace

TEST_SUITE("Stage")
{

    TEST_CASE("Stage::Stage")
    {
        SUBCASE("null context throws")
        {
            CHECK_THROWS_AS(Stage(nullptr), std::invalid_argument);
        }

        SUBCASE("the context is retained")
        {
            const auto context = test::makeTestContext();
            Stage stage(context);
            CHECK_EQ(stage.getContext(), context);
            REQUIRE_NOTHROW(stage.closeStage());
        }

        SUBCASE("a context without IPrim or IStage capabilities is not supported")
        {
            const Stage stage(std::make_shared<DataOnlyContext>());
            const auto notSupported = interfaces::StatusCode::eNotSupported;
            std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.client.stage", "variant.usda");
            CHECK(test::getThrownCode([&] { stage.definePrim("/World"); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.removePrim("/World"); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.movePrim("/World", "/Other"); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.addReference(usdPath, "/World"); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.getUpAxis(); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.setUpAxis("Y"); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.getUnits(); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.setUnits(1.0); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.getTimeCode(); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.setTimeCode(1.0); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.saveStage("unused.usda"); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.exportStageToString(); }) == notSupported);
            CHECK(test::getThrownCode([&] { stage.closeStage(); }) == notSupported);
        }

        SUBCASE("parameters of an unexpected type are reported")
        {
            const auto context = std::make_shared<MistypedParameterContext>();
            const Stage stage(context);
            const auto invalidArgument = interfaces::StatusCode::eInvalidArgument;
            CHECK(test::getThrownCode([&] { stage.getUnits(); }) == invalidArgument);
            CHECK(test::getThrownCode([&] { stage.getTimeCode(); }) == invalidArgument);
            CHECK(test::getThrownCode([&] { stage.getUpAxis(); }) == invalidArgument);
            CHECK_THROWS_WITH_AS(
                stage.getUnits(), "Stage parameter 'meters-per-unit' does not hold a number", interfaces::StatusError);
            CHECK_THROWS_WITH_AS(
                stage.getUpAxis(), "Stage parameter 'up-axis' does not hold a string", interfaces::StatusError);

            // An integer is a number
            context->number = std::int64_t{ 60 };
            CHECK_EQ(stage.getUnits(), std::tuple<double, double>{ 60.0, 60.0 });
            CHECK_EQ(stage.getTimeCode(), std::tuple<double, double, double>{ 60.0, 60.0, 60.0 });
        }
    }

    TEST_CASE("Stage::closeStage")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd, test::Backend::eOvStage);
        CAPTURE(test::getBackendName(backend));

        SUBCASE("Create and close a stage")
        {
            const auto context = isaacsim::context::usd::makeUsdContext(backend);
            REQUIRE_UNARY(context->create().hasValue());
            Stage stage(context);
            REQUIRE_NE(context->getStageId(), -1);
            REQUIRE_NOTHROW(stage.closeStage());
            REQUIRE_EQ(context->getStageId(), -1);
            REQUIRE(test::getThrownCode([&] { stage.closeStage(); }) == interfaces::StatusCode::ePreconditionFailed);
        }

        SUBCASE("A closed stage can be created again")
        {
            const auto context = isaacsim::context::usd::makeUsdContext(backend);
            REQUIRE_UNARY(context->create().hasValue());
            Stage stage(context);
            REQUIRE_NOTHROW(stage.closeStage());
            REQUIRE_UNARY(context->create().hasValue());
            REQUIRE_NOTHROW(stage.definePrim("/World", "Xform"));
            REQUIRE_NOTHROW(stage.closeStage());
        }

        SUBCASE("Open and close a stage")
        {
            std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.client.stage", "scene.usda");
            Stage stage(test::openTestContext(usdPath, backend));
            REQUIRE_NOTHROW(stage.closeStage());
            REQUIRE(test::getThrownCode([&] { stage.closeStage(); }) == interfaces::StatusCode::ePreconditionFailed);
        }
    }

    TEST_CASE("Stage::saveStage")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd); // TODO: unsupported by ovstage (save)

        SUBCASE("Save to a new file")
        {
            Stage stage(test::makeTestContext(backend));
            stage.definePrim("/World", "Xform");
            std::filesystem::path outputPath = std::filesystem::temp_directory_path() / "test_save_stage.usda";
            REQUIRE_NOTHROW(stage.saveStage(outputPath.string()));
            REQUIRE_UNARY(std::filesystem::exists(outputPath));
            std::filesystem::remove(outputPath);
            REQUIRE_NOTHROW(stage.closeStage());
        }

        SUBCASE("Save and reopen")
        {
            Stage stage(test::makeTestContext(backend));
            stage.definePrim("/World", "Xform");
            std::filesystem::path outputPath = std::filesystem::temp_directory_path() / "test_save_reopen.usda";
            REQUIRE_NOTHROW(stage.saveStage(outputPath.string()));
            REQUIRE_NOTHROW(stage.closeStage());

            const auto context = test::openTestContext(outputPath.string(), backend);
            Stage reopened(context);
            CHECK_UNARY(isPrimDefined(context, "/World"));
            REQUIRE_NOTHROW(reopened.closeStage());
            std::filesystem::remove(outputPath);
        }

        SUBCASE("Save on closed stage throws")
        {
            Stage stage(test::makeTestContext(backend));
            REQUIRE_NOTHROW(stage.closeStage());
            CHECK(test::getThrownCode([&] { stage.saveStage("/tmp/should_not_exist.usda"); }) ==
                  interfaces::StatusCode::ePreconditionFailed);
        }

        SUBCASE("Save to an invalid destination throws")
        {
            Stage stage(test::makeTestContext(backend));
            CHECK(test::getThrownCode([&] { stage.saveStage(""); }) == interfaces::StatusCode::eInvalidArgument);
            REQUIRE_NOTHROW(stage.closeStage());
        }

        SUBCASE("ovstage")
        {
            Stage stage(test::makeTestContext(test::Backend::eOvStage));
            CHECK(test::getThrownCode([&] { stage.saveStage("unused.usda"); }) == interfaces::StatusCode::eNotSupported);
            REQUIRE_NOTHROW(stage.closeStage());
        }
    }

    TEST_CASE("Stage::addReference")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd); // TODO: unsupported by ovstage (add reference)

        std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.client.stage", "variant.usda");

        SUBCASE("Add reference")
        {
            const auto context = test::makeTestContext(backend);
            Stage stage(context);
            REQUIRE_NOTHROW(stage.addReference(usdPath, "/World/Reference"));
            // The referenced default prim keeps the requested type, and brings its descendants
            CHECK_EQ(utils::readStrings(context, { "/World/Reference" }, "usd-prim-type"),
                     std::vector<std::string>{ "Xform" });
            CHECK_UNARY(isPrimDefined(context, "/World/Reference/Cube/Cone"));
            REQUIRE_NOTHROW(stage.closeStage());
        }

        SUBCASE("Add reference with a prim type")
        {
            const auto context = test::makeTestContext(backend);
            Stage stage(context);
            REQUIRE_NOTHROW(stage.addReference(usdPath, "/World/Reference", "Sphere"));
            CHECK_EQ(utils::readStrings(context, { "/World/Reference" }, "usd-prim-type"),
                     std::vector<std::string>{ "Sphere" });
            REQUIRE_NOTHROW(stage.closeStage());
        }

        SUBCASE("Add reference with variant selection")
        {
            const auto context = test::makeTestContext(backend);
            Stage stage(context);
            REQUIRE_NOTHROW(stage.addReference(
                usdPath, "/World/Reference", "Xform",
                std::unordered_map<std::string, std::string>{ { "color", "blue" }, { "radius", "large" } }));
            auto result = utils::take(utils::getPrimInterface(context).getVariantSelection({ "/World/Reference" }));
            REQUIRE_EQ(result.size(), 1u);
            CHECK_EQ(result[0].at("color"), "blue");
            CHECK_EQ(result[0].at("radius"), "large");
            REQUIRE_NOTHROW(stage.closeStage());
        }

        SUBCASE("Exceptions")
        {
            Stage stage(test::makeTestContext(backend));
            CHECK(test::getThrownCode([&] { stage.addReference(usdPath, "/World/"); }) ==
                  interfaces::StatusCode::eInvalidArgument);
            CHECK(test::getThrownCode([&] { stage.addReference("", "/World/Reference"); }) ==
                  interfaces::StatusCode::eInvalidArgument);
            CHECK(test::getThrownCode([&] { stage.addReference("/unknown/file.usda", "/World/Reference"); }) ==
                  interfaces::StatusCode::eInternalError);
            CHECK(test::getThrownCode(
                      [&]
                      {
                          stage.addReference(usdPath, "/World/Variant", "Xform",
                                             std::unordered_map<std::string, std::string>{ { "color", "green" } });
                      }) == interfaces::StatusCode::eInvalidArgument);
            REQUIRE_NOTHROW(stage.closeStage());
        }

        SUBCASE("ovstage")
        {
            Stage stage(test::makeTestContext(test::Backend::eOvStage));
            CHECK(test::getThrownCode([&] { stage.addReference(usdPath, "/World/Reference"); }) ==
                  interfaces::StatusCode::eNotSupported);
            REQUIRE_NOTHROW(stage.closeStage());
        }
    }

    TEST_CASE("Stage::definePrim")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd, test::Backend::eOvStage);

        const auto context = test::makeTestContext(backend);
        Stage stage(context);

        const std::vector<std::string> typeNames = {
            "Camera",    "Capsule",      "Cone",      "Cube",      "Cylinder",    "Mesh",
            "Plane",     "Points",       "Scope",     "Sphere",    "Xform",       "CylinderLight",
            "DiskLight", "DistantLight", "DomeLight", "RectLight", "SphereLight", "PhysicsScene",
        };
        for (const auto& typeName : typeNames)
        {
            REQUIRE_NOTHROW(stage.definePrim("/" + typeName, typeName));
            CHECK_EQ(
                utils::readStrings(context, { "/" + typeName }, "usd-prim-type"), std::vector<std::string>{ typeName });
        }

        // Redefining a prim with the same type does not throw
        REQUIRE_NOTHROW(stage.definePrim("/Sphere", "Sphere"));

        // Non-absolute path
        CHECK(test::getThrownCode([&] { stage.definePrim("World", "Xform"); }) ==
              interfaces::StatusCode::eInvalidArgument);
        // Non-valid path (trailing slash)
        CHECK(test::getThrownCode([&] { stage.definePrim("/World/", "Xform"); }) ==
              interfaces::StatusCode::eInvalidArgument);
        // Prim already exists with a different type
        CHECK(test::getThrownCode([&] { stage.definePrim("/Sphere", "Cube"); }) == interfaces::StatusCode::eAlreadyExists);

        REQUIRE_NOTHROW(stage.closeStage());
    }

    TEST_CASE("Stage::movePrim")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd); // TODO: unsupported by ovstage (move prim)

        const auto context = test::makeTestContext(backend);
        Stage stage(context);

        stage.definePrim("/World/A", "Xform");
        stage.definePrim("/World/A/Child", "Cube");
        stage.definePrim("/World/B", "Xform");

        SUBCASE("movePrim")
        {
            // Into a sibling, with its descendants
            stage.movePrim("/World/A", "/World/B/A");
            CHECK_UNARY(isPrimDefined(context, "/World/B/A/Child"));
            CHECK_UNARY_FALSE(isPrimDefined(context, "/World/A"));
            // Back next to the sibling
            stage.movePrim("/World/B/A", "/World/A");
            CHECK_UNARY(isPrimDefined(context, "/World/A"));
            CHECK_UNARY_FALSE(isPrimDefined(context, "/World/B/A"));
            // To the root
            stage.movePrim("/World/A", "/A");
            CHECK_UNARY(isPrimDefined(context, "/A"));
            // To a new name
            stage.movePrim("/A", "/World/C");
            CHECK_UNARY(isPrimDefined(context, "/World/C"));
            CHECK_UNARY_FALSE(isPrimDefined(context, "/A"));
        }

        SUBCASE("Exceptions")
        {
            CHECK(test::getThrownCode([&] { stage.movePrim("/NonExistent", "/D"); }) == interfaces::StatusCode::eNotFound);
            CHECK(test::getThrownCode([&] { stage.movePrim("/World/A", "/World/B"); }) ==
                  interfaces::StatusCode::eAlreadyExists);
            CHECK(test::getThrownCode([&] { stage.movePrim("/World/B", "?"); }) ==
                  interfaces::StatusCode::eInvalidArgument);
            CHECK(test::getThrownCode([&] { stage.movePrim("/World/B", "/World/X/Y"); }) ==
                  interfaces::StatusCode::eInvalidArgument);
        }

        SUBCASE("ovstage")
        {
            Stage ovStage(test::makeTestContext(test::Backend::eOvStage));
            ovStage.definePrim("/World/A", "Xform");
            CHECK(test::getThrownCode([&] { ovStage.movePrim("/World/A", "/World/C"); }) ==
                  interfaces::StatusCode::eNotSupported);
            REQUIRE_NOTHROW(ovStage.closeStage());
        }

        REQUIRE_NOTHROW(stage.closeStage());
    }

    TEST_CASE("Stage::removePrim")
    {
        // TODO: unsupported by ovstage (add reference, used by this test)
        auto backend = GENERATE(test::Backend::eOpenUsd);

        const auto context = test::makeTestContext(backend);
        Stage stage(context);

        SUBCASE("Delete a locally defined prim")
        {
            stage.definePrim("/World/A/B", "Xform");
            CHECK_NOTHROW(stage.removePrim("/World/A"));
            CHECK_UNARY_FALSE(isPrimDefined(context, "/World/A/B"));
            CHECK_UNARY(isPrimDefined(context, "/World"));
        }

        SUBCASE("Delete an ancestral prim (defined inside the reference)")
        {
            std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.client.stage", "variant.usda");
            stage.addReference(usdPath, "/World/Reference");
            CHECK(test::getThrownCode([&] { stage.removePrim("/World/Reference/Cube"); }) ==
                  interfaces::StatusCode::eInternalError);
            CHECK_NOTHROW(stage.removePrim("/World/Reference"));
            CHECK_UNARY_FALSE(isPrimDefined(context, "/World/Reference"));
        }

        SUBCASE("Delete non-existent prim")
        {
            CHECK(test::getThrownCode([&] { stage.removePrim("/NonExistent"); }) == interfaces::StatusCode::eNotFound);
        }

        SUBCASE("ovstage")
        {
            const auto ovContext = test::makeTestContext(test::Backend::eOvStage);
            Stage ovStage(ovContext);
            ovStage.definePrim("/World/A/B", "Xform");
            CHECK_NOTHROW(ovStage.removePrim("/World/A"));
            CHECK_UNARY_FALSE(isPrimDefined(ovContext, "/World/A/B"));
            CHECK(test::getThrownCode([&] { ovStage.removePrim("/NonExistent"); }) == interfaces::StatusCode::eNotFound);
            REQUIRE_NOTHROW(ovStage.closeStage());
        }

        REQUIRE_NOTHROW(stage.closeStage());
    }

    TEST_CASE("Stage::exportStageToString")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd); // TODO: unsupported by ovstage (export)

        Stage stage(test::makeTestContext(backend));
        stage.definePrim("/World/Cube", "Cube");

        SUBCASE("Non-empty USDA string")
        {
            std::string usdaString = stage.exportStageToString();
            CHECK_UNARY_FALSE(usdaString.empty());
            CHECK_UNARY(usdaString.find("def Cube \"Cube\"") != std::string::npos);
        }

        SUBCASE("The exported string recreates the stage")
        {
            std::string usdaString = stage.exportStageToString();
            const auto context = isaacsim::context::usd::makeUsdContext(backend);
            REQUIRE_UNARY(context->create(interfaces::SerializedUsd{ usdaString, std::nullopt }).hasValue());
            CHECK_UNARY(isPrimDefined(context, "/World/Cube"));
            REQUIRE_NOTHROW(Stage(context).closeStage());
        }

        SUBCASE("Export on a closed stage throws")
        {
            Stage closed(test::makeTestContext(backend));
            REQUIRE_NOTHROW(closed.closeStage());
            CHECK_UNARY(test::getThrownCode([&] { closed.exportStageToString(); }).has_value());
        }

        SUBCASE("ovstage")
        {
            Stage ovStage(test::makeTestContext(test::Backend::eOvStage));
            CHECK(test::getThrownCode([&] { ovStage.exportStageToString(); }) == interfaces::StatusCode::eNotSupported);
            REQUIRE_NOTHROW(ovStage.closeStage());
        }

        REQUIRE_NOTHROW(stage.closeStage());
    }

    TEST_CASE("Stage::getUpAxis|setUpAxis")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd); // TODO: unsupported by ovstage (axis)

        Stage stage(test::makeTestContext(backend));

        SUBCASE("getUpAxis")
        {
            CHECK_EQ(stage.getUpAxis(), "Z");
        }

        SUBCASE("setUpAxis")
        {
            for (const auto& upAxis : std::vector<std::string>{ "Z", "z" })
            {
                REQUIRE_NOTHROW(stage.setUpAxis(upAxis));
                CHECK_EQ(stage.getUpAxis(), "Z");
            }
        }

        SUBCASE("setUpAxis: invalid up axis")
        {
            // Simulation stages are Z-up, so a UsdContext refuses every other axis.
            CHECK(test::getThrownCode([&] { stage.setUpAxis("Y"); }) == interfaces::StatusCode::eInvalidArgument);
            CHECK(test::getThrownCode([&] { stage.setUpAxis("X"); }) == interfaces::StatusCode::eInvalidArgument);
            CHECK(test::getThrownCode([&] { stage.setUpAxis(""); }) == interfaces::StatusCode::eInvalidArgument);
            CHECK_EQ(stage.getUpAxis(), "Z");
        }

        SUBCASE("ovstage")
        {
            Stage ovStage(test::makeTestContext(test::Backend::eOvStage));
            CHECK(test::getThrownCode([&] { ovStage.getUpAxis(); }) == interfaces::StatusCode::eNotSupported);
            CHECK(test::getThrownCode([&] { ovStage.setUpAxis("Z"); }) == interfaces::StatusCode::eNotSupported);
            CHECK(test::getThrownCode([&] { ovStage.setUpAxis("Y"); }) == interfaces::StatusCode::eInvalidArgument);
            REQUIRE_NOTHROW(ovStage.closeStage());
        }

        REQUIRE_NOTHROW(stage.closeStage());
    }

    TEST_CASE("Stage::getUnits|setUnits")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd); // TODO: unsupported by ovstage (units)

        Stage stage(test::makeTestContext(backend));

        // The OpenUSD context stores units in single precision (see UsdOperations::setStageUnits)
        SUBCASE("getUnits")
        {
            auto [metersPerUnit, kilogramsPerUnit] = stage.getUnits();
            CHECK_EQ(metersPerUnit, 1.0);
            CHECK_EQ(kilogramsPerUnit, 1.0);
        }

        SUBCASE("setUnits(metersPerUnit, kilogramsPerUnit)")
        {
            // Values within 1e-6 of 1 are accepted.
            stage.setUnits(1.0000005, 0.9999995);
            auto [metersPerUnit, kilogramsPerUnit] = stage.getUnits();
            CHECK_EQ(metersPerUnit, doctest::Approx(1.0).epsilon(1e-6));
            CHECK_EQ(kilogramsPerUnit, doctest::Approx(1.0).epsilon(1e-6));
        }

        SUBCASE("setUnits: units other than meters and kilograms")
        {
            // Simulation stages are in meters and kilograms, so a UsdContext refuses other units.
            CHECK(test::getThrownCode([&] { stage.setUnits(0.01, std::nullopt); }) ==
                  interfaces::StatusCode::eInvalidArgument);
            CHECK(test::getThrownCode([&] { stage.setUnits(std::nullopt, 0.001); }) ==
                  interfaces::StatusCode::eInvalidArgument);
            CHECK(test::getThrownCode([&] { stage.setUnits(1.00001, std::nullopt); }) ==
                  interfaces::StatusCode::eInvalidArgument);
            auto [metersPerUnit, kilogramsPerUnit] = stage.getUnits();
            CHECK_EQ(metersPerUnit, 1.0);
            CHECK_EQ(kilogramsPerUnit, 1.0);
        }

        SUBCASE("ovstage")
        {
            Stage ovStage(test::makeTestContext(test::Backend::eOvStage));
            CHECK(test::getThrownCode([&] { ovStage.getUnits(); }) == interfaces::StatusCode::eNotSupported);
            CHECK(test::getThrownCode([&] { ovStage.setUnits(1.0); }) == interfaces::StatusCode::eNotSupported);
            CHECK(test::getThrownCode([&] { ovStage.setUnits(0.01); }) == interfaces::StatusCode::eInvalidArgument);
            // Without values nothing is written, so the unsupported parameter is never reached.
            CHECK_NOTHROW(ovStage.setUnits());
            REQUIRE_NOTHROW(ovStage.closeStage());
        }

        REQUIRE_NOTHROW(stage.closeStage());
    }

    TEST_CASE("Stage::getTimeCode|setTimeCode")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd); // TODO: unsupported by ovstage (time code)

        Stage stage(test::makeTestContext(backend));

        SUBCASE("getTimeCode")
        {
            auto [startTimeCode, endTimeCode, timeCodesPerSecond] = stage.getTimeCode();
            CHECK_EQ(startTimeCode, 0.0);
            CHECK_EQ(endTimeCode, 1000000.0);
            CHECK_EQ(timeCodesPerSecond, 60.0);
        }

        SUBCASE("setTimeCode(startTimeCode)")
        {
            stage.setTimeCode(10.0, std::nullopt, std::nullopt);
            auto [startTimeCode, endTimeCode, timeCodesPerSecond] = stage.getTimeCode();
            CHECK_EQ(startTimeCode, 10.0);
            CHECK_EQ(endTimeCode, 1000000.0);
            CHECK_EQ(timeCodesPerSecond, 60.0);
        }

        SUBCASE("setTimeCode(endTimeCode)")
        {
            stage.setTimeCode(std::nullopt, 200.0, std::nullopt);
            auto [startTimeCode, endTimeCode, timeCodesPerSecond] = stage.getTimeCode();
            CHECK_EQ(startTimeCode, 0.0);
            CHECK_EQ(endTimeCode, 200.0);
            CHECK_EQ(timeCodesPerSecond, 60.0);
        }

        SUBCASE("setTimeCode(timeCodesPerSecond)")
        {
            stage.setTimeCode(std::nullopt, std::nullopt, 30.0);
            auto [startTimeCode, endTimeCode, timeCodesPerSecond] = stage.getTimeCode();
            CHECK_EQ(startTimeCode, 0.0);
            CHECK_EQ(endTimeCode, 1000000.0);
            CHECK_EQ(timeCodesPerSecond, 30.0);
        }

        SUBCASE("setTimeCode(startTimeCode, endTimeCode, timeCodesPerSecond)")
        {
            stage.setTimeCode(20.0, 300.0, 40.0);
            auto [startTimeCode, endTimeCode, timeCodesPerSecond] = stage.getTimeCode();
            CHECK_EQ(startTimeCode, 20.0);
            CHECK_EQ(endTimeCode, 300.0);
            CHECK_EQ(timeCodesPerSecond, 40.0);
        }

        SUBCASE("ovstage")
        {
            Stage ovStage(test::makeTestContext(test::Backend::eOvStage));
            CHECK(test::getThrownCode([&] { ovStage.getTimeCode(); }) == interfaces::StatusCode::eNotSupported);
            CHECK(test::getThrownCode([&] { ovStage.setTimeCode(1.0); }) == interfaces::StatusCode::eNotSupported);
            REQUIRE_NOTHROW(ovStage.closeStage());
        }

        REQUIRE_NOTHROW(stage.closeStage());
    }

    TEST_CASE("Stage::generateStringRepresentation")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd, test::Backend::eOvStage);
        CAPTURE(test::getBackendName(backend));

        Stage stage(test::makeTestContext(backend));

        SUBCASE("Empty stage")
        {
            CHECK_EQ(stage.generateStringRepresentation("tree"), "/ ()");
            CHECK_EQ(stage.generateStringRepresentation("list"), "");
        }

        SUBCASE("Populated stage")
        {
            stage.definePrim("/World/A", "Xform");
            stage.definePrim("/World/A/Cube", "Cube");
            stage.definePrim("/World/B", "Scope");

            CHECK_EQ(stage.generateStringRepresentation(), stage.generateStringRepresentation("tree"));
            CHECK_EQ(stage.generateStringRepresentation("tree"),
                     "/ ()\n"
                     "├─ World ()\n"
                     "│  ├─ A (Xform)\n"
                     "│  │  ├─ Cube (Cube)\n"
                     "│  ├─ B (Scope)");
            CHECK_EQ(stage.generateStringRepresentation("list"),
                     "/World ()\n"
                     "/World/A (Xform)\n"
                     "/World/A/Cube (Cube)\n"
                     "/World/B (Scope)");
        }

        SUBCASE("Invalid mode")
        {
            CHECK_THROWS_AS(stage.generateStringRepresentation("invalid"), std::invalid_argument);
        }

        REQUIRE_NOTHROW(stage.closeStage());
    }
}
