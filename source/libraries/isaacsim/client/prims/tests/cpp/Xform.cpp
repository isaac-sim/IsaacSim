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
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

using namespace isaacsim::client::prims;
using isaacsim::client::stage::Stage;

TEST_SUITE("Xform")
{

    TEST_CASE("Xform::define")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        SUBCASE("non-existing paths are defined as Xform prims")
        {
            Xform prim = Xform::define(context, std::vector<std::string>{ "/World/A", "/World/B" });
            CHECK_EQ(prim.size(), 2u);
            CHECK_EQ(prim.paths(), (std::vector<std::string>{ "/World/A", "/World/B" }));
            CHECK_EQ(prim.getTypeName(), (std::vector<std::string>{ "Xform", "Xform" }));
            CHECK_EQ(prim.isA("Xform").flatten().get<std::vector<bool>>(), (std::vector<bool>{ true, true }));
        }

        SUBCASE("existing paths throw")
        {
            stage.definePrim("/World/Existing", "Xform");
            CHECK_THROWS_AS(Xform::define(context, "/World/Existing"), std::runtime_error);
            // A mix of existing and non-existing paths throws without defining any prim
            CHECK_THROWS_AS(Xform::define(context, std::vector<std::string>{ "/World/Existing", "/World/New" }),
                            std::runtime_error);
            CHECK_THROWS_AS(Xform(context, "/World/New"), std::runtime_error);
        }

        stage.closeStage();
    }

    TEST_CASE("Xform::Xform (non-existing throws)")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        CHECK_THROWS_AS(Xform(context, "/World/Missing"), std::runtime_error);
        CHECK_THROWS_AS(
            Xform(context, std::vector<std::string>{ "/World/Missing0", "/World/Missing1" }), std::runtime_error);

        stage.closeStage();
    }

    TEST_CASE("Xform::Xform (ovstage)")
    {
        const auto context = test::makeTestContext(test::Backend::eOvStage);
        Stage stage(context);
        stage.definePrim("/World/Xform", "Xform");
        stage.definePrim("/World/Camera", "Camera");

        // Schema inheritance is resolved, so any Xformable is wrapped
        Xform prim(context, std::vector<std::string>{ "/World/Xform", "/World/Camera" });
        CHECK_EQ(prim.paths(), (std::vector<std::string>{ "/World/Xform", "/World/Camera" }));
        CHECK_EQ(prim.getTypeName(), (std::vector<std::string>{ "Xform", "Camera" }));
        CHECK_THROWS_AS(Xform(context, "/World/Missing"), std::runtime_error);

        // Poses of wrapped prims are read through the context
        const auto [positions, orientations] = prim.getWorldPoses();
        CHECK_EQ(positions.get<std::vector<std::vector<double>>>(),
                 (std::vector<std::vector<double>>{ { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 0.0 } }));
        CHECK_EQ(orientations.get<std::vector<std::vector<double>>>(),
                 (std::vector<std::vector<double>>{ { 0.0, 0.0, 0.0, 1.0 }, { 0.0, 0.0, 0.0, 1.0 } }));

        // The backend cannot reset the transform operation order, which defining an Xform requires
        CHECK(test::getThrownCode([&] { Xform::define(context, "/World/Defined"); }) ==
              interfaces::StatusCode::eNotSupported);

        stage.closeStage();
    }

    TEST_CASE("Xform::Xform (wrap existing)")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        stage.definePrim("/World/X0", "Xform");
        stage.definePrim("/World/X1", "Xform");

        SUBCASE("explicit paths")
        {
            Xform prim(context, std::vector<std::string>{ "/World/X0", "/World/X1" });
            CHECK_EQ(prim.size(), 2u);
            CHECK_EQ(prim.paths(), (std::vector<std::string>{ "/World/X0", "/World/X1" }));
            CHECK_EQ(prim.isA("Xform").flatten().get<std::vector<bool>>(), (std::vector<bool>{ true, true }));
        }

        SUBCASE("regex")
        {
            Xform prim(context, "/World/X.*");
            CHECK_EQ(prim.size(), 2u);
            CHECK_EQ(prim.getTypeName(), (std::vector<std::string>{ "Xform", "Xform" }));
        }

        stage.closeStage();
    }

    TEST_CASE("Xform::Xform (non-Xform throws)")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd, test::Backend::eOvStage);
        CAPTURE(test::getBackendName(backend));

        const auto context = test::makeTestContext(backend);
        Stage stage(context);

        stage.definePrim("/World/Scope", "Scope");

        CHECK_THROWS_AS(Xform(context, "/World/Scope"), std::runtime_error);
        // A mix that includes a non-Xformable existing prim also throws
        stage.definePrim("/World/Xform", "Xform");
        CHECK_THROWS_AS(Xform(context, std::vector<std::string>{ "/World/Xform", "/World/Scope" }), std::runtime_error);
        CHECK_EQ(Xform::areOfType(context, std::vector<std::string>{ "/World/Xform", "/World/Scope" })
                     .flatten()
                     .get<std::vector<bool>>(),
                 (std::vector<bool>{ true, false }));

        stage.closeStage();
    }

    TEST_CASE("Xform::Xform (null context throws)")
    {
        const std::shared_ptr<interfaces::IContext> missing;
        CHECK_THROWS_AS(Xform(missing, "/World"), std::invalid_argument);
        CHECK_THROWS_AS(Xform::define(missing, "/World"), std::invalid_argument);
        CHECK_THROWS_AS(Xform::areOfType(missing, "/World"), std::invalid_argument);
    }

    TEST_CASE("Xform pose methods - rotation format")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);

        // A unit quaternion whose four components are distinct and non-zero, so that a wrong
        // component permutation cannot coincide with the expected result.
        const std::vector<double> expectedXyzw{ 0.2, -0.4, 0.8, 0.4 };
        const std::vector<double> expectedWxyz{ 0.4, 0.2, -0.4, 0.8 };
        const array::Array orientationsXyzw(std::vector<std::vector<double>>{ expectedXyzw });
        const array::Array orientationsWxyz(std::vector<std::vector<double>>{ expectedWxyz });

        auto checkRow = [](const array::Array& orientations, const std::vector<double>& expected)
        {
            const auto rows = orientations.get<std::vector<std::vector<double>>>();
            REQUIRE_EQ(rows.size(), 1u);
            REQUIRE_EQ(rows[0].size(), 4u);
            for (size_t i = 0; i < expected.size(); ++i)
            {
                CHECK_UNARY(rows[0][i] == doctest::Approx(expected[i]));
            }
        };

        SUBCASE("world poses")
        {
            Xform prim = Xform::define(context, "/World/A");
            // The default is xyzw, so an omitted argument matches an explicit one.
            prim.setWorldPoses(std::nullopt, orientationsXyzw);
            checkRow(std::get<1>(prim.getWorldPoses()), expectedXyzw);
            checkRow(std::get<1>(prim.getWorldPoses(std::nullopt, "xyzw")), expectedXyzw);
            // Reading the same pose as wxyz reorders the components.
            checkRow(std::get<1>(prim.getWorldPoses(std::nullopt, "wxyz")), expectedWxyz);
            // Writing as wxyz round-trips, and agrees with an xyzw read of the same pose.
            prim.setWorldPoses(std::nullopt, orientationsWxyz, std::nullopt, "wxyz");
            checkRow(std::get<1>(prim.getWorldPoses(std::nullopt, "wxyz")), expectedWxyz);
            checkRow(std::get<1>(prim.getWorldPoses()), expectedXyzw);
        }

        SUBCASE("local poses")
        {
            Xform prim = Xform::define(context, "/World/B");
            prim.setLocalPoses(std::nullopt, orientationsXyzw);
            checkRow(std::get<1>(prim.getLocalPoses()), expectedXyzw);
            checkRow(std::get<1>(prim.getLocalPoses(std::nullopt, "xyzw")), expectedXyzw);
            checkRow(std::get<1>(prim.getLocalPoses(std::nullopt, "wxyz")), expectedWxyz);
            prim.setLocalPoses(std::nullopt, orientationsWxyz, std::nullopt, "wxyz");
            checkRow(std::get<1>(prim.getLocalPoses(std::nullopt, "wxyz")), expectedWxyz);
            checkRow(std::get<1>(prim.getLocalPoses()), expectedXyzw);
        }

        SUBCASE("unsupported formats are rejected")
        {
            Xform prim = Xform::define(context, "/World/C");
            for (const char* rotationFormat : { "XYZW", "wxzy", "" })
            {
                CHECK_THROWS_AS(prim.getWorldPoses(std::nullopt, rotationFormat), std::invalid_argument);
                CHECK_THROWS_AS(prim.getLocalPoses(std::nullopt, rotationFormat), std::invalid_argument);
                CHECK_THROWS_AS(prim.setWorldPoses(std::nullopt, orientationsXyzw, std::nullopt, rotationFormat),
                                std::invalid_argument);
                CHECK_THROWS_AS(prim.setLocalPoses(std::nullopt, orientationsXyzw, std::nullopt, rotationFormat),
                                std::invalid_argument);
            }
        }

        stage.closeStage();
    }

    TEST_CASE("Xform::bindMaterials|getBoundMaterials")
    {
        auto backend = GENERATE(test::Backend::eOpenUsd, test::Backend::eOvStage);
        CAPTURE(test::getBackendName(backend));

        const auto context = test::makeTestContext(backend);
        Stage stage(context);
        for (const char* path : { "/World/A", "/World/B", "/World/C" })
        {
            stage.definePrim(path, "Xform");
        }
        for (const char* path : { "/World/Looks/Red", "/World/Looks/Green", "/World/Looks/Blue" })
        {
            stage.definePrim(path, "Material");
        }
        Xform prims(context, std::vector<std::string>{ "/World/A", "/World/B", "/World/C" });
        const std::vector<std::string> unbound{ "", "", "" };

        SUBCASE("unbound prims have no materials")
        {
            CHECK_EQ(prims.getBoundMaterials(), unbound);
            CHECK_EQ(prims.getBoundMaterials("physics"), unbound);
        }

        SUBCASE("one material is broadcast")
        {
            prims.bindMaterials(Prim(context, "/World/Looks/Red"));
            CHECK_EQ(prims.hasApi("MaterialBindingAPI").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ true, true, true }));
            CHECK_EQ(prims.getRelationshipTargets("material:binding"),
                     (std::vector<std::vector<std::string>>(3, { "/World/Looks/Red" })));
            CHECK_EQ(prims.getBoundMaterials(), (std::vector<std::string>(3, "/World/Looks/Red")));
            // Purposes are bound independently
            CHECK_EQ(prims.getBoundMaterials("physics"), unbound);
        }

        SUBCASE("one material per prim")
        {
            const std::vector<std::string> materials{ "/World/Looks/Red", "/World/Looks/Green", "/World/Looks/Blue" };
            prims.bindMaterials(Prim(context, materials), "physics");
            CHECK_EQ(prims.getRelationshipTargets("material:binding:physics"),
                     (std::vector<std::vector<std::string>>{ { materials[0] }, { materials[1] }, { materials[2] } }));
            CHECK_EQ(prims.getBoundMaterials("physics"), materials);
            CHECK_EQ(prims.getBoundMaterials(), unbound);
        }

        SUBCASE("indices select the prims to bind")
        {
            const auto indices = array::Array(std::vector<int64_t>{ 2, 0 });
            prims.bindMaterials(Prim(context, std::vector<std::string>{ "/World/Looks/Blue", "/World/Looks/Red" }),
                                "all", std::nullopt, indices);
            CHECK_EQ(
                prims.getBoundMaterials(), (std::vector<std::string>{ "/World/Looks/Red", "", "/World/Looks/Blue" }));
            CHECK_EQ(prims.getBoundMaterials("all", indices),
                     (std::vector<std::string>{ "/World/Looks/Blue", "/World/Looks/Red" }));
            CHECK_EQ(prims.hasApi("MaterialBindingAPI").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ true, false, true }));
        }

        SUBCASE("binding strength")
        {
            const auto strengths = [&prims](const std::string& relationship,
                                            const std::optional<array::Array>& indices = std::nullopt) {
                return std::get<std::vector<std::string>>(
                    prims.getPropertyMetadata(relationship, "bindMaterialAs", indices));
            };
            // One flag applies to every selected prim
            prims.bindMaterials(Prim(context, "/World/Looks/Red"), "all", array::Array(std::vector<bool>{ false }));
            CHECK_EQ(strengths("material:binding"), (std::vector<std::string>(3, "strongerThanDescendants")));
            // One flag per selected prim
            const auto indices = array::Array(std::vector<int64_t>{ 2, 0 });
            prims.bindMaterials(Prim(context, "/World/Looks/Green"), "physics",
                                array::Array(std::vector<bool>{ true, false }).reshape({ 2, 1 }), indices);
            CHECK_EQ(strengths("material:binding:physics", indices),
                     (std::vector<std::string>{ "weakerThanDescendants", "strongerThanDescendants" }));
            // Rebinding without flags leaves the strength unchanged
            prims.bindMaterials(Prim(context, "/World/Looks/Blue"));
            CHECK_EQ(prims.getBoundMaterials(), (std::vector<std::string>(3, "/World/Looks/Blue")));
            CHECK_EQ(strengths("material:binding"), (std::vector<std::string>(3, "strongerThanDescendants")));
        }

        SUBCASE("rebinding replaces the material")
        {
            prims.bindMaterials(Prim(context, "/World/Looks/Red"));
            prims.bindMaterials(Prim(context, "/World/Looks/Green"));
            CHECK_EQ(prims.getBoundMaterials(), (std::vector<std::string>(3, "/World/Looks/Green")));
        }

        SUBCASE("an empty selection binds nothing")
        {
            prims.bindMaterials(
                Prim(context, "/World/Looks/Red"), "all", std::nullopt, array::Array(std::vector<int64_t>{}));
            CHECK_EQ(prims.getBoundMaterials(), unbound);
        }

        SUBCASE("invalid arguments throw without authoring")
        {
            const Prim material(context, "/World/Looks/Red");
            for (const char* purpose : { "", "All", "preview", "full" })
            {
                CHECK_THROWS_AS(prims.bindMaterials(material, purpose), std::invalid_argument);
                CHECK_THROWS_AS(prims.getBoundMaterials(purpose), std::invalid_argument);
            }
            // Neither one material nor one per selected prim
            CHECK_THROWS_AS(
                prims.bindMaterials(Prim(context, std::vector<std::string>{ "/World/Looks/Red", "/World/Looks/Green" })),
                std::invalid_argument);
            // Binding strength flags that are not boolean (such as indices passed positionally), or neither one flag
            // nor one per selected prim
            CHECK_THROWS_AS(prims.bindMaterials(material, "all", array::Array(std::vector<int64_t>{ 0, 1, 2 })),
                            std::invalid_argument);
            CHECK_THROWS_AS(prims.bindMaterials(material, "all", array::Array(std::vector<bool>{ true, false })),
                            std::invalid_argument);
            CHECK_THROWS_AS(prims.bindMaterials(material, "all",
                                                array::Array(std::vector<bool>{ true, false, true }).reshape({ 1, 3 })),
                            std::invalid_argument);
            // Out-of-range indices
            CHECK_THROWS_AS(prims.bindMaterials(material, "all", std::nullopt, array::Array(std::vector<int64_t>{ 7 })),
                            std::out_of_range);
            // Not a USD Material
            CHECK_THROWS_AS(prims.bindMaterials(Prim(context, "/World/A")), std::invalid_argument);
            CHECK_THROWS_AS(prims.bindMaterials(Prim(context, std::vector<std::string>{ "/World/Looks/Red", "/World/B",
                                                                                        "/World/Looks/Blue" })),
                            std::invalid_argument);
            CHECK_EQ(prims.hasApi("MaterialBindingAPI").flatten().get<std::vector<bool>>(),
                     (std::vector<bool>{ false, false, false }));
            CHECK_EQ(prims.getBoundMaterials(), unbound);
        }

        stage.closeStage();
    }

    TEST_CASE("Xform poses compose through the hierarchy")
    {
        const auto backend = GENERATE(test::Backend::eOpenUsd, test::Backend::eOvStage);
        CAPTURE(test::getBackendName(backend));
        const auto context = test::makeTestContext(backend);
        Stage stage(context);
        // A Scope passes its parent's transform through; prims defined on OVStage have no stored transform yet.
        stage.definePrim("/World", "Xform");
        stage.definePrim("/World/Scope", "Scope");
        stage.definePrim("/World/Scope/A", "Xform");
        stage.definePrim("/World/Scope/A/B", "Xform");
        if (backend == test::Backend::eOpenUsd)
        {
            Xform(context, std::vector<std::string>{ "/World", "/World/Scope/A", "/World/Scope/A/B" })
                .resetXformOpProperties();
        }
        auto rows = [](const array::Array& values) { return values.get<std::vector<std::vector<double>>>(); };
        auto checkRow = [](const std::vector<double>& actual, const std::vector<double>& expected)
        {
            REQUIRE(actual.size() == expected.size());
            for (size_t i = 0; i < expected.size(); ++i)
            {
                CHECK(actual[i] == doctest::Approx(expected[i]));
            }
        };
        const double s = std::sqrt(0.5);

        // /World turns a quarter about Z, and A is scaled by 2, so B's local (1, 0, 0) is (0, 2, 0) from A
        Xform world(context, "/World");
        world.setLocalPoses(
            array::Array(std::vector<double>{ 1.0, 0.0, 0.0 }), array::Array(std::vector<double>{ 0.0, 0.0, s, s }));
        Xform a(context, "/World/Scope/A");
        a.setLocalPoses(array::Array(std::vector<double>{ 1.0, 0.0, 0.0 }));
        a.setLocalScales(array::Array(std::vector<double>{ 2.0, 2.0, 2.0 }));
        Xform b(context, "/World/Scope/A/B");
        b.setLocalPoses(array::Array(std::vector<double>{ 1.0, 0.0, 0.0 }));

        Xform both(context, std::vector<std::string>{ "/World/Scope/A", "/World/Scope/A/B" });
        auto [positions, orientations] = both.getWorldPoses();
        checkRow(rows(positions)[0], { 1.0, 1.0, 0.0 });
        checkRow(rows(positions)[1], { 1.0, 3.0, 0.0 });
        checkRow(rows(orientations)[1], { 0.0, 0.0, s, s });
        checkRow(rows(a.getLocalScales())[0], { 2.0, 2.0, 2.0 });

        // A prim and its descendant both reach their given world positions, keeping their orientations and scales
        both.setWorldPoses(array::Array(std::vector<std::vector<double>>{ { 0.0, 0.0, 5.0 }, { 0.0, 0.0, 10.0 } }));
        std::tie(positions, orientations) = both.getWorldPoses();
        checkRow(rows(positions)[0], { 0.0, 0.0, 5.0 });
        checkRow(rows(positions)[1], { 0.0, 0.0, 10.0 });
        checkRow(rows(orientations)[0], { 0.0, 0.0, s, s });
        checkRow(rows(a.getLocalScales())[0], { 2.0, 2.0, 2.0 });
        auto [translations, localOrientations] = b.getLocalPoses();
        checkRow(rows(translations)[0], { 0.0, 0.0, 2.5 });
        checkRow(rows(localOrientations)[0], { 0.0, 0.0, 0.0, 1.0 });

        // A world orientation is reached through the rotated parent
        b.setWorldPoses(std::nullopt, array::Array(std::vector<double>{ 0.0, 0.0, 0.0, 1.0 }));
        std::tie(positions, orientations) = b.getWorldPoses();
        checkRow(rows(positions)[0], { 0.0, 0.0, 10.0 });
        checkRow(rows(orientations)[0], { 0.0, 0.0, 0.0, 1.0 });
        std::tie(translations, localOrientations) = b.getLocalPoses();
        checkRow(rows(localOrientations)[0], { 0.0, 0.0, -s, s });

        // Values that are neither one row nor one row per prim are refused
        CHECK_THROWS_AS(
            both.setWorldPoses(array::Array(std::vector<double>{ 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0 })),
            std::invalid_argument);

        stage.closeStage();
    }

    TEST_CASE("Xform world poses of a prim that resets the transform stack")
    {
        const auto context = test::makeTestContext();
        Stage stage(context);
        Xform parent = Xform::define(context, "/World");
        Xform child = Xform::define(context, "/World/Child");
        parent.setLocalPoses(array::Array(std::vector<double>{ 1.0, 2.0, 3.0 }));
        child.setAttributeValues(
            "xformOpOrder", std::vector<std::vector<std::string>>{
                                { "!resetXformStack!", "xformOp:translate", "xformOp:orient", "xformOp:scale" } });

        // The child ignores its parent's transform, so its world pose is its local one
        child.setWorldPoses(array::Array(std::vector<double>{ 7.0, 0.0, 0.0 }));
        const auto translations = std::get<0>(child.getLocalPoses()).get<std::vector<std::vector<double>>>();
        CHECK(translations[0][0] == doctest::Approx(7.0));
        CHECK(translations[0][1] == doctest::Approx(0.0));
        const auto positions = std::get<0>(child.getWorldPoses()).get<std::vector<std::vector<double>>>();
        CHECK(positions[0][0] == doctest::Approx(7.0));
        CHECK(positions[0][2] == doctest::Approx(0.0));

        stage.closeStage();
    }

    TEST_CASE("Xform world poses with scaled parents, mirrored prims and resets between selected prims")
    {
        const auto backend = GENERATE(test::Backend::eOpenUsd, test::Backend::eOvStage);
        CAPTURE(test::getBackendName(backend));
        const auto context = test::makeTestContext(backend);
        Stage stage(context);
        // /A is scaled non-uniformly, so B, rotated under it, has a sheared world transform. R resets the transform
        // stack between /A and its descendant C. M mirrors.
        const std::vector<std::string> paths{ "/A", "/A/B", "/A/R", "/A/R/C", "/M" };
        for (const auto& path : paths)
        {
            stage.definePrim(path, "Xform");
        }
        if (backend == test::Backend::eOpenUsd)
        {
            Xform(context, paths).resetXformOpProperties();
            Xform(context, "/A/R")
                .setAttributeValues(
                    "xformOpOrder", std::vector<std::vector<std::string>>{ { "!resetXformStack!", "xformOp:translate",
                                                                             "xformOp:orient", "xformOp:scale" } });
        }
        else
        {
            interfaces::Values reset{ array::Array(std::vector<bool>{ true }) };
            reset.setTypeName("bool");
            const auto data = std::dynamic_pointer_cast<interfaces::IData>(context);
            REQUIRE_UNARY(data != nullptr);
            REQUIRE_UNARY(data->write(interfaces::Query("/A/R"), "omni:resetXformStack", reset).hasValue());
        }
        auto rows = [](const array::Array& values) { return values.get<std::vector<std::vector<double>>>(); };
        auto checkRow = [](const std::vector<double>& actual, const std::vector<double>& expected)
        {
            REQUIRE(actual.size() == expected.size());
            for (size_t i = 0; i < expected.size(); ++i)
            {
                CHECK(actual[i] == doctest::Approx(expected[i]));
            }
        };
        // Quaternions are equal up to sign
        auto checkOrientation = [](const std::vector<double>& actual, const std::vector<double>& expected)
        {
            double dot = 0.0;
            for (size_t i = 0; i < 4; ++i)
            {
                dot += actual[i] * expected[i];
            }
            CHECK(std::abs(dot) == doctest::Approx(1.0));
        };
        const double c = std::cos(0.39269908169872414); // half of 45 degrees
        const double s = std::sin(0.39269908169872414);
        const std::vector<double> turnY{ 0.0, s, 0.0, c };

        Xform a(context, "/A");
        a.setLocalPoses(array::Array(std::vector<double>{ 10.0, 0.0, 0.0 }));
        a.setLocalScales(array::Array(std::vector<double>{ 2.0, 1.0, 0.5 }));
        Xform b(context, "/A/B");
        b.setLocalPoses(array::Array(std::vector<double>{ 1.0, 0.0, 0.0 }), array::Array(turnY));
        Xform r(context, "/A/R");
        r.setLocalPoses(array::Array(std::vector<double>{ 0.0, 5.0, 0.0 }));
        Xform m(context, "/M");
        m.setLocalScales(array::Array(std::vector<double>{ -1.0, -2.0, -3.0 }));

        // Moving B keeps its local rotation and scale, although its world transform is sheared
        b.setWorldPoses(array::Array(std::vector<double>{ 4.0, 5.0, 6.0 }));
        checkRow(rows(std::get<0>(b.getWorldPoses()))[0], { 4.0, 5.0, 6.0 });
        checkOrientation(rows(std::get<1>(b.getLocalPoses()))[0], turnY);
        checkRow(rows(b.getLocalScales())[0], { 1.0, 1.0, 1.0 });

        // C is under R, which resets the stack, so moving /A along with C does not move C
        Xform both(context, std::vector<std::string>{ "/A", "/A/R/C" });
        both.setWorldPoses(array::Array(std::vector<std::vector<double>>{ { 20.0, 0.0, 0.0 }, { 7.0, 7.0, 7.0 } }));
        const auto positions = rows(std::get<0>(both.getWorldPoses()));
        checkRow(positions[0], { 20.0, 0.0, 0.0 });
        checkRow(positions[1], { 7.0, 7.0, 7.0 });
        checkRow(rows(std::get<0>(Xform(context, "/A/R/C").getLocalPoses()))[0], { 7.0, 2.0, 7.0 });

        // A mirrored prim keeps its scale and world orientation when it is moved
        const auto mirroredBefore = rows(std::get<1>(m.getWorldPoses()))[0];
        m.setWorldPoses(array::Array(std::vector<double>{ 1.0, 2.0, 3.0 }));
        checkRow(rows(m.getLocalScales())[0], { -1.0, -2.0, -3.0 });
        checkOrientation(rows(std::get<1>(m.getWorldPoses()))[0], mirroredBefore);
        checkRow(rows(std::get<0>(m.getWorldPoses()))[0], { 1.0, 2.0, 3.0 });

        stage.closeStage();
    }

    TEST_CASE("Xform world poses through resetting ancestors, of mirrored prims, and under singular parents")
    {
        const auto backend = GENERATE(test::Backend::eOpenUsd, test::Backend::eOvStage);
        CAPTURE(test::getBackendName(backend));
        const auto context = test::makeTestContext(backend);
        const auto data = std::dynamic_pointer_cast<interfaces::IData>(context);
        REQUIRE_UNARY(data != nullptr);
        Stage stage(context);
        // P turns a quarter about Z. Q, under P, resets the transform stack; I sits between Q and the leaf D. M is a
        // mirrored child of P. Z is singular.
        const std::vector<std::string> paths{ "/P", "/P/Q", "/P/Q/I", "/P/Q/I/D", "/P/M", "/Z", "/Z/K" };
        for (const auto& path : paths)
        {
            stage.definePrim(path, "Xform");
        }
        if (backend == test::Backend::eOpenUsd)
        {
            Xform(context, paths).resetXformOpProperties();
            Xform(context, "/P/Q")
                .setAttributeValues(
                    "xformOpOrder", std::vector<std::vector<std::string>>{ { "!resetXformStack!", "xformOp:translate",
                                                                             "xformOp:orient", "xformOp:scale" } });
        }
        else
        {
            interfaces::Values reset{ array::Array(std::vector<bool>{ true }) };
            reset.setTypeName("bool");
            REQUIRE_UNARY(data->write(interfaces::Query("/P/Q"), "omni:resetXformStack", reset).hasValue());
        }
        auto rows = [](const array::Array& values) { return values.get<std::vector<std::vector<double>>>(); };
        auto checkRow = [](const std::vector<double>& actual, const std::vector<double>& expected)
        {
            REQUIRE(actual.size() == expected.size());
            for (size_t i = 0; i < expected.size(); ++i)
            {
                CHECK(actual[i] == doctest::Approx(expected[i]));
            }
        };
        auto checkOrientation = [](const std::vector<double>& actual, const std::vector<double>& expected)
        {
            double dot = 0.0;
            for (size_t i = 0; i < 4; ++i)
            {
                dot += actual[i] * expected[i];
            }
            CHECK(std::abs(dot) == doctest::Approx(1.0));
        };
        auto localMatrix = [&](const std::string& path)
        {
            const auto values = isaacsim::client::utils::take(data->read(interfaces::Query(path), "omni:xform"));
            return std::get<array::Array>(values.getStorage()).flatten().get<std::vector<double>>();
        };
        const double s = std::sqrt(0.5);
        const std::vector<double> quarterTurn{ 0.0, 0.0, s, s };
        Xform(context, "/P").setLocalPoses(array::Array(std::vector<double>{ 1.0, 0.0, 0.0 }), array::Array(quarterTurn));
        Xform(context, "/P/Q").setLocalPoses(array::Array(std::vector<double>{ 0.0, 3.0, 0.0 }));
        Xform(context, "/P/Q/I").setLocalPoses(array::Array(std::vector<double>{ 0.0, 0.0, 1.0 }), array::Array(quarterTurn));
        Xform(context, "/P/Q/I/D").setLocalScales(array::Array(std::vector<double>{ 1.0, 2.0, 3.0 }));

        // Moving P does not move D, which an intermediate reset between them detaches; D reaches its position, and
        // only its local translation changes, bit for bit.
        const auto before = localMatrix("/P/Q/I/D");
        Xform pd(context, std::vector<std::string>{ "/P", "/P/Q/I/D" });
        pd.setWorldPoses(array::Array(std::vector<std::vector<double>>{ { 5.0, 0.0, 0.0 }, { 2.0, 2.0, 2.0 } }));
        checkRow(rows(std::get<0>(pd.getWorldPoses()))[0], { 5.0, 0.0, 0.0 });
        checkRow(rows(std::get<0>(pd.getWorldPoses()))[1], { 2.0, 2.0, 2.0 });
        const auto after = localMatrix("/P/Q/I/D");
        CHECK(std::vector<double>(after.begin(), after.begin() + 12) ==
              std::vector<double>(before.begin(), before.begin() + 12));

        // A selected ancestor that resets the stack moves its descendant with it, which still reaches its own pose
        Xform qd(context, std::vector<std::string>{ "/P/Q/I/D", "/P/Q" });
        qd.setWorldPoses(array::Array(std::vector<std::vector<double>>{ { 10.0, 0.0, 5.0 }, { 10.0, 0.0, 0.0 } }),
                         array::Array(std::vector<double>{ 0.0, 0.0, 0.0, 1.0 }));
        auto [positions, orientations] = qd.getWorldPoses();
        checkRow(rows(positions)[0], { 10.0, 0.0, 5.0 });
        checkRow(rows(positions)[1], { 10.0, 0.0, 0.0 });
        checkOrientation(rows(orientations)[0], { 0.0, 0.0, 0.0, 1.0 });
        checkRow(rows(Xform(context, "/P/Q/I/D").getLocalScales())[0], { 1.0, 2.0, 3.0 });

        // A mirrored prim under a rotated parent reaches a world orientation and keeps its mirrored scale
        Xform m(context, "/P/M");
        m.setLocalScales(array::Array(std::vector<double>{ -1.0, -2.0, -3.0 }));
        const double c = std::cos(0.39269908169872414);
        const std::vector<double> turnY{ 0.0, std::sin(0.39269908169872414), 0.0, c };
        m.setWorldPoses(std::nullopt, array::Array(turnY));
        checkOrientation(rows(std::get<1>(m.getWorldPoses()))[0], turnY);
        checkRow(rows(m.getLocalScales())[0], { -1.0, -2.0, -3.0 });
        checkRow(rows(std::get<0>(m.getWorldPoses()))[0], { 5.0, 0.0, 0.0 });

        // A singular parent has no inverse to place its child with
        if (backend == test::Backend::eOpenUsd)
        {
            Xform(context, "/Z").setAttributeValues("xformOp:scale", array::Array(std::vector<double>{ 0.0, 1.0, 1.0 }));
        }
        else
        {
            std::vector<double> singular{ 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
            interfaces::Values flat{ array::Array(std::vector<std::vector<double>>{ singular }) };
            flat.setTypeName("matrix4d");
            REQUIRE_UNARY(data->write(interfaces::Query("/Z"), "omni:xform", flat).hasValue());
        }
        CHECK_THROWS_AS(Xform(context, "/Z/K").setWorldPoses(array::Array(std::vector<double>{ 1.0, 0.0, 0.0 })),
                        std::runtime_error);
        // So has a singular selected ancestor to place its descendant relative to.
        CHECK_THROWS_WITH_AS(Xform(context, std::vector<std::string>{ "/Z", "/Z/K" })
                                 .setWorldPoses(array::Array(std::vector<double>{ 1.0, 0.0, 0.0 })),
                             "The world transform of '/Z' is singular", std::runtime_error);

        stage.closeStage();
    }
}
