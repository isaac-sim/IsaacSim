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
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

using namespace isaacsim::usd::ovstage;
namespace array = isaacsim::common::array;

namespace
{

bool hasCanonicalTransformOpsOrder(int64_t stageId, const std::string& path)
{
    auto values = getPrimAttributeValues(stageId, { path }, "xformOpOrder");
    return std::get<std::vector<std::vector<std::string>>>(values)[0] ==
           std::vector<std::string>{ "xformOp:translate", "xformOp:orient", "xformOp:scale" };
}

} // namespace

TEST_SUITE("Xform")
{

    TEST_CASE("getXformLocalScales | setXformLocalScales")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/A", "Xform");
        definePrim(stageId, "/World/B", "Xform");
        definePrim(stageId, "/World/Scope", "Scope");

        auto scales = getXformLocalScales(stageId, { "/World/A", "/World/B" });
        auto scalesVector = scales.get<std::vector<std::vector<double>>>();
        REQUIRE_EQ(scalesVector.size(), 2);
        for (size_t i = 0; i < scalesVector.size(); ++i)
        {
            CHECK_UNARY(scalesVector[i][0] == doctest::Approx(1.0));
            CHECK_UNARY(scalesVector[i][1] == doctest::Approx(1.0));
            CHECK_UNARY(scalesVector[i][2] == doctest::Approx(1.0));
        }

        // Set different scales for each prim
        // resetXformOpProperties(stageId, "/World/A");
        // resetXformOpProperties(stageId, "/World/B");
        setXformLocalScales(stageId, { "/World/A", "/World/B" },
                            array::Array(std::vector<std::vector<double>>{ { 2.0, 3.0, 4.0 }, { 5.0, 6.0, 7.0 } }));
        scales = getXformLocalScales(stageId, { "/World/A", "/World/B" });
        scalesVector = scales.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(scalesVector[0][0] == doctest::Approx(2.0));
        CHECK_UNARY(scalesVector[0][1] == doctest::Approx(3.0));
        CHECK_UNARY(scalesVector[0][2] == doctest::Approx(4.0));
        CHECK_UNARY(scalesVector[1][0] == doctest::Approx(5.0));
        CHECK_UNARY(scalesVector[1][1] == doctest::Approx(6.0));
        CHECK_UNARY(scalesVector[1][2] == doctest::Approx(7.0));

        closeStage(stageId);
    }

    TEST_CASE("getXformLocalPoses | setXformLocalPoses")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/A", "Xform");
        definePrim(stageId, "/World/B", "Xform");

        // Default: identity poses
        auto [translations, orientations] = getXformLocalPoses(stageId, { "/World/A", "/World/B" });
        auto translationsVector = translations.get<std::vector<std::vector<double>>>();
        auto orientationsVector = orientations.get<std::vector<std::vector<double>>>();
        REQUIRE_EQ(translationsVector.size(), 2);
        REQUIRE_EQ(orientationsVector.size(), 2);
        for (size_t i = 0; i < translationsVector.size(); ++i)
        {
            CHECK_UNARY(translationsVector[i][0] == doctest::Approx(0.0));
            CHECK_UNARY(translationsVector[i][1] == doctest::Approx(0.0));
            CHECK_UNARY(translationsVector[i][2] == doctest::Approx(0.0));
            CHECK_UNARY(orientationsVector[i][0] == doctest::Approx(0.0));
            CHECK_UNARY(orientationsVector[i][1] == doctest::Approx(0.0));
            CHECK_UNARY(orientationsVector[i][2] == doctest::Approx(0.0));
            CHECK_UNARY(orientationsVector[i][3] == doctest::Approx(1.0));
        }

        // Set translations for both prims
        // resetXformOpProperties(stageId, "/World/A");
        // resetXformOpProperties(stageId, "/World/B");
        setXformLocalPoses(stageId, { "/World/A", "/World/B" },
                           array::Array(std::vector<std::vector<double>>{ { 1.0, 2.0, 3.0 }, { 4.0, 5.0, 6.0 } }));
        std::tie(translations, orientations) = getXformLocalPoses(stageId, { "/World/A", "/World/B" });
        translationsVector = translations.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(translationsVector[0][0] == doctest::Approx(1.0));
        CHECK_UNARY(translationsVector[0][1] == doctest::Approx(2.0));
        CHECK_UNARY(translationsVector[0][2] == doctest::Approx(3.0));
        CHECK_UNARY(translationsVector[1][0] == doctest::Approx(4.0));
        CHECK_UNARY(translationsVector[1][1] == doctest::Approx(5.0));
        CHECK_UNARY(translationsVector[1][2] == doctest::Approx(6.0));

        // Set orientations only
        setXformLocalPoses(
            stageId, { "/World/A" }, std::nullopt,
            array::Array(std::vector<std::vector<double>>{ { 0.6180884, 0.0165899, 0.6776496, 0.3980986 } }));
        std::tie(translations, orientations) = getXformLocalPoses(stageId, { "/World/A" });
        orientationsVector = orientations.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(std::abs(orientationsVector[0][0]) == doctest::Approx(0.6180884));
        CHECK_UNARY(std::abs(orientationsVector[0][1]) == doctest::Approx(0.0165899));
        CHECK_UNARY(std::abs(orientationsVector[0][2]) == doctest::Approx(0.6776496));
        CHECK_UNARY(std::abs(orientationsVector[0][3]) == doctest::Approx(0.3980986));

        closeStage(stageId);
    }

    TEST_CASE("getXformWorldPoses | setXformWorldPoses - hierarchy and multi-prim")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World", "Xform");
        definePrim(stageId, "/World/A", "Xform");
        definePrim(stageId, "/World/A/B", "Xform");
        definePrim(stageId, "/World/C", "Xform");

        // Place parents
        // resetXformOpProperties(stageId, "/World/A");
        // resetXformOpProperties(stageId, "/World/A/B");
        // resetXformOpProperties(stageId, "/World/C");
        setXformLocalPoses(stageId, { "/World/A" }, array::Array(std::vector<std::vector<double>>{ { 10.0, 0.0, 0.0 } }));
        setXformLocalPoses(
            stageId, { "/World/A/B" }, array::Array(std::vector<std::vector<double>>{ { 5.0, 0.0, 0.0 } }));
        setXformLocalPoses(stageId, { "/World/C" }, array::Array(std::vector<std::vector<double>>{ { 0.0, 7.0, 0.0 } }));

        // World positions: /World/A/B -> (15, 0, 0), /World/C -> (0, 7, 0)
        auto [positions, orientations] = getXformWorldPoses(stageId, { "/World/A/B", "/World/C" });
        auto positionsVector = positions.get<std::vector<std::vector<double>>>();
        REQUIRE_EQ(positionsVector.size(), 2);
        CHECK_UNARY(positionsVector[0][0] == doctest::Approx(15.0));
        CHECK_UNARY(positionsVector[0][1] == doctest::Approx(0.0));
        CHECK_UNARY(positionsVector[1][0] == doctest::Approx(0.0));
        CHECK_UNARY(positionsVector[1][1] == doctest::Approx(7.0));

        // setXformWorldPoses: move /World/A/B to world (20, 0, 0); local should become (10, 0, 0)
        setXformWorldPoses(
            stageId, { "/World/A/B" }, array::Array(std::vector<std::vector<double>>{ { 20.0, 0.0, 0.0 } }));
        std::tie(positions, orientations) = getXformWorldPoses(stageId, { "/World/A/B" });
        positionsVector = positions.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(positionsVector[0][0] == doctest::Approx(20.0));

        auto [localTranslations, localOrientations] = getXformLocalPoses(stageId, { "/World/A/B" });
        auto localTranslationsVector = localTranslations.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(localTranslationsVector[0][0] == doctest::Approx(10.0));

        // setXformWorldPoses orientation: 90-degree rotation around Z
        const double s = std::sqrt(2.0) / 2.0;
        setXformWorldPoses(stageId, { "/World/C" }, std::nullopt,
                           array::Array(std::vector<std::vector<double>>{ { 0.0, 0.0, s, s } }));
        std::tie(positions, orientations) = getXformWorldPoses(stageId, { "/World/C" });
        auto orientationsVector = orientations.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(std::abs(orientationsVector[0][0]) == doctest::Approx(0.0));
        CHECK_UNARY(std::abs(orientationsVector[0][1]) == doctest::Approx(0.0));
        CHECK_UNARY(std::abs(orientationsVector[0][2]) == doctest::Approx(s));
        CHECK_UNARY(std::abs(orientationsVector[0][3]) == doctest::Approx(s));

        // Multi-prim set: move both prims at once
        setXformWorldPoses(stageId, { "/World/A/B", "/World/C" },
                           array::Array(std::vector<std::vector<double>>{ { 1.0, 0.0, 0.0 }, { 2.0, 0.0, 0.0 } }));
        std::tie(positions, orientations) = getXformWorldPoses(stageId, { "/World/A/B", "/World/C" });
        positionsVector = positions.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(positionsVector[0][0] == doctest::Approx(1.0));
        CHECK_UNARY(positionsVector[1][0] == doctest::Approx(2.0));

        // Row count mismatch
        CHECK_THROWS_AS(
            setXformWorldPoses(stageId, { "/World/A/B" },
                               array::Array(std::vector<std::vector<double>>{ { 1.0, 0.0, 0.0 }, { 2.0, 0.0, 0.0 } })),
            std::invalid_argument);

        closeStage(stageId);
    }

    TEST_CASE("setXformResetXformStacks")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World", "Xform");
        definePrim(stageId, "/World/Scope", "Scope");
        definePrim(stageId, "/World/Scope/A", "Xform");
        definePrim(stageId, "/World/Scope/A/B", "Xform");
        definePrim(stageId, "/World/B", "Xform");
        const auto translation = [](double x, double y, double z)
        { return std::vector<double>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1 }; };
        const auto rows = [](const array::Array& matrices) { return matrices.get<std::vector<std::vector<double>>>(); };
        setXformLocalMatrices(stageId, { "/World", "/World/Scope/A", "/World/Scope/A/B" },
                              array::Array(std::vector<std::vector<double>>{ translation(10, 0, 0), translation(1, 2, 3),
                                                                             translation(0, 0, 5) }));

        // Setting the flags writes omni:resetXformStack, so a prim that resets drops its ancestors' transforms.
        setXformResetXformStacks(stageId, { "/World/Scope/A", "/World/B" }, { true, false });
        CHECK_EQ(getXformResetXformStacks(stageId, { "/World/Scope/A", "/World/B" }), std::vector<bool>{ true, false });
        CHECK_EQ(rows(getXformWorldMatrices(stageId, { "/World/Scope/A/B" }))[0], translation(1, 2, 8));
        CHECK_EQ(rows(getXformLocalMatrices(stageId, { "/World/Scope/A" }))[0], translation(1, 2, 3));
        setXformResetXformStacks(stageId, { "/World/Scope/A" }, { false });
        CHECK_EQ(getXformResetXformStacks(stageId, { "/World/Scope/A" }), std::vector<bool>{ false });
        CHECK_EQ(rows(getXformWorldMatrices(stageId, { "/World/Scope/A/B" }))[0], translation(11, 2, 8));

        // Only flags that change are written, each to its own prim: an unchanged prim between two changed ones keeps
        // its flag and does not shift the others.
        setXformResetXformStacks(stageId, { "/World/B" }, { true });
        setXformResetXformStacks(stageId, { "/World/Scope/A/B", "/World/B", "/World/Scope/A" }, { true, true, true });
        CHECK_EQ(getXformResetXformStacks(stageId, { "/World/Scope/A/B", "/World/B", "/World/Scope/A" }),
                 std::vector<bool>{ true, true, true });
        setXformResetXformStacks(stageId, { "/World/Scope/A", "/World/B", "/World/Scope/A/B" }, { false, true, false });
        CHECK_EQ(getXformResetXformStacks(stageId, { "/World/Scope/A", "/World/B", "/World/Scope/A/B" }),
                 std::vector<bool>{ false, true, false });
        setXformResetXformStacks(stageId, { "/World/B" }, { false });

        // A call whose flags all hold already writes nothing, so it publishes no ordinal.
        auto state = WorldState::create(stageId);
        REQUIRE_UNARY(state.hasValue());
        const auto floor = state.getValue()->getWriteFloor().getValue();
        setXformResetXformStacks(stageId, { "/World/B", "/World/Scope" }, { false, false });
        CHECK_EQ(state.getValue()->getWriteFloor().getValue(), floor);
        state.getValue().reset();

        // A prim that is not Xformable can be set not to reset, but not set to reset; every prim is checked before any
        // is changed, and the flags must match the paths. An empty selection writes nothing.
        setXformResetXformStacks(stageId, { "/World/Scope" }, { false });
        CHECK_THROWS_AS(
            setXformResetXformStacks(stageId, { "/World/B", "/World/Scope" }, { true, true }), std::invalid_argument);
        CHECK_EQ(getXformResetXformStacks(stageId, { "/World/B" }), std::vector<bool>{ false });
        CHECK_THROWS_AS(setXformResetXformStacks(stageId, { "/World/B" }, { true, false }), std::invalid_argument);
        CHECK_THROWS_AS(setXformResetXformStacks(stageId, { "/World/B", "/World/Missing" }, { true, false }),
                        isaacsim::common::exceptions::PrimPathError);
        CHECK_EQ(getXformResetXformStacks(stageId, { "/World/B" }), std::vector<bool>{ false });
        setXformResetXformStacks(stageId, {}, {});

        closeStage(stageId);
        CHECK_THROWS_AS(setXformResetXformStacks(stageId, {}, {}), std::invalid_argument);
    }

    TEST_CASE("getXformLocalMatrices | setXformLocalMatrices | getXformWorldMatrices | getXformResetXformStacks")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World", "Xform");
        definePrim(stageId, "/World/Scope", "Scope");
        definePrim(stageId, "/World/Scope/A", "Xform");
        definePrim(stageId, "/World/Scope/A/B", "Xform");
        definePrim(stageId, "/World/Child", "Xform");
        const auto translation = [](double x, double y, double z)
        { return std::vector<double>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1 }; };
        const auto rows = [](const array::Array& matrices) { return matrices.get<std::vector<std::vector<double>>>(); };

        // Without omni:xform a prim's local matrix is the identity.
        auto locals = getXformLocalMatrices(stageId, { "/World/Scope/A" });
        CHECK_EQ(locals.shape().shape(), std::vector<int64_t>{ 1, 16 });
        CHECK_EQ(rows(locals)[0], translation(0, 0, 0));

        // A matrix written is read back as given, and composes with its ancestors' through a Scope.
        setXformLocalMatrices(stageId, { "/World", "/World/Scope/A", "/World/Scope/A/B" },
                              array::Array(std::vector<std::vector<double>>{ translation(10, 0, 0), translation(1, 2, 3),
                                                                             translation(0, 0, 5) }));
        CHECK_EQ(rows(getXformLocalMatrices(stageId, { "/World/Scope/A/B", "/World/Scope/A" })),
                 std::vector<std::vector<double>>{ translation(0, 0, 5), translation(1, 2, 3) });
        const auto worlds = rows(getXformWorldMatrices(stageId, { "/World/Scope", "/World/Scope/A/B", "/World" }));
        CHECK_EQ(worlds[0], translation(10, 0, 0));
        CHECK_EQ(worlds[1], translation(11, 2, 8));
        CHECK_EQ(worlds[2], translation(10, 0, 0));
        // The matrix written is what the pose getters decompose.
        auto [positions, orientations] = getXformLocalPoses(stageId, { "/World/Scope/A" });
        CHECK_EQ(positions.get<std::vector<std::vector<double>>>()[0], std::vector<double>{ 1, 2, 3 });

        // A prim that resets the transform stack drops its ancestors' transforms; a prim without the flag does not.
        CHECK_EQ(
            getXformResetXformStacks(stageId, { "/World/Scope/A", "/World/Scope" }), std::vector<bool>{ false, false });
        REQUIRE_UNARY(createPrimAttribute(stageId, "/World/Scope/A", "omni:resetXformStack", "bool"));
        REQUIRE_EQ(setPrimAttributeValues(stageId, { "/World/Scope/A" }, "omni:resetXformStack",
                                          array::Array(std::vector<uint8_t>{ 1 }, array::Dtype::Bool())),
                   std::vector<bool>{ true });
        CHECK_EQ(
            getXformResetXformStacks(stageId, { "/World/Scope/A", "/World/Scope" }), std::vector<bool>{ true, false });
        CHECK_EQ(rows(getXformWorldMatrices(stageId, { "/World/Scope/A/B" }))[0], translation(1, 2, 8));

        // Rotations compose in the row-vector order: a child moved along x below a parent turned 90 degrees about z
        // ends up along y, and a sheared matrix is stored as given.
        const std::vector<double> quarterTurn{ 0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
        const std::vector<double> sheared{ 1, 0.5, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 2, 0, 0, 1 };
        setXformLocalMatrices(
            stageId, { "/World", "/World/Child", "/World/Scope/A/B" },
            array::Array(std::vector<std::vector<double>>{ quarterTurn, translation(1, 0, 0), sheared }));
        const auto turned = rows(getXformWorldMatrices(stageId, { "/World/Child" }))[0];
        CHECK_UNARY(turned[12] == doctest::Approx(0.0));
        CHECK_UNARY(turned[13] == doctest::Approx(1.0));
        CHECK_EQ(rows(getXformLocalMatrices(stageId, { "/World/Scope/A/B" }))[0], sheared);
        // The pseudo-root has the identity; an empty selection reads no rows and writes nothing.
        CHECK_EQ(rows(getXformWorldMatrices(stageId, { "/" }))[0], translation(0, 0, 0));
        CHECK_EQ(getXformLocalMatrices(stageId, {}).shape().shape(), std::vector<int64_t>{ 0, 16 });
        CHECK_EQ(getXformWorldMatrices(stageId, {}).shape().shape(), std::vector<int64_t>{ 0, 16 });
        CHECK_UNARY(getXformResetXformStacks(stageId, {}).empty());
        setXformLocalMatrices(stageId, {}, array::Array(std::vector<double>{}).reshape(array::Shape({ 0, 16 })));

        // A Scope is not Xformable; a matrix of another shape or a singular one, or a missing prim, is refused, and a
        // refused write leaves every prim's matrix as it was.
        const auto before = rows(getXformLocalMatrices(stageId, { "/World/Scope/A", "/World" }));
        CHECK_THROWS_AS(getXformLocalMatrices(stageId, { "/World/Scope" }), std::invalid_argument);
        CHECK_THROWS_AS(setXformLocalMatrices(stageId, { "/World/Scope" },
                                              array::Array(std::vector<std::vector<double>>{ translation(0, 0, 0) })),
                        std::invalid_argument);
        CHECK_THROWS_AS(setXformLocalMatrices(stageId, { "/World/Scope/A" },
                                              array::Array(std::vector<std::vector<double>>{ { 1, 2, 3 } })),
                        std::invalid_argument);
        CHECK_THROWS_AS(setXformLocalMatrices(stageId, { "/World/Scope/A" }, array::Array(translation(5, 0, 0))),
                        std::invalid_argument);
        CHECK_THROWS_AS(setXformLocalMatrices(stageId, { "/World/Scope/A" },
                                              array::Array(translation(5, 0, 0)).reshape(array::Shape({ 1, 4, 4 }))),
                        std::invalid_argument);
        CHECK_THROWS_AS(setXformLocalMatrices(stageId, { "/World/Scope/A", "/World" },
                                              array::Array(std::vector<std::vector<double>>{ translation(5, 0, 0) })),
                        std::invalid_argument);
        CHECK_THROWS_AS(
            setXformLocalMatrices(
                stageId, { "/World/Scope/A", "/World" },
                array::Array(std::vector<std::vector<double>>{ translation(5, 0, 0), std::vector<double>(16, 0.0) })),
            std::invalid_argument);
        auto nonFinite = translation(5, 0, 0);
        nonFinite[0] = std::nan("");
        auto projective = translation(5, 0, 0);
        projective[3] = 0.5;
        const auto zeroScale = std::vector<double>{ 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
        for (const auto& invalid : { nonFinite, projective, zeroScale })
        {
            CHECK_THROWS_AS(
                setXformLocalMatrices(stageId, { "/World/Scope/A", "/World" },
                                      array::Array(std::vector<std::vector<double>>{ translation(5, 0, 0), invalid })),
                std::invalid_argument);
        }
        // A generic write of omni:xform refuses a non-finite or non-affine matrix too, also among more rows than prims,
        // but stores a singular one.
        for (const auto& invalid : { nonFinite, projective })
        {
            CHECK_THROWS_AS(
                setPrimAttributeValues(stageId, { "/World/Scope/A", "/World" }, "omni:xform",
                                       array::Array(std::vector<std::vector<double>>{ translation(5, 0, 0), invalid })),
                std::invalid_argument);
            CHECK_THROWS_AS(setPrimAttributeValues(stageId, { "/World/Scope/A" }, "omni:xform",
                                                   array::Array(std::vector<std::vector<double>>{
                                                       invalid, translation(5, 0, 0), translation(5, 0, 0) })),
                            std::invalid_argument);
        }
        CHECK_THROWS_AS(setXformLocalMatrices(
                            stageId, { "/World/Scope/A", "/World/Missing" },
                            array::Array(std::vector<std::vector<double>>{ translation(5, 0, 0), translation(5, 0, 0) })),
                        isaacsim::common::exceptions::PrimPathError);
        CHECK_EQ(rows(getXformLocalMatrices(stageId, { "/World/Scope/A", "/World" })), before);
        CHECK_THROWS_AS(
            getXformLocalMatrices(stageId, { "/World/Missing" }), isaacsim::common::exceptions::PrimPathError);
        CHECK_THROWS_AS(
            getXformWorldMatrices(stageId, { "/World/Missing" }), isaacsim::common::exceptions::PrimPathError);
        CHECK_THROWS_AS(
            getXformResetXformStacks(stageId, { "/World/Missing" }), isaacsim::common::exceptions::PrimPathError);

        setPrimAttributeValues(
            stageId, { "/World/Scope/A" }, "omni:xform", array::Array(std::vector<std::vector<double>>{ zeroScale }));
        CHECK_EQ(rows(getXformLocalMatrices(stageId, { "/World/Scope/A" }))[0], zeroScale);

        // An empty selection still needs an open stage.
        closeStage(stageId);
        CHECK_THROWS_AS(getXformLocalMatrices(stageId, {}), std::invalid_argument);
        CHECK_THROWS_AS(getXformWorldMatrices(stageId, {}), std::invalid_argument);
        CHECK_THROWS_AS(getXformResetXformStacks(stageId, {}), std::invalid_argument);
        CHECK_THROWS_AS(
            setXformLocalMatrices(stageId, {}, array::Array(std::vector<double>{}).reshape(array::Shape({ 0, 16 }))),
            std::invalid_argument);
    }

    TEST_CASE("getXformWorldPoses | setXformWorldPoses - a reset transform stack drops ancestors")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World", "Xform");
        definePrim(stageId, "/World/A", "Xform");
        definePrim(stageId, "/World/A/Body", "Xform");
        definePrim(stageId, "/World/A/Body/Child", "Xform");
        setXformLocalPoses(stageId, { "/World/A" }, array::Array(std::vector<std::vector<double>>{ { 10.0, 0.0, 0.0 } }));
        setXformLocalPoses(
            stageId, { "/World/A/Body" }, array::Array(std::vector<std::vector<double>>{ { 1.0, 0.0, 0.0 } }));
        setXformLocalPoses(
            stageId, { "/World/A/Body/Child" }, array::Array(std::vector<std::vector<double>>{ { 0.0, 2.0, 0.0 } }));
        // Physics publishes a body's world pose as its local transform below a reset transform stack.
        REQUIRE_UNARY(createPrimAttribute(stageId, "/World/A/Body", "omni:resetXformStack", "bool"));
        REQUIRE_EQ(setPrimAttributeValues(stageId, { "/World/A/Body" }, "omni:resetXformStack",
                                          array::Array(std::vector<uint8_t>{ 1 }, array::Dtype::Bool())),
                   std::vector<bool>{ true });

        auto [positions, orientations] = getXformWorldPoses(stageId, { "/World/A/Body", "/World/A/Body/Child" });
        auto positionsVector = positions.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(positionsVector[0][0] == doctest::Approx(1.0));
        CHECK_UNARY(positionsVector[1][0] == doctest::Approx(1.0));
        CHECK_UNARY(positionsVector[1][1] == doctest::Approx(2.0));

        // The body's local transform is its world pose, whatever its ancestors' transforms.
        setXformWorldPoses(
            stageId, { "/World/A/Body" }, array::Array(std::vector<std::vector<double>>{ { 5.0, 0.0, 0.0 } }));
        auto [localTranslations, localOrientations] = getXformLocalPoses(stageId, { "/World/A/Body" });
        CHECK_UNARY(localTranslations.get<std::vector<std::vector<double>>>()[0][0] == doctest::Approx(5.0));
        std::tie(positions, orientations) = getXformWorldPoses(stageId, { "/World/A/Body/Child" });
        CHECK_UNARY(positions.get<std::vector<std::vector<double>>>()[0][0] == doctest::Approx(5.0));

        // A nested reset drops the body as well; a world pose written for it becomes its local transform.
        REQUIRE_UNARY(createPrimAttribute(stageId, "/World/A/Body/Child", "omni:resetXformStack", "bool"));
        REQUIRE_EQ(setPrimAttributeValues(stageId, { "/World/A/Body/Child" }, "omni:resetXformStack",
                                          array::Array(std::vector<uint8_t>{ 1 }, array::Dtype::Bool())),
                   std::vector<bool>{ true });
        std::tie(positions, orientations) = getXformWorldPoses(stageId, { "/World/A/Body", "/World/A/Body/Child" });
        positionsVector = positions.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(positionsVector[0][0] == doctest::Approx(5.0));
        CHECK_UNARY(positionsVector[1][0] == doctest::Approx(0.0));
        CHECK_UNARY(positionsVector[1][1] == doctest::Approx(2.0));
        setXformWorldPoses(stageId, { "/World/A/Body", "/World/A/Body/Child" },
                           array::Array(std::vector<std::vector<double>>{ { 6.0, 0.0, 0.0 }, { 0.0, 3.0, 0.0 } }));
        std::tie(positions, orientations) = getXformWorldPoses(stageId, { "/World/A/Body", "/World/A/Body/Child" });
        positionsVector = positions.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(positionsVector[0][0] == doctest::Approx(6.0));
        CHECK_UNARY(positionsVector[1][1] == doctest::Approx(3.0));
        CHECK_UNARY(positionsVector[1][0] == doctest::Approx(0.0));

        closeStage(stageId);
    }

    TEST_CASE("setXformLocalPoses preserves scale across multiple prims")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/A", "Xform");
        definePrim(stageId, "/World/B", "Xform");

        // resetXformOpProperties(stageId, "/World/A");
        // resetXformOpProperties(stageId, "/World/B");
        setXformLocalScales(stageId, { "/World/A", "/World/B" },
                            array::Array(std::vector<std::vector<double>>{ { 2.0, 3.0, 4.0 }, { 5.0, 6.0, 7.0 } }));
        setXformLocalPoses(stageId, { "/World/A", "/World/B" },
                           array::Array(std::vector<std::vector<double>>{ { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 } }));

        auto scales = getXformLocalScales(stageId, { "/World/A", "/World/B" });
        auto scalesVector = scales.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(scalesVector[0][0] == doctest::Approx(2.0));
        CHECK_UNARY(scalesVector[0][1] == doctest::Approx(3.0));
        CHECK_UNARY(scalesVector[0][2] == doctest::Approx(4.0));
        CHECK_UNARY(scalesVector[1][0] == doctest::Approx(5.0));
        CHECK_UNARY(scalesVector[1][1] == doctest::Approx(6.0));
        CHECK_UNARY(scalesVector[1][2] == doctest::Approx(7.0));

        auto [translations, orientations] = getXformLocalPoses(stageId, { "/World/A", "/World/B" });
        auto translationsVector = translations.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(translationsVector[0][0] == doctest::Approx(1.0));
        CHECK_UNARY(translationsVector[1][1] == doctest::Approx(1.0));

        closeStage(stageId);
    }

    TEST_CASE("setXformWorldPoses - Scope ancestor does not corrupt local matrix")
    {
        // Hierarchy: /World (Xform) -> /World/X (Xform, T=(10,0,0)) -> /World/X/Scope (Scope) -> /World/X/Scope/Child
        // (Xform)
        int64_t stageId = createStage();
        definePrim(stageId, "/World", "Xform");
        definePrim(stageId, "/World/X", "Xform");
        definePrim(stageId, "/World/X/Scope", "Scope");
        definePrim(stageId, "/World/X/Scope/Child", "Xform");

        // Give /World/X a known world translation
        // resetXformOpProperties(stageId, "/World/X");
        setXformLocalPoses(stageId, { "/World/X" }, array::Array(std::vector<std::vector<double>>{ { 10.0, 0.0, 0.0 } }));

        // Child starts at its parent's world position (inherits X's transform through Scope)
        auto [positions, orientations] = getXformWorldPoses(stageId, { "/World/X/Scope/Child" });
        auto positionsVector = positions.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(positionsVector[0][0] == doctest::Approx(10.0));
        CHECK_UNARY(positionsVector[0][1] == doctest::Approx(0.0));
        CHECK_UNARY(positionsVector[0][2] == doctest::Approx(0.0));

        // Move Child to world (20, 5, 0): local offset from X should be (10, 5, 0)
        // resetXformOpProperties(stageId, "/World/X/Scope/Child");
        setXformWorldPoses(
            stageId, { "/World/X/Scope/Child" }, array::Array(std::vector<std::vector<double>>{ { 20.0, 5.0, 0.0 } }));

        std::tie(positions, orientations) = getXformWorldPoses(stageId, { "/World/X/Scope/Child" });
        positionsVector = positions.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(positionsVector[0][0] == doctest::Approx(20.0));
        CHECK_UNARY(positionsVector[0][1] == doctest::Approx(5.0));
        CHECK_UNARY(positionsVector[0][2] == doctest::Approx(0.0));

        auto [localTranslations, localOrientations] = getXformLocalPoses(stageId, { "/World/X/Scope/Child" });
        auto localTranslationsVector = localTranslations.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(localTranslationsVector[0][0] == doctest::Approx(10.0));
        CHECK_UNARY(localTranslationsVector[0][1] == doctest::Approx(5.0));
        CHECK_UNARY(localTranslationsVector[0][2] == doctest::Approx(0.0));

        closeStage(stageId);
    }

    TEST_CASE("resetXformOpProperties" * doctest::skip())
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World", "Xform");

        CHECK_UNARY_FALSE(hasCanonicalTransformOpsOrder(stageId, "/World"));
        resetXformOpProperties(stageId, "/World");
        CHECK_UNARY(hasCanonicalTransformOpsOrder(stageId, "/World"));
        resetXformOpProperties(stageId, "/World");
        CHECK_UNARY(hasCanonicalTransformOpsOrder(stageId, "/World"));

        closeStage(stageId);
    }

    TEST_CASE("Non-Xformable prim throws")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/Scope", "Scope");

        // CHECK_THROWS_AS(resetXformOpProperties(stageId, "/World/Scope"), std::invalid_argument);
        CHECK_THROWS_AS(getXformLocalScales(stageId, { "/World/Scope" }), std::invalid_argument);
        CHECK_THROWS_AS(getXformLocalPoses(stageId, { "/World/Scope" }), std::invalid_argument);
        CHECK_THROWS_AS(getXformWorldPoses(stageId, { "/World/Scope" }), std::invalid_argument);
        CHECK_THROWS_AS(setXformLocalScales(stageId, { "/World/Scope" },
                                            array::Array(std::vector<std::vector<double>>{ { 1.0, 0.0, 0.0 } })),
                        std::invalid_argument);
        CHECK_THROWS_AS(setXformLocalPoses(stageId, { "/World/Scope" },
                                           array::Array(std::vector<std::vector<double>>{ { 1.0, 0.0, 0.0 } })),
                        std::invalid_argument);
        CHECK_THROWS_AS(setXformWorldPoses(stageId, { "/World/Scope" },
                                           array::Array(std::vector<std::vector<double>>{ { 1.0, 0.0, 0.0 } })),
                        std::invalid_argument);

        closeStage(stageId);
    }

} // TEST_SUITE("Xform")


TEST_CASE("Transforms honor populated schema ancestry")
{
    const auto stage = importStageFromString("#usda 1.0\ndef OmniNuRecFieldAsset \"Field\" {}\n");
    REQUIRE(stage >= 0);
    REQUIRE(isA(stage, "/Field", "Xformable"));
    setXformLocalPoses(stage, { "/Field" }, array::Array(std::vector<std::vector<double>>{ { 1, 2, 3 } }));
    CHECK(std::get<0>(getXformLocalPoses(stage, { "/Field" })).flatten().get<std::vector<double>>() ==
          std::vector<double>{ 1, 2, 3 });
    CHECK(std::get<0>(getXformWorldPoses(stage, { "/Field" })).flatten().get<std::vector<double>>() ==
          std::vector<double>{ 1, 2, 3 });
    setXformLocalScales(stage, { "/Field" }, array::Array(std::vector<std::vector<double>>{ { 2, 3, 4 } }));
    CHECK(getXformLocalScales(stage, { "/Field" }).flatten().get<std::vector<double>>() == std::vector<double>{ 2, 3, 4 });
    definePrim(stage, "/Scope", "Scope");
    CHECK_THROWS_WITH_AS(getXformLocalPoses(stage, { "/Scope" }), "Prim '/Scope' (type 'Scope') is not Xformable",
                         std::invalid_argument);
    REQUIRE(closeStage(stage));
}
