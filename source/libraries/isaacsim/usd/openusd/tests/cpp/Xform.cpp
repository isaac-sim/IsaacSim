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
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/usd/openusd/Usd.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

using namespace isaacsim::usd::openusd;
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
        resetXformOpProperties(stageId, "/World/A");
        resetXformOpProperties(stageId, "/World/B");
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
        resetXformOpProperties(stageId, "/World/A");
        resetXformOpProperties(stageId, "/World/B");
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
        resetXformOpProperties(stageId, "/World/A");
        resetXformOpProperties(stageId, "/World/A/B");
        resetXformOpProperties(stageId, "/World/C");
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

    TEST_CASE("setXformLocalPoses preserves scale across multiple prims")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/A", "Xform");
        definePrim(stageId, "/World/B", "Xform");

        resetXformOpProperties(stageId, "/World/A");
        resetXformOpProperties(stageId, "/World/B");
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
        resetXformOpProperties(stageId, "/World/X");
        setXformLocalPoses(stageId, { "/World/X" }, array::Array(std::vector<std::vector<double>>{ { 10.0, 0.0, 0.0 } }));

        // Child starts at its parent's world position (inherits X's transform through Scope)
        auto [positions, orientations] = getXformWorldPoses(stageId, { "/World/X/Scope/Child" });
        auto positionsVector = positions.get<std::vector<std::vector<double>>>();
        CHECK_UNARY(positionsVector[0][0] == doctest::Approx(10.0));
        CHECK_UNARY(positionsVector[0][1] == doctest::Approx(0.0));
        CHECK_UNARY(positionsVector[0][2] == doctest::Approx(0.0));

        // Move Child to world (20, 5, 0): local offset from X should be (10, 5, 0)
        resetXformOpProperties(stageId, "/World/X/Scope/Child");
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

    TEST_CASE("resetXformOpProperties")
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

        CHECK_THROWS_AS(resetXformOpProperties(stageId, "/World/Scope"), std::invalid_argument);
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

    TEST_CASE("getXformLocalMatrices | setXformLocalMatrices | getXformWorldMatrices | getXformResetXformStacks")
    {
        // Hierarchy: /World (Xform, T=(1,0,0)) -> /World/Scope (Scope) -> /World/Scope/A (Xform) and /World/B (Xform,
        // resets the transform stack)
        int64_t stageId = createStage();
        definePrim(stageId, "/World", "Xform");
        definePrim(stageId, "/World/Scope", "Scope");
        definePrim(stageId, "/World/Scope/A", "Xform");
        definePrim(stageId, "/World/B", "Xform");
        for (const std::string path : { "/World", "/World/Scope/A", "/World/B" })
        {
            resetXformOpProperties(stageId, path);
        }
        setXformLocalPoses(stageId, { "/World" }, array::Array(std::vector<std::vector<double>>{ { 1.0, 0.0, 0.0 } }));

        // A matrix of translation (2, 3, 4), a 90-degree rotation about Z, and scale (2, 1, 1), in the row-vector
        // convention: the rows are the scaled, rotated axes, and the last row is the translation.
        const std::vector<double> local{ 0.0, 2.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 2.0, 3.0, 4.0, 1.0 };
        setXformLocalMatrices(
            stageId, { "/World/Scope/A", "/World/B" }, array::Array(std::vector<std::vector<double>>{ local, local }));
        const auto [translations, orientations] = getXformLocalPoses(stageId, { "/World/Scope/A" });
        const auto translation = translations.get<std::vector<std::vector<double>>>()[0];
        CHECK(translation[0] == doctest::Approx(2.0));
        CHECK(translation[1] == doctest::Approx(3.0));
        CHECK(translation[2] == doctest::Approx(4.0));
        const auto orientation = orientations.get<std::vector<std::vector<double>>>()[0];
        CHECK(std::abs(orientation[2]) == doctest::Approx(std::sqrt(0.5)));
        CHECK(std::abs(orientation[3]) == doctest::Approx(std::sqrt(0.5)));
        const auto scale = getXformLocalScales(stageId, { "/World/Scope/A" }).get<std::vector<std::vector<double>>>()[0];
        CHECK(scale[0] == doctest::Approx(2.0));
        CHECK(scale[1] == doctest::Approx(1.0));

        const auto locals = getXformLocalMatrices(stageId, { "/World/Scope/A", "/World" });
        REQUIRE(locals.ndim() == 2);
        CHECK(locals.shape()[0] == 2);
        CHECK(locals.shape()[1] == 16);
        const auto localRows = locals.get<std::vector<std::vector<double>>>();
        for (size_t i = 0; i < 16; ++i)
        {
            CHECK(localRows[0][i] == doctest::Approx(local[i]));
        }
        CHECK(localRows[1][12] == doctest::Approx(1.0));

        // The Scope passes /World's transform through; /World/B drops it once it resets the transform stack.
        setPrimAttributeValues(stageId, { "/World/B" }, "xformOpOrder",
                               std::vector<std::vector<std::string>>{
                                   { "!resetXformStack!", "xformOp:translate", "xformOp:orient", "xformOp:scale" } });
        CHECK(getXformResetXformStacks(stageId, { "/World/Scope/A", "/World/B" }) == std::vector<bool>{ false, true });
        const auto worlds = getXformWorldMatrices(stageId, { "/World/Scope/A", "/World/B", "/World/Scope", "/" })
                                .get<std::vector<std::vector<double>>>();
        REQUIRE(worlds.size() == 4);
        CHECK(worlds[0][12] == doctest::Approx(3.0));
        CHECK(worlds[1][12] == doctest::Approx(2.0));
        CHECK(worlds[2][12] == doctest::Approx(1.0));
        CHECK(worlds[3][12] == doctest::Approx(0.0));
        CHECK(worlds[3][0] == doctest::Approx(1.0));

        // Invalid input leaves the stage unchanged.
        CHECK_THROWS_AS(setXformLocalMatrices(stageId, { "/World/Scope/A" },
                                              array::Array(std::vector<std::vector<double>>{ local, local })),
                        std::invalid_argument);
        CHECK_THROWS_AS(setXformLocalMatrices(stageId, { "/World/Scope/A" },
                                              array::Array(std::vector<std::vector<double>>{ std::vector<double>(16) })),
                        std::invalid_argument);
        auto nonFinite = local;
        nonFinite[0] = std::nan("");
        auto projective = local;
        projective[3] = 0.5;
        const std::vector<double> zeroScale{ 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
        // Every matrix and prim is checked before any is written: /World, written first, keeps its translation.
        for (const auto& invalid : { nonFinite, projective, zeroScale })
        {
            CHECK_THROWS_AS(setXformLocalMatrices(stageId, { "/World", "/World/Scope/A" },
                                                  array::Array(std::vector<std::vector<double>>{ local, invalid })),
                            std::invalid_argument);
        }
        CHECK_THROWS_AS(setXformLocalMatrices(stageId, { "/World", "/World/Missing" },
                                              array::Array(std::vector<std::vector<double>>{ local, local })),
                        isaacsim::common::exceptions::PrimPathError);
        CHECK(getXformLocalMatrices(stageId, { "/World" }).get<std::vector<std::vector<double>>>()[0][12] ==
              doctest::Approx(1.0));
        CHECK_THROWS_AS(getXformLocalMatrices(stageId, { "/World/Scope" }), std::invalid_argument);
        CHECK(getXformResetXformStacks(stageId, { "/World/Scope" }) == std::vector<bool>{ false });
        CHECK(getXformLocalMatrices(stageId, { "/World/Scope/A" }).get<std::vector<std::vector<double>>>()[0][12] ==
              doctest::Approx(2.0));

        // Setting the reset flags adds or removes `!resetXformStack!`, keeping the ops after it.
        setXformResetXformStacks(stageId, { "/World/Scope/A", "/World/B" }, { true, false });
        CHECK(getXformResetXformStacks(stageId, { "/World/Scope/A", "/World/B" }) == std::vector<bool>{ true, false });
        CHECK(getXformLocalMatrices(stageId, { "/World/Scope/A" }).get<std::vector<std::vector<double>>>()[0][12] ==
              doctest::Approx(2.0));
        // A prim that is not Xformable can be set not to reset, but not set to reset; every prim is checked before any
        // is changed, and the flags must match the paths.
        setXformResetXformStacks(stageId, { "/World/Scope" }, { false });
        CHECK_THROWS_AS(
            setXformResetXformStacks(stageId, { "/World/B", "/World/Scope" }, { true, true }), std::invalid_argument);
        CHECK(getXformResetXformStacks(stageId, { "/World/B" }) == std::vector<bool>{ false });
        CHECK_THROWS_AS(setXformResetXformStacks(stageId, { "/World/B" }, { true, false }), std::invalid_argument);
        CHECK_THROWS_AS(setXformResetXformStacks(stageId, { "/World/Missing" }, { false }),
                        isaacsim::common::exceptions::PrimPathError);

        closeStage(stageId);
    }

    TEST_CASE("setXformLocalMatrices keeps the authored orient and scale ops of a mirrored prim")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/A", "Xform");
        resetXformOpProperties(stageId, "/World/A");
        // 30 degrees about X, with a mirroring scale whose signs a factoring alone does not determine
        const double c = std::cos(0.2617993877991494);
        const double s = std::sin(0.2617993877991494);
        setXformLocalPoses(stageId, { "/World/A" }, std::nullopt,
                           array::Array(std::vector<std::vector<double>>{ { c, s, 0.0, 0.0 } }));
        setXformLocalScales(
            stageId, { "/World/A" }, array::Array(std::vector<std::vector<double>>{ { -1.0, 2.0, 3.0 } }));
        auto authored = [&](const std::string& name)
        {
            return std::get<array::Array>(getPrimAttributeValues(stageId, { "/World/A" }, name))
                .flatten()
                .toDtype(array::Dtype::Float64())
                .get<std::vector<double>>();
        };
        const auto orientBefore = authored("xformOp:orient");
        const auto scaleBefore = authored("xformOp:scale");

        // Moving the prim through its matrix rewrites only the translate op
        auto matrix = getXformLocalMatrices(stageId, { "/World/A" }).get<std::vector<std::vector<double>>>()[0];
        matrix[12] = 5.0;
        setXformLocalMatrices(stageId, { "/World/A" }, array::Array(std::vector<std::vector<double>>{ matrix }));
        CHECK(authored("xformOp:orient") == orientBefore);
        CHECK(authored("xformOp:scale") == scaleBefore);
        CHECK(authored("xformOp:translate")[0] == doctest::Approx(5.0));

        // A new mirrored scale keeps the sign pattern closest to the authored orientation
        for (size_t i = 0; i < 12; ++i)
        {
            matrix[i] *= (i < 4 ? 1.0 : i < 8 ? 2.0 : 0.5);
        }
        setXformLocalMatrices(stageId, { "/World/A" }, array::Array(std::vector<std::vector<double>>{ matrix }));
        const auto scale = authored("xformOp:scale");
        CHECK(scale[0] == doctest::Approx(-1.0));
        CHECK(scale[1] == doctest::Approx(4.0));
        CHECK(scale[2] == doctest::Approx(1.5));
        const auto orientAfter = authored("xformOp:orient");
        for (size_t i = 0; i < 4; ++i)
        {
            CHECK(orientAfter[i] == doctest::Approx(orientBefore[i]));
        }

        // A new orientation keeps the authored scale signs: a quarter turn about Z, scaled by (-1, 4, 1.5)
        const std::vector<double> turned{ 0.0, -1.0, 0.0, 0.0, -4.0, 0.0, 0.0, 0.0,
                                          0.0, 0.0,  1.5, 0.0, 5.0,  0.0, 0.0, 1.0 };
        setXformLocalMatrices(stageId, { "/World/A" }, array::Array(std::vector<std::vector<double>>{ turned }));
        const auto turnedScale = authored("xformOp:scale");
        CHECK(turnedScale[0] == doctest::Approx(-1.0));
        CHECK(turnedScale[1] == doctest::Approx(4.0));
        CHECK(turnedScale[2] == doctest::Approx(1.5));
        const auto turnedMatrix =
            getXformLocalMatrices(stageId, { "/World/A" }).get<std::vector<std::vector<double>>>()[0];
        for (size_t i = 0; i < 16; ++i)
        {
            CHECK(turnedMatrix[i] == doctest::Approx(turned[i]));
        }

        closeStage(stageId);
    }

} // TEST_SUITE("Xform")
