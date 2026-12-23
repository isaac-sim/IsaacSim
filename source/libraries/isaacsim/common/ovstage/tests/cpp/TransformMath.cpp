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
#include <isaacsim/common/ovstage/details/TransformMath.hpp>

#include <array>
#include <cmath>
#include <cstddef>

using namespace isaacsim::common::ovstage::details;

namespace
{

void checkMatrix(const Matrix& actual, const Matrix& expected)
{
    for (size_t i = 0; i < 16; ++i)
    {
        CAPTURE(i);
        CHECK(actual[i] == doctest::Approx(expected[i]).epsilon(1e-12));
    }
}

// The sign of a quaternion is arbitrary, so compare it up to sign.
void checkOrientation(const std::array<double, 4>& actual, const std::array<double, 4>& expected)
{
    const double dot =
        actual[0] * expected[0] + actual[1] * expected[1] + actual[2] * expected[2] + actual[3] * expected[3];
    CHECK(std::abs(dot) == doctest::Approx(1.0));
}

} // namespace

TEST_SUITE("TransformMath")
{
    TEST_CASE("decompose and compose round-trip every quaternion branch")
    {
        const double s = std::sqrt(0.5);
        // Identity (positive trace), and half turns about X, Y and Z, each of which selects another branch.
        const std::array<std::array<double, 4>, 6> orientations{ { { 0.0, 0.0, 0.0, 1.0 },
                                                                   { 1.0, 0.0, 0.0, 0.0 },
                                                                   { 0.0, 1.0, 0.0, 0.0 },
                                                                   { 0.0, 0.0, 1.0, 0.0 },
                                                                   { 0.0, s, s, 0.0 },
                                                                   { 0.2, -0.4, 0.8, 0.4 } } };
        for (const auto& orientation : orientations)
        {
            CAPTURE(orientation[0]);
            CAPTURE(orientation[1]);
            CAPTURE(orientation[2]);
            Trs trs;
            trs.translation = { 1.0, -2.0, 3.0 };
            trs.orientation = orientation;
            trs.scale = { 2.0, 0.5, 3.0 };
            const Matrix matrix = compose(trs);
            const Trs factored = decompose(matrix);
            CHECK(factored.translation[0] == doctest::Approx(1.0));
            CHECK(factored.translation[1] == doctest::Approx(-2.0));
            CHECK(factored.translation[2] == doctest::Approx(3.0));
            CHECK(factored.scale[0] == doctest::Approx(2.0));
            CHECK(factored.scale[1] == doctest::Approx(0.5));
            CHECK(factored.scale[2] == doctest::Approx(3.0));
            checkOrientation(factored.orientation, orientation);
            checkMatrix(compose(factored), matrix);
        }
    }

    TEST_CASE("a mirroring transform factors into a negative scale on every axis")
    {
        Trs trs;
        trs.orientation = { 0.2, -0.4, 0.8, 0.4 };
        trs.scale = { -1.0, 2.0, 3.0 };
        const Matrix matrix = compose(trs);
        const Trs factored = decompose(matrix);
        CHECK(factored.scale[0] == doctest::Approx(-1.0));
        CHECK(factored.scale[1] == doctest::Approx(-2.0));
        CHECK(factored.scale[2] == doctest::Approx(-3.0));
        checkMatrix(compose(factored), matrix);
    }

    TEST_CASE("a sheared transform factors into the nearest rotation")
    {
        // The Y axis leans 45 degrees toward X: the nearest rotation turns -22.5 degrees about Z, splitting the shear.
        Matrix matrix = identityMatrix();
        matrix[4] = 2.0;
        matrix[5] = 2.0;
        const Trs factored = decompose(matrix);
        const double half = -0.19634954084936207; // half of -22.5 degrees
        checkOrientation(factored.orientation, { 0.0, 0.0, std::sin(half), std::cos(half) });
        CHECK(factored.scale[1] == doctest::Approx(std::sqrt(8.0)));
    }

    TEST_CASE("a nearly flattened transform still factors into the nearest rotation")
    {
        // The Y axis nearly coincides with X: the nearest rotation turns -45 degrees about Z.
        const double half = -0.39269908169872414; // half of -45 degrees
        for (const double lean : { 1e-8, 1e-12, 1e-14 })
        {
            CAPTURE(lean);
            Matrix matrix = identityMatrix();
            matrix[4] = 1.0;
            matrix[5] = lean;
            checkOrientation(decompose(matrix).orientation, { 0.0, 0.0, std::sin(half), std::cos(half) });
        }
        // A large shear converges as well.
        Matrix sheared = identityMatrix();
        sheared[4] = 1e12;
        const Trs factored = decompose(sheared);
        checkOrientation(factored.orientation, { 0.0, 0.0, std::sin(half), std::cos(half) });
    }

    TEST_CASE("a nearly flattened mirrored transform factors into the same rotation with a negative scale")
    {
        const double half = -0.39269908169872414; // half of -45 degrees
        Matrix matrix = identityMatrix();
        matrix[0] = -1.0;
        matrix[4] = -1.0;
        matrix[5] = -1e-12;
        matrix[10] = -1.0;
        const Trs factored = decompose(matrix);
        checkOrientation(factored.orientation, { 0.0, 0.0, std::sin(half), std::cos(half) });
        CHECK(factored.scale[0] == doctest::Approx(-1.0));
        CHECK(factored.scale[1] == doctest::Approx(-1.0));
        CHECK(factored.scale[2] == doctest::Approx(-1.0));
    }

    TEST_CASE("nearly coplanar rows factor into the nearest rotation")
    {
        // The Z axis nearly coincides with X: the nearest rotation turns 45 degrees about Y.
        const double half = 0.39269908169872414; // half of 45 degrees
        for (const double lean : { 1e-99, 1e-101, 1e-150, 1e-240, 1e-299 })
        {
            CAPTURE(lean);
            for (const double mirror : { 1.0, -1.0 })
            {
                CAPTURE(mirror);
                Matrix matrix = identityMatrix();
                matrix[0] = mirror;
                matrix[5] = mirror;
                matrix[8] = mirror;
                matrix[10] = mirror * lean;
                const Trs factored = decompose(matrix);
                checkOrientation(factored.orientation, { 0.0, std::sin(half), 0.0, std::cos(half) });
                CHECK(factored.scale[0] == doctest::Approx(mirror));
                CHECK(factored.scale[1] == doctest::Approx(mirror));
                CHECK(factored.scale[2] == doctest::Approx(mirror));
            }
        }
    }

    TEST_CASE("extreme uniform scales, mirrored or not, factor exactly")
    {
        for (const double scale : { 1e200, -1e200, 1e-110, -1e-110, 1e-170, -1e-170, -1e-200 })
        {
            CAPTURE(scale);
            Trs trs;
            trs.orientation = { 0.2, -0.4, 0.8, 0.4 };
            trs.scale = { scale, scale, scale };
            const Trs factored = decompose(compose(trs));
            for (const double component : factored.scale)
            {
                CHECK(component / scale == doctest::Approx(1.0));
            }
            checkOrientation(factored.orientation, trs.orientation);
        }
    }

    TEST_CASE("a transform with an axis that reads as zero does not mirror")
    {
        for (const double tiny : { 0.0, 1e-20 })
        {
            CAPTURE(tiny);
            Matrix matrix = identityMatrix();
            matrix[0] = -2.0;
            matrix[5] = 3.0;
            matrix[10] = tiny;
            const Trs factored = decompose(matrix);
            CHECK(factored.scale[0] == doctest::Approx(2.0));
            CHECK(factored.scale[1] == doctest::Approx(3.0));
            CHECK(factored.scale[2] == doctest::Approx(0.0));
            Matrix expected = matrix;
            expected[10] = 0.0;
            checkMatrix(compose(factored), expected);
        }
    }

    TEST_CASE("a uniformly tiny scale keeps its directions")
    {
        Trs trs;
        trs.orientation = { 0.2, -0.4, 0.8, 0.4 };
        trs.scale = { 1e-16, 2e-16, 3e-16 };
        const Trs factored = decompose(compose(trs));
        CHECK(factored.scale[0] == doctest::Approx(1e-16).epsilon(1e-12).scale(0.0));
        CHECK(factored.scale[1] == doctest::Approx(2e-16).epsilon(1e-12).scale(0.0));
        CHECK(factored.scale[2] == doctest::Approx(3e-16).epsilon(1e-12).scale(0.0));
        checkOrientation(factored.orientation, trs.orientation);
    }

    TEST_CASE("axes of zero length are completed to a proper rotation that composes back")
    {
        // One zero axis, with a mirrored X axis: the missing Y axis completes a half turn about Z
        Matrix oneZero = identityMatrix();
        oneZero[0] = -1.0;
        oneZero[5] = 0.0;
        Trs factored = decompose(oneZero);
        CHECK(factored.scale[1] == doctest::Approx(0.0));
        checkOrientation(factored.orientation, { 0.0, 0.0, 1.0, 0.0 });
        checkMatrix(compose(factored), oneZero);

        // One zero axis, with the other two swapped
        Matrix swapped{ 0, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1 };
        checkMatrix(compose(decompose(swapped)), swapped);

        // Two zero axes: the remaining one is kept
        Matrix twoZero{ 0, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0, 0, 0, 0, 0, 1 };
        factored = decompose(twoZero);
        checkMatrix(compose(factored), twoZero);

        // Two zero axes, with the remaining axis smallest away from its first component: the completion starts
        // from another helper axis
        Matrix tilted{ 0.2, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1 };
        factored = decompose(tilted);
        CHECK(factored.scale[1] == doctest::Approx(0.0));
        CHECK(factored.scale[2] == doctest::Approx(0.0));
        checkMatrix(compose(factored), tilted);

        // Three zero axes: the identity rotation
        Matrix allZero{};
        allZero[15] = 1.0;
        factored = decompose(allZero);
        checkOrientation(factored.orientation, { 0.0, 0.0, 0.0, 1.0 });
        checkMatrix(compose(factored), allZero);
    }

    TEST_CASE("exactly coplanar rows factor into a unit orientation")
    {
        // The rows span a plane, so they have no nearest rotation; the orientation is still a unit quaternion.
        const Matrix coplanar{ 1, 0, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 1 };
        const Trs factored = decompose(coplanar);
        const auto& q = factored.orientation;
        CHECK(std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]) == doctest::Approx(1.0));
        CHECK(factored.scale[0] == doctest::Approx(1.0));
        CHECK(factored.scale[1] == doctest::Approx(1.0));
        CHECK(factored.scale[2] == doctest::Approx(std::sqrt(2.0)));
    }

    TEST_CASE("vector helpers")
    {
        const Vector3 product = cross({ 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 });
        CHECK(product[0] == doctest::Approx(0.0));
        CHECK(product[1] == doctest::Approx(0.0));
        CHECK(product[2] == doctest::Approx(1.0));
        CHECK(norm({ 3.0, 0.0, 4.0 }) == doctest::Approx(5.0));
        const Vector3 unit = normalized({ 3.0, 0.0, 4.0 });
        CHECK(unit[0] == doctest::Approx(0.6));
        CHECK(unit[2] == doctest::Approx(0.8));
        // A vector not longer than the threshold is zero.
        CHECK(normalized({ 0.0, 0.0, 0.0 }) == Vector3{ 0.0, 0.0, 0.0 });
        CHECK(normalized({ 1e-16, 0.0, 0.0 }, 1e-15) == Vector3{ 0.0, 0.0, 0.0 });
    }

    TEST_CASE("compose normalizes the orientation, and a degenerate one is the identity")
    {
        Trs trs;
        trs.orientation = { 0.0, 0.0, 2.0, 2.0 };
        const Trs scaled = decompose(compose(trs));
        checkOrientation(scaled.orientation, { 0.0, 0.0, std::sqrt(0.5), std::sqrt(0.5) });
        trs.orientation = { 0.0, 0.0, 0.0, 0.0 };
        checkMatrix(compose(trs), identityMatrix());
    }

    TEST_CASE("multiply applies the first transform before the second")
    {
        // Translate by (1, 0, 0), then turn a quarter about Z: the origin lands at (0, 1, 0).
        Trs translate;
        translate.translation = { 1.0, 0.0, 0.0 };
        Trs turn;
        turn.orientation = { 0.0, 0.0, std::sqrt(0.5), std::sqrt(0.5) };
        const Matrix product = multiply(compose(translate), compose(turn));
        CHECK(product[12] == doctest::Approx(0.0).epsilon(1e-12));
        CHECK(product[13] == doctest::Approx(1.0));
    }

    TEST_CASE("invertAffine inverts a non-singular transform and rejects a singular one")
    {
        Trs trs;
        trs.translation = { 4.0, -5.0, 6.0 };
        trs.orientation = { 0.2, -0.4, 0.8, 0.4 };
        trs.scale = { 2.0, -0.5, 3.0 };
        const Matrix matrix = compose(trs);
        const auto inverse = invertAffine(matrix);
        REQUIRE(inverse);
        checkMatrix(multiply(matrix, *inverse), identityMatrix());
        checkMatrix(multiply(*inverse, matrix), identityMatrix());

        Matrix singular = identityMatrix();
        singular[10] = 0.0;
        CHECK_FALSE(invertAffine(singular));
    }
}
