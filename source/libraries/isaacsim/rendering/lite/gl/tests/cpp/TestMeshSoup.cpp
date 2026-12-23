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

#include "MeshSoup.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <cstddef>
#include <iomanip>
#include <vector>

namespace
{

void checkVector(const char* label, const std::vector<float>& actual, const std::vector<float>& expected)
{
    INFO(label << ": got " << actual.size() << " floats, expected " << expected.size());
    CHECK(actual == expected);
}

} // namespace

TEST_SUITE("opengl mesh soup")
{
    TEST_CASE("quad is fanned into triangles with authored normal and UV streams")
    {
        const float points[] = { 0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0 };
        const int counts[] = { 4 };
        const int indices[] = { 0, 1, 2, 3 };
        const float normals[] = { 1, 0, 0, 0, 1, 0, 0, 0, 1, -1, 0, 0 };
        const float texcoords[] = { 0, 0, 1, 0, 1, 1, 0, 1 };
        const int texcoordIndices[] = { 3, 2, 1, 0 };
        std::vector<float> outputPoints, outputNormals, outputTexcoords;
        isaacsim::rendering::lite::gl::details::buildMeshSoup(points, 4, counts, 1, indices, 4, normals, 4, texcoords,
                                                              4, texcoordIndices, 4, outputPoints, outputNormals,
                                                              outputTexcoords);

        checkVector("points", outputPoints, { 0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0, 1, 0 });
        checkVector("face-varying normals", outputNormals, { 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0, 0, 0, 0, 1, -1, 0, 0 });
        checkVector("indexed face-varying UVs", outputTexcoords, { 0, 1, 1, 1, 1, 0, 0, 1, 1, 0, 0, 0 });
    }

    TEST_CASE("degenerate faces are skipped")
    {
        const float points[] = {
            0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0, 2, 0, 0, 3, 0, 0, 3, 1, 0, 2, 1, 0,
        };
        const int counts[] = { 4, 2, 4 };
        const int indices[] = { 0, 1, 2, 3, 0, 1, 4, 5, 6, 7 };
        std::vector<float> outputPoints, outputNormals, outputTexcoords;
        isaacsim::rendering::lite::gl::details::buildMeshSoup(points, 8, counts, 3, indices, 10, nullptr, 0, nullptr, 0,
                                                              nullptr, 0, outputPoints, outputNormals, outputTexcoords);

        checkVector("points around degenerate face", outputPoints,
                    {
                        0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0, 1, 0,
                        2, 0, 0, 3, 0, 0, 3, 1, 0, 2, 0, 0, 3, 1, 0, 2, 1, 0,
                    });
    }

    TEST_CASE("a truncated index buffer stops face expansion")
    {
        const float points[] = { 0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0 };
        const int counts[] = { 4, 4 };
        const int indices[] = { 0, 1, 2, 3, 0, 1 };
        std::vector<float> outputPoints, outputNormals, outputTexcoords;
        isaacsim::rendering::lite::gl::details::buildMeshSoup(points, 4, counts, 2, indices, 6, nullptr, 0, nullptr, 0,
                                                              nullptr, 0, outputPoints, outputNormals, outputTexcoords);

        checkVector(
            "points after truncated buffer", outputPoints, { 0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0, 1, 0 });
    }

    TEST_CASE("unauthored normals are generated smooth across shared vertices")
    {
        const float points[] = {
            0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0, // quad A, in z=0  -> +Z
            1, 1, 1, 0, 1, 1, // quad B rises in y=1 -> -Y
        };
        const int counts[] = { 4, 4 };
        const int indices[] = { 0, 1, 2, 3, 3, 2, 4, 5 };
        std::vector<float> outputPoints, outputNormals, outputTexcoords;
        isaacsim::rendering::lite::gl::details::buildMeshSoup(points, 6, counts, 2, indices, 8, nullptr, 0, nullptr, 0,
                                                              nullptr, 0, outputPoints, outputNormals, outputTexcoords);

        const float s = 0.70710678f; // normalize(0,-1,1)
        const float expected[] = {
            0, 0,  1, 0, 0,  1, 0, -s, s, // A tri 0: v0 v1 v2
            0, 0,  1, 0, -s, s, 0, -s, s, // A tri 1: v0 v2 v3
            0, -s, s, 0, -s, s, 0, -1, 0, // B tri 0: v3 v2 v4
            0, -s, s, 0, -1, 0, 0, -1, 0, // B tri 1: v3 v4 v5
        };
        const size_t expectedCount = sizeof(expected) / sizeof(expected[0]);
        INFO("smooth normals: got " << outputNormals.size() << " floats, expected " << expectedCount);
        REQUIRE(outputNormals.size() == expectedCount);
        for (size_t i = 0; i < expectedCount; ++i)
        {
            INFO("smooth normals[" << i << "]: got " << std::setprecision(9) << outputNormals[i] << ", expected "
                                   << expected[i]);
            CHECK(std::fabs(outputNormals[i] - expected[i]) <= 1e-5f);
        }
    }
}
