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

#include "VertexBuffer.hpp"
#include "gl/Scene.h"

#include <doctest/doctest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <vector>

namespace
{

constexpr float g_kTolerance = 1e-6f;

void checkNear(const char* label, float actual, float expected)
{
    INFO(label << std::setprecision(9) << ": got " << actual << ", expected " << expected);
    CHECK(std::fabs(actual - expected) <= g_kTolerance);
}

} // namespace

TEST_SUITE("opengl vertex buffer")
{
    TEST_CASE("interleaving packs fifteen floats per vertex including V coordinates and tangents")
    {
        float positions[] = { 0, 0, 0, 1, 0, 0, 0, 1, 0 };
        float normals[] = { 0, 0, 1, 0, 0, 1, 0, 0, 1 };
        float texcoords[] = { 0, 0, 1, 0, 0, 1 };
        uint32_t indices[] = { 0, 1, 2 };
        SceneMesh mesh;
        std::memset(&mesh, 0, sizeof(mesh));
        mesh.positions = positions;
        mesh.normals = normals;
        mesh.texcoords = texcoords;
        mesh.indices = indices;
        mesh.nvertices = 3;
        mesh.nindices = 3;

        std::vector<float> packed;
        isaacsim::rendering::lite::gl::details::interleaveMeshVertices(mesh, packed);
        INFO("packed size: got " << packed.size() << ", expected 45");
        REQUIRE(packed.size() == 45);

        checkNear("v0.v", packed[10], 1.0f);
        checkNear("v1.v", packed[25], 1.0f);
        checkNear("v2.v", packed[40], 0.0f);
        for (int vertex = 0; vertex < 3; ++vertex)
        {
            const size_t offset = static_cast<size_t>(vertex) * 15;
            checkNear("tangent.x", packed[offset + 11], 1.0f);
            checkNear("tangent.y", packed[offset + 12], 0.0f);
            checkNear("tangent.z", packed[offset + 13], 0.0f);
            checkNear("tangent.sign", packed[offset + 14], -1.0f);
        }
    }
}
