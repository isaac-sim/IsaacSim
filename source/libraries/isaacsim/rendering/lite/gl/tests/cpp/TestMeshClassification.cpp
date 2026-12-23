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

#include "MeshClassification.hpp"

#include <doctest/doctest.h>

namespace
{

void checkFloor(const char* path, bool expected)
{
    INFO("isFloorMesh(" << (path ? path : "<null>") << ")");
    CHECK(isaacsim::rendering::lite::gl::details::isFloorMesh(path) == expected);
}

} // namespace

TEST_SUITE("opengl mesh classification")
{
    TEST_CASE("floor-like mesh paths are classified as floors")
    {
        checkFloor("/World/Floor", true);
        checkFloor("/World/ground_plane", true);
        checkFloor("/World/GroundPlane", true);
        checkFloor("/World/Plane001", true);
    }

    TEST_CASE("non-floor and null mesh paths are not classified as floors")
    {
        checkFloor("/toy_biplane_idle/rig/biplane_mesh", false);
        checkFloor("/World/Airplane", false);
        checkFloor("/World/playground", false);
        checkFloor(nullptr, false);
    }
}
