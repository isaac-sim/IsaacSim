// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "MeshTransforms.hpp"
#include "gl/Scene.h"

#include <doctest/doctest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <limits>

namespace
{
using isaacsim::rendering::lite::gl::details::applyMeshTransforms;

std::array<double, 16> world(double x)
{
    return { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, 0, 0, 1 };
}

struct Fixture
{
    char path[6] = "/Mesh";
    std::array<SceneMesh, 3> meshes{};
    Scene scene{};

    Fixture()
    {
        scene.meshes = meshes.data();
        scene.nmeshes = static_cast<int>(meshes.size());
        for (auto& mesh : meshes)
        {
            mesh.path = path;
            mesh.visible = 1;
            mesh.nvertices = 8;
            for (size_t axis = 0; axis < 3; ++axis)
            {
                mesh.localBoundsMin[axis] = -1;
                mesh.localBoundsMax[axis] = 1;
            }
        }
        std::array<double, 48> dense{};
        for (size_t index = 0; index < meshes.size(); ++index)
        {
            const auto value = world(index * 10);
            std::memcpy(dense.data() + index * 16, value.data(), sizeof(value));
        }
        REQUIRE(applyMeshTransforms(scene, nullptr, dense.data(), meshes.size()) == nullptr);
    }
};
} // namespace

TEST_SUITE("opengl indexed mesh transforms")
{
    TEST_CASE("selected consumers move while the other mesh remains byte-identical")
    {
        Fixture fixture;
        const auto unchanged = fixture.meshes[1];
        const int32_t indices[]{ 0, 2 };
        std::array<double, 32> values{};
        const auto left = world(-20), right = world(30);
        std::memcpy(values.data(), left.data(), sizeof(left));
        std::memcpy(values.data() + 16, right.data(), sizeof(right));
        REQUIRE(applyMeshTransforms(fixture.scene, indices, values.data(), 2) == nullptr);
        CHECK(std::memcmp(&unchanged, &fixture.meshes[1], sizeof(unchanged)) == 0);
        CHECK(fixture.meshes[0].worldXform[12] == -20);
        CHECK(fixture.meshes[2].worldXform[12] == 30);
        CHECK(fixture.scene.boundsMin[0] == -21);
        CHECK(fixture.scene.boundsMax[0] == 31);
    }

    TEST_CASE("inward motion shrinks global bounds and empty updates touch nothing")
    {
        Fixture fixture;
        const int32_t index = 2;
        const auto value = world(5);
        REQUIRE(applyMeshTransforms(fixture.scene, &index, value.data(), 1) == nullptr);
        CHECK(fixture.scene.boundsMax[0] == 11);
        CHECK(fixture.meshes[2].boundsMin[0] == 4);
        CHECK(fixture.meshes[2].boundsMax[0] == 6);
        const auto meshes = fixture.meshes;
        const auto scene = fixture.scene;
        REQUIRE(applyMeshTransforms(fixture.scene, nullptr, nullptr, 0) == nullptr);
        CHECK(std::memcmp(meshes.data(), fixture.meshes.data(), sizeof(meshes)) == 0);
        CHECK(std::memcmp(&scene, &fixture.scene, sizeof(scene)) == 0);
    }

    TEST_CASE("invalid later rows leave all prior meshes and global bounds unchanged")
    {
        Fixture fixture;
        const auto meshes = fixture.meshes;
        const auto scene = fixture.scene;
        int32_t indices[]{ 0, 3 };
        std::array<double, 32> values{};
        const auto value = world(50);
        std::memcpy(values.data(), value.data(), sizeof(value));
        std::memcpy(values.data() + 16, value.data(), sizeof(value));
        CHECK(applyMeshTransforms(fixture.scene, indices, values.data(), 2) != nullptr);
        indices[1] = 2;
        values[16] = std::numeric_limits<double>::quiet_NaN();
        CHECK(applyMeshTransforms(fixture.scene, indices, values.data(), 2) != nullptr);
        CHECK(std::memcmp(meshes.data(), fixture.meshes.data(), sizeof(meshes)) == 0);
        CHECK(std::memcmp(&scene, &fixture.scene, sizeof(scene)) == 0);
    }
}
