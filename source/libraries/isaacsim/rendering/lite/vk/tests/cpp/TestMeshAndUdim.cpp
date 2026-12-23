// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <compat/ovgl/ovgl_udim.h>
#include <doctest/doctest.h>

#include <cstddef>
#include <mesh_conversion.h>
#include <string>

TEST_SUITE("Vulkan mesh and texture preparation")
{
    TEST_CASE("Mesh conversion honors the generated-normal policy")
    {
        const float points[] = { 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1 };
        const int faceCounts[] = { 3, 3 };
        const int faceIndices[] = { 0, 1, 2, 0, 3, 1 };
        const ovr::provider::MeshConversionSettings settings;
        ovr::provider::MeshConversionInput input{ points, {}, {}, faceCounts, faceIndices, {} };
        const auto normal = [](const ovr::provider::MeshConversionResult& mesh, size_t corner, size_t axis)
        {
            const auto vertex = mesh.indices.empty() ? corner : mesh.indices.at(corner);
            return mesh.normals.at(vertex * 3 + axis);
        };

        const auto smooth = ovr::provider::convert_mesh(input, settings);
        CHECK(normal(smooth, 0, 1) == doctest::Approx(0.7071068f));
        CHECK(normal(smooth, 0, 2) == doctest::Approx(0.7071068f));

        input.flat_normals = true;
        for (const bool preserveCorners : { false, true })
        {
            input.preserve_corners = preserveCorners;
            const auto flat = ovr::provider::convert_mesh(input, settings);
            CHECK(normal(flat, 0, 2) == 1.0f);
            CHECK(normal(flat, 3, 1) == 1.0f);
        }

        const float authoredNormals[] = { 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0 };
        input.normals = authoredNormals;
        const auto authored = ovr::provider::convert_mesh(input, settings);
        CHECK(normal(authored, 0, 0) == 1.0f);
        CHECK(normal(authored, 3, 0) == 1.0f);
    }

    TEST_CASE("UDIM coverage reuses known tiles and keeps the last valid layout")
    {
        ovgl::detail::UdimCoverage coverage;
        std::string error;
        const float first[] = { 0.1f, 0.1f, 0.9f, 0.1f, 0.1f, 0.9f };
        const float overlap[] = { 0.1f, 0.1f, 1.5f, 0.1f, 1.5f, 0.9f };
        const float distant[] = { 9.1f, 7.1f, 9.9f, 7.1f, 9.1f, 7.9f };

        REQUIRE(coverage.add_triangle(first, error));
        CHECK(coverage.add_triangle(first, error));
        CHECK(coverage.tiles.size() == 1);
        REQUIRE(coverage.add_triangle(overlap, error));
        CHECK(coverage.tiles.contains(1001));
        CHECK(coverage.tiles.contains(1002));
        CHECK_FALSE(coverage.add_triangle(distant, error));
        CHECK(coverage.tiles.size() == 2);
    }
}
