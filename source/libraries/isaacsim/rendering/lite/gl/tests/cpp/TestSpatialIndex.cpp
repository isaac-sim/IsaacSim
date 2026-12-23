// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "CameraFrustum.hpp"
#include "SpatialIndex.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <random>
#include <vector>

namespace
{
using isaacsim::rendering::lite::gl::details::CameraFrustum;
using isaacsim::rendering::lite::gl::details::SpatialBounds;
using isaacsim::rendering::lite::gl::details::SpatialIndex;

constexpr float g_kIdentity[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
constexpr float g_kPerspective[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -11.0f / 9.0f, -20.0f / 9.0f, 0, 0, -1, 0 };

void checkVisibility(const SpatialIndex& index, const std::vector<SpatialBounds>& bounds, const float (&matrix)[16])
{
    const CameraFrustum frustum(matrix);
    std::vector<uint8_t> visible;
    index.query(frustum, visible);
    REQUIRE(visible.size() == bounds.size());
    for (size_t mesh = 0; mesh < bounds.size(); ++mesh)
    {
        CAPTURE(mesh);
        const auto& box = bounds[mesh];
        CHECK(bool(visible[mesh]) ==
              (box.conservative || frustum.intersectsBounds(box.lower, box.upper, box.uncertainty)));
    }
}
} // namespace

TEST_SUITE("opengl spatial index")
{
    TEST_CASE("hierarchical queries match source-order linear queries across camera changes")
    {
        std::mt19937 generator(117);
        std::uniform_real_distribution<float> coordinate(-20.0f, 20.0f);
        std::uniform_real_distribution<float> extent(0.0f, 3.0f);
        std::vector<SpatialBounds> boxes(4097);
        for (auto& box : boxes)
        {
            for (size_t axis = 0; axis < 3; ++axis)
            {
                box.lower[axis] = coordinate(generator);
                box.upper[axis] = box.lower[axis] + extent(generator);
            }
        }
        SpatialIndex index;
        index.build(boxes);
        CHECK(index.size() == boxes.size());
        checkVisibility(index, boxes, g_kPerspective);
        for (size_t camera = 0; camera < 12; ++camera)
        {
            float matrix[16];
            std::copy(std::begin(g_kIdentity), std::end(g_kIdentity), matrix);
            for (size_t axis = 0; axis < 3; ++axis)
            {
                matrix[4 * axis + 3] = coordinate(generator);
            }
            checkVisibility(index, boxes, matrix);
        }
        // Moving every instance through a different partition does not rely on a stale leaf's bounds.
        for (auto& box : boxes)
        {
            box.lower[0] += 25.0f;
            box.upper[0] += 25.0f;
        }
        index.refit(boxes);
        checkVisibility(index, boxes, g_kIdentity);
        checkVisibility(index, boxes, g_kPerspective);
    }

    TEST_CASE("non-affine and invalid bounds remain visible across classification changes")
    {
        SpatialBounds outside{ { 5, 5, 5 }, { 6, 6, 6 }, false };
        std::vector<SpatialBounds> boxes(33, outside);
        boxes[0].conservative = true;
        boxes[1].lower[0] = std::numeric_limits<float>::quiet_NaN();
        boxes[2].upper[1] = std::numeric_limits<float>::infinity();
        boxes[3].lower[2] = 7.0f;
        SpatialIndex index;
        index.build(boxes);
        checkVisibility(index, boxes, g_kIdentity);
        boxes[0].conservative = false;
        boxes[1] = outside;
        boxes[10].conservative = true;
        boxes[20].lower[0] = -std::numeric_limits<float>::infinity();
        index.refit(boxes);
        checkVisibility(index, boxes, g_kIdentity);
        boxes.resize(7);
        index.refit(boxes);
        checkVisibility(index, boxes, g_kIdentity);
    }

    TEST_CASE("parents retain the largest descendant float-evaluation uncertainty")
    {
        std::vector<SpatialBounds> boxes(65, SpatialBounds{ { 5, -0.1f, -0.1f }, { 6, 0.1f, 0.1f }, false });
        boxes[31].uncertainty[0] = 8.0f;
        SpatialIndex index;
        index.build(boxes);
        checkVisibility(index, boxes, g_kIdentity);
        boxes[31].uncertainty[0] = 0.0f;
        boxes[40].uncertainty[1] = std::numeric_limits<float>::infinity();
        index.refit(boxes);
        checkVisibility(index, boxes, g_kIdentity);
    }

    TEST_CASE("empty trees invalid cameras and clip-plane rounding bands are conservative")
    {
        SpatialIndex index;
        std::vector<uint8_t> visible{ 1, 1 };
        index.query(CameraFrustum(g_kIdentity), visible);
        CHECK(visible.empty());
        const float nearPlane = 1.0f + std::numeric_limits<float>::epsilon();
        std::vector<SpatialBounds> boxes(17, SpatialBounds{ { nearPlane, -0.1f, -0.1f }, { 2, 0.1f, 0.1f }, false });
        index.build(boxes);
        checkVisibility(index, boxes, g_kIdentity);
        const float invalid[16]{};
        checkVisibility(index, boxes, invalid);
        index.refit({});
        CHECK(index.size() == 0);
        index.query(CameraFrustum(g_kIdentity), visible);
        CHECK(visible.empty());
    }
}
