// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "CameraFrustum.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <limits>

namespace
{
using isaacsim::rendering::lite::gl::details::CameraFrustum;

constexpr float g_kIdentity[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
// A 90-degree vertical field of view, aspect 1, near 1 and far 10, looking along -Z.
constexpr float g_kPerspective[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -11.0f / 9.0f, -20.0f / 9.0f, 0, 0, -1, 0 };
}

TEST_SUITE("opengl camera frustum")
{
    TEST_CASE("every orthographic clip plane excludes only complete outside bounds")
    {
        const CameraFrustum frustum(g_kIdentity);
        const float insideLower[3] = { -0.5f, -0.5f, -0.5f };
        const float insideUpper[3] = { 0.5f, 0.5f, 0.5f };
        CHECK(frustum.intersectsBounds(insideLower, insideUpper));
        for (size_t axis = 0; axis < 3; ++axis)
        {
            for (const float sign : { -1.0f, 1.0f })
            {
                CAPTURE(axis);
                CAPTURE(sign);
                float lower[3] = { -0.1f, -0.1f, -0.1f };
                float upper[3] = { 0.1f, 0.1f, 0.1f };
                lower[axis] = sign < 0 ? -2.0f : 1.01f;
                upper[axis] = sign < 0 ? -1.01f : 2.0f;
                CHECK_FALSE(frustum.intersectsBounds(lower, upper));
                // A box touching a plane and a box straddling it must both survive.
                lower[axis] = sign < 0 ? -2.0f : 1.0f;
                upper[axis] = sign < 0 ? -1.0f : 2.0f;
                CHECK(frustum.intersectsBounds(lower, upper));
                lower[axis] = sign < 0 ? -2.0f : 0.9f;
                upper[axis] = sign < 0 ? -0.9f : 2.0f;
                CHECK(frustum.intersectsBounds(lower, upper));
            }
        }
    }

    TEST_CASE("perspective planes retain intersections and reject geometry behind the camera")
    {
        const CameraFrustum frustum(g_kPerspective);
        const float visibleLower[3] = { -0.5f, -0.5f, -3.0f };
        const float visibleUpper[3] = { 0.5f, 0.5f, -2.0f };
        CHECK(frustum.intersectsBounds(visibleLower, visibleUpper));
        const float behindLower[3] = { -0.5f, -0.5f, 1.0f };
        const float behindUpper[3] = { 0.5f, 0.5f, 2.0f };
        CHECK_FALSE(frustum.intersectsBounds(behindLower, behindUpper));
        const float enclosingLower[3] = { -100.0f, -100.0f, -100.0f };
        const float enclosingUpper[3] = { 100.0f, 100.0f, 100.0f };
        CHECK(frustum.intersectsBounds(enclosingLower, enclosingUpper));
        const float nearLower[3] = { -0.5f, -0.5f, -1.0f };
        const float nearUpper[3] = { 0.5f, 0.5f, -0.5f };
        CHECK(frustum.intersectsBounds(nearLower, nearUpper));
        const float farLower[3] = { -0.5f, -0.5f, -11.0f };
        const float farUpper[3] = { 0.5f, 0.5f, -10.0f };
        CHECK(frustum.intersectsBounds(farLower, farUpper));
        const float sideLower[3] = { 4.0f, -0.5f, -3.0f };
        const float sideUpper[3] = { 5.0f, 0.5f, -2.0f };
        CHECK_FALSE(frustum.intersectsBounds(sideLower, sideUpper));
    }

    TEST_CASE("camera and object changes use their current bounds and matrix")
    {
        const float lower[3] = { 4.0f, -0.5f, -3.0f };
        const float upper[3] = { 5.0f, 0.5f, -2.0f };
        CHECK_FALSE(CameraFrustum(g_kPerspective).intersectsBounds(lower, upper));
        float movedCamera[16];
        std::copy(std::begin(g_kPerspective), std::end(g_kPerspective), movedCamera);
        movedCamera[3] = -4.5f;
        CHECK(CameraFrustum(movedCamera).intersectsBounds(lower, upper));
        const float movedLower[3] = { -0.5f, -0.5f, -3.0f };
        const float movedUpper[3] = { 0.5f, 0.5f, -2.0f };
        CHECK(CameraFrustum(g_kPerspective).intersectsBounds(movedLower, movedUpper));
    }

    TEST_CASE("invalid matrices and bounds retain geometry")
    {
        const float lower[3] = { 4.0f, 4.0f, 4.0f };
        const float upper[3] = { 5.0f, 5.0f, 5.0f };
        float invalid[16]{};
        CHECK(CameraFrustum(invalid).intersectsBounds(lower, upper));
        std::copy(std::begin(g_kIdentity), std::end(g_kIdentity), invalid);
        invalid[7] = std::numeric_limits<float>::infinity();
        CHECK(CameraFrustum(invalid).intersectsBounds(lower, upper));
        invalid[7] = std::numeric_limits<float>::quiet_NaN();
        CHECK(CameraFrustum(invalid).intersectsBounds(lower, upper));
        const CameraFrustum frustum(g_kIdentity);
        float invalidLower[3] = { 6.0f, 4.0f, 4.0f };
        CHECK(frustum.intersectsBounds(invalidLower, upper));
        invalidLower[0] = std::numeric_limits<float>::quiet_NaN();
        CHECK(frustum.intersectsBounds(invalidLower, upper));
        invalidLower[0] = -std::numeric_limits<float>::infinity();
        CHECK(frustum.intersectsBounds(invalidLower, upper));
    }

    TEST_CASE("float-model cancellation uncertainty retains geometry outside its double-world bounds")
    {
        const float projectionView[16] = {
            1, 0, 0, 64, 0, 1, 0, 0, 0, 0, -201.0f / 199.0f, 80.0f * (201.0f / 199.0f) - 400.0f / 199.0f, 0, 0, -1, 80
        };
        const CameraFrustum frustum(projectionView);
        const float lower[3] = { 31, -10, -10 };
        const float upper[3] = { 31, 10, 10 };
        CHECK_FALSE(frustum.intersectsBounds(lower, upper));
        // The uploaded float translation loses the 31-unit offset before MVP evaluation.
        const float uncertainty[4] = { 64, 0, 0, 0 };
        CHECK(frustum.intersectsBounds(lower, upper, uncertainty));
        const float invalid[4] = { -1, 0, 0, 0 };
        CHECK(frustum.intersectsBounds(lower, upper, invalid));
    }

    TEST_CASE("the floating-point band around clip planes is retained")
    {
        const CameraFrustum frustum(g_kIdentity);
        const float lower[3] = { 1.0f + std::numeric_limits<float>::epsilon(), -0.5f, -0.5f };
        const float upper[3] = { 2.0f, 0.5f, 0.5f };
        CHECK(frustum.intersectsBounds(lower, upper));
    }
}
