// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "CullingBounds.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

namespace
{
using isaacsim::rendering::lite::gl::details::computeCullingBounds;
constexpr double g_kIdentity[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
}

TEST_SUITE("opengl culling bounds")
{
    TEST_CASE("ordinary affine bounds have finite upward-rounded homogeneous uncertainty")
    {
        const float lower[3] = { -2, -5, -7 };
        const float upper[3] = { 2, 5, 7 };
        double world[16];
        std::copy(std::begin(g_kIdentity), std::end(g_kIdentity), world);
        world[4] = 3;
        world[12] = 11;
        const auto result = computeCullingBounds(lower, upper, world);
        CHECK_FALSE(result.conservative);
        const double scale = 128.0 * std::numeric_limits<float>::epsilon();
        CHECK(result.uncertainty[0] > scale * (2 + 3 * 5 + 11));
        CHECK(result.uncertainty[1] > scale * 5);
        CHECK(result.uncertainty[2] > scale * 7);
        CHECK(result.uncertainty[3] > scale);
    }

    TEST_CASE("large translation cancellation retains the difference from the uploaded float model")
    {
        const float lower[3] = { -1.0e9f, -1, -1 };
        const float upper[3] = { -1.0e9f, 1, 1 };
        double world[16];
        std::copy(std::begin(g_kIdentity), std::end(g_kIdentity), world);
        world[12] = 1000000031.0;
        const auto result = computeCullingBounds(lower, upper, world);
        REQUIRE_FALSE(result.conservative);
        const double cpuWorld = static_cast<double>(lower[0]) + world[12];
        const float gpuWorld = lower[0] + static_cast<float>(world[12]);
        CHECK(cpuWorld == 31.0);
        CHECK(gpuWorld == 0.0f);
        CHECK(result.uncertainty[0] > std::fabs(cpuWorld - gpuWorld));
    }

    TEST_CASE("invalid non-affine and underflow-prone inputs retain the complete mesh")
    {
        const float ordinaryLower[3] = { -1, -1, -1 };
        const float upper[3] = { 1, 1, 1 };
        for (const double value : { 0.25, std::numeric_limits<double>::infinity(),
                                    std::numeric_limits<double>::quiet_NaN(), 1.0e-40, 1.0e40 })
        {
            double world[16];
            std::copy(std::begin(g_kIdentity), std::end(g_kIdentity), world);
            world[3] = value;
            CHECK(computeCullingBounds(ordinaryLower, upper, world).conservative);
        }
        for (const float value : { std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN(),
                                   std::numeric_limits<float>::denorm_min(), -1.0e13f, 2.0f })
        {
            float lower[3] = { value, -1, -1 };
            CHECK(computeCullingBounds(lower, upper, g_kIdentity).conservative);
        }
    }

    TEST_CASE("finite inputs whose uncertainty cannot fit a float retain the complete mesh")
    {
        const float lower[3] = { -1.0e12f, -1, -1 };
        const float upper[3] = { 1.0e12f, 1, 1 };
        double world[16];
        std::copy(std::begin(g_kIdentity), std::end(g_kIdentity), world);
        world[0] = 1.0e38;
        CHECK(computeCullingBounds(lower, upper, world).conservative);
    }

    TEST_CASE("coordinate weights include unit size and unsafe affine coefficients retain the mesh")
    {
        const float lower[3] = { -0.25f, -0.25f, -0.25f };
        const float upper[3] = { 0.25f, 0.25f, 0.25f };
        double world[16];
        std::copy(std::begin(g_kIdentity), std::end(g_kIdentity), world);
        world[0] = 1.0e19;
        const auto safe = computeCullingBounds(lower, upper, world);
        REQUIRE_FALSE(safe.conservative);
        CHECK(safe.uncertainty[0] > 128.0 * std::numeric_limits<float>::epsilon() * 1.0e19);
        world[0] = 1.0e21;
        CHECK(computeCullingBounds(lower, upper, world).conservative);
        world[0] = 1.0e-40;
        CHECK(computeCullingBounds(lower, upper, world).conservative);
    }
}
