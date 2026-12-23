// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>

/**
 * @file
 * @brief Interface of the test renderer library that counts renderers created and destroyed.
 * @details The library links the real renderer library and replaces only ovrtx_create_renderer and
 * ovrtx_destroy_renderer, so tests can tell whether a closed renderer was taken over instead of recreated. Tests find
 * the count function by name once the module has loaded the library with global symbol scope. The test case that uses
 * it runs only when ISAACSIM_TEST_RENDERER_COUNTS is set, and it releases the renderer system, so run it alone, as
 * its ctest entry does.
 */

/** @brief Renderers created and destroyed since the test library loaded. */
struct RendererCounts
{
    /** @brief Successful ovrtx_create_renderer calls. */
    uint64_t created = 0;
    /** @brief Successful ovrtx_destroy_renderer calls. */
    uint64_t destroyed = 0;
};

/** @brief Read the counts. */
using GetRendererCounts = RendererCounts (*)();

/** @brief Name of the GetRendererCounts entry point. */
constexpr char g_kGetRendererCounts[] = "isaacsim_test_renderer_counts";
