// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Test renderer library: links a real one, so every other ovrtx_ entry point resolves to it, and counts renderers.
// See RendererCounts.hpp.
#include "RendererCounts.hpp"

#include <ovrtx/ovrtx.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <dlfcn.h>

namespace
{
std::atomic<uint64_t> g_created{ 0 };
std::atomic<uint64_t> g_destroyed{ 0 };

/** @brief The real renderer library's entry point that this library replaces. */
template <class Function>
Function next(const char* name)
{
    auto function = reinterpret_cast<Function>(dlsym(RTLD_NEXT, name));
    if (!function)
    {
        std::fprintf(stderr, "The counting renderer library does not link a renderer library providing %s\n", name);
        std::abort();
    }
    return function;
}
}

extern "C"
{
    __attribute__((visibility("default"))) ovrtx_result_t ovrtx_create_renderer(const ovrtx_config_t* config,
                                                                                ovrtx_renderer_t** renderer)
    {
        static const auto s_kNext = next<decltype(&ovrtx_create_renderer)>("ovrtx_create_renderer");
        const auto result = s_kNext(config, renderer);
        if (result.status == OVRTX_API_SUCCESS)
        {
            ++g_created;
        }
        return result;
    }

    __attribute__((visibility("default"))) ovrtx_result_t ovrtx_destroy_renderer(ovrtx_renderer_t* renderer)
    {
        static const auto s_kNext = next<decltype(&ovrtx_destroy_renderer)>("ovrtx_destroy_renderer");
        const auto result = s_kNext(renderer);
        if (result.status == OVRTX_API_SUCCESS)
        {
            ++g_destroyed;
        }
        return result;
    }

    // NOLINTNEXTLINE(readability-identifier-naming): an exported C name that tests look up with dlsym.
    __attribute__((visibility("default"))) RendererCounts isaacsim_test_renderer_counts()
    {
        return { g_created.load(), g_destroyed.load() };
    }
}
