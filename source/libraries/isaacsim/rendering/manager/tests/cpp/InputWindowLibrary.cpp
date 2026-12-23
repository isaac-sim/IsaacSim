// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Test renderer library: links a real one, so every ovrtx_ entry point resolves to it, and adds a counting
// ovrtx.raster.input_window.v1 table. See InputWindowLibrary.hpp.
#include "InputWindowLibrary.hpp"

#include <ovr/extensions.h>
#include <ovrtx/ovrtx.h>

#include <cstdint>
#include <cstring>
#include <dlfcn.h>
#include <mutex>

namespace
{
std::mutex g_mutex;
InputWindowDeclarations g_declarations;

ovrtx_result_t result(ovrtx_api_status_t status)
{
    ovrtx_result_t value{};
    value.status = status;
    return value;
}

ovrtx_result_t declare(ovrtx_renderer_t* /*renderer*/, uint64_t inputStart, uint64_t ordinal)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    ++g_declarations.count;
    g_declarations.start = inputStart;
    g_declarations.ordinal = ordinal;
    return result(OVRTX_API_SUCCESS);
}

const ovr_input_window_v1 g_kTable{ 1, &declare };
} // namespace

extern "C"
{
    __attribute__((visibility("default"))) ovrtx_result_t ovrtx_query_extension(const char* name, const void** vtable)
    {
        if (name && std::strcmp(name, OVR_EXTENSION_INPUT_WINDOW_V1) == 0)
        {
            *vtable = &g_kTable;
            return result(OVRTX_API_SUCCESS);
        }
        static const auto s_kNext =
            reinterpret_cast<decltype(&ovrtx_query_extension)>(dlsym(RTLD_NEXT, "ovrtx_query_extension"));
        if (!s_kNext)
        {
            *vtable = nullptr;
            return result(OVRTX_API_ERROR);
        }
        return s_kNext(name, vtable);
    }

    // NOLINTNEXTLINE(readability-identifier-naming): an exported C name that tests look up with dlsym.
    __attribute__((visibility("default"))) InputWindowDeclarations isaacsim_test_input_window_declarations()
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        return g_declarations;
    }

    // NOLINTNEXTLINE(readability-identifier-naming): an exported C name that tests look up with dlsym.
    __attribute__((visibility("default"))) void isaacsim_test_input_window_reset()
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        g_declarations = {};
    }
}
