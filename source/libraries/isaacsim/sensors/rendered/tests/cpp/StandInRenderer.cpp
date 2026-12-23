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

// Test stand-in for a renderer library, so the rendered provider's tests can make ovsensors refuse one. It exports the
// OVRTX C ABI entry points that the ovsensors OVRTX provider resolves, and renders nothing:
// - ovrtx_get_version reports ISAACSIM_TEST_STAND_IN_MAJOR and ISAACSIM_TEST_STAND_IN_MINOR. Only a build with
//   ISAACSIM_TEST_STAND_IN_EXPORTS_VERSION set exports it, and it clears the calling thread's last error unless
//   ISAACSIM_TEST_STAND_IN_KEEPS_ERRORS is set, as OVRTX 0.7 leaves it in place.
// - ovrtx_wait_op is exported only by a build with ISAACSIM_TEST_STAND_IN_EXPORTS_WAIT_OP set.
// - ovrtx_create_renderer fails with a fixed last error, and the other entry points fail too.
// - A build with ISAACSIM_TEST_STAND_IN_MARKS_LOAD set creates the file that the environment variable
//   ISAACSIM_TEST_STAND_IN_LOAD_MARKER names as it loads, so a test can tell that it was loaded at all.
// The last error is a thread-local pointer to a constant, which registers no destructor, so nothing keeps the library
// loaded once every reference to it is released.

#include <ovrtx/ovrtx.h>

#include <cstring>
#if ISAACSIM_TEST_STAND_IN_EXPORTS_VERSION
#    include <cstdint>
#endif
#if ISAACSIM_TEST_STAND_IN_MARKS_LOAD
#    include <cstdlib>
#    include <fstream>
#    if defined(_WIN32)
#        include <cstddef>
#    endif
#endif

namespace
{

constexpr const char* g_kRefusesToStart = "the stand-in renderer refuses to start";
constexpr const char* g_kNotImplemented = "the stand-in renderer implements nothing else";

thread_local const char* g_lastError = nullptr;

#if ISAACSIM_TEST_STAND_IN_MARKS_LOAD
/** Create the file that ISAACSIM_TEST_STAND_IN_LOAD_MARKER names, if it names one. */
bool markLoad()
{
#    if defined(_WIN32)
    char* marker = nullptr;
    std::size_t length = 0;
    if (_dupenv_s(&marker, &length, "ISAACSIM_TEST_STAND_IN_LOAD_MARKER") != 0 || marker == nullptr)
    {
        return false;
    }
    const bool created = std::ofstream(marker).good();
    std::free(marker);
    return created;
#    else
    const char* marker = std::getenv("ISAACSIM_TEST_STAND_IN_LOAD_MARKER");
    return marker != nullptr && std::ofstream(marker).good();
#    endif
}

[[maybe_unused]] const bool g_kLoadMarked = markLoad();
#endif

ovrtx_result_t fail(const char* error)
{
    g_lastError = error;
    return ovrtx_result_t{ OVRTX_API_ERROR };
}

ovrtx_enqueue_result_t failToEnqueue()
{
    g_lastError = g_kNotImplemented;
    return ovrtx_enqueue_result_t{ OVRTX_API_ERROR, OVRTX_INVALID_OP_ID };
}

} // namespace

extern "C"
{

#if ISAACSIM_TEST_STAND_IN_EXPORTS_VERSION
    void ovrtx_get_version(uint32_t* majorVersion, uint32_t* minorVersion, uint32_t* patchVersion)
    {
#    if !ISAACSIM_TEST_STAND_IN_KEEPS_ERRORS
        g_lastError = nullptr;
#    endif
        if (majorVersion != nullptr)
        {
            *majorVersion = ISAACSIM_TEST_STAND_IN_MAJOR;
        }
        if (minorVersion != nullptr)
        {
            *minorVersion = ISAACSIM_TEST_STAND_IN_MINOR;
        }
        if (patchVersion != nullptr)
        {
            *patchVersion = 0;
        }
    }
#endif

    ovrtx_result_t ovrtx_create_renderer(const ovrtx_config_t*, ovrtx_renderer_t** renderer)
    {
        if (renderer != nullptr)
        {
            *renderer = nullptr;
        }
        return fail(g_kRefusesToStart);
    }

    ovrtx_result_t ovrtx_destroy_renderer(ovrtx_renderer_t*)
    {
        return fail(g_kNotImplemented);
    }

    ovrtx_result_t ovrtx_attach_ovstage(ovrtx_renderer_t*, ovstage_instance_t*)
    {
        return fail(g_kNotImplemented);
    }

    ovrtx_result_t ovrtx_detach_ovstage(ovrtx_renderer_t*)
    {
        return fail(g_kNotImplemented);
    }

    ovrtx_enqueue_result_t ovrtx_update_from_stage(ovrtx_renderer_t*, ovstage_ordinal_t)
    {
        return failToEnqueue();
    }

    ovrtx_enqueue_result_t ovrtx_step_with_stage(
        ovrtx_renderer_t*, ovrtx_render_product_set_t, double, ovstage_ordinal_t, ovrtx_step_result_handle_t*)
    {
        return failToEnqueue();
    }

    ovrtx_result_t ovrtx_fetch_results(ovrtx_renderer_t*,
                                       ovrtx_step_result_handle_t,
                                       ovrtx_timeout_t,
                                       ovrtx_render_product_set_outputs_t*)
    {
        return fail(g_kNotImplemented);
    }

    ovrtx_result_t ovrtx_map_render_var_output(ovrtx_renderer_t*,
                                               ovrtx_render_var_output_handle_t,
                                               const ovrtx_map_output_description_t*,
                                               ovrtx_timeout_t,
                                               ovrtx_render_var_output_t*)
    {
        return fail(g_kNotImplemented);
    }

    ovrtx_result_t ovrtx_unmap_render_var_output(ovrtx_renderer_t*, ovrtx_render_var_output_map_handle_t, ovrtx_cuda_sync_t)
    {
        return fail(g_kNotImplemented);
    }

    ovrtx_result_t ovrtx_destroy_results(ovrtx_renderer_t*, ovrtx_step_result_handle_t)
    {
        return fail(g_kNotImplemented);
    }

    ovrtx_enqueue_result_t ovrtx_reset(ovrtx_renderer_t*, double)
    {
        return failToEnqueue();
    }

#if ISAACSIM_TEST_STAND_IN_EXPORTS_WAIT_OP
    ovrtx_result_t ovrtx_wait_op(ovrtx_renderer_t*, ovrtx_op_id_t, ovrtx_timeout_t, ovrtx_op_wait_result_t*)
    {
        return fail(g_kNotImplemented);
    }
#endif

    ovx_string_t ovrtx_get_last_error()
    {
        return g_lastError != nullptr ? ovx_string_t{ g_lastError, std::strlen(g_lastError) } :
                                        ovx_string_t{ nullptr, 0 };
    }

    ovx_string_t ovrtx_get_last_op_error(ovrtx_op_id_t)
    {
        return ovx_string_t{ nullptr, 0 };
    }

} // extern "C"
