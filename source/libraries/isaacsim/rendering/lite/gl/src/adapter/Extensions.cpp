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

// What lite.gl adds to the provider core's OVRTX C ABI: its settings table, which the core offers through
// ovr_renderer_extension(), and the OVRTX profiling, telemetry and data-provider functions, which lite.gl implements as
// unsupported or as no-ops so that it exports every function of the OVRTX C ABI.

#include "GlSettings.h"

#include <ovrtx/ovrtx.h>
#include <provider/api/error.h>
#include <provider/api/state.h> // IWYU pragma: keep, the complete ovrtx_renderer_t.
#include <provider/backend_interface.h>
#include <provider/renderer_interface.h>

#include <cstdint>
#include <cstring>
#include <string>

// An exported C ABI name, defined in RendererAdapter.cpp.
// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" ovgl_result_t lite_gl_set_grid_overlay(ovgl_renderer_t* renderer, int enabled);

namespace
{
using ovr::provider::api::clear_err;
using ovr::provider::api::set_err;

/** @brief Fail @p operation as unsupported, the way the core reports its own unsupported calls. */
ovrtx_result_t unsupported(const char* operation) noexcept
{
    set_err(std::string(operation) + " is not supported by lite.gl");
    return { OVRTX_API_ERROR };
}

/** @brief The core's error for @p operation after a failed backend call. */
ovrtx_result_t backendFailure(const char* operation) noexcept
{
    set_err(std::string(operation) + ": " + be_last_error());
    return { OVRTX_API_ERROR };
}

ovrtx_result_t setAmbientOcclusion(
    ovrtx_renderer_t* renderer, int enabled, float radius, float bias, float intensity, float strength)
{
    constexpr const char* operation = "isaacsim_lite_gl_settings.set_ambient_occlusion";
    if (!renderer || !renderer->be)
    {
        return unsupported(operation);
    }
    clear_err();
    return be_set_ao_settings(renderer->be, enabled, radius, bias, intensity, strength) == 0 ?
               ovrtx_result_t{ OVRTX_API_SUCCESS } :
               backendFailure(operation);
}

ovrtx_result_t getAmbientOcclusion(
    ovrtx_renderer_t* renderer, int* enabled, float* radius, float* bias, float* intensity, float* strength)
{
    constexpr const char* operation = "isaacsim_lite_gl_settings.get_ambient_occlusion";
    if (!renderer || !renderer->be)
    {
        return unsupported(operation);
    }
    clear_err();
    return be_get_ao_settings(renderer->be, enabled, radius, bias, intensity, strength) == 0 ?
               ovrtx_result_t{ OVRTX_API_SUCCESS } :
               backendFailure(operation);
}

ovrtx_result_t setGridOverlay(ovrtx_renderer_t* renderer, int enabled)
{
    constexpr const char* operation = "isaacsim_lite_gl_settings.set_grid_overlay";
    if (!renderer || !renderer->be)
    {
        return unsupported(operation);
    }
    clear_err();
    if (lite_gl_set_grid_overlay(be_get_ovgl_renderer(renderer->be), enabled ? 1 : 0).status != 0)
    {
        const ovx_string_t error = ovgl_get_last_error();
        set_err(std::string(error.ptr ? error.ptr : "", error.ptr ? error.length : 0));
        return { OVRTX_API_ERROR };
    }
    return { OVRTX_API_SUCCESS };
}

const isaacsim_lite_gl_settings_v1 g_kSettings{ 1, setAmbientOcclusion, getAmbientOcclusion, setGridOverlay };
} // namespace

const void* ovr_renderer_extension(const char* name)
{
    return name && std::strcmp(name, ISAACSIM_RENDERING_LITE_GL_SETTINGS_V1) == 0 ? &g_kSettings : nullptr;
}

extern "C"
{
    ovrtx_data_status_t ovrtx_register_data_provider(const ovrtx_data_provider_desc_t*,
                                                     const ovrtx_data_provider_t*,
                                                     ovrtx_data_provider_id_t*)
    {
        unsupported("ovrtx_register_data_provider");
        return OVRTX_DATA_UNSUPPORTED;
    }

    ovrtx_data_status_t ovrtx_unregister_data_provider(ovrtx_data_provider_id_t)
    {
        unsupported("ovrtx_unregister_data_provider");
        return OVRTX_DATA_UNSUPPORTED;
    }

    ovrtx_data_status_t ovrtx_data_notify_changed(ovrtx_data_provider_id_t, const ovx_string_t*, uint64_t)
    {
        unsupported("ovrtx_data_notify_changed");
        return OVRTX_DATA_UNSUPPORTED;
    }

    void ovrtx_library_telemetry_opt_out()
    {
        // lite.gl sends no telemetry, so the opt-out is already in effect.
    }

    ovrtx_enqueue_result_t ovrtx_clear_history(
        ovrtx_renderer_t*, ovrtx_render_product_set_t, uint32_t, const ovrtx_render_quality_t*, const ovrtx_tile_list_t*)
    {
        unsupported("ovrtx_clear_history");
        ovrtx_enqueue_result_t result{};
        result.status = OVRTX_API_ERROR;
        return result;
    }

    ovrtx_result_t ovrtx_start_profiling(const ovrtx_profiling_config_t*)
    {
        return unsupported("ovrtx_start_profiling");
    }

    ovrtx_result_t ovrtx_stop_profiling()
    {
        // lite.gl never starts a capture, and stopping when none is active succeeds.
        return { OVRTX_API_SUCCESS };
    }

    void ovrtx_add_performance_metric_value(uint64_t, double)
    {
        // Injected values only feed the performance data lite.gl never reports, so dropping them is unobservable. The
        // call cannot return a failure, and setting the last error would overwrite an unrelated one.
    }

    void ovrtx_add_performance_metric_value_with_thread_execution_id(uint64_t, double)
    {
    }

    void ovrtx_add_performance_metric_value_with_custom_execution_id(uint64_t, double, uint32_t)
    {
    }

    ovrtx_result_t ovrtx_get_performance_data_update(ovrtx_performance_data_update_t*)
    {
        return unsupported("ovrtx_get_performance_data_update");
    }

    ovrtx_result_t ovrtx_get_performance_data_update_as_json(ovrtx_performance_data_update_t*)
    {
        return unsupported("ovrtx_get_performance_data_update_as_json");
    }

    ovrtx_result_t ovrtx_release_performance_data_update(ovrtx_performance_data_update_t*)
    {
        return unsupported("ovrtx_release_performance_data_update");
    }
} // extern "C"
