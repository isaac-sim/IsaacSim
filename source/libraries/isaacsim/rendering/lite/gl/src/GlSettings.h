/* SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. */
/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file
 * @brief Settings of the OpenGL renderer library, between GlConfig and the library it names.
 * @details The library returns the table from ovrtx_query_extension() with the name
 * ISAACSIM_RENDERING_LITE_GL_SETTINGS_V1. Calls are serialized with the renderer's other calls, apply from its next
 * frame, and report failures through ovrtx_get_last_error().
 */
#ifndef ISAACSIM_RENDERING_LITE_GL_SETTINGS_H
#define ISAACSIM_RENDERING_LITE_GL_SETTINGS_H

#include <ovrtx/ovrtx_types.h>

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief Name of the version 1 table, isaacsim_lite_gl_settings_v1. */
#define ISAACSIM_RENDERING_LITE_GL_SETTINGS_V1 "isaacsim.rendering.lite.gl.settings.v1"

    /* C ABI names follow the OVRTX C API convention. */
    /* NOLINTBEGIN(readability-identifier-naming) */
    /** @brief Functions that set the OpenGL renderer's settings. */
    typedef struct isaacsim_lite_gl_settings_v1
    {
        /** @brief Version of the table; 1. */
        uint32_t version;
        /**
         * @brief Set screen-space ambient occlusion: switch, radius in stage units, cosine bias, intensity and
         * strength.
         * @details A negative value keeps a setting; others are clamped to the renderer's ranges.
         */
        ovrtx_result_t (*set_ambient_occlusion)(
            ovrtx_renderer_t* renderer, int enabled, float radius, float bias, float intensity, float strength);
        /** @brief Read the ambient occlusion settings; any output may be null. */
        ovrtx_result_t (*get_ambient_occlusion)(
            ovrtx_renderer_t* renderer, int* enabled, float* radius, float* bias, float* intensity, float* strength);
        /** @brief Draw (nonzero) or hide (zero) the ground grid and axes. */
        ovrtx_result_t (*set_grid_overlay)(ovrtx_renderer_t* renderer, int enabled);
    } isaacsim_lite_gl_settings_v1;
    /* NOLINTEND(readability-identifier-naming) */

#ifdef __cplusplus
}
#endif

#endif
