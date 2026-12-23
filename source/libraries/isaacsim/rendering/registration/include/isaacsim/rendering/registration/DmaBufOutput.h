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
 * @brief DMA-BUF output of an OVRTX C ABI renderer library, for zero-copy local presentation on Linux.
 * @details A library that supports it returns the table from ovrtx_query_extension() with the name
 * ISAACSIM_RENDERING_DMA_BUF_OUTPUT_V1. The table is immutable and valid until the library unloads. A library may also
 * return it on a host where it cannot export; every acquisition then fails and every output keeps its host pixels.
 *
 * Enable the output before a step to make that step's RGBA8 outputs exportable; disabling it again lets the library
 * skip the export. Enabled with ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY, the library may also skip producing host pixels
 * for outputs it exports, so mapping them to host memory may fail. Acquire a lease on
 * a step's output while the step's results are alive. A lease owns the allocation across result destruction, stage
 * detachment and renderer destruction, until it is released exactly once. The descriptor is borrowed from the lease:
 * duplicate it before handing it to an API that takes ownership of it.
 *
 * Pixels are top-down RGBA8, described as DRM_FORMAT_ABGR8888 on little-endian Linux, in one plane at offset zero.
 * Import the image with the returned DRM modifier and row pitch; a tiled allocation cannot be read as linear bytes.
 * copy_to_host() reads an image whose output kept its host pixels or whose allocation is linear, and may fail for
 * others. Every function reports failures through ovrtx_get_last_error().
 */
#ifndef ISAACSIM_RENDERING_REGISTRATION_DMA_BUF_OUTPUT_H
#define ISAACSIM_RENDERING_REGISTRATION_DMA_BUF_OUTPUT_H

#include <ovrtx/ovrtx_types.h>

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief Name of the version 1 table, isaacsim_dma_buf_output_extension_v1. */
#define ISAACSIM_RENDERING_DMA_BUF_OUTPUT_V1 "isaacsim.rendering.dma_buf_output.v1"

/** @brief DRM fourcc of every image, DRM_FORMAT_ABGR8888: RGBA8 bytes on little-endian hosts. */
#define ISAACSIM_DMA_BUF_OUTPUT_DRM_FORMAT 0x34324241u

/** @brief set_enabled() value that stops exporting outputs. */
#define ISAACSIM_DMA_BUF_OUTPUT_DISABLED 0
/** @brief set_enabled() value that exports outputs and keeps them mappable to host memory. */
#define ISAACSIM_DMA_BUF_OUTPUT_EXPORT 1
/** @brief set_enabled() value that exports outputs and lets the library skip their host pixels. */
#define ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY 2

    /* C ABI names follow the OVRTX C API convention. */
    /* NOLINTBEGIN(readability-identifier-naming) */
    /** @brief One leased DMA-BUF image. */
    typedef struct isaacsim_dma_buf_output_v1
    {
        /** @brief Lease to pass to release(), wait(), abandon() and copy_to_host(); null when nothing was leased. */
        void* lease;
        /** @brief Descriptor borrowed from the lease; -1 when nothing was leased. */
        int32_t fd;
        /** @brief Image width in pixels. */
        uint32_t width;
        /** @brief Image height in pixels. */
        uint32_t height;
        /** @brief Byte distance between rows. */
        uint32_t row_pitch_bytes;
        /** @brief DRM fourcc of the pixels. */
        uint32_t drm_format;
        /** @brief DRM format modifier of the allocation. */
        uint64_t modifier;
        /** @brief Size of the allocation in bytes. */
        uint64_t allocation_bytes;
        /** @brief UUID of the device that owns the allocation, or zeros when unknown. */
        uint8_t device_uuid[16];
    } isaacsim_dma_buf_output_v1;

    /** @brief Signature of isaacsim_dma_buf_output_extension_v1::set_enabled. */
    typedef ovrtx_result_t isaacsim_dma_buf_output_set_enabled_t(ovrtx_renderer_t* renderer, int enabled);
    /** @brief Signature of isaacsim_dma_buf_output_extension_v1::acquire. */
    typedef ovrtx_result_t isaacsim_dma_buf_output_acquire_t(ovrtx_renderer_t* renderer,
                                                             ovrtx_render_var_output_handle_t output,
                                                             ovrtx_timeout_t timeout,
                                                             isaacsim_dma_buf_output_v1* image);
    /** @brief Signature of isaacsim_dma_buf_output_extension_v1::release. */
    typedef void isaacsim_dma_buf_output_release_t(void* lease);
    /** @brief Signature of isaacsim_dma_buf_output_extension_v1::copy_to_host. */
    typedef ovrtx_result_t isaacsim_dma_buf_output_copy_to_host_t(void* lease,
                                                                  uint8_t* destination,
                                                                  uint64_t destination_bytes);
    /** @brief Signature of isaacsim_dma_buf_output_extension_v1::acquire_deferred. */
    typedef ovrtx_result_t isaacsim_dma_buf_output_acquire_deferred_t(ovrtx_renderer_t* renderer,
                                                                      ovrtx_render_var_output_handle_t output,
                                                                      isaacsim_dma_buf_output_v1* image);
    /** @brief Signature of isaacsim_dma_buf_output_extension_v1::wait. */
    typedef ovrtx_result_t isaacsim_dma_buf_output_wait_t(void* lease, ovrtx_timeout_t timeout);
    /** @brief Signature of isaacsim_dma_buf_output_extension_v1::abandon. */
    typedef ovrtx_result_t isaacsim_dma_buf_output_abandon_t(void* lease);

    /** @brief Functions of the DMA-BUF output; calls that take a renderer are serialized with its other calls. */
    typedef struct isaacsim_dma_buf_output_extension_v1
    {
        /** @brief Version of the table; 1. */
        uint32_t version;
        /**
         * @brief Select the export of later steps' outputs: ISAACSIM_DMA_BUF_OUTPUT_DISABLED, _EXPORT or _EXPORT_ONLY.
         * @details A library may treat _EXPORT_ONLY as _EXPORT; other values fail.
         */
        isaacsim_dma_buf_output_set_enabled_t* set_enabled;
        /**
         * @brief Lease an output once production completed; the image can be imported and read when this returns.
         * @details Fails without a lease for an output that cannot be exported, such as one that is not RGBA8.
         */
        isaacsim_dma_buf_output_acquire_t* acquire;
        /** @brief Release a lease once every consumer finished its GPU reads; any thread, null is accepted. */
        isaacsim_dma_buf_output_release_t* release;
        /**
         * @brief Copy the image as packed top-down RGBA8 of width * height * 4 bytes; any thread.
         * @details Succeeds when the output kept its host pixels or the allocation is linear; may fail otherwise.
         */
        isaacsim_dma_buf_output_copy_to_host_t* copy_to_host;
        /** @brief Lease an output that may still be in production; wait() before importing or reading it. */
        isaacsim_dma_buf_output_acquire_deferred_t* acquire_deferred;
        /** @brief Wait until production of a leased image completed; a timeout keeps the lease. Any thread. */
        isaacsim_dma_buf_output_wait_t* wait;
        /**
         * @brief Mark an allocation as not reusable, when a consumer went away without confirming that its reads are
         *        done; release the lease afterwards as usual. Any thread.
         */
        isaacsim_dma_buf_output_abandon_t* abandon;
    } isaacsim_dma_buf_output_extension_v1;
    /* NOLINTEND(readability-identifier-naming) */

#ifdef __cplusplus
    static_assert(sizeof(isaacsim_dma_buf_output_v1) == 64, "isaacsim_dma_buf_output_v1 layout changed");
    static_assert(offsetof(isaacsim_dma_buf_output_v1, modifier) == 32, "isaacsim_dma_buf_output_v1 layout changed");
    static_assert(offsetof(isaacsim_dma_buf_output_v1, device_uuid) == 48, "isaacsim_dma_buf_output_v1 layout changed");
    static_assert(offsetof(isaacsim_dma_buf_output_extension_v1, abandon) == 7 * sizeof(void*),
                  "isaacsim_dma_buf_output_extension_v1 layout changed");
}
#endif

#endif
