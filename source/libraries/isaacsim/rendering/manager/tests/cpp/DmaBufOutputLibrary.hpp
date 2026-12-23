// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>

/**
 * @file
 * @brief Interface of the test renderer library that adds the DMA-BUF output extension to the RTX one.
 * @details The library links the real renderer library, so every ovrtx_ entry point resolves to it. It replaces
 * ovrtx_query_extension to return an isaacsim.rendering.dma_buf_output.v1 table, whose acquire() maps the output on the
 * CPU and copies its RGBA8 pixels into a memfd with a padded row pitch, described as DRM_FORMAT_ABGR8888 with the
 * linear modifier. It also replaces ovrtx_map_render_var_output: while a renderer's set_enabled() selected
 * ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY, it refuses to map the outputs of the current step whose host pixels the library
 * skipped: the outputs it leased, the ones it failed to lease in DmaBufOutputMode::eFailWithoutPixels, and, with
 * SkipAllHostPixels, every RGBA8 output. A rejected set_enabled() keeps the renderer's previous selection. It replaces
 * ovrtx_step_with_stage, ovrtx_create_renderer and ovrtx_destroy_renderer to track steps and renderers, and
 * ovrtx_fetch_results to drop frames or RenderVars from results under DmaBufOutputFetchFault. Read when it loads:
 * ISAACSIM_TEST_DMA_BUF_OUTPUT_TABLE selects the tables it offers: "isaacsim" (the default), "raster" for an
 * ovrtx.raster.dma_buf_output.v2 table over the same leases, whose set_enabled() receives 0 or 1 and which therefore
 * never skips host pixels, "both", or "none". ISAACSIM_TEST_DMA_BUF_OUTPUT_LATE offers them only once a renderer
 * exists; set to "isaacsim", only the isaacsim table is late, and set to "second", they are offered once a second
 * renderer was created. ISAACSIM_TEST_DMA_BUF_OUTPUT_RASTER_PROVIDER answers ovrtx.raster.provider, always. Tests find
 * the functions below by name. The test cases that use it run only when ISAACSIM_TEST_DMA_BUF_OUTPUT_LIBRARY names it,
 * as their ctest entries do.
 */

/** @brief Calls of the extension since the test library loaded. */
struct DmaBufOutputCounts
{
    /** @brief Accepted set_enabled() calls. */
    uint64_t setEnabled = 0;
    /** @brief Rejected set_enabled() calls. */
    uint64_t rejectedSelections = 0;
    /** @brief Renderers created. */
    uint64_t created = 0;
    /** @brief Mode of the last accepted set_enabled() call: ISAACSIM_DMA_BUF_OUTPUT_DISABLED, _EXPORT or _EXPORT_ONLY;
     * through the raster table, 0 or 1. */
    int32_t mode = 0;
    /** @brief Host mappings refused because the library skipped the output's host pixels. */
    uint64_t refusedMaps = 0;
    /** @brief Leases handed out by acquire() or acquire_deferred(), including ones the caller must refuse. */
    uint64_t acquired = 0;
    /** @brief Leases released. */
    uint64_t released = 0;
    /** @brief abandon() calls. */
    uint64_t abandoned = 0;
    /** @brief ovrtx_step_with_stage() calls. */
    uint64_t steps = 0;
};

/** @brief How the next acquisitions behave. */
enum class DmaBufOutputMode : int32_t
{
    /** @brief Lease every RGBA8 output. */
    eExport = 0,
    /** @brief Fail without a lease. */
    eFail = 1,
    /** @brief Lease with a format other than DRM_FORMAT_ABGR8888, which the caller must release and refuse. */
    eWrongFormat = 2,
    /** @brief Fail without a lease, and, with ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY, without host pixels either. */
    eFailWithoutPixels = 3,
    /** @brief Lease without a descriptor, which the caller must release and refuse. */
    eNoDescriptor = 4,
    /** @brief Lease with a zero width, which the caller must release and refuse. */
    eZeroWidth = 5,
    /** @brief Lease with a row pitch shorter than a row, which the caller must release and refuse. */
    eShortPitch = 6,
    /** @brief Lease with an allocation smaller than its rows, which the caller must release and refuse. */
    eShortAllocation = 7,
    /** @brief Fail set_enabled(), without changing the export mode. */
    eRejectSelection = 8,
};

/** @brief How host mappings that the library does not refuse behave. */
enum class DmaBufOutputMapFault : int32_t
{
    /** @brief Map normally. */
    eNone = 0,
    /** @brief Describe the mapping with a tensor of more dimensions than a frame has, as a copy of the real one. */
    eInvalidTensor = 1,
    /** @brief Fail the mapping through its OVRTX_EVENT_FAILURE status; counted as a refused map. */
    eEventFailure = 2,
    /** @brief Refuse to map RenderVars whose path ends in HdrColor, with an error status; counted as a refused map. */
    eRefuseHdrColor = 3,
    /** @brief Fail mappings of RenderVars whose path ends in HdrColor as eEventFailure does; others map normally. */
    eFailHdrColor = 4,
};

/** @brief How later step results are altered. */
enum class DmaBufOutputFetchFault : int32_t
{
    /** @brief Return results unchanged. */
    eNone = 0,
    /** @brief Return no frame for /Render/Product, as a step that produced none for it; others are unchanged. */
    eNoProductFrames = 1,
    /** @brief Leave every RenderVar whose path ends in HdrColor out of each frame. */
    eDropHdrColor = 2,
};

/** @brief Read the counts. */
using GetDmaBufOutputCounts = DmaBufOutputCounts (*)();
/** @brief Select how later acquisitions behave. */
using SetDmaBufOutputMode = void (*)(DmaBufOutputMode mode);
/** @brief Make renderers that selected ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY skip host pixels of every RGBA8 output. */
using SkipAllHostPixels = void (*)(bool skip);
/** @brief Select how later host mappings that the library does not refuse behave. */
using SetDmaBufOutputMapFault = void (*)(DmaBufOutputMapFault fault);

/** @brief Select how later step results are altered. */
using SetDmaBufOutputFetchFault = void (*)(DmaBufOutputFetchFault fault);

/** @brief Row pitch of a leased image of a width, in bytes; wider than the packed rows, to exercise the pitch. */
constexpr uint32_t dmaBufOutputPitch(uint32_t width)
{
    return width * 4 + 64;
}

/** @brief Name of the GetDmaBufOutputCounts entry point. */
constexpr char g_kGetDmaBufOutputCounts[] = "isaacsim_test_dma_buf_output_counts";
/** @brief Name of the SetDmaBufOutputMode entry point. */
constexpr char g_kSetDmaBufOutputMode[] = "isaacsim_test_dma_buf_output_set_mode";
/** @brief Name of the SkipAllHostPixels entry point. */
constexpr char g_kSkipAllHostPixels[] = "isaacsim_test_dma_buf_output_skip_all";
/** @brief Name of the SetDmaBufOutputMapFault entry point. */
constexpr char g_kSetDmaBufOutputMapFault[] = "isaacsim_test_dma_buf_output_set_map_fault";
/** @brief Name of the SetDmaBufOutputFetchFault entry point. */
constexpr char g_kSetDmaBufOutputFetchFault[] = "isaacsim_test_dma_buf_output_set_fetch_fault";
