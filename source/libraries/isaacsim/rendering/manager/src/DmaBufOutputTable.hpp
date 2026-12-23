// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/rendering/registration/DmaBufOutput.h>
#include <ovr/extensions.h>
#include <ovrtx/ovrtx.h>

#include <algorithm>
#include <iterator>
#include <string>

namespace isaacsim
{
namespace rendering
{
namespace manager
{
namespace details
{

/** @brief A DMA-BUF output record that holds no lease. */
inline isaacsim_dma_buf_output_v1 noLease()
{
    isaacsim_dma_buf_output_v1 output{};
    output.fd = -1;
    return output;
}

/**
 * @brief What one renderer library answered for its DMA-BUF output; answers are only ever added.
 * @details A library may answer only once its system is initialized, so it is asked again once a renderer exists.
 */
struct DmaBufOutputDiscovery
{
    // Its complete isaacsim.rendering.dma_buf_output.v1 table, or null.
    const isaacsim_dma_buf_output_extension_v1* isaacsim = nullptr;
    // Its complete ovrtx.raster.dma_buf_output.v2 table, or null.
    const ovr_dma_buf_output_extension_v2* raster = nullptr;
    // Whether it answers ovrtx.raster.provider: a provider built from the renderer source, which maps its frames to
    // host memory and has no CUDA output.
    bool rasterProvider = false;

    /** @brief Keep every answer of either discovery. */
    void merge(const DmaBufOutputDiscovery& found)
    {
        isaacsim = isaacsim ? isaacsim : found.isaacsim;
        raster = raster ? raster : found.raster;
        rasterProvider = rasterProvider || found.rasterProvider;
    }
};

/**
 * @brief Ask a library for its DMA-BUF output tables and its provider identity; runs library code.
 * @param[in] query The library's ovrtx_query_extension, or null for a library without extensions.
 * @return The complete tables and whether the identity answered.
 */
inline DmaBufOutputDiscovery discoverDmaBufOutput(decltype(&::ovrtx_query_extension) query)
{
    DmaBufOutputDiscovery found;
    if (!query)
    {
        return found;
    }
    const void* table = nullptr;
    if (query(ISAACSIM_RENDERING_DMA_BUF_OUTPUT_V1, &table).status == OVRTX_API_SUCCESS && table)
    {
        const auto* output = static_cast<const isaacsim_dma_buf_output_extension_v1*>(table);
        if (output->version >= 1 && output->set_enabled && output->acquire && output->release && output->copy_to_host &&
            output->acquire_deferred && output->wait && output->abandon)
        {
            found.isaacsim = output;
        }
    }
    table = nullptr;
    // Version 1 lacks abandon(), which presentation needs for consumers that disappear.
    if (query(OVR_EXTENSION_DMA_BUF_OUTPUT_V2, &table).status == OVRTX_API_SUCCESS && table)
    {
        const auto* output = static_cast<const ovr_dma_buf_output_extension_v2*>(table);
        if (output->version >= 2 && output->set_enabled && output->acquire && output->release && output->copy_to_host &&
            output->acquire_deferred && output->wait && output->abandon)
        {
            found.raster = output;
        }
    }
    table = nullptr;
    if (query(OVR_EXTENSION_PROVIDER_V1, &table).status == OVRTX_API_SUCCESS && table)
    {
        found.rasterProvider = static_cast<const ovr_provider_identity_v1*>(table)->version >= 1;
    }
    return found;
}

/**
 * @brief The DMA-BUF output that the manager drives for one attachment, presented with Isaac Sim's records.
 * @details In order of preference: the library's isaacsim.rendering.dma_buf_output.v1 table; its
 * ovrtx.raster.dma_buf_output.v2 table; for a renderer-source provider with neither, an output that accepts every
 * selection and leases nothing, so its frames stay in their device and present host pixels; else none. A copy names
 * the table it was selected from, so a lease is always returned to the table that made it.
 */
class DmaBufOutputTable
{
public:
    /** @brief The preferred output of what a library answered. */
    static DmaBufOutputTable select(const DmaBufOutputDiscovery& found)
    {
        DmaBufOutputTable table;
        if (found.isaacsim)
        {
            table.m_kind = Kind::eIsaacsim;
            table.m_isaacsim = found.isaacsim;
        }
        else if (found.raster)
        {
            table.m_kind = Kind::eRaster;
            table.m_raster = found.raster;
        }
        else if (found.rasterProvider)
        {
            table.m_kind = Kind::eRefusing;
        }
        return table;
    }

    /** @brief Whether there is an output, which may lease nothing. */
    explicit operator bool() const
    {
        return m_kind != Kind::eNone;
    }

    /**
     * @brief Select the export of later steps' outputs; the caller holds the renderer lock.
     * @param[in] renderer The attached renderer.
     * @param[in] mode ISAACSIM_DMA_BUF_OUTPUT_DISABLED, _EXPORT or _EXPORT_ONLY.
     * @param[out] reason Why the manager refused the selection without asking the library; empty otherwise.
     * @return The status.
     */
    ovrtx_result_t setEnabled(ovrtx_renderer_t* renderer, int mode, std::string& reason) const
    {
        reason.clear();
        if (m_kind == Kind::eIsaacsim)
        {
            return m_isaacsim->set_enabled(renderer, mode);
        }
        if (mode != ISAACSIM_DMA_BUF_OUTPUT_DISABLED && mode != ISAACSIM_DMA_BUF_OUTPUT_EXPORT &&
            mode != ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY)
        {
            reason = "Invalid DMA-BUF output mode " + std::to_string(mode);
            return _status(OVRTX_API_ERROR);
        }
        if (m_kind == Kind::eRaster)
        {
            // The renderer's table has no EXPORT_ONLY; it keeps host pixels mappable, which EXPORT_ONLY permits.
            return m_raster->set_enabled(renderer, mode != ISAACSIM_DMA_BUF_OUTPUT_DISABLED);
        }
        if (m_kind == Kind::eRefusing && renderer)
        {
            // Every output keeps its host pixels, which EXPORT_ONLY permits.
            return _status(OVRTX_API_SUCCESS);
        }
        reason = m_kind == Kind::eRefusing ? "DMA-BUF output requires a renderer" : "No DMA-BUF output";
        return _status(OVRTX_API_ERROR);
    }

    /**
     * @brief Lease an output's image; the caller holds the renderer lock.
     * @param[out] image The lease, or noLease() on failure.
     * @return The library's status, or an error for an output that leases nothing.
     */
    ovrtx_result_t acquire(ovrtx_renderer_t* renderer,
                           ovrtx_render_var_output_handle_t output,
                           ovrtx_timeout_t timeout,
                           isaacsim_dma_buf_output_v1& image) const
    {
        image = noLease();
        if (m_kind == Kind::eIsaacsim)
        {
            return m_isaacsim->acquire(renderer, output, timeout, &image);
        }
        if (m_kind != Kind::eRaster)
        {
            return _status(OVRTX_API_ERROR);
        }
        ovr_dma_buf_output_v1 native{};
        native.fd = -1;
        const auto result = m_raster->acquire(renderer, output, timeout, &native);
        if (result.status != OVRTX_API_SUCCESS)
        {
            return result;
        }
        // The records are distinct C types, so fields are copied rather than aliased.
        image.lease = native.lease;
        image.fd = native.fd;
        image.width = native.width;
        image.height = native.height;
        image.row_pitch_bytes = native.row_pitch_bytes;
        image.drm_format = native.drm_format;
        image.modifier = native.modifier;
        image.allocation_bytes = native.allocation_bytes;
        std::copy(std::begin(native.device_uuid), std::end(native.device_uuid), std::begin(image.device_uuid));
        return result;
    }

    /**
     * @brief Release a lease this output made, or nothing for null; any thread, no renderer lock needed.
     * @details Once per lease, after its other calls returned and its consumers finished their GPU reads.
     */
    void release(void* lease) const
    {
        if (m_kind == Kind::eIsaacsim)
        {
            m_isaacsim->release(lease);
        }
        else if (m_kind == Kind::eRaster)
        {
            m_raster->release(lease);
        }
    }

    /** @brief Keep a lease's allocation from being reused, before release(); any thread. */
    ovrtx_result_t abandon(void* lease) const
    {
        if (m_kind == Kind::eIsaacsim)
        {
            return m_isaacsim->abandon(lease);
        }
        if (m_kind == Kind::eRaster)
        {
            return m_raster->abandon(lease);
        }
        return _status(OVRTX_API_ERROR);
    }

private:
    enum class Kind
    {
        eNone,
        eIsaacsim,
        eRaster,
        eRefusing,
    };

    static ovrtx_result_t _status(ovrtx_api_status_t value)
    {
        ovrtx_result_t result{};
        result.status = value;
        return result;
    }

    Kind m_kind = Kind::eNone;
    const isaacsim_dma_buf_output_extension_v1* m_isaacsim = nullptr;
    const ovr_dma_buf_output_extension_v2* m_raster = nullptr;
};

} // namespace details
} // namespace manager
} // namespace rendering
} // namespace isaacsim
