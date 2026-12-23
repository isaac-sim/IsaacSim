// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "DmaBufOutputTable.hpp"

#include <doctest/doctest.h>
#include <isaacsim/rendering/registration/DmaBufOutput.h>
#include <ovr/extensions.h>

#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace
{
namespace details = isaacsim::rendering::manager::details;

ovrtx_result_t result(ovrtx_api_status_t status)
{
    ovrtx_result_t value{};
    value.status = status;
    return value;
}

/** @brief What the stub tables were called with, and how they answer. */
struct Calls
{
    std::vector<int> isaacsimModes;
    std::vector<int> rasterEnabled;
    std::vector<void*> isaacsimReleased;
    std::vector<void*> rasterReleased;
    std::vector<void*> rasterAbandoned;
    ovrtx_api_status_t acquireStatus = OVRTX_API_SUCCESS;
};
Calls g_calls;

int g_lease = 0;

ovrtx_result_t isaacsimSetEnabled(ovrtx_renderer_t*, int mode)
{
    g_calls.isaacsimModes.push_back(mode);
    return result(OVRTX_API_SUCCESS);
}

ovrtx_result_t isaacsimAcquire(ovrtx_renderer_t*,
                               ovrtx_render_var_output_handle_t,
                               ovrtx_timeout_t,
                               isaacsim_dma_buf_output_v1* image)
{
    image->lease = &g_lease;
    image->fd = 7;
    return result(OVRTX_API_SUCCESS);
}

void isaacsimRelease(void* lease)
{
    g_calls.isaacsimReleased.push_back(lease);
}

ovrtx_result_t isaacsimCopy(void*, uint8_t*, uint64_t)
{
    return result(OVRTX_API_SUCCESS);
}

ovrtx_result_t isaacsimDeferred(ovrtx_renderer_t*, ovrtx_render_var_output_handle_t, isaacsim_dma_buf_output_v1*)
{
    return result(OVRTX_API_SUCCESS);
}

ovrtx_result_t leaseCall(void*, ovrtx_timeout_t)
{
    return result(OVRTX_API_SUCCESS);
}

ovrtx_result_t isaacsimAbandon(void*)
{
    return result(OVRTX_API_SUCCESS);
}

ovrtx_result_t rasterSetEnabled(ovrtx_renderer_t*, int enabled)
{
    g_calls.rasterEnabled.push_back(enabled);
    return result(OVRTX_API_SUCCESS);
}

/** @brief Fills every field with a distinct value, even when failing, as a careless library might. */
ovrtx_result_t rasterAcquire(ovrtx_renderer_t*,
                             ovrtx_render_var_output_handle_t,
                             ovrtx_timeout_t,
                             ovr_dma_buf_output_v1* native)
{
    native->lease = &g_lease;
    native->fd = 11;
    native->width = 13;
    native->height = 17;
    native->row_pitch_bytes = 19;
    native->drm_format = 23;
    native->modifier = 0x0100000000000029ULL;
    native->allocation_bytes = 31;
    for (uint8_t index = 0; index < 16; ++index)
    {
        native->device_uuid[index] = static_cast<uint8_t>(0xA0 + index);
    }
    return result(g_calls.acquireStatus);
}

void rasterRelease(void* lease)
{
    g_calls.rasterReleased.push_back(lease);
}

ovrtx_result_t rasterDeferred(ovrtx_renderer_t*, ovrtx_render_var_output_handle_t, ovr_dma_buf_output_v1*)
{
    return result(OVRTX_API_SUCCESS);
}

ovrtx_result_t rasterAbandon(void* lease)
{
    g_calls.rasterAbandoned.push_back(lease);
    return result(OVRTX_API_SUCCESS);
}

const isaacsim_dma_buf_output_extension_v1 g_kIsaacsim{
    1, isaacsimSetEnabled, isaacsimAcquire, isaacsimRelease, isaacsimCopy, isaacsimDeferred, leaseCall, isaacsimAbandon,
};
const ovr_dma_buf_output_extension_v2 g_kRaster{
    2, rasterSetEnabled, rasterAcquire, rasterRelease, isaacsimCopy, rasterDeferred, leaseCall, rasterAbandon,
};
const ovr_dma_buf_output_extension_v1 g_kRasterV1{ 1, rasterSetEnabled, rasterAcquire, rasterRelease };
const ovr_provider_identity_v1 g_kIdentity{ 1, "test" };

/** @brief The tables a fake library offers to ovrtx_query_extension. */
struct Offered
{
    const void* isaacsim = nullptr;
    const void* raster = nullptr;
    const void* rasterV1 = nullptr;
    const void* identity = nullptr;
};
Offered g_offered;

ovrtx_result_t query(const char* name, const void** table)
{
    const std::string_view requested(name);
    const void* answer = requested == ISAACSIM_RENDERING_DMA_BUF_OUTPUT_V1 ? g_offered.isaacsim :
                         requested == OVR_EXTENSION_DMA_BUF_OUTPUT_V2      ? g_offered.raster :
                         requested == OVR_EXTENSION_DMA_BUF_OUTPUT_V1      ? g_offered.rasterV1 :
                         requested == OVR_EXTENSION_PROVIDER_V1            ? g_offered.identity :
                                                                             nullptr;
    *table = answer;
    return result(answer ? OVRTX_API_SUCCESS : OVRTX_API_ERROR);
}

/** @brief The output selected from what the fake library offers now. */
details::DmaBufOutputTable selectOffered(const Offered& offered)
{
    g_offered = offered;
    return details::DmaBufOutputTable::select(details::discoverDmaBufOutput(&query));
}

/** @brief Which stub table a selection drives, told apart by the set_enabled() it calls. */
enum class Driven
{
    eNone,
    eIsaacsim,
    eRaster,
    eRefusing,
};

Driven driven(const details::DmaBufOutputTable& table)
{
    if (!table)
    {
        return Driven::eNone;
    }
    g_calls = {};
    std::string reason;
    auto* renderer = reinterpret_cast<ovrtx_renderer_t*>(&g_lease);
    const auto status = table.setEnabled(renderer, ISAACSIM_DMA_BUF_OUTPUT_EXPORT, reason).status;
    REQUIRE(status == OVRTX_API_SUCCESS);
    if (!g_calls.isaacsimModes.empty())
    {
        return Driven::eIsaacsim;
    }
    return g_calls.rasterEnabled.empty() ? Driven::eRefusing : Driven::eRaster;
}

/** @brief A record that holds stale values in every field. */
isaacsim_dma_buf_output_v1 staleRecord()
{
    isaacsim_dma_buf_output_v1 image{};
    std::memset(&image, 0xFF, sizeof(image));
    image.fd = 123;
    return image;
}

/** @brief Whether a record holds no lease and no stale field. */
bool emptyRecord(const isaacsim_dma_buf_output_v1& image)
{
    const uint8_t noDevice[16]{};
    return !image.lease && image.fd == -1 && image.width == 0 && image.height == 0 && image.row_pitch_bytes == 0 &&
           image.drm_format == 0 && image.modifier == 0 && image.allocation_bytes == 0 &&
           std::memcmp(image.device_uuid, noDevice, sizeof(noDevice)) == 0;
}
} // namespace

TEST_SUITE("Renderer DMA-BUF output table")
{
    TEST_CASE("the manager prefers Isaac Sim's table, then the renderer's, then a provider's identity")
    {
        isaacsim_dma_buf_output_extension_v1 incomplete = g_kIsaacsim;
        incomplete.abandon = nullptr;
        ovr_dma_buf_output_extension_v2 oldRaster = g_kRaster;
        oldRaster.version = 1;
        ovr_dma_buf_output_extension_v2 incompleteRaster = g_kRaster;
        incompleteRaster.wait = nullptr;
        const ovr_provider_identity_v1 unversioned{ 0, "test" };

        // A library that offers both, as the Vulkan provider did with Isaac Sim's table, uses Isaac Sim's.
        CHECK(driven(selectOffered({ &g_kIsaacsim, &g_kRaster, &g_kRasterV1, &g_kIdentity })) == Driven::eIsaacsim);
        CHECK(driven(selectOffered({ &incomplete, &g_kRaster, nullptr, &g_kIdentity })) == Driven::eRaster);
        CHECK(driven(selectOffered({ nullptr, &g_kRaster, nullptr, nullptr })) == Driven::eRaster);
        // Without abandon(), the renderer's version 1 table is not used, however the library labels it.
        CHECK(driven(selectOffered({ nullptr, &oldRaster, &g_kRasterV1, &g_kIdentity })) == Driven::eRefusing);
        CHECK(driven(selectOffered({ nullptr, &incompleteRaster, nullptr, &g_kIdentity })) == Driven::eRefusing);
        CHECK(driven(selectOffered({ nullptr, nullptr, &g_kRasterV1, nullptr })) == Driven::eNone);
        CHECK(driven(selectOffered({ &incomplete, nullptr, nullptr, &unversioned })) == Driven::eNone);
        CHECK(driven(selectOffered({})) == Driven::eNone);
        CHECK_FALSE(details::DmaBufOutputTable::select(details::discoverDmaBufOutput(nullptr)));
    }

    TEST_CASE("answers are only ever added, so a later preferred table replaces an earlier one")
    {
        details::DmaBufOutputDiscovery record;
        g_offered = { nullptr, nullptr, nullptr, &g_kIdentity };
        record.merge(details::discoverDmaBufOutput(&query));
        CHECK(driven(details::DmaBufOutputTable::select(record)) == Driven::eRefusing);
        g_offered = { nullptr, &g_kRaster, nullptr, &g_kIdentity };
        record.merge(details::discoverDmaBufOutput(&query));
        CHECK(driven(details::DmaBufOutputTable::select(record)) == Driven::eRaster);
        g_offered = { &g_kIsaacsim, &g_kRaster, nullptr, &g_kIdentity };
        record.merge(details::discoverDmaBufOutput(&query));
        CHECK(driven(details::DmaBufOutputTable::select(record)) == Driven::eIsaacsim);
        // A library that stops answering keeps what it answered.
        record.merge(details::discoverDmaBufOutput(nullptr));
        CHECK(driven(details::DmaBufOutputTable::select(record)) == Driven::eIsaacsim);
    }

    TEST_CASE("the renderer's table is enabled for both export modes, and never sees another mode")
    {
        const auto table = selectOffered({ nullptr, &g_kRaster, nullptr, nullptr });
        auto* renderer = reinterpret_cast<ovrtx_renderer_t*>(&g_lease);
        g_calls = {};
        std::string reason;
        CHECK(table.setEnabled(renderer, ISAACSIM_DMA_BUF_OUTPUT_DISABLED, reason).status == OVRTX_API_SUCCESS);
        CHECK(table.setEnabled(renderer, ISAACSIM_DMA_BUF_OUTPUT_EXPORT, reason).status == OVRTX_API_SUCCESS);
        CHECK(table.setEnabled(renderer, ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY, reason).status == OVRTX_API_SUCCESS);
        CHECK(reason.empty());
        CHECK(g_calls.rasterEnabled == std::vector<int>{ 0, 1, 1 });
        for (const int mode : { -1, 3 })
        {
            CAPTURE(mode);
            CHECK(table.setEnabled(renderer, mode, reason).status == OVRTX_API_ERROR);
            CHECK(reason == "Invalid DMA-BUF output mode " + std::to_string(mode));
        }
        CHECK(g_calls.rasterEnabled.size() == 3);
        // Isaac Sim's table receives the mode itself.
        const auto isaacsim = selectOffered({ &g_kIsaacsim, nullptr, nullptr, nullptr });
        CHECK(isaacsim.setEnabled(renderer, ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY, reason).status == OVRTX_API_SUCCESS);
        CHECK(g_calls.isaacsimModes == std::vector<int>{ ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY });
    }

    TEST_CASE("a lease of the renderer's table arrives field by field, and a failure leaves no stale field")
    {
        const auto table = selectOffered({ nullptr, &g_kRaster, nullptr, nullptr });
        auto image = staleRecord();
        g_calls = {};
        REQUIRE(table.acquire(nullptr, {}, ovrtx_timeout_infinite, image).status == OVRTX_API_SUCCESS);
        CHECK(image.lease == &g_lease);
        CHECK(image.fd == 11);
        CHECK(image.width == 13);
        CHECK(image.height == 17);
        CHECK(image.row_pitch_bytes == 19);
        CHECK(image.drm_format == 23);
        CHECK(image.modifier == 0x0100000000000029ULL);
        CHECK(image.allocation_bytes == 31);
        for (uint8_t index = 0; index < 16; ++index)
        {
            CHECK(image.device_uuid[index] == 0xA0 + index);
        }
        for (const auto status : { OVRTX_API_ERROR, OVRTX_API_TIMEOUT })
        {
            CAPTURE(static_cast<int>(status));
            g_calls.acquireStatus = status;
            image = staleRecord();
            CHECK(table.acquire(nullptr, {}, ovrtx_timeout_infinite, image).status == status);
            CHECK(emptyRecord(image));
        }
    }

    TEST_CASE("a lease returns to the table that made it")
    {
        details::DmaBufOutputDiscovery record;
        g_offered = { nullptr, &g_kRaster, nullptr, nullptr };
        record.merge(details::discoverDmaBufOutput(&query));
        const auto leasing = details::DmaBufOutputTable::select(record);
        auto image = staleRecord();
        g_calls = {};
        REQUIRE(leasing.acquire(nullptr, {}, ovrtx_timeout_infinite, image).status == OVRTX_API_SUCCESS);
        // A later attachment of the library selects Isaac Sim's table; the earlier lease is still the renderer's.
        g_offered = { &g_kIsaacsim, &g_kRaster, nullptr, nullptr };
        record.merge(details::discoverDmaBufOutput(&query));
        CHECK(driven(details::DmaBufOutputTable::select(record)) == Driven::eIsaacsim);
        g_calls = {};
        const auto copy = leasing;
        CHECK(copy.abandon(image.lease).status == OVRTX_API_SUCCESS);
        copy.release(image.lease);
        CHECK(g_calls.rasterAbandoned == std::vector<void*>{ &g_lease });
        CHECK(g_calls.rasterReleased == std::vector<void*>{ &g_lease });
        CHECK(g_calls.isaacsimReleased.empty());
    }

    TEST_CASE("a provider without a DMA-BUF table accepts every selection and leases nothing")
    {
        const auto table = selectOffered({ nullptr, nullptr, nullptr, &g_kIdentity });
        REQUIRE(table);
        auto* renderer = reinterpret_cast<ovrtx_renderer_t*>(&g_lease);
        std::string reason;
        for (const int mode :
             { ISAACSIM_DMA_BUF_OUTPUT_DISABLED, ISAACSIM_DMA_BUF_OUTPUT_EXPORT, ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY })
        {
            CAPTURE(mode);
            CHECK(table.setEnabled(renderer, mode, reason).status == OVRTX_API_SUCCESS);
            CHECK(reason.empty());
            CHECK(table.setEnabled(nullptr, mode, reason).status == OVRTX_API_ERROR);
            CHECK(reason == "DMA-BUF output requires a renderer");
        }
        CHECK(table.setEnabled(renderer, 3, reason).status == OVRTX_API_ERROR);
        CHECK(reason == "Invalid DMA-BUF output mode 3");
        auto image = staleRecord();
        CHECK(table.acquire(renderer, {}, ovrtx_timeout_infinite, image).status == OVRTX_API_ERROR);
        CHECK(emptyRecord(image));
        CHECK(table.abandon(nullptr).status == OVRTX_API_ERROR);
        table.release(nullptr);
    }
}
