// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Test renderer library: links a real one, so every ovrtx_ entry point resolves to it, and adds the DMA-BUF output
// extension with memfd-backed images. See DmaBufOutputLibrary.hpp.
#include "DmaBufOutputLibrary.hpp"

#include <isaacsim/rendering/registration/DmaBufOutput.h>
#include <ovr/extensions.h>
#include <ovrtx/ovrtx.h>
#include <sys/mman.h>
#include <sys/types.h>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <iterator>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <string_view>
#include <unistd.h>
#include <vector>

namespace
{
std::atomic<uint64_t> g_setEnabled{ 0 };
std::atomic<uint64_t> g_rejectedSelections{ 0 };
std::atomic<uint64_t> g_created{ 0 };
// Mode of the last accepted set_enabled() call of any renderer.
std::atomic<int32_t> g_exportMode{ ISAACSIM_DMA_BUF_OUTPUT_DISABLED };
std::atomic<uint64_t> g_refusedMaps{ 0 };
std::atomic<bool> g_skipAll{ false };
std::atomic<DmaBufOutputMapFault> g_mapFault{ DmaBufOutputMapFault::eNone };
// Copies of a mapped output's first tensor that eInvalidTensor describes, valid until the next map on this thread.
thread_local ovrtx_render_var_tensor_t g_faultyTensor{};
thread_local DLTensor g_faultyDl{};
// Set once a renderer exists, which a library that offers its output only after initialization waits for.
std::atomic<bool> g_initialized{ false };
std::mutex g_stateMutex;
// The export mode each renderer selected.
std::map<ovrtx_renderer_t*, int32_t> g_modes;
// Outputs of the current step whose host pixels the library skipped.
std::set<ovrtx_render_var_output_handle_t> g_skipped;
std::atomic<uint64_t> g_acquired{ 0 };
std::atomic<uint64_t> g_released{ 0 };
std::atomic<uint64_t> g_abandoned{ 0 };
std::atomic<uint64_t> g_steps{ 0 };
// Outputs of the current step whose RenderVar path ends in HdrColor, which some map faults apply to.
std::set<ovrtx_render_var_output_handle_t> g_hdrOutputs;
std::atomic<DmaBufOutputMode> g_mode{ DmaBufOutputMode::eExport };
constexpr std::string_view g_kDroppedVarSuffix = "HdrColor";

constexpr uint32_t g_kDrmFormatXbgr8888 = 0x34324258;

/** @brief One leased image: a memfd holding the pixels with a padded row pitch. */
struct Lease
{
    int fd = -1;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t pitch = 0;
};

ovrtx_result_t result(ovrtx_api_status_t status)
{
    ovrtx_result_t value{};
    value.status = status;
    return value;
}

/** @brief The real renderer library's entry point that this library replaces. */
template <class Function>
Function next(const char* name)
{
    auto function = reinterpret_cast<Function>(dlsym(RTLD_NEXT, name));
    if (!function)
    {
        std::fprintf(stderr, "The DMA-BUF output test library does not link a renderer library providing %s\n", name);
        std::abort();
    }
    return function;
}

decltype(&ovrtx_map_render_var_output) nextMap()
{
    static const auto s_kNext = next<decltype(&ovrtx_map_render_var_output)>("ovrtx_map_render_var_output");
    return s_kNext;
}

/** @brief Whether a renderer selected ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY; the caller holds the state lock. */
bool exportsOnly(ovrtx_renderer_t* renderer)
{
    const auto mode = g_modes.find(renderer);
    return mode != g_modes.end() && mode->second == ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY;
}

/** @brief Record that the library skipped an output's host pixels, if the renderer's export mode lets it. */
void skipHostPixels(ovrtx_renderer_t* renderer, ovrtx_render_var_output_handle_t output)
{
    std::lock_guard<std::mutex> lock(g_stateMutex);
    if (exportsOnly(renderer))
    {
        g_skipped.insert(output);
    }
}

/** @brief Width and height of a host RGBA8 tensor with packed rows, or zeros for any other output. */
bool packedRgba8(const DLTensor& tensor, uint32_t& width, uint32_t& height)
{
    if (tensor.device.device_type != kDLCPU || tensor.ndim < 2 || tensor.ndim > 3 || tensor.dtype.code != kDLUInt ||
        tensor.dtype.bits != 8)
    {
        return false;
    }
    const int64_t channels = tensor.ndim == 3 ? tensor.shape[2] : 1;
    if (channels * tensor.dtype.lanes != 4)
    {
        return false;
    }
    if (tensor.strides)
    {
        int64_t expected = 1;
        for (int32_t axis = tensor.ndim - 1; axis >= 0; --axis)
        {
            if (tensor.strides[axis] != expected)
            {
                return false;
            }
            expected *= tensor.shape[axis];
        }
    }
    height = static_cast<uint32_t>(tensor.shape[0]);
    width = static_cast<uint32_t>(tensor.shape[1]);
    return width > 0 && height > 0;
}

ovrtx_result_t setEnabled(ovrtx_renderer_t* renderer, int mode)
{
    // A rejected selection keeps the previous one.
    if (mode < ISAACSIM_DMA_BUF_OUTPUT_DISABLED || mode > ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY ||
        g_mode == DmaBufOutputMode::eRejectSelection)
    {
        ++g_rejectedSelections;
        return result(OVRTX_API_ERROR);
    }
    ++g_setEnabled;
    g_exportMode = mode;
    std::lock_guard<std::mutex> lock(g_stateMutex);
    g_modes[renderer] = mode;
    return result(OVRTX_API_SUCCESS);
}

ovrtx_result_t acquire(ovrtx_renderer_t* renderer,
                       ovrtx_render_var_output_handle_t output,
                       ovrtx_timeout_t timeout,
                       isaacsim_dma_buf_output_v1* image)
{
    *image = isaacsim_dma_buf_output_v1{};
    image->fd = -1;
    if (g_mode == DmaBufOutputMode::eFail)
    {
        return result(OVRTX_API_ERROR);
    }
    if (g_mode == DmaBufOutputMode::eFailWithoutPixels)
    {
        skipHostPixels(renderer, output);
        return result(OVRTX_API_ERROR);
    }
    const ovrtx_map_output_description_t description{ OVRTX_MAP_DEVICE_TYPE_CPU, 0 };
    ovrtx_render_var_output_t mapped{};
    if (nextMap()(renderer, output, &description, timeout, &mapped).status != OVRTX_API_SUCCESS)
    {
        return result(OVRTX_API_ERROR);
    }
    auto* lease = new Lease();
    bool copied = false;
    if (mapped.status != OVRTX_EVENT_FAILURE && mapped.num_tensors > 0 && mapped.tensors[0].dl &&
        packedRgba8(*mapped.tensors[0].dl, lease->width, lease->height))
    {
        const DLTensor& tensor = *mapped.tensors[0].dl;
        lease->pitch = dmaBufOutputPitch(lease->width);
        const size_t bytes = size_t{ lease->pitch } * lease->height;
        lease->fd = memfd_create("isaacsim-test-dma-buf-output", MFD_CLOEXEC);
        if (lease->fd >= 0 && ftruncate(lease->fd, static_cast<off_t>(bytes)) == 0)
        {
            void* memory = mmap(nullptr, bytes, PROT_WRITE, MAP_SHARED, lease->fd, 0);
            if (memory != MAP_FAILED)
            {
                const auto* source = static_cast<const uint8_t*>(tensor.data) + tensor.byte_offset;
                for (uint32_t row = 0; row < lease->height; ++row)
                {
                    std::memcpy(static_cast<uint8_t*>(memory) + size_t{ row } * lease->pitch,
                                source + size_t{ row } * lease->width * 4, size_t{ lease->width } * 4);
                }
                munmap(memory, bytes);
                copied = true;
            }
        }
    }
    ovrtx_unmap_render_var_output(renderer, mapped.map_handle, ovrtx_cuda_sync_t{ 0, 0 });
    if (!copied)
    {
        if (lease->fd >= 0)
        {
            close(lease->fd);
        }
        delete lease;
        return result(OVRTX_API_ERROR);
    }
    ++g_acquired;
    // A lease that the caller must refuse keeps host pixels, so the caller can fall back to them.
    if (g_mode == DmaBufOutputMode::eExport)
    {
        skipHostPixels(renderer, output);
    }
    image->lease = lease;
    image->fd = lease->fd;
    image->width = lease->width;
    image->height = lease->height;
    image->row_pitch_bytes = lease->pitch;
    image->drm_format =
        g_mode == DmaBufOutputMode::eWrongFormat ? g_kDrmFormatXbgr8888 : ISAACSIM_DMA_BUF_OUTPUT_DRM_FORMAT;
    image->modifier = 0;
    image->allocation_bytes = uint64_t{ lease->pitch } * lease->height;
    switch (g_mode.load())
    {
    case DmaBufOutputMode::eNoDescriptor:
        image->fd = -1;
        break;
    case DmaBufOutputMode::eZeroWidth:
        image->width = 0;
        break;
    case DmaBufOutputMode::eShortPitch:
        image->row_pitch_bytes = lease->width * 4 - 1;
        break;
    case DmaBufOutputMode::eShortAllocation:
        image->allocation_bytes -= 1;
        break;
    default:
        break;
    }
    return result(OVRTX_API_SUCCESS);
}

void release(void* opaque)
{
    auto* lease = static_cast<Lease*>(opaque);
    if (!lease)
    {
        return;
    }
    ++g_released;
    close(lease->fd);
    delete lease;
}

ovrtx_result_t copyToHost(void* opaque, uint8_t* destination, uint64_t destinationBytes)
{
    const auto* lease = static_cast<const Lease*>(opaque);
    const uint64_t row = uint64_t{ lease->width } * 4;
    if (destinationBytes < row * lease->height)
    {
        return result(OVRTX_API_ERROR);
    }
    for (uint32_t index = 0; index < lease->height; ++index)
    {
        const off_t offset = static_cast<off_t>(index) * lease->pitch;
        if (pread(lease->fd, destination + index * row, row, offset) != static_cast<ssize_t>(row))
        {
            return result(OVRTX_API_ERROR);
        }
    }
    return result(OVRTX_API_SUCCESS);
}

ovrtx_result_t acquireDeferred(ovrtx_renderer_t* renderer,
                               ovrtx_render_var_output_handle_t output,
                               isaacsim_dma_buf_output_v1* image)
{
    return acquire(renderer, output, ovrtx_timeout_infinite, image);
}

ovrtx_result_t wait(void*, ovrtx_timeout_t)
{
    return result(OVRTX_API_SUCCESS);
}

ovrtx_result_t abandon(void*)
{
    ++g_abandoned;
    return result(OVRTX_API_SUCCESS);
}

/** @brief The renderer's record of a lease, as its ovrtx.raster.dma_buf_output.v2 table returns it. */
ovrtx_result_t toRaster(ovrtx_result_t acquired, const isaacsim_dma_buf_output_v1& image, ovr_dma_buf_output_v1* native)
{
    native->lease = image.lease;
    native->fd = image.fd;
    native->width = image.width;
    native->height = image.height;
    native->row_pitch_bytes = image.row_pitch_bytes;
    native->drm_format = image.drm_format;
    native->modifier = image.modifier;
    native->allocation_bytes = image.allocation_bytes;
    std::copy(std::begin(image.device_uuid), std::end(image.device_uuid), std::begin(native->device_uuid));
    return acquired;
}

ovrtx_result_t acquireRaster(ovrtx_renderer_t* renderer,
                             ovrtx_render_var_output_handle_t output,
                             ovrtx_timeout_t timeout,
                             ovr_dma_buf_output_v1* native)
{
    isaacsim_dma_buf_output_v1 image{};
    const auto acquired = acquire(renderer, output, timeout, &image);
    return toRaster(acquired, image, native);
}

ovrtx_result_t acquireRasterDeferred(ovrtx_renderer_t* renderer,
                                     ovrtx_render_var_output_handle_t output,
                                     ovr_dma_buf_output_v1* native)
{
    return acquireRaster(renderer, output, ovrtx_timeout_infinite, native);
}

/** @brief Whether a RenderVar path ends in HdrColor. */
bool isHdrColor(const ovx_string_t& path)
{
    const std::string_view view(path.ptr, path.length);
    return view.size() >= g_kDroppedVarSuffix.size() &&
           view.substr(view.size() - g_kDroppedVarSuffix.size()) == g_kDroppedVarSuffix;
}

/** @brief Remember the step's HdrColor outputs, which some map faults apply to. */
void recordHdrOutputs(const ovrtx_render_product_set_outputs_t& outputs)
{
    std::lock_guard<std::mutex> lock(g_stateMutex);
    for (size_t product = 0; product < outputs.output_count; ++product)
    {
        const auto& frames = outputs.outputs[product];
        for (size_t frame = 0; frame < frames.output_frame_count; ++frame)
        {
            const auto& vars = frames.output_frames[frame];
            for (size_t var = 0; var < vars.render_var_count; ++var)
            {
                if (isHdrColor(vars.output_render_vars[var].render_var_path))
                {
                    g_hdrOutputs.insert(vars.output_render_vars[var].output_handle);
                }
            }
        }
    }
}

std::atomic<DmaBufOutputFetchFault> g_fetchFault{ DmaBufOutputFetchFault::eNone };
constexpr std::string_view g_kFramelessProduct = "/Render/Product";
// Altered results of the calling thread's last fetch; valid until its next fetch, as the renderer reads them before.
thread_local std::vector<ovrtx_render_product_output_t> g_tlsProducts;
thread_local std::vector<ovrtx_render_product_frame_output_t> g_tlsFrames;
thread_local std::vector<ovrtx_render_product_render_var_output_t> g_tlsVars;

/** @brief Apply the fetch fault to results the renderer library returned. */
void alterResults(ovrtx_render_product_set_outputs_t& outputs)
{
    const auto fault = g_fetchFault.load();
    if (fault == DmaBufOutputFetchFault::eNone)
    {
        return;
    }
    g_tlsProducts.assign(outputs.outputs, outputs.outputs + outputs.output_count);
    size_t frameCount = 0;
    size_t varCount = 0;
    for (const auto& product : g_tlsProducts)
    {
        frameCount += product.output_frame_count;
        for (size_t index = 0; index < product.output_frame_count; ++index)
        {
            varCount += product.output_frames[index].render_var_count;
        }
    }
    // Reserved, so the pointers into them stay valid.
    g_tlsFrames.clear();
    g_tlsFrames.reserve(frameCount);
    g_tlsVars.clear();
    g_tlsVars.reserve(varCount);
    for (auto& product : g_tlsProducts)
    {
        if (fault == DmaBufOutputFetchFault::eNoProductFrames &&
            std::string_view(product.render_product_path.ptr, product.render_product_path.length) == g_kFramelessProduct)
        {
            product.output_frames = nullptr;
            product.output_frame_count = 0;
            continue;
        }
        const size_t firstFrame = g_tlsFrames.size();
        for (size_t index = 0; index < product.output_frame_count; ++index)
        {
            auto frame = product.output_frames[index];
            const size_t firstVar = g_tlsVars.size();
            for (size_t var = 0; var < frame.render_var_count; ++var)
            {
                const auto& output = frame.output_render_vars[var];
                const bool dropped = fault == DmaBufOutputFetchFault::eDropHdrColor && isHdrColor(output.render_var_path);
                if (!dropped)
                {
                    g_tlsVars.push_back(output);
                }
            }
            frame.output_render_vars = g_tlsVars.data() + firstVar;
            frame.render_var_count = g_tlsVars.size() - firstVar;
            g_tlsFrames.push_back(frame);
        }
        product.output_frames = g_tlsFrames.data() + firstFrame;
    }
    outputs.outputs = g_tlsProducts.data();
}

const isaacsim_dma_buf_output_extension_v1 g_kExtension{
    1, setEnabled, acquire, release, copyToHost, acquireDeferred, wait, abandon,
};
// The renderer's table passes set_enabled() 0 or 1, which never lets the library skip host pixels.
const ovr_dma_buf_output_extension_v2 g_kRasterExtension{
    2, setEnabled, acquireRaster, release, copyToHost, acquireRasterDeferred, wait, abandon,
};
const ovr_provider_identity_v1 g_kIdentity{ 1, "test" };

/** @brief An environment variable read when the library loads, or empty. */
std::string environment(const char* name)
{
    const char* value = std::getenv(name);
    return value ? value : "";
}
}

extern "C"
{
    __attribute__((visibility("default"))) ovrtx_result_t ovrtx_map_render_var_output(
        ovrtx_renderer_t* renderer,
        ovrtx_render_var_output_handle_t output,
        const ovrtx_map_output_description_t* description,
        ovrtx_timeout_t timeout,
        ovrtx_render_var_output_t* mapped)
    {
        bool skipAll = false;
        bool failHdr = false;
        {
            std::lock_guard<std::mutex> lock(g_stateMutex);
            if (g_skipped.erase(output) ||
                (g_mapFault == DmaBufOutputMapFault::eRefuseHdrColor && g_hdrOutputs.count(output) != 0))
            {
                ++g_refusedMaps;
                return result(OVRTX_API_ERROR);
            }
            skipAll = g_skipAll && exportsOnly(renderer);
            if (g_mapFault == DmaBufOutputMapFault::eFailHdrColor && g_hdrOutputs.count(output) != 0)
            {
                failHdr = true;
            }
        }
        const auto mappedResult = nextMap()(renderer, output, description, timeout, mapped);
        uint32_t width = 0;
        uint32_t height = 0;
        if (skipAll && mappedResult.status == OVRTX_API_SUCCESS && mapped->num_tensors > 0 && mapped->tensors[0].dl &&
            packedRgba8(*mapped->tensors[0].dl, width, height))
        {
            // The library skipped host pixels of every RGBA8 output while rendering the step.
            ovrtx_unmap_render_var_output(renderer, mapped->map_handle, ovrtx_cuda_sync_t{ 0, 0 });
            ++g_refusedMaps;
            return result(OVRTX_API_ERROR);
        }
        if (mappedResult.status != OVRTX_API_SUCCESS || mapped->num_tensors == 0 || !mapped->tensors[0].dl)
        {
            return mappedResult;
        }
        switch (failHdr ? DmaBufOutputMapFault::eEventFailure : g_mapFault.load())
        {
        case DmaBufOutputMapFault::eInvalidTensor:
            // A copy, so the library's mapping is never written; the caller unmaps it by its handle.
            g_faultyDl = *mapped->tensors[0].dl;
            g_faultyDl.ndim = 5;
            g_faultyTensor = mapped->tensors[0];
            g_faultyTensor.dl = &g_faultyDl;
            mapped->tensors = &g_faultyTensor;
            mapped->num_tensors = 1;
            break;
        case DmaBufOutputMapFault::eEventFailure:
        {
            ovrtx_unmap_render_var_output(renderer, mapped->map_handle, ovrtx_cuda_sync_t{ 0, 0 });
            static const char s_kMessage[] = "the test library failed the output";
            *mapped = ovrtx_render_var_output_t{};
            mapped->status = OVRTX_EVENT_FAILURE;
            mapped->error_message = { s_kMessage, sizeof(s_kMessage) - 1 };
            mapped->map_handle = OVRTX_INVALID_RENDER_VAR_OUTPUT_MAP_HANDLE;
            ++g_refusedMaps;
            break;
        }
        default:
            break;
        }
        return mappedResult;
    }

    __attribute__((visibility("default"))) ovrtx_enqueue_result_t ovrtx_step_with_stage(ovrtx_renderer_t* renderer,
                                                                                        ovrtx_render_product_set_t products,
                                                                                        double deltaTime,
                                                                                        ovstage_ordinal_t ordinal,
                                                                                        ovrtx_step_result_handle_t* step)
    {
        static const auto s_kNext = next<decltype(&ovrtx_step_with_stage)>("ovrtx_step_with_stage");
        {
            // Output handles of earlier steps may be reused.
            std::lock_guard<std::mutex> lock(g_stateMutex);
            g_skipped.clear();
            g_hdrOutputs.clear();
        }
        ++g_steps;
        return s_kNext(renderer, products, deltaTime, ordinal, step);
    }

    __attribute__((visibility("default"))) ovrtx_result_t ovrtx_create_renderer(const ovrtx_config_t* config,
                                                                                ovrtx_renderer_t** renderer)
    {
        static const auto s_kNext = next<decltype(&ovrtx_create_renderer)>("ovrtx_create_renderer");
        const auto created = s_kNext(config, renderer);
        if (created.status == OVRTX_API_SUCCESS)
        {
            ++g_created;
            g_initialized = true;
        }
        return created;
    }

    __attribute__((visibility("default"))) ovrtx_result_t ovrtx_destroy_renderer(ovrtx_renderer_t* renderer)
    {
        static const auto s_kNext = next<decltype(&ovrtx_destroy_renderer)>("ovrtx_destroy_renderer");
        {
            std::lock_guard<std::mutex> lock(g_stateMutex);
            g_modes.erase(renderer);
        }
        return s_kNext(renderer);
    }

    __attribute__((visibility("default"))) ovrtx_result_t ovrtx_fetch_results(ovrtx_renderer_t* renderer,
                                                                              ovrtx_step_result_handle_t handle,
                                                                              ovrtx_timeout_t timeout,
                                                                              ovrtx_render_product_set_outputs_t* outputs)
    {
        static const auto s_kNext = next<decltype(&ovrtx_fetch_results)>("ovrtx_fetch_results");
        const auto fetched = s_kNext(renderer, handle, timeout, outputs);
        if (fetched.status == OVRTX_API_SUCCESS && outputs)
        {
            recordHdrOutputs(*outputs);
            alterResults(*outputs);
        }
        return fetched;
    }

    __attribute__((visibility("default"))) ovrtx_result_t ovrtx_query_extension(const char* name, const void** vtable)
    {
        static const std::string s_kTable = environment("ISAACSIM_TEST_DMA_BUF_OUTPUT_TABLE");
        static const std::string s_kLate = environment("ISAACSIM_TEST_DMA_BUF_OUTPUT_LATE");
        static const bool s_kRasterProvider = std::getenv("ISAACSIM_TEST_DMA_BUF_OUTPUT_RASTER_PROVIDER") != nullptr;
        const std::string_view requested = name ? name : "";
        const bool isaacsim = s_kTable.empty() || s_kTable == "isaacsim" || s_kTable == "both";
        const bool raster = s_kTable == "raster" || s_kTable == "both";
        // Late tables are offered only once a renderer exists, or with "second", once a second one does.
        const bool late = s_kLate == "second" ? g_created < 2 : !g_initialized;
        const bool isaacsimOffered = isaacsim && (s_kLate.empty() || !late);
        const bool rasterOffered = raster && (s_kLate.empty() || s_kLate == "isaacsim" || !late);
        if (requested == ISAACSIM_RENDERING_DMA_BUF_OUTPUT_V1 && isaacsimOffered)
        {
            *vtable = &g_kExtension;
            return result(OVRTX_API_SUCCESS);
        }
        if (requested == OVR_EXTENSION_DMA_BUF_OUTPUT_V2 && rasterOffered)
        {
            *vtable = &g_kRasterExtension;
            return result(OVRTX_API_SUCCESS);
        }
        if (requested == OVR_EXTENSION_PROVIDER_V1 && s_kRasterProvider)
        {
            *vtable = &g_kIdentity;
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
    __attribute__((visibility("default"))) DmaBufOutputCounts isaacsim_test_dma_buf_output_counts()
    {
        DmaBufOutputCounts counts;
        counts.setEnabled = g_setEnabled;
        counts.rejectedSelections = g_rejectedSelections;
        counts.mode = g_exportMode;
        counts.refusedMaps = g_refusedMaps;
        counts.created = g_created;
        counts.acquired = g_acquired;
        counts.released = g_released;
        counts.abandoned = g_abandoned;
        counts.steps = g_steps;
        return counts;
    }

    // NOLINTNEXTLINE(readability-identifier-naming): an exported C name that tests look up with dlsym.
    __attribute__((visibility("default"))) void isaacsim_test_dma_buf_output_set_mode(DmaBufOutputMode mode)
    {
        g_mode = mode;
    }

    // NOLINTNEXTLINE(readability-identifier-naming): an exported C name that tests look up with dlsym.
    __attribute__((visibility("default"))) void isaacsim_test_dma_buf_output_skip_all(bool skip)
    {
        g_skipAll = skip;
    }

    // NOLINTNEXTLINE(readability-identifier-naming): an exported C name that tests look up with dlsym.
    __attribute__((visibility("default"))) void isaacsim_test_dma_buf_output_set_map_fault(DmaBufOutputMapFault fault)
    {
        g_mapFault = fault;
    }

    // NOLINTNEXTLINE(readability-identifier-naming): an exported C name that tests look up with dlsym.
    __attribute__((visibility("default"))) void isaacsim_test_dma_buf_output_set_fetch_fault(DmaBufOutputFetchFault fault)
    {
        g_fetchFault = fault;
    }
}
