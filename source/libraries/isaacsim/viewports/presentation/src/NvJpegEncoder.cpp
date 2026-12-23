// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "isaacsim/viewports/presentation/NvJpegEncoder.hpp"

#include "Pixels.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/cuda/ToolkitLibrary.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
namespace isaacsim
{
namespace viewports
{
namespace presentation
{
namespace
{
namespace ca = common::array;
// Values from nvjpeg.h and cuda_runtime_api.h; the module loads both libraries at runtime and includes neither header.
constexpr int g_kNvJpegCssYuv444 = 0; // NVJPEG_CSS_444
constexpr int g_kNvJpegInputRgbInterleaved = 5; // NVJPEG_INPUT_RGBI
constexpr int g_kCudaMemcpyHostToDevice = 1; // cudaMemcpyHostToDevice
constexpr int64_t g_kMaxExtent = 16384;
common::system::SharedLibrary openLibrary(const std::vector<std::string>& candidates,
                                          common::cuda::ToolkitLibrary library,
                                          const char* name)
{
    std::vector<std::filesystem::path> paths;
    paths.reserve(candidates.size());
    for (const auto& candidate : candidates)
    {
        paths.push_back(std::filesystem::u8path(candidate));
    }
    if (paths.empty())
    {
        paths = common::cuda::getToolkitLibraryCandidates(library);
    }
    auto result = common::system::SharedLibrary::openFirst(paths);
    if (!result.isLoaded())
    {
        throw std::runtime_error(std::string(name) + " library is not loadable: " + result.getError());
    }
    return result;
}
// nvJPEG's stable C ABI uses opaque handles and a four-plane image descriptor.
struct Image
{
    unsigned char* channel[4]{};
    size_t pitch[4]{};
};
// DeviceGuard reports CUDA failures as CudaRuntimeError, which is not a std::runtime_error and which Python maps to
// IsaacSimException once isaacsim.common.exceptions is imported. This API documents std::runtime_error instead.
void selectDevice(std::optional<ca::DeviceGuard>& guard, int ordinal)
{
    try
    {
        guard.emplace(ordinal);
    }
    catch (const common::exceptions::CudaRuntimeError& error)
    {
        throw std::runtime_error(error.what());
    }
}
void check(int status, const char* operation)
{
    if (status)
    {
        throw std::runtime_error(std::string(operation) + " failed with status " + std::to_string(status));
    }
}
}
class NvJpegEncoder::State
{
public:
    common::system::SharedLibrary jpeg, cuda;
    int ordinal = 0;
    int (*create)(void**);
    int (*stateCreate)(void*, void**, void*);
    int (*paramsCreate)(void*, void**, void*);
    int (*setQuality)(void*, int, void*);
    int (*setSampling)(void*, int, void*);
    int (*destroy)(void*);
    int (*stateDestroy)(void*);
    int (*paramsDestroy)(void*);
    int (*encode)(void*, void*, void*, const Image*, int, int, int, void*);
    int (*retrieve)(void*, void*, unsigned char*, size_t*, void*);
    int (*allocate)(void**, size_t);
    int (*release)(void*);
    int (*copy)(void*, const void*, size_t, int);
    int (*synchronize)(void*);
    void* handle = nullptr;
    void* state = nullptr;
    void* params = nullptr;
    void* device = nullptr;
    size_t capacity = 0;
    std::vector<uint8_t> rgb;
    std::mutex lock;
    State(const std::vector<std::string>& nvjpeg, const std::vector<std::string>& cudart)
        : jpeg(openLibrary(nvjpeg, common::cuda::ToolkitLibrary::eNvJpeg, "nvJPEG")),
          cuda(openLibrary(cudart, common::cuda::ToolkitLibrary::eRuntime, "CUDA runtime"))
    {
        create = jpeg.getFunction<decltype(create)>("nvjpegCreateSimple");
        stateCreate = jpeg.getFunction<decltype(stateCreate)>("nvjpegEncoderStateCreate");
        paramsCreate = jpeg.getFunction<decltype(paramsCreate)>("nvjpegEncoderParamsCreate");
        setQuality = jpeg.getFunction<decltype(setQuality)>("nvjpegEncoderParamsSetQuality");
        setSampling = jpeg.getFunction<decltype(setSampling)>("nvjpegEncoderParamsSetSamplingFactors");
        destroy = jpeg.getFunction<decltype(destroy)>("nvjpegDestroy");
        stateDestroy = jpeg.getFunction<decltype(stateDestroy)>("nvjpegEncoderStateDestroy");
        paramsDestroy = jpeg.getFunction<decltype(paramsDestroy)>("nvjpegEncoderParamsDestroy");
        encode = jpeg.getFunction<decltype(encode)>("nvjpegEncodeImage");
        retrieve = jpeg.getFunction<decltype(retrieve)>("nvjpegEncodeRetrieveBitstream");
        allocate = cuda.getFunction<decltype(allocate)>("cudaMalloc");
        release = cuda.getFunction<decltype(release)>("cudaFree");
        copy = cuda.getFunction<decltype(copy)>("cudaMemcpy");
        synchronize = cuda.getFunction<decltype(synchronize)>("cudaStreamSynchronize");
    }
    ~State()
    {
        if (!handle && !device)
        {
            return;
        }
        try
        {
            ca::DeviceGuard guard(ca::Device::Cuda(ordinal));
            close();
        }
        catch (...)
        {
            // CUDA may already be unavailable during process shutdown.
        }
    }
    void close() noexcept
    {
        if (device)
        {
            release(device);
            device = nullptr;
            capacity = 0;
        }
        if (params)
        {
            paramsDestroy(params);
            params = nullptr;
        }
        if (state)
        {
            stateDestroy(state);
            state = nullptr;
        }
        if (handle)
        {
            destroy(handle);
            handle = nullptr;
        }
    }
};
NvJpegEncoder::NvJpegEncoder(std::vector<std::string> nvjpeg, std::vector<std::string> cudart, int quality, int device)
{
    if (quality < 1 || quality > 100)
    {
        throw std::invalid_argument("nvJPEG quality must be in [1, 100], got " + std::to_string(quality));
    }
    if (device < 0)
    {
        throw std::invalid_argument("nvJPEG device must be a CUDA ordinal of at least 0, got " + std::to_string(device));
    }
    m_state = std::make_unique<State>(nvjpeg, cudart);
    m_state->ordinal = device;
    std::optional<ca::DeviceGuard> guard;
    selectDevice(guard, device);
    check(m_state->create(&m_state->handle), "nvjpeg create");
    check(m_state->stateCreate(m_state->handle, &m_state->state, nullptr), "nvjpeg state create");
    check(m_state->paramsCreate(m_state->handle, &m_state->params, nullptr), "nvjpeg params create");
    check(m_state->setQuality(m_state->params, quality, nullptr), "nvjpeg set quality");
    check(m_state->setSampling(m_state->params, g_kNvJpegCssYuv444, nullptr), "nvjpeg set 4:4:4 sampling");
}
NvJpegEncoder::~NvJpegEncoder()
{
    try
    {
        close();
    }
    catch (...)
    {
    }
}
std::vector<uint8_t> NvJpegEncoder::encode(const ca::Array& input)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.presentation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "NvJpegEncoder.encode");

    const auto& shape = input.shape();
    if (!input.device().isCpu() || input.dtype() != ca::Dtype::UInt8() || shape.ndim() != 3 ||
        (shape[2] != 3 && shape[2] != 4) || shape[0] < 1 || shape[1] < 1 || shape[0] > g_kMaxExtent ||
        shape[1] > g_kMaxExtent)
    {
        throw std::invalid_argument(
            "nvJPEG expects CPU uint8 pixels of shape (H, W, 3 or 4) with H and W in [1, 16384], got " +
            describePixels(input));
    }
    std::lock_guard<std::mutex> guard(m_state->lock);
    if (!m_state->handle)
    {
        throw std::runtime_error("nvJPEG encoder is closed");
    }
    std::optional<ca::DeviceGuard> deviceGuard;
    selectDevice(deviceGuard, m_state->ordinal);
    const auto pixels = input.contiguous();
    const auto* data = static_cast<const uint8_t*>(pixels.data());
    const size_t count = size_t(shape[0]) * shape[1], size = count * 3;
    if (shape[2] == 4)
    {
        m_state->rgb.resize(size);
        for (size_t pixel = 0; pixel < count; ++pixel)
        {
            std::memcpy(m_state->rgb.data() + pixel * 3, data + pixel * 4, 3);
        }
        data = m_state->rgb.data();
    }
    if (m_state->capacity < size)
    {
        if (m_state->device)
        {
            check(m_state->release(m_state->device), "CUDA free");
            m_state->device = nullptr;
        }
        m_state->capacity = 0;
        check(m_state->allocate(&m_state->device, size), "CUDA allocate");
        m_state->capacity = size;
    }
    check(m_state->copy(m_state->device, data, size, g_kCudaMemcpyHostToDevice), "CUDA image upload");
    Image image;
    image.channel[0] = static_cast<unsigned char*>(m_state->device);
    image.pitch[0] = shape[1] * 3;
    check(m_state->encode(m_state->handle, m_state->state, m_state->params, &image, g_kNvJpegInputRgbInterleaved,
                          shape[1], shape[0], nullptr),
          "nvjpeg encode image");
    size_t length = 0;
    check(m_state->retrieve(m_state->handle, m_state->state, nullptr, &length, nullptr), "nvjpeg bitstream size");
    std::vector<uint8_t> result(length);
    check(m_state->retrieve(m_state->handle, m_state->state, result.data(), &length, nullptr),
          "nvjpeg retrieve bitstream");
    check(m_state->synchronize(nullptr), "CUDA encode completion");
    result.resize(length);
    return result;
}
void NvJpegEncoder::close()
{
    std::lock_guard<std::mutex> guard(m_state->lock);
    if (!m_state->handle && !m_state->device)
    {
        return;
    }
    std::optional<ca::DeviceGuard> deviceGuard;
    selectDevice(deviceGuard, m_state->ordinal);
    m_state->close();
}
}
}
}
