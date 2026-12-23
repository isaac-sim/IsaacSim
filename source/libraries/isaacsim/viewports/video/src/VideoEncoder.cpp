// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "isaacsim/viewports/video/VideoEncoder.hpp"

#include <ffnvcodec/nvEncodeAPI.h>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/ManagedAccess.hpp>
#include <isaacsim/common/cuda/CudaRuntime.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <vpx/vp8cx.h>
#include <vpx/vpx_encoder.h>
#include <vpx/vpx_image.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cuda.h>
#include <exception>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace video
{
namespace
{
namespace ca = common::array;

class DriverLibrary
{
public:
    explicit DriverLibrary(const char* name)
    {
        // The NVIDIA driver installs these into the Windows system directory; never load a planted copy.
        common::system::LoadOptions options;
        options.search = common::system::SearchPolicy::eSystemDirectory;
        m_library = common::system::SharedLibrary::open(name, options);
        if (!m_library.isLoaded())
        {
            throw std::runtime_error(std::string("Cannot load NVIDIA driver library ") + name + ": " +
                                     m_library.getError());
        }
    }

    template <typename Function>
    Function load(const char* name)
    {
        void* address = m_library.getSymbol(name);
        if (!address)
        {
            throw std::runtime_error(std::string("NVIDIA driver is missing ") + name);
        }
        return reinterpret_cast<Function>(address);
    }

private:
    common::system::SharedLibrary m_library;
};

void checkCuda(CUresult result, const char* operation)
{
    if (result != CUDA_SUCCESS)
    {
        throw std::runtime_error(std::string(operation) + ": CUDA error " + std::to_string(result));
    }
}

template <typename Function>
Function loadCuda(const common::cuda::CudaRuntime& cuda, const char* name)
{
    const auto function = cuda.getFunction<Function>(name);
    if (!function)
    {
        throw std::runtime_error(std::string("NVIDIA driver is missing ") + name);
    }
    return function;
}

class NvidiaDriver
{
public:
#if defined(_WIN32)
    DriverLibrary encoder{ "nvEncodeAPI64.dll" };
#else
    DriverLibrary encoder{ "libnvidia-encode.so.1" };
#endif
    const common::cuda::CudaRuntime& cuda = common::cuda::CudaRuntime::getInstance();
    decltype(&cuDeviceGet) getDevice = loadCuda<decltype(&cuDeviceGet)>(cuda, "cuDeviceGet");
    decltype(&cuDevicePrimaryCtxRetain) retainContext =
        loadCuda<decltype(&cuDevicePrimaryCtxRetain)>(cuda, "cuDevicePrimaryCtxRetain");
    decltype(&cuDevicePrimaryCtxRelease) releaseContext =
        loadCuda<decltype(&cuDevicePrimaryCtxRelease)>(cuda, "cuDevicePrimaryCtxRelease_v2");
    decltype(&cuCtxPushCurrent) pushContext = loadCuda<decltype(&cuCtxPushCurrent)>(cuda, "cuCtxPushCurrent_v2");
    decltype(&cuCtxPopCurrent) popContext = loadCuda<decltype(&cuCtxPopCurrent)>(cuda, "cuCtxPopCurrent_v2");
    decltype(&cuMemAllocPitch) allocate = loadCuda<decltype(&cuMemAllocPitch)>(cuda, "cuMemAllocPitch_v2");
    decltype(&cuMemFree) free = loadCuda<decltype(&cuMemFree)>(cuda, "cuMemFree_v2");
    decltype(&cuMemcpy2D) copy = loadCuda<decltype(&cuMemcpy2D)>(cuda, "cuMemcpy2D_v2");
    decltype(&cuMemcpy3DPeer) copyPeer = loadCuda<decltype(&cuMemcpy3DPeer)>(cuda, "cuMemcpy3DPeer");
    decltype(&cuPointerGetAttribute) getPointerAttribute =
        loadCuda<decltype(&cuPointerGetAttribute)>(cuda, "cuPointerGetAttribute");
    decltype(&cuStreamSynchronize) synchronize = loadCuda<decltype(&cuStreamSynchronize)>(cuda, "cuStreamSynchronize");
    NV_ENCODE_API_FUNCTION_LIST functions{};

    NvidiaDriver()
    {
        using GetVersion = NVENCSTATUS(NVENCAPI*)(uint32_t*);
        uint32_t supportedVersion = 0;
        if (encoder.load<GetVersion>("NvEncodeAPIGetMaxSupportedVersion")(&supportedVersion) != NV_ENC_SUCCESS ||
            supportedVersion < ((NVENCAPI_MAJOR_VERSION << 4) | NVENCAPI_MINOR_VERSION))
        {
            throw std::runtime_error("NVIDIA driver does not support the required NVENC API version");
        }
        using CreateFunctions = NVENCSTATUS(NVENCAPI*)(NV_ENCODE_API_FUNCTION_LIST*);
        functions.version = NV_ENCODE_API_FUNCTION_LIST_VER;
        if (encoder.load<CreateFunctions>("NvEncodeAPICreateInstance")(&functions) != NV_ENC_SUCCESS)
        {
            throw std::runtime_error("Could not initialize the NVENC driver API");
        }
    }
};

class ContextScope
{
public:
    ContextScope(NvidiaDriver& driver, CUcontext context) : m_driver(driver)
    {
        checkCuda(m_driver.pushContext(context), "Activate video CUDA context");
    }
    ~ContextScope()
    {
        CUcontext previous = nullptr;
        m_driver.popContext(&previous);
    }
    ContextScope(const ContextScope&) = delete;
    ContextScope& operator=(const ContextScope&) = delete;

private:
    NvidiaDriver& m_driver;
};

class HardwareEncoder
{
public:
    explicit HardwareEncoder(NvidiaDriver& driver) : m_driver(driver)
    {
    }
    ~HardwareEncoder()
    {
        // All resources, including partial initialization, belong to this retained primary context.
        const bool current = m_context && m_driver.pushContext(m_context) == CUDA_SUCCESS;
        if (m_mapped)
        {
            m_driver.functions.nvEncUnmapInputResource(m_encoder, m_mapped);
        }
        if (m_registered)
        {
            m_driver.functions.nvEncUnregisterResource(m_encoder, m_registered);
        }
        if (m_output)
        {
            m_driver.functions.nvEncDestroyBitstreamBuffer(m_encoder, m_output);
        }
        if (m_encoder)
        {
            m_driver.functions.nvEncDestroyEncoder(m_encoder);
        }
        if (m_input && current)
        {
            m_driver.free(m_input);
        }
        if (current)
        {
            CUcontext previous = nullptr;
            m_driver.popContext(&previous);
        }
        if (m_context)
        {
            m_driver.releaseContext(m_device);
        }
    }
    HardwareEncoder(const HardwareEncoder&) = delete;
    HardwareEncoder& operator=(const HardwareEncoder&) = delete;

    void open(int width, int height, int ordinal, double fps, uint32_t bitrate)
    {
        m_width = width;
        m_height = height;
        m_ordinal = ordinal;
        checkCuda(m_driver.getDevice(&m_device, ordinal), "Select video CUDA device");
        checkCuda(m_driver.retainContext(&m_context, m_device), "Retain video CUDA context");
        ContextScope scope(m_driver, m_context);
        NV_ENC_OPEN_ENCODE_SESSION_EX_PARAMS session{};
        session.version = NV_ENC_OPEN_ENCODE_SESSION_EX_PARAMS_VER;
        session.device = m_context;
        session.deviceType = NV_ENC_DEVICE_TYPE_CUDA;
        session.apiVersion = NVENCAPI_VERSION;
        _check(m_driver.functions.nvEncOpenEncodeSessionEx(&session, &m_encoder), "Open NVENC session");
        NV_ENC_PRESET_CONFIG preset{};
        preset.version = NV_ENC_PRESET_CONFIG_VER;
        preset.presetCfg.version = NV_ENC_CONFIG_VER;
        _check(m_driver.functions.nvEncGetEncodePresetConfigEx(m_encoder, NV_ENC_CODEC_H264_GUID, NV_ENC_PRESET_P1_GUID,
                                                               NV_ENC_TUNING_INFO_ULTRA_LOW_LATENCY, &preset),
               "Read NVENC low latency preset");
        m_config = preset.presetCfg;
        m_config.profileGUID = NV_ENC_H264_PROFILE_BASELINE_GUID;
        m_config.gopLength = std::max(1, static_cast<int>(std::ceil(fps)));
        m_config.frameIntervalP = 1;
        m_config.frameFieldMode = NV_ENC_PARAMS_FRAME_FIELD_MODE_FRAME;
        m_config.rcParams.rateControlMode = NV_ENC_PARAMS_RC_CBR;
        m_config.rcParams.enableLookahead = 0;
        m_config.rcParams.zeroReorderDelay = 1;
        m_config.encodeCodecConfig.h264Config.idrPeriod = m_config.gopLength;
        m_config.encodeCodecConfig.h264Config.repeatSPSPPS = 1;
        m_config.encodeCodecConfig.h264Config.outputAUD = 1;
        // NVENC converts packed RGBA input to limited-range BT.709 YUV. Signal that matrix
        // explicitly so receivers do not interpret these samples as unspecified/BT.601.
        auto& color = m_config.encodeCodecConfig.h264Config.h264VUIParameters;
        color.videoSignalTypePresentFlag = 1;
        color.videoFormat = NV_ENC_VUI_VIDEO_FORMAT_UNSPECIFIED;
        color.videoFullRangeFlag = 0;
        color.colourDescriptionPresentFlag = 1;
        color.colourPrimaries = NV_ENC_VUI_COLOR_PRIMARIES_BT709;
        color.transferCharacteristics = NV_ENC_VUI_TRANSFER_CHARACTERISTIC_BT709;
        color.colourMatrix = NV_ENC_VUI_MATRIX_COEFFS_BT709;
        m_initialize.version = NV_ENC_INITIALIZE_PARAMS_VER;
        m_initialize.encodeGUID = NV_ENC_CODEC_H264_GUID;
        m_initialize.presetGUID = NV_ENC_PRESET_P1_GUID;
        m_initialize.tuningInfo = NV_ENC_TUNING_INFO_ULTRA_LOW_LATENCY;
        m_initialize.encodeWidth = m_initialize.darWidth = m_initialize.maxEncodeWidth = width;
        m_initialize.encodeHeight = m_initialize.darHeight = m_initialize.maxEncodeHeight = height;
        m_initialize.frameRateNum = std::max(1L, std::lround(fps * 1000000));
        m_initialize.frameRateDen = 1000000;
        m_initialize.enablePTD = 1;
        m_initialize.encodeConfig = &m_config;
        _setBitrate(bitrate);
        _check(m_driver.functions.nvEncInitializeEncoder(m_encoder, &m_initialize), "Initialize NVENC H.264");
        checkCuda(m_driver.allocate(&m_input, &m_pitch, size_t(width) * 4, height, 16), "Allocate owned NVENC input");
        NV_ENC_REGISTER_RESOURCE registration{};
        registration.version = NV_ENC_REGISTER_RESOURCE_VER;
        registration.resourceType = NV_ENC_INPUT_RESOURCE_TYPE_CUDADEVICEPTR;
        registration.resourceToRegister = reinterpret_cast<void*>(m_input);
        registration.width = width;
        registration.height = height;
        registration.pitch = static_cast<uint32_t>(m_pitch);
        // NVENC names packed formats in word order; ABGR is RGBA bytes on supported little-endian hosts.
        registration.bufferFormat = NV_ENC_BUFFER_FORMAT_ABGR;
        registration.bufferUsage = NV_ENC_INPUT_IMAGE;
        _check(m_driver.functions.nvEncRegisterResource(m_encoder, &registration), "Register owned NVENC input");
        m_registered = registration.registeredResource;
        NV_ENC_CREATE_BITSTREAM_BUFFER output{};
        output.version = NV_ENC_CREATE_BITSTREAM_BUFFER_VER;
        _check(m_driver.functions.nvEncCreateBitstreamBuffer(m_encoder, &output), "Allocate NVENC output");
        m_output = output.bitstreamBuffer;
    }

    bool matches(int width, int height, int ordinal) const
    {
        return width == m_width && height == m_height && ordinal == m_ordinal;
    }
    int getOrdinal() const
    {
        return m_ordinal;
    }

    void stage(const void* pixels, bool cuda)
    {
        CUcontext sourceContext = nullptr;
        if (cuda)
        {
            // Scoped array access queues its producer wait in the caller's current context.
            // Finish that wait before switching to the encoder's retained primary context.
            checkCuda(m_driver.synchronize(nullptr), "Wait for CUDA video producer");
            checkCuda(m_driver.getPointerAttribute(
                          &sourceContext, CU_POINTER_ATTRIBUTE_CONTEXT, reinterpret_cast<CUdeviceptr>(pixels)),
                      "Resolve video source CUDA context");
        }
        ContextScope scope(m_driver, m_context);
        if (cuda && sourceContext != m_context)
        {
            CUDA_MEMCPY3D_PEER transfer{};
            transfer.srcMemoryType = CU_MEMORYTYPE_DEVICE;
            transfer.srcDevice = reinterpret_cast<CUdeviceptr>(pixels);
            transfer.srcContext = sourceContext;
            transfer.srcPitch = size_t(m_width) * 4;
            transfer.srcHeight = m_height;
            transfer.dstMemoryType = CU_MEMORYTYPE_DEVICE;
            transfer.dstDevice = m_input;
            transfer.dstContext = m_context;
            transfer.dstPitch = m_pitch;
            transfer.dstHeight = m_height;
            transfer.WidthInBytes = size_t(m_width) * 4;
            transfer.Height = m_height;
            transfer.Depth = 1;
            checkCuda(m_driver.copyPeer(&transfer), "Stage CUDA pixels across contexts");
            checkCuda(m_driver.synchronize(nullptr), "Complete NVENC input copy");
            return;
        }
        CUDA_MEMCPY2D transfer{};
        transfer.srcMemoryType = cuda ? CU_MEMORYTYPE_DEVICE : CU_MEMORYTYPE_HOST;
        transfer.srcDevice = cuda ? reinterpret_cast<CUdeviceptr>(pixels) : 0;
        transfer.srcHost = cuda ? nullptr : pixels;
        transfer.srcPitch = size_t(m_width) * 4;
        transfer.dstMemoryType = CU_MEMORYTYPE_DEVICE;
        transfer.dstDevice = m_input;
        transfer.dstPitch = m_pitch;
        transfer.WidthInBytes = size_t(m_width) * 4;
        transfer.Height = m_height;
        // NVENC must never register renderer-owned external memory: renderer replacement can hang.
        // Only this owned allocation is registered; retained array access covers the whole copy.
        checkCuda(m_driver.copy(&transfer), "Stage NVENC pixels");
        checkCuda(m_driver.synchronize(nullptr), "Complete NVENC input copy");
    }

    std::vector<uint8_t> encode(int64_t timestamp, bool keyframe, uint32_t bitrate)
    {
        ContextScope scope(m_driver, m_context);
        if (bitrate != m_config.rcParams.averageBitRate)
        {
            _setBitrate(bitrate);
            NV_ENC_RECONFIGURE_PARAMS update{};
            update.version = NV_ENC_RECONFIGURE_PARAMS_VER;
            update.reInitEncodeParams = m_initialize;
            _check(m_driver.functions.nvEncReconfigureEncoder(m_encoder, &update), "Change NVENC bitrate");
        }
        NV_ENC_MAP_INPUT_RESOURCE mapping{};
        mapping.version = NV_ENC_MAP_INPUT_RESOURCE_VER;
        mapping.registeredResource = m_registered;
        _check(m_driver.functions.nvEncMapInputResource(m_encoder, &mapping), "Map owned NVENC input");
        m_mapped = mapping.mappedResource;
        try
        {
            NV_ENC_PIC_PARAMS picture{};
            picture.version = NV_ENC_PIC_PARAMS_VER;
            picture.inputBuffer = m_mapped;
            picture.bufferFmt = mapping.mappedBufferFmt;
            picture.inputWidth = m_width;
            picture.inputHeight = m_height;
            picture.inputPitch = static_cast<uint32_t>(m_pitch);
            picture.outputBitstream = m_output;
            picture.pictureStruct = NV_ENC_PIC_STRUCT_FRAME;
            picture.inputTimeStamp = static_cast<uint64_t>(timestamp);
            picture.encodePicFlags = keyframe ? NV_ENC_PIC_FLAG_FORCEIDR | NV_ENC_PIC_FLAG_OUTPUT_SPSPPS : 0;
            _check(m_driver.functions.nvEncEncodePicture(m_encoder, &picture), "Encode NVENC frame");
            NV_ENC_LOCK_BITSTREAM output{};
            output.version = NV_ENC_LOCK_BITSTREAM_VER;
            output.outputBitstream = m_output;
            _check(m_driver.functions.nvEncLockBitstream(m_encoder, &output), "Read NVENC frame");
            std::vector<uint8_t> bytes;
            try
            {
                const auto* begin = static_cast<const uint8_t*>(output.bitstreamBufferPtr);
                bytes.assign(begin, begin + output.bitstreamSizeInBytes);
            }
            catch (...)
            {
                m_driver.functions.nvEncUnlockBitstream(m_encoder, m_output);
                throw;
            }
            _check(m_driver.functions.nvEncUnlockBitstream(m_encoder, m_output), "Release NVENC frame");
            _check(m_driver.functions.nvEncUnmapInputResource(m_encoder, m_mapped), "Unmap NVENC input");
            m_mapped = nullptr;
            if (bytes.empty())
            {
                throw std::runtime_error("NVENC buffered a capture");
            }
            return bytes;
        }
        catch (...)
        {
            if (m_mapped)
            {
                m_driver.functions.nvEncUnmapInputResource(m_encoder, m_mapped);
            }
            m_mapped = nullptr;
            throw;
        }
    }

private:
    void _check(NVENCSTATUS result, const char* operation) const
    {
        if (result != NV_ENC_SUCCESS)
        {
            const char* detail = m_encoder && m_driver.functions.nvEncGetLastErrorString ?
                                     m_driver.functions.nvEncGetLastErrorString(m_encoder) :
                                     nullptr;
            throw std::runtime_error(std::string(operation) + ": NVENC error " + std::to_string(result) +
                                     (detail ? std::string(" (") + detail + ")" : ""));
        }
    }
    void _setBitrate(uint32_t bitrate)
    {
        m_config.rcParams.averageBitRate = bitrate;
        m_config.rcParams.maxBitRate = bitrate;
        const double fps = double(m_initialize.frameRateNum) / m_initialize.frameRateDen;
        m_config.rcParams.vbvBufferSize = static_cast<uint32_t>(std::ceil(bitrate / std::max(1.0, fps)));
        m_config.rcParams.vbvInitialDelay = m_config.rcParams.vbvBufferSize;
    }

    NvidiaDriver& m_driver;
    CUdevice m_device = 0;
    CUcontext m_context = nullptr;
    CUdeviceptr m_input = 0;
    size_t m_pitch = 0;
    void* m_encoder = nullptr;
    NV_ENC_REGISTERED_PTR m_registered = nullptr;
    NV_ENC_INPUT_PTR m_mapped = nullptr;
    NV_ENC_OUTPUT_PTR m_output = nullptr;
    NV_ENC_CONFIG m_config{};
    NV_ENC_INITIALIZE_PARAMS m_initialize{};
    int m_width = 0, m_height = 0, m_ordinal = 0;
};

std::string formatSize(int64_t width, int64_t height)
{
    return std::to_string(width) + "x" + std::to_string(height);
}

void validatePixels(const ca::Array& pixels)
{
    const auto& shape = pixels.shape();
    if (pixels.dtype() != ca::Dtype::UInt8() || shape.ndim() != 3 || (shape[2] != 3 && shape[2] != 4) || shape[0] < 1 ||
        shape[1] < 1 || shape[0] > 16384 || shape[1] > 16384)
    {
        throw std::invalid_argument(
            "Video frames require uint8 pixels of shape (height, width, 3 or 4) with dimensions in [1, 16384], got " +
            pixels.dtype().toString() + " " + shape.toString());
    }
}

std::vector<uint8_t> readRgba(const ca::Array& pixels, int width, int height)
{
    const auto access = ca::acquireRead(pixels);
    const auto* input = static_cast<const uint8_t*>(access.data());
    const auto& shape = pixels.shape();
    const size_t channels = shape[2];
    std::vector<uint8_t> output(size_t(width) * height * 4);
    for (int row = 0; row < height; ++row)
    {
        const size_t sourceRow = (2LL * row + 1) * shape[0] / (2LL * height);
        for (int column = 0; column < width; ++column)
        {
            const size_t sourceColumn = (2LL * column + 1) * shape[1] / (2LL * width);
            const auto* source = input + (sourceRow * shape[1] + sourceColumn) * channels;
            auto* destination = output.data() + (size_t(row) * width + column) * 4;
            std::memcpy(destination, source, 3);
            destination[3] = 255;
        }
    }
    return output;
}

void convertI420(const std::vector<uint8_t>& rgba, int width, int height, std::vector<uint8_t>& output)
{
    const size_t area = size_t(width) * height;
    output.resize(area * 3 / 2);
    auto* y = output.data();
    auto* u = y + area;
    auto* v = u + area / 4;
    // BT.601 limited-range YUV, with chroma averaged over each complete 2x2 pixel block.
    for (int row = 0; row < height; row += 2)
    {
        for (int column = 0; column < width; column += 2)
        {
            int red = 0, green = 0, blue = 0;
            for (int dy = 0; dy < 2; ++dy)
            {
                for (int dx = 0; dx < 2; ++dx)
                {
                    const size_t index = size_t(row + dy) * width + column + dx;
                    const auto* pixel = rgba.data() + index * 4;
                    y[index] = static_cast<uint8_t>(((66 * pixel[0] + 129 * pixel[1] + 25 * pixel[2] + 128) >> 8) + 16);
                    red += pixel[0];
                    green += pixel[1];
                    blue += pixel[2];
                }
            }
            const size_t index = size_t(row / 2) * (width / 2) + column / 2;
            u[index] =
                static_cast<uint8_t>(std::clamp(((-38 * red - 74 * green + 112 * blue + 512) >> 10) + 128, 0, 255));
            v[index] = static_cast<uint8_t>(std::clamp(((112 * red - 94 * green - 18 * blue + 512) >> 10) + 128, 0, 255));
        }
    }
}
}

class VideoEncoder::State
{
public:
    mutable std::mutex lock;
    double fps;
    bool preferHardware;
    std::string codec, name = "pending", fallback;
    std::unique_ptr<NvidiaDriver> driver;
    std::unique_ptr<HardwareEncoder> hardware;
    vpx_codec_ctx_t software{};
    vpx_codec_enc_cfg_t configuration{};
    bool softwareInitialized = false;
    bool prepared = false, gpuStaging = false, needsKeyframe = true;
    int width = 0, height = 0;
    std::vector<uint8_t> i420;
    manager::Metadata identity;
    int64_t lastTimestamp = -1;

    State(double rate, bool hw) : fps(rate), preferHardware(hw)
    {
    }
    ~State()
    {
        if (softwareInitialized)
        {
            vpx_codec_destroy(&software);
        }
    }

    std::string select(bool allowH264, bool allowVp8, uint32_t probeWidth, uint32_t probeHeight, int device)
    {
        if (!probeWidth || !probeHeight || probeWidth > 16384 || probeHeight > 16384)
        {
            throw std::invalid_argument("Video dimensions must be in [1, 16384], got " +
                                        formatSize(probeWidth, probeHeight));
        }
        if (device < 0)
        {
            throw std::invalid_argument("Video CUDA device ordinal must be nonnegative, got " + std::to_string(device));
        }
        probeWidth += probeWidth % 2;
        probeHeight += probeHeight % 2;
        if (!codec.empty())
        {
            if ((codec == "h264" && !allowH264) || (codec == "vp8" && !allowVp8))
            {
                throw std::runtime_error("The selected video codec " + codec + " is not among the allowed codecs");
            }
            return codec;
        }
        if (preferHardware && allowH264)
        {
            try
            {
                driver = std::make_unique<NvidiaDriver>();
                hardware = std::make_unique<HardwareEncoder>(*driver);
                // Opening a session, registering owned storage and allocating output proves that
                // encoding is available before WebRTC commits to H.264 in its answer.
                hardware->open(static_cast<int>(probeWidth), static_cast<int>(probeHeight), device, fps, 3000000);
                codec = "h264";
                name = "nvenc";
                return codec;
            }
            catch (const std::exception& error)
            {
                fallback = error.what();
                hardware.reset();
                driver.reset();
            }
        }
        if (!allowVp8)
        {
            throw std::runtime_error("No available video encoder for the offered codecs" +
                                     (fallback.empty() ? std::string{} : ": " + fallback));
        }
        if (probeWidth > 16383 || probeHeight > 16383)
        {
            throw std::invalid_argument("VP8 encoded dimensions must not exceed 16383 pixels, got " +
                                        formatSize(probeWidth, probeHeight));
        }
        codec = "vp8";
        name = "vp8";
        return codec;
    }

    void checkSoftware(vpx_codec_err_t result, const char* operation)
    {
        if (result != VPX_CODEC_OK)
        {
            const char* detail = vpx_codec_error_detail(&software);
            throw std::runtime_error(std::string(operation) + ": " + vpx_codec_err_to_string(result) +
                                     (detail ? std::string(" (") + detail + ")" : ""));
        }
    }

    void openSoftware(uint32_t bitrate)
    {
        if (softwareInitialized)
        {
            vpx_codec_destroy(&software);
            softwareInitialized = false;
        }
        software = {};
        checkSoftware(vpx_codec_enc_config_default(vpx_codec_vp8_cx(), &configuration, 0), "Configure VP8");
        configuration.g_w = width;
        configuration.g_h = height;
        configuration.g_timebase = { 1, 90000 };
        configuration.g_threads = std::clamp(std::thread::hardware_concurrency(), 1U, 8U);
        configuration.g_lag_in_frames = 0;
        configuration.rc_end_usage = VPX_CBR;
        configuration.rc_target_bitrate = bitrate / 1000;
        // Repeated forced keyframes can push realtime rate control to its worst quantizer.
        // Bound quantization to preserve viewport colors and text during those recovery frames.
        configuration.rc_max_quantizer = 40;
        configuration.rc_dropframe_thresh = 0;
        configuration.rc_resize_allowed = 0;
        configuration.kf_max_dist = std::max(1, static_cast<int>(std::ceil(fps)));
        checkSoftware(vpx_codec_enc_init(&software, vpx_codec_vp8_cx(), &configuration, 0), "Open VP8 encoder");
        softwareInitialized = true;
        checkSoftware(vpx_codec_control(&software, VP8E_SET_CPUUSED, 8), "Set VP8 realtime speed");
        needsKeyframe = true;
    }

    void prepare(const manager::ViewportFrame& frame, uint32_t bitrate)
    {
        const auto capture = manager::describeFrame(frame);
        if (prepared && capture == identity)
        {
            return;
        }
        prepared = false;
        gpuStaging = false;
        if (codec == "h264" && frame.storage.pixels && frame.storage.pixels->device().isCuda())
        {
            validatePixels(*frame.storage.pixels);
            if (frame.storage.pixels->shape()[2] == 4)
            {
                if (frame.storage.waitReady)
                {
                    frame.storage.waitReady();
                }
                ca::DeviceGuard deviceGuard(frame.storage.pixels->device());
                auto pixels = frame.storage.pixels->contiguous();
                // Scale around pixel centers, matching CPU conversion and preserving the full viewport.
                for (int axis = 0; axis < 2; ++axis)
                {
                    const int64_t size = pixels.shape()[axis];
                    if (size % 2)
                    {
                        std::vector<int64_t> indices(size + 1);
                        for (int64_t index = 0; index <= size; ++index)
                        {
                            indices[index] = (2 * index + 1) * size / (2 * (size + 1));
                        }
                        pixels = ca::take(pixels, indices, axis);
                    }
                }
                width = static_cast<int>(pixels.shape()[1]);
                height = static_cast<int>(pixels.shape()[0]);
                openHardware(pixels.device().ordinal(), bitrate);
                const auto access = ca::acquireRead(pixels);
                hardware->stage(access.data(), true);
                gpuStaging = true;
                name = "nvenc-cuda";
                identity = capture;
                prepared = true;
                return;
            }
        }
        const auto pixels = manager::readPixels(frame).contiguous();
        validatePixels(pixels);
        width = static_cast<int>(pixels.shape()[1] + pixels.shape()[1] % 2);
        height = static_cast<int>(pixels.shape()[0] + pixels.shape()[0] % 2);
        const auto rgba = readRgba(pixels, width, height);
        if (codec == "h264")
        {
            openHardware(hardware ? hardware->getOrdinal() : 0, bitrate);
            hardware->stage(rgba.data(), false);
            name = "nvenc";
        }
        else
        {
            if (width > 16383 || height > 16383)
            {
                throw std::invalid_argument("VP8 encoded dimensions must not exceed 16383 pixels, got " +
                                            formatSize(width, height));
            }
            convertI420(rgba, width, height, i420);
            if (!softwareInitialized || configuration.g_w != unsigned(width) || configuration.g_h != unsigned(height))
            {
                openSoftware(bitrate);
            }
        }
        identity = capture;
        prepared = true;
    }

    void openHardware(int ordinal, uint32_t bitrate)
    {
        if (!hardware || !hardware->matches(width, height, ordinal))
        {
            hardware.reset();
            auto replacement = std::make_unique<HardwareEncoder>(*driver);
            replacement->open(width, height, ordinal, fps, bitrate);
            hardware = std::move(replacement);
            needsKeyframe = true;
        }
    }

    std::vector<uint8_t> encodeSoftware(int64_t timestamp, bool keyframe, uint32_t bitrate)
    {
        if (configuration.rc_target_bitrate != bitrate / 1000)
        {
            configuration.rc_target_bitrate = bitrate / 1000;
            checkSoftware(vpx_codec_enc_config_set(&software, &configuration), "Change VP8 bitrate");
        }
        vpx_image_t image{};
        if (!vpx_img_wrap(&image, VPX_IMG_FMT_I420, width, height, 1, i420.data()))
        {
            throw std::runtime_error("Could not describe VP8 pixels");
        }
        image.cs = VPX_CS_BT_601;
        image.range = VPX_CR_STUDIO_RANGE;
        const auto duration = static_cast<unsigned long>(std::clamp(90000.0 / fps, 1.0, double(UINT32_MAX)));
        checkSoftware(
            vpx_codec_encode(&software, &image, timestamp, duration, keyframe ? VPX_EFLAG_FORCE_KF : 0, VPX_DL_REALTIME),
            "Encode VP8 frame");
        vpx_codec_iter_t iterator = nullptr;
        std::vector<uint8_t> bytes;
        while (const auto* packet = vpx_codec_get_cx_data(&software, &iterator))
        {
            if (packet->kind == VPX_CODEC_CX_FRAME_PKT)
            {
                const auto* data = static_cast<const uint8_t*>(packet->data.frame.buf);
                bytes.insert(bytes.end(), data, data + packet->data.frame.sz);
            }
        }
        if (bytes.empty())
        {
            throw std::runtime_error("VP8 encoder buffered a capture");
        }
        return bytes;
    }
};

VideoEncoder::VideoEncoder(double maxFps, const std::string& encoder)
{
    if (!std::isfinite(maxFps) || maxFps <= 0 || maxFps > 240)
    {
        std::ostringstream message;
        message << "Video maximum frame rate must be in (0, 240], got " << maxFps;
        throw std::invalid_argument(message.str());
    }
    if (encoder != "auto" && encoder != "cpu")
    {
        throw std::invalid_argument("Video encoder must be \"auto\" or \"cpu\", got \"" + encoder + "\"");
    }
    m_state = std::make_unique<State>(maxFps, encoder == "auto");
}

VideoEncoder::~VideoEncoder() = default;

std::string VideoEncoder::selectCodec(bool allowH264, bool allowVp8, uint32_t width, uint32_t height, int device)
{
    std::lock_guard<std::mutex> guard(m_state->lock);
    return m_state->select(allowH264, allowVp8, width, height, device);
}

std::vector<uint8_t> VideoEncoder::encode(const manager::ViewportFrame& frame,
                                          int64_t timestamp,
                                          bool keyframe,
                                          uint32_t bitrate)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.video");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "VideoEncoder.encode");

    std::lock_guard<std::mutex> guard(m_state->lock);
    if (timestamp < 0)
    {
        throw std::invalid_argument("Video timestamp must be nonnegative, got " + std::to_string(timestamp));
    }
    if (timestamp <= m_state->lastTimestamp)
    {
        throw std::invalid_argument("Video timestamp " + std::to_string(timestamp) +
                                    " must be greater than the previous timestamp " +
                                    std::to_string(m_state->lastTimestamp));
    }
    if (bitrate < 100000 || bitrate > 100000000)
    {
        throw std::invalid_argument("Video bitrate must be in [100000, 100000000] bits per second, got " +
                                    std::to_string(bitrate));
    }
    if (m_state->codec.empty())
    {
        if (!frame.storage.pixels)
        {
            throw std::invalid_argument("Video frames require RGB8 or RGBA8 pixels; the frame has no pixel array");
        }
        validatePixels(*frame.storage.pixels);
        const auto& shape = frame.storage.pixels->shape();
        const auto device = frame.storage.pixels->device();
        m_state->select(true, true, static_cast<uint32_t>(shape[1]), static_cast<uint32_t>(shape[0]),
                        device.isCuda() ? device.ordinal() : 0);
    }
    m_state->prepare(frame, bitrate);
    keyframe = keyframe || m_state->needsKeyframe;
    auto bytes = m_state->codec == "h264" ? m_state->hardware->encode(timestamp, keyframe, bitrate) :
                                            m_state->encodeSoftware(timestamp, keyframe, bitrate);
    m_state->needsKeyframe = false;
    m_state->lastTimestamp = timestamp;
    return bytes;
}

manager::Metadata VideoEncoder::statistics() const
{
    std::lock_guard<std::mutex> guard(m_state->lock);
    return { { "codec", m_state->codec },
             { "encoder", m_state->name },
             { "encoder_fallback", m_state->fallback },
             { "gpu_staging", m_state->gpuStaging } };
}
}
}
}
