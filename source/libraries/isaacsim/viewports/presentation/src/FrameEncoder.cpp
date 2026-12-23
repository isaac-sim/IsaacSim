// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "isaacsim/viewports/presentation/FrameEncoder.hpp"

#include "Pixels.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <climits>
#include <csetjmp>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <png.h>
#include <stdexcept>
#include <string>
#include <turbojpeg.h>
#include <utility>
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
void validatePixels(const ca::Array& pixels)
{
    const auto& shape = pixels.shape();
    if (pixels.device() != ca::Device::Cpu() || pixels.dtype() != ca::Dtype::UInt8() || shape.ndim() != 3 ||
        shape[2] != 4 || shape[0] < 1 || shape[1] < 1 || shape[0] > INT_MAX || shape[1] > INT_MAX / 4)
    {
        throw std::invalid_argument("Expected nonempty CPU uint8 pixels of shape (H, W, 4), got " +
                                    describePixels(pixels));
    }
}
class JpegEncoder
{
public:
    explicit JpegEncoder(int quality) : m_encoder(tjInitCompress()), m_quality(quality)
    {
        if (!m_encoder)
        {
            throw std::runtime_error("Could not initialize the JPEG encoder");
        }
    }
    ~JpegEncoder()
    {
        tjDestroy(m_encoder);
    }
    JpegEncoder(const JpegEncoder&) = delete;
    JpegEncoder& operator=(const JpegEncoder&) = delete;
    std::vector<uint8_t> encode(const ca::Array& pixels)
    {
        const auto contiguous = pixels.contiguous();
        unsigned char* buffer = nullptr;
        unsigned long size = 0;
        const int result = tjCompress2(m_encoder, static_cast<const unsigned char*>(contiguous.data()),
                                       static_cast<int>(pixels.shape()[1]), 0, static_cast<int>(pixels.shape()[0]),
                                       TJPF_RGBA, &buffer, &size, TJSAMP_444, m_quality, TJFLAG_FASTDCT);
        std::unique_ptr<unsigned char, decltype(&tjFree)> owner(buffer, &tjFree);
        if (result != 0)
        {
            throw std::runtime_error(tjGetErrorStr2(m_encoder));
        }
        return { buffer, buffer + size };
    }

private:
    tjhandle m_encoder;
    int m_quality;
};
}
std::vector<uint8_t> encodePng(const common::array::Array& pixels)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.presentation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "encodePng");

    validatePixels(pixels);
    const auto contiguous = pixels.contiguous();
    const auto width = static_cast<png_uint_32>(pixels.shape()[1]);
    const auto height = static_cast<png_uint_32>(pixels.shape()[0]);
    auto result = std::make_unique<std::vector<uint8_t>>();
    std::vector<png_bytep> rows(height);
    const auto* data = static_cast<const uint8_t*>(contiguous.data());
    for (size_t row = 0; row < height; ++row)
    {
        rows[row] = const_cast<png_bytep>(data + row * width * 4);
    }
    auto* png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    if (!png)
    {
        throw std::runtime_error("Could not initialize the PNG encoder");
    }
    auto* info = png_create_info_struct(png);
    if (!info)
    {
        png_destroy_write_struct(&png, nullptr);
        throw std::runtime_error("Could not initialize PNG metadata");
    }
    // All C++ owners precede setjmp; libpng never bypasses their construction/destruction.
    if (setjmp(png_jmpbuf(png)))
    {
        png_destroy_write_struct(&png, &info);
        throw std::runtime_error("PNG encoding failed");
    }
    png_set_write_fn(
        png, result.get(),
        [](png_structp encoder, png_bytep bytes, png_size_t count)
        {
            auto& output = *static_cast<std::vector<uint8_t>*>(png_get_io_ptr(encoder));
            bool failed = false;
            try
            {
                output.insert(output.end(), bytes, bytes + count);
            }
            catch (...)
            {
                failed = true;
            }
            // Leave the catch before longjmp so the active C++ exception is destroyed.
            if (failed)
            {
                png_error(encoder, "PNG output allocation failed");
            }
        },
        nullptr);
    png_set_compression_level(png, 1);
    png_set_filter(png, PNG_FILTER_TYPE_BASE, PNG_FILTER_NONE);
    png_set_IHDR(png, info, width, height, 8, PNG_COLOR_TYPE_RGBA, PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_BASE,
                 PNG_FILTER_TYPE_BASE);
    png_write_info(png, info);
    png_write_image(png, rows.data());
    png_write_end(png, info);
    png_destroy_write_struct(&png, &info);
    return std::move(*result);
}
class FrameEncoder::State
{
public:
    mutable std::mutex lock;
    EncodeFunction jpeg;
    std::optional<std::string> error;
    std::function<void()> cleanup;
    bool strict = false;
    bool closed = false;
};
FrameEncoder::FrameEncoder(std::string codec, int quality) : m_state(std::make_unique<State>())
{
    if (codec != "auto" && codec != "jpeg" && codec != "png")
    {
        throw std::invalid_argument("Image codec must be auto, jpeg or png, got " + codec);
    }
    if (quality < 1 || quality > 100)
    {
        throw std::invalid_argument("JPEG quality must be in [1, 100], got " + std::to_string(quality));
    }
    m_state->strict = codec != "auto";
    if (codec != "png")
    {
        auto encoder = std::make_shared<JpegEncoder>(quality);
        m_state->jpeg = [encoder](const ca::Array& pixels) { return encoder->encode(pixels); };
    }
}
FrameEncoder::FrameEncoder(EncodeFunction jpeg, std::optional<std::string> reason, std::function<void()> cleanup, bool strict)
    : m_state(std::make_unique<State>())
{
    m_state->jpeg = std::move(jpeg);
    m_state->error = std::move(reason);
    m_state->cleanup = std::move(cleanup);
    m_state->strict = strict;
}
FrameEncoder::~FrameEncoder()
{
    try
    {
        close();
    }
    catch (...)
    {
    }
}
EncodedImage FrameEncoder::encode(const ca::Array& pixels)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.presentation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "FrameEncoder.encode");

    validatePixels(pixels);
    std::lock_guard<std::mutex> guard(m_state->lock);
    if (m_state->closed)
    {
        throw std::runtime_error("The image encoder is closed");
    }
    if (m_state->jpeg)
    {
        try
        {
            return { m_state->jpeg(pixels), "jpeg" };
        }
        catch (const std::exception& error)
        {
            if (m_state->strict)
            {
                throw;
            }
            m_state->error = error.what();
            m_state->jpeg = {};
        }
    }
    return { encodePng(pixels), "png" };
}
std::string FrameEncoder::getEncoding() const
{
    std::lock_guard<std::mutex> guard(m_state->lock);
    return m_state->jpeg ? "jpeg" : "png";
}
std::optional<std::string> FrameEncoder::getJpegError() const
{
    std::lock_guard<std::mutex> guard(m_state->lock);
    return m_state->error;
}
void FrameEncoder::close()
{
    std::function<void()> cleanup;
    {
        std::lock_guard<std::mutex> guard(m_state->lock);
        if (m_state->closed)
        {
            return;
        }
        m_state->closed = true;
        m_state->jpeg = {};
        cleanup = std::move(m_state->cleanup);
    }
    if (cleanup)
    {
        cleanup();
    }
}
}
}
}
