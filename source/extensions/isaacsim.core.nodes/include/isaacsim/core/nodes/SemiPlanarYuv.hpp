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

#pragma once

#include <cstddef>
#include <cstdint>
#include <cuda_runtime.h>
#include <limits>
#include <optional>
#include <string_view>

namespace isaacsim
{
namespace core
{
namespace nodes
{

enum class SemiPlanarYuvFormat
{
    eNv12,
    eNv21,
    eNv24
};

/// Identify one of the supported semi-planar output encodings.
inline std::optional<SemiPlanarYuvFormat> parseSemiPlanarYuvFormat(std::string_view encoding)
{
    if (encoding == "nv12")
    {
        return SemiPlanarYuvFormat::eNv12;
    }
    if (encoding == "nv21")
    {
        return SemiPlanarYuvFormat::eNv21;
    }
    if (encoding == "nv24")
    {
        return SemiPlanarYuvFormat::eNv24;
    }
    return std::nullopt;
}

/// Return the tightly packed payload size, or zero for unsupported dimensions or formats.
inline size_t getSemiPlanarYuvSize(uint32_t width, uint32_t height, SemiPlanarYuvFormat format)
{
    constexpr size_t maxSize = std::numeric_limits<size_t>::max();
    if (!height || !width || width > maxSize / height)
    {
        return 0;
    }
    const size_t pixels = size_t(width) * height;
    switch (format)
    {
    case SemiPlanarYuvFormat::eNv12:
    case SemiPlanarYuvFormat::eNv21:
        return (width % 2 || height % 2 || pixels / 2 > maxSize - pixels) ? 0 : pixels + pixels / 2;
    case SemiPlanarYuvFormat::eNv24:
        return pixels > maxSize / 3 ? 0 : pixels * 3;
    }
    return 0;
}

/// Write limited-range BT.601 luma and one interleaved chroma pair for a 1x1 or 2x2 block.
template <int blockSide>
__host__ __device__ inline void writeYuvBlock(const uchar3 (&rgb)[blockSide * blockSide],
                                              uint8_t* output,
                                              uint32_t width,
                                              uint32_t height,
                                              uint32_t x,
                                              uint32_t y,
                                              bool reverseChroma)
{
    constexpr int count = blockSide * blockSide;
    uint8_t* luma = output + size_t(y) * width + x;
    int red = 0;
    int green = 0;
    int blue = 0;
    for (int i = 0; i < count; ++i)
    {
        const uchar3 color = rgb[i];
        luma[(i / blockSide) * size_t(width) + i % blockSide] =
            16 + ((66 * color.x + 129 * color.y + 25 * color.z + 128) >> 8);
        red += color.x;
        green += color.y;
        blue += color.z;
    }
    uint8_t* uvPlane = output + size_t(width) * height;
    uint8_t* chroma = uvPlane + 2 * (size_t(y / blockSide) * (width / blockSide) + x / blockSide);
    constexpr int divisor = 256 * count;
    constexpr int bias = 128 * divisor + divisor / 2;
    chroma[reverseChroma ? 1 : 0] = (bias - 38 * red - 74 * green + 112 * blue) / divisor;
    chroma[reverseChroma ? 0 : 1] = (bias + 112 * red - 94 * green - 18 * blue) / divisor;
}

template <int blockSide>
inline void convertRgbBlocks(
    uint8_t* output, const uint8_t* input, uint32_t width, uint32_t height, unsigned channels, bool bgra, bool reverseChroma)
{
    for (uint32_t y = 0; y < height; y += blockSide)
    {
        for (uint32_t x = 0; x < width; x += blockSide)
        {
            const size_t offset = size_t(y) * width + x;
            uchar3 rgb[blockSide * blockSide];
            for (int i = 0; i < blockSide * blockSide; ++i)
            {
                const uint8_t* pixel = input + (offset + (i / blockSide) * size_t(width) + i % blockSide) * channels;
                rgb[i] = { pixel[bgra ? 2 : 0], pixel[1], pixel[bgra ? 0 : 2] };
            }
            writeYuvBlock<blockSide>(rgb, output, width, height, x, y, reverseChroma);
        }
    }
}

/**
 * @brief Convert tightly packed RGB or BGR pixels, with optional alpha, on the host.
 * @param[out] output Buffer of getSemiPlanarYuvSize(width, height, format) bytes, which must be nonzero.
 * @param[in] input Buffer of width * height * channels bytes.
 * @param[in] width Image width in pixels.
 * @param[in] height Image height in pixels.
 * @param[in] channels Number of channels in each input pixel (3 or 4).
 * @param[in] bgra True for BGR channel order.
 * @param[in] format Output encoding. NV12 and NV21 require even dimensions.
 */
inline void convertRgbToSemiPlanarYuv(uint8_t* output,
                                      const uint8_t* input,
                                      uint32_t width,
                                      uint32_t height,
                                      unsigned channels,
                                      bool bgra,
                                      SemiPlanarYuvFormat format)
{
    if (format == SemiPlanarYuvFormat::eNv24)
    {
        convertRgbBlocks<1>(output, input, width, height, channels, bgra, false);
    }
    else
    {
        convertRgbBlocks<2>(output, input, width, height, channels, bgra, format == SemiPlanarYuvFormat::eNv21);
    }
}

} // namespace nodes
} // namespace core
} // namespace isaacsim
