// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <ovr/detail/host_concurrency.h>
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <exception>
#include <limits>
#include <mutex>
#include <ovr/half.h>
#include <ovr/normal_texture.h>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

namespace ovr {
namespace {
using Moment = std::array<float, 4>;
template <class Work>
void forRows(uint32_t width, uint32_t height, Work work, size_t inputPixels = 0) {
  // A few large normal maps dominate startup. Keep small maps on the caller
  // thread and cap large-map workers below typical physical-core counts.
  const size_t pixels = inputPixels ? inputPixels : size_t(width) * height;
  const auto budget = unsigned(std::min<size_t>(
      8, std::max<size_t>(1, pixels / 131072)));
  const unsigned workers = std::min(
      {budget, height, std::max(1u, detail::hostConcurrency())});
  if (workers == 1) {
    work(0, height);
    return;
  }
  std::exception_ptr failure;
  std::mutex failureMutex;
  auto run = [&](unsigned worker) {
    try {
      work(uint32_t(uint64_t(height) * worker / workers),
           uint32_t(uint64_t(height) * (worker + 1) / workers));
    } catch (...) {
      std::lock_guard lock(failureMutex);
      if (!failure)
        failure = std::current_exception();
    }
  };
  {
    // A worker that cannot start, as when a WebAssembly build's fixed thread pool is exhausted,
    // leaves its rows to the calling thread.
    std::vector<std::jthread> threads;
    threads.reserve(workers - 1);
    unsigned started = 1;
    for (; started < workers; ++started) {
      try {
        threads.emplace_back(run, started);
      } catch (const std::system_error &) {
        break;
      }
    }
    run(0);
    for (unsigned worker = started; worker < workers; ++worker) run(worker);
  }
  if (failure)
    std::rethrow_exception(failure);
}
float decodeHalf(const uint8_t *p) {
  uint16_t bits;
  std::memcpy(&bits, p, sizeof(bits));
  const unsigned e = (bits >> 10) & 31, m = bits & 1023;
  if (e == 31)
    throw std::invalid_argument("Non-finite normal texture");
  const uint32_t sign = uint32_t(bits & 32768) << 16;
  if (e)
    return std::bit_cast<float>(sign | ((e + 112) << 23) | (m << 13));
  return (bits & 32768 ? -1.f : 1.f) * std::ldexp(float(m), -24);
}
Moment readNormal(const Texture &source, size_t pixel, const NormalTextureConversion& conversion) {
  Moment n{};
  std::array<double,3> decoded{};
  double lengthSquared = 0;
  for (unsigned c = 0; c < 3; ++c) {
    float value = source.format == TextureFormat::Rgba8
                      ? source.rgba[4 * pixel + c] / 255.f
                      : decodeHalf(source.rgba.data() + 8 * pixel + 2 * c);
    decoded[c] = double(conversion.scale[c]) * value + conversion.bias[c];
    lengthSquared += decoded[c] * decoded[c];
  }
  if (lengthSquared <= 1e-20)
    return {0, 0, 1, 0};
  for (unsigned c = 0; c < 3; ++c)
    n[c] = float(decoded[c] / std::sqrt(lengthSquared));
  return n;
}
void encode(const Moment &n, uint8_t *p, const NormalTextureConversion& conversion) {
  for (unsigned c = 0; c < 4; ++c) {
    uint16_t value = half(c == 3 ? n[c] : .5f * (n[c]-conversion.encodedZero[c]));
    std::memcpy(p + 2 * c, &value, sizeof(value));
  }
}
} // namespace

NormalTexture prepareNormalTexture(const Texture &source) {
  return prepareNormalTexture(source,{});
}
NormalTexture prepareNormalTexture(const Texture &source, const NormalTextureConversion& conversion) {
  for(unsigned c=0;c<3;++c)
    if(!std::isfinite(conversion.scale[c]) || !std::isfinite(conversion.bias[c]) ||
       !std::isfinite(conversion.encodedZero[c]) || std::abs(conversion.encodedZero[c])>1)
      throw std::invalid_argument("Non-finite normal texture conversion");
  if (!source.width || !source.height || source.srgb ||
      (source.format != TextureFormat::Rgba8 &&
       source.format != TextureFormat::Rgba16Float) ||
      size_t(source.width) >
          std::numeric_limits<size_t>::max() / source.height / 8)
    throw std::invalid_argument("Invalid linear normal texture extent/format");
  size_t count = size_t(source.width) * source.height;
  if (source.rgba.size() != count * source.bytesPerPixel())
    throw std::invalid_argument("Invalid normal texture byte count");
  NormalTexture result{
      source.width, source.height, std::vector<uint8_t>(count * 8), {}};
  // With even extents (or a singleton axis), the first mip partitions the
  // source into disjoint blocks. Publish the base texel when that mip decodes
  // it, avoiding a second normalization without retaining full-size moments.
  // Odd extents overlap blocks and keep the separate, race-free base pass.
  const bool fuseBase = (source.width > 1 || source.height > 1) &&
      (source.width == 1 || source.width % 2 == 0) &&
      (source.height == 1 || source.height % 2 == 0);
  if (!fuseBase)
    forRows(source.width, source.height, [&](uint32_t first, uint32_t end) {
      for (size_t i = size_t(first) * source.width;
           i < size_t(end) * source.width; ++i)
        encode(readNormal(source, i, conversion), result.rgba.data() + i * 8, conversion);
    });

  // Only retain intermediate mip moments, never a full-size float source copy.
  std::vector<Moment> previous;
  uint32_t width = source.width, height = source.height;
  while (width > 1 || height > 1) {
    uint32_t nextWidth = std::max(1u, width / 2);
    uint32_t nextHeight = std::max(1u, height / 2);
    std::vector<Moment> next(size_t(nextWidth) * nextHeight);
    size_t offset = result.mips.size();
    result.mips.resize(offset + next.size() * 8);
    const bool publishBase = fuseBase && previous.empty();
    // Account for source work when choosing first-mip workers. Each output
    // owns up to four base texels, so budgeting only output pixels would
    // underutilize the fused pass on common 512/1024-square baked maps.
    forRows(nextWidth, nextHeight, [&](uint32_t first, uint32_t end) {
      for (uint32_t y = first; y < end; ++y)
        for (uint32_t x = 0; x < nextWidth; ++x) {
          const double x0 = double(x) * width / nextWidth;
          const double x1 = double(x + 1) * width / nextWidth;
          const double y0 = double(y) * height / nextHeight;
          const double y1 = double(y + 1) * height / nextHeight;
          // At most three source texels overlap each axis, even for odd
          // extents. Keep a small local block so source half-floats are decoded
          // once and the second pass evaluates variance without cancellation.
          std::array<Moment, 9> block{};
          std::array<double, 9> weights{};
          std::array<double, 3> sum{};
          double weight = 0;
          unsigned samples = 0;
          for (uint32_t sy = uint32_t(y0); sy < uint32_t(std::ceil(y1)); ++sy)
            for (uint32_t sx = uint32_t(x0); sx < uint32_t(std::ceil(x1));
                 ++sx) {
              const double w =
                  (std::min(x1, double(sx + 1)) - std::max(x0, double(sx))) *
                  (std::min(y1, double(sy + 1)) - std::max(y0, double(sy)));
              const size_t i = size_t(sy) * width + sx;
              block[samples] =
                  previous.empty() ? readNormal(source, i, conversion) : previous[i];
              if (publishBase)
                encode(block[samples], result.rgba.data() + i * 8, conversion);
              weights[samples++] = w;
              for (unsigned c = 0; c < 3; ++c)
                sum[c] += w * block[samples - 1][c];
              weight += w;
            }
          auto &n = next[size_t(y) * nextWidth + x];
          for (unsigned c = 0; c < 3; ++c)
            n[c] = float(sum[c] / weight);
          double varianceSum = 0;
          for (unsigned j = 0; j < samples; ++j) {
            double variance = block[j][3];
            for (unsigned c = 0; c < 3; ++c) {
              const double delta = double(block[j][c]) - n[c];
              variance += delta * delta;
            }
            varianceSum += weights[j] * variance;
          }
          n[3] = float(varianceSum / weight);
          encode(n,
                 result.mips.data() + offset + (size_t(y) * nextWidth + x) * 8, conversion);
        }
    }, publishBase ? count : 0);
    previous = std::move(next);
    width = nextWidth;
    height = nextHeight;
  }
  return result;
}

} // namespace ovr
