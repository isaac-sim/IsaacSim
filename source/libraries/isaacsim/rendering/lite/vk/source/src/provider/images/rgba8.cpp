// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "rgba8.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ovr_png/png.h>

namespace ovr::images {
namespace {
uint32_t bigEndian(const uint8_t *p) {
  return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
         (uint32_t(p[2]) << 8) | p[3];
}
bool ordinaryPng(std::span<const uint8_t> bytes) {
  constexpr uint8_t signature[]{137, 80, 78, 71, 13, 10, 26, 10};
  if (bytes.size() < 33 || std::memcmp(bytes.data(), signature, 8))
    return false;
  bool header = false, data = false, physical = false;
  for (size_t offset = 8; offset < bytes.size();) {
    if (bytes.size() - offset < 12)
      return false;
    const auto length = bigEndian(bytes.data() + offset);
    if (length > bytes.size() - offset - 12)
      return false;
    const auto *type = bytes.data() + offset + 4;
    const auto *payload = type + 4;
    if (!std::memcmp(type, "IHDR", 4)) {
      if (header || offset != 8 || length != 13 || payload[8] != 8 ||
          (payload[9] != 2 && payload[9] != 6) || payload[10] || payload[11] ||
          payload[12])
        return false;
      header = true;
    } else if (!std::memcmp(type, "IDAT", 4)) {
      if (!header)
        return false;
      data = true;
    } else if (!std::memcmp(type, "IEND", 4)) {
      return header && data && !length && offset + 12 == bytes.size();
    } else if (!std::memcmp(type, "pHYs", 4)) {
      // Pixel density affects physical display size, not decoded RGBA or
      // material UVs. Keep the row-streaming path for this bounded metadata.
      if (!header || data || physical || length != 9 || payload[8] > 1)
        return false;
      physical = true;
    } else {
      // Preserve the established decoder for other formats, ancillary metadata,
      // interlacing, palette/grayscale, high bit depths and nonstandard chunks.
      return false;
    }
    offset += size_t(length) + 12;
  }
  return false;
}
struct Input {
  std::span<const uint8_t> bytes;
  size_t offset{};
};
void PNGCBAPI readPng(png_structp png, png_bytep output, png_size_t count) {
  auto &input = *static_cast<Input *>(png_get_io_ptr(png));
  if (count > input.bytes.size() - input.offset)
    png_error(png, "Truncated PNG");
  std::memcpy(output, input.bytes.data() + input.offset, count);
  input.offset += count;
}
void PNGCBAPI pngFailure(png_structp png, png_const_charp) {
  png_longjmp(png, 1);
}
void PNGCBAPI pngWarning(png_structp, png_const_charp) {}
struct PngRows {
  struct Level {
    uint32_t width{}, seen{};
    std::vector<uint8_t> pending, next;
  };
  Input input;
  std::vector<uint8_t> &pixels;
  std::vector<Level> levels;
  std::vector<uint8_t> row;
  uint32_t width{}, height{}, written{};
  double readRowsMs{}, reduceRowsMs{};
  bool valid{true};
  PngRows(std::span<const uint8_t> bytes, int sourceWidth, int sourceHeight,
          int cap, std::vector<uint8_t> &output)
      : input{bytes}, pixels(output), width(sourceWidth), height(sourceHeight) {
    size_t scratch = size_t(width) * 4;
    uint32_t w = width, h = height;
    while (cap > 0 && (w > uint32_t(cap) || h > uint32_t(cap))) {
      const auto next = (w + 1) / 2;
      scratch += size_t(w + next) * 4;
      w = next;
      h = (h + 1) / 2;
    }
    // Narrow/short images can use more row scratch than full-image storage.
    // Keep their existing full decode/filter path rather than growing memory.
    if ((w != width || h != height) && scratch < size_t(width) * height * 4) {
      row.resize(size_t(width) * 4);
      while (width != w || height != h) {
        const auto nextWidth = (width + 1) / 2;
        levels.push_back({width, 0, std::vector<uint8_t>(size_t(width) * 4),
                          std::vector<uint8_t>(size_t(nextWidth) * 4)});
        width = nextWidth;
        height = (height + 1) / 2;
      }
    }
    pixels.resize(size_t(width) * height * 4);
  }
  void accept(size_t level, const uint8_t *incoming) noexcept {
    if (level == levels.size()) {
      if (written >= height) {
        valid = false;
        return;
      }
      std::memcpy(pixels.data() + size_t(written++) * width * 4, incoming,
                  size_t(width) * 4);
    } else {
      auto &state = levels[level];
      if (!(state.seen++ & 1))
        std::memcpy(state.pending.data(), incoming, state.pending.size());
      else
        reduce(level, incoming);
    }
  }
  void reduce(size_t level, const uint8_t *incoming) noexcept {
    auto &state = levels[level];
    const auto nextWidth = (state.width + 1) / 2;
    for (uint32_t x = 0; x < nextWidth; ++x) {
      const size_t a = size_t(x) * 8,
                   b = std::min(2 * x + 1, state.width - 1) * 4;
      for (unsigned c = 0; c < 4; ++c)
        state.next[size_t(x) * 4 + c] =
            uint8_t((unsigned(state.pending[a + c]) + state.pending[b + c] +
                     incoming[a + c] + incoming[b + c] + 2) /
                    4);
    }
    accept(level + 1, state.next.data());
  }
  bool finish() noexcept {
    for (size_t i = 0; i < levels.size(); ++i)
      if (levels[i].seen & 1) {
        reduce(i, levels[i].pending.data());
        ++levels[i].seen;
      }
    return valid && (levels.empty() || written == height);
  }
};
bool decodePng(std::span<const uint8_t> bytes, int &width, int &height, int cap,
               std::vector<uint8_t> &pixels) {
  if (!ordinaryPng(bytes))
    return false;
  const bool profile = std::getenv("OVR_PROFILE_LOAD") != nullptr;
  const auto now = [profile] {
    return profile ? std::chrono::steady_clock::now()
                   : std::chrono::steady_clock::time_point{};
  };
  const auto started = now();
  // Mutable row state lives on the heap. No automatic C++ object's metadata
  // changes across a libpng longjmp, and all owners precede setjmp.
  auto rows = std::make_unique<PngRows>(bytes, width, height, cap, pixels);
  auto png = png_create_read_struct(PNG_LIBPNG_VER_STRING, nullptr, pngFailure,
                                    pngWarning);
  if (!png)
    return false;
  auto info = png_create_info_struct(png);
  if (!info) {
    png_destroy_read_struct(&png, nullptr, nullptr);
    return false;
  }
  if (setjmp(png_jmpbuf(png))) {
    png_destroy_read_struct(&png, &info, nullptr);
    return false;
  }
  png_set_read_fn(png, &rows->input, readPng);
  png_read_info(png, info);
  if (png_get_image_width(png, info) != uint32_t(width) ||
      png_get_image_height(png, info) != uint32_t(height))
    png_error(png, "PNG dimensions changed");
  if (png_get_color_type(png, info) == PNG_COLOR_TYPE_RGB)
    png_set_add_alpha(png, 255, PNG_FILLER_AFTER);
  png_read_update_info(png, info);
  if (png_get_rowbytes(png, info) != size_t(width) * 4)
    png_error(png, "Unexpected PNG row width");
  const auto prepared = now();
  for (int y = 0; y < height; ++y) {
    auto *output = rows->levels.empty() ? pixels.data() + size_t(y) * width * 4
                                        : rows->row.data();
    const auto rowStarted = now();
    png_read_row(png, output, nullptr);
    const auto rowRead = now();
    if (!rows->levels.empty())
      rows->accept(0, output);
    if (profile) {
      rows->readRowsMs += std::chrono::duration<double, std::milli>(rowRead-rowStarted).count();
      rows->reduceRowsMs += std::chrono::duration<double, std::milli>(now()-rowRead).count();
    }
  }
  png_read_end(png, info);
  png_destroy_read_struct(&png, &info, nullptr);
  if (!rows->finish())
    return false;
  if (profile) {
    size_t scratch = rows->row.capacity();
    for (const auto &level : rows->levels)
      scratch += level.pending.capacity() + level.next.capacity();
    std::fprintf(stderr,
                 "OVR authored-png source=%dx%d target=%ux%u streamed=%d "
                 "row-bytes=%zu output-bytes=%zu prepare=%.3f read-rows=%.3f reduce-rows=%.3f total=%.3f ms\n",
                 width, height, rows->width, rows->height,
                 int(!rows->levels.empty()), scratch, pixels.capacity(),
                 std::chrono::duration<double, std::milli>(prepared-started).count(),
                 rows->readRowsMs, rows->reduceRowsMs,
                 std::chrono::duration<double, std::milli>(now()-started).count());
  }
  width = int(rows->width);
  height = int(rows->height);
  return true;
}
} // namespace

Rgba8Image decode(std::span<const uint8_t> bytes, int cap) {
  int width = 0, height = 0, channels = 0;
  if (!ovgl_image_layout(bytes.data(), bytes.size(), 4, &width, &height))
    throw std::runtime_error("Invalid authored texture layout");
  Rgba8Image result;
  const bool profile = std::getenv("OVR_PROFILE_LOAD") != nullptr;
  const auto began = profile ? std::chrono::steady_clock::now()
                             : std::chrono::steady_clock::time_point{};
  const bool png = decodePng(bytes, width, height, cap, result.pixels);
  if (!png) {
    std::vector<uint8_t>().swap(result.pixels);
    std::unique_ptr<stbi_uc, decltype(&stbi_image_free)> pixels(
        stbi_load_from_memory(bytes.data(), int(bytes.size()), &width, &height,
                              &channels, 4),
        stbi_image_free);
    if (!pixels || width <= 0 || height <= 0)
      throw std::runtime_error("Cannot decode authored texture");
    // An image above the cap halves straight from the decoder's buffer, without a full-size copy.
    if (cap > 0 && (width > cap || height > cap))
      result.pixels = boxHalve(pixels.get(), width, height);
    else
      result.pixels.assign(pixels.get(), pixels.get() + size_t(width) * height * 4);
    pixels.reset();
  }
  boxDownsample(result.pixels, width, height, cap);
  result.width = uint32_t(width);
  result.height = uint32_t(height);
  if (profile)
    std::fprintf(
        stderr,
        "OVR authored-image decoder=%s width=%d height=%d bytes=%zu ms=%.3f\n",
        png ? "private-png" : "stb", width, height, bytes.size(),
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - began)
            .count());
  return result;
}
} // namespace ovr::images
