// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/runtime.h"
#include "detail/png_initial_level.h"
#include <algorithm>
#include <array>
#include <bit>
#include <climits>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <vector>
#ifdef OVR_MDL_HAVE_PNG
#include <ovr_png/png.h>
#endif

namespace ovr::mdl::detail {
namespace {
uint32_t initialDivisor(uint32_t width, uint32_t height, uint32_t limit) {
  uint32_t divisor = 1;
  while ((uint64_t(width) + divisor - 1) / divisor > limit ||
         (uint64_t(height) + divisor - 1) / divisor > limit)
    divisor *= 2;
  return divisor;
}
#ifdef OVR_MDL_HAVE_PNG
uint32_t bigEndian(const unsigned char *bytes) {
  return uint32_t(bytes[0]) << 24 | uint32_t(bytes[1]) << 16 |
         uint32_t(bytes[2]) << 8 | bytes[3];
}
bool simplePng(const char *filename, uint32_t width, uint32_t height) {
  FILE *file = std::fopen(filename, "rb");
  if (!file) return false;
  const auto close = [&] { std::fclose(file); };
  unsigned char signature[8]{};
  constexpr unsigned char pngSignature[8]{137, 80, 78, 71, 13, 10, 26, 10};
  if (std::fread(signature, 1, 8, file) != 8 ||
      std::memcmp(signature, pngSignature, 8) != 0) {
    close(); return false;
  }
  bool ihdr = false, idat = false;
  for (;;) {
    unsigned char header[8]{};
    if (std::fread(header, 1, 8, file) != 8) { close(); return false; }
    const uint32_t length = bigEndian(header);
    const char *kind = reinterpret_cast<const char *>(header + 4);
    if (std::memcmp(kind, "IHDR", 4) == 0) {
      unsigned char data[13]{};
      if (ihdr || length != 13 || std::fread(data, 1, 13, file) != 13 ||
          bigEndian(data) != width || bigEndian(data + 4) != height ||
          data[8] != 8 || data[9] != 6 || data[10] != 0 ||
          data[11] != 0 || data[12] != 0 ||
          std::fseek(file, 4, SEEK_CUR) != 0) {
        close(); return false;
      }
      ihdr = true;
    } else if (std::memcmp(kind, "IDAT", 4) == 0) {
      if (!ihdr || length > LONG_MAX - 4 ||
          std::fseek(file, long(length) + 4, SEEK_CUR) != 0) {
        close(); return false;
      }
      idat = true;
    } else if (std::memcmp(kind, "IEND", 4) == 0) {
      const bool valid = ihdr && idat && length == 0;
      close(); return valid;
    } else {
      // Ancillary chunks can change color interpretation or image layout.
      close(); return false;
    }
  }
}
struct PngFilter {
  uint32_t width{}, divisor{}, outWidth{}, outHeight{};
  float gamma{};
  const float *decode{};
  const uint8_t *encode{};
  std::vector<uint8_t> *pixels{};
  static void group(const void *opaque, const uint8_t *rows, uint32_t group) noexcept {
    const auto &filter = *static_cast<const PngFilter *>(opaque);
    for (uint32_t x = 0; x < filter.outWidth; ++x) {
      float sum[4]{};
      for (uint32_t sy = filter.divisor; sy-- > 0;)
        for (uint32_t sx = x * filter.divisor;
             sx < (x + 1) * filter.divisor; ++sx) {
          const size_t index = (size_t(sy) * filter.width + sx) * 4;
          for (unsigned c = 0; c < 4; ++c)
            sum[c] += c == 3 ? float(rows[index + c]) / 255.f
                             : filter.decode[rows[index + c]];
        }
      const float weight = 1.f / float(filter.divisor * filter.divisor);
      const size_t output =
          (size_t(filter.outHeight - 1 - group) * filter.outWidth + x) * 4;
      for (unsigned c = 0; c < 4; ++c) {
        const float normalized = std::clamp(sum[c] * weight, 0.f, 1.f);
        (*filter.pixels)[output + c] = c < 3 && filter.gamma != 1.f
            ? filter.encode[uint32_t(std::lround(normalized * 65535.f))]
            : uint8_t(std::lround(normalized * 255.f));
      }
    }
  }
};
// Isolate libpng's setjmp frame from C++ owners. No nontrivial local object is
// created or changed between setjmp and a possible libpng error jump.
bool readPngRows(const char *filename, uint32_t width, uint32_t height,
                 uint32_t divisor, uint8_t *rows, const PngFilter &filter) {
  FILE *file = std::fopen(filename, "rb");
  if (!file) return false;
  png_structp png = png_create_read_struct(PNG_LIBPNG_VER_STRING, nullptr,
                                           nullptr, nullptr);
  png_infop info = png ? png_create_info_struct(png) : nullptr;
  if (!info) {
    if (png) png_destroy_read_struct(&png, nullptr, nullptr);
    std::fclose(file);
    return false;
  }
  if (setjmp(png_jmpbuf(png))) {
    png_destroy_read_struct(&png, &info, nullptr);
    std::fclose(file);
    return false;
  }
  png_init_io(png, file);
  png_read_info(png, info);
  png_uint_32 actualWidth = 0, actualHeight = 0;
  int bitDepth = 0, colorType = 0, interlace = 0, compression = 0, filterType = 0;
  png_get_IHDR(png, info, &actualWidth, &actualHeight, &bitDepth, &colorType,
               &interlace, &compression, &filterType);
  const bool valid = actualWidth == width && actualHeight == height &&
      bitDepth == 8 && colorType == PNG_COLOR_TYPE_RGBA &&
      interlace == PNG_INTERLACE_NONE &&
      png_get_rowbytes(png, info) == size_t(width) * 4;
  if (valid) {
    for (uint32_t group = 0; group < height / divisor; ++group) {
      for (uint32_t row = 0; row < divisor; ++row)
        png_read_row(png, rows + size_t(row) * width * 4, nullptr);
      PngFilter::group(&filter, rows, group);
    }
    png_read_end(png, info);
  }
  png_destroy_read_struct(&png, &info, nullptr);
  std::fclose(file);
  return valid;
}
#endif
} // namespace

bool streamPngEligible(const mi::neuraylib::IImage *image,
                       const char *databaseName, const Dependencies &dependencies,
                       uint32_t maxDimension) {
#ifdef OVR_MDL_HAVE_PNG
  if (const char *setting = std::getenv("OVR_MDL_STREAM_PNG");
      setting && std::strcmp(setting, "0") == 0) return false;
  if (!image || !databaseName || !maxDimension || image->is_animated() ||
      image->is_uvtile()) return false;
  const char *selector = image->get_selector();
  if (selector && *selector) return false;
  const char *filename = image->get_filename(0, 0);
  const char *type = image->get_type(0, 0);
  if (!filename || !type || std::strcmp(type, "Rgba") != 0 ||
      std::filesystem::path(filename).extension() != ".png") return false;
  const auto dependency = dependencies.images.find(databaseName);
  if (dependency == dependencies.images.end() ||
      dependency->second.filename != filename ||
      !dependency->second.file.exists ||
      stamp(filename) != dependency->second.file) return false;
  const uint32_t width = image->resolution_x(0, 0, 0);
  const uint32_t height = image->resolution_y(0, 0, 0);
  if (!width || !height || width > 32768 || height > 32768) return false;
  const uint32_t divisor = initialDivisor(width, height, maxDimension);
  if (divisor == 1 || width % divisor || height % divisor ||
      size_t(divisor) * width * 4 > (size_t(16) << 20)) return false;
  return simplePng(filename, width, height) &&
         stamp(filename) == dependency->second.file;
#else
  (void)image; (void)databaseName; (void)dependencies; (void)maxDimension;
  return false;
#endif
}

void streamPngInitialLevel(const std::string &filename, uint32_t width,
                           uint32_t height, float gamma, uint32_t maxDimension,
                           ProgramImage &destination) {
#ifdef OVR_MDL_HAVE_PNG
  if (!width || !height || width > 32768 || height > 32768 || !maxDimension ||
      !std::isfinite(gamma) || gamma <= 0)
    throw std::invalid_argument("Invalid streaming PNG image parameters");
  const uint32_t divisor = initialDivisor(width, height, maxDimension);
  if (divisor == 1 || width % divisor || height % divisor ||
      size_t(divisor) * width * 4 > (size_t(16) << 20))
    throw std::invalid_argument("Streaming PNG requires aligned reduced image");
  const bool profile = std::getenv("OVR_MDL_PROFILE") != nullptr;
  const auto started = std::chrono::steady_clock::now();
  std::vector<uint8_t> rows, pixels;
  std::array<float, 256> decode{};
  std::array<uint8_t, 65536> encode{};
  const uint32_t outWidth = width / divisor, outHeight = height / divisor;
  if (destination.width != outWidth || destination.height != outHeight ||
      destination.format != ProgramTextureFormat::Rgba8Unorm)
    throw std::logic_error("Streaming PNG destination metadata differs");
  rows.resize(size_t(divisor) * width * 4);
  pixels.resize(size_t(outWidth) * outHeight * 4);
  for (unsigned i = 0; i < decode.size(); ++i)
    decode[i] = gamma == 1.f ? float(i) / 255.f
                               : std::pow(float(i) / 255.f, gamma);
  if (gamma != 1.f)
    for (unsigned i = 0; i < encode.size(); ++i)
      encode[i] = uint8_t(std::lround(
          std::pow(float(i) / 65535.f, 1.f / gamma) * 255.f));
  const auto lutReady = std::chrono::steady_clock::now();
  const PngFilter filter{width, divisor, outWidth, outHeight, gamma,
                         decode.data(), encode.data(), &pixels};
  if (!readPngRows(filename.c_str(), width, height, divisor, rows.data(), filter))
    throw std::runtime_error("Cannot decode MDL PNG image: " + filename);
  destination.pixels = std::move(pixels);
  if (profile) {
    const auto finished = std::chrono::steady_clock::now();
    const auto ms = [](auto from, auto to) {
      return std::chrono::duration<double, std::milli>(to - from).count();
    };
    std::fprintf(stderr,
                 "OVR MDL streamed-png source=%ux%u initial=%ux%u gamma=%.6f "
                 "lut=%.3f decode=%.3f total=%.3f ms\n",
                 width, height, outWidth, outHeight, gamma,
                 ms(started, lutReady), ms(lutReady, finished),
                 ms(started, finished));
  }
#else
  (void)filename; (void)width; (void)height; (void)gamma;
  (void)maxDimension; (void)destination;
  throw std::logic_error("Streaming PNG support was not built");
#endif
}
} // namespace ovr::mdl::detail
