// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "environment.h"
#include "gl_core/stb_image.h"
#include "ovgl_asset_io.h"
#include "ovgl_usdz.h"
#include <zlib.h>
#define TINYEXR_USE_MINIZ 0
#define TINYEXR_IMPLEMENTATION
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string_view>
#include <tinyexr.h>

namespace ovr::lighting {
namespace {
void dimensions(int width, int height) {
  if (width <= 0 || height <= 0 || width > 16384 || height > 16384 ||
      uint64_t(width) * height > 64u * 1024u * 1024u)
    throw std::runtime_error(
        "Environment image exceeds 64 megapixels or has invalid dimensions");
}
void exrError(int code, const char *error) {
  if (code == TINYEXR_SUCCESS)
    return;
  std::string message = error ? error : "Unsupported EXR image";
  if (error)
    FreeEXRErrorMessage(error);
  throw std::runtime_error(message);
}
// Exact IEEE half to float, as tinyexr converts when asked for float channels.
float halfToFloat(uint16_t bits) {
    const uint32_t sign = uint32_t(bits & 0x8000) << 16, exponent = (bits >> 10) & 31,
                   mantissa = bits & 1023;
    if (exponent == 31) return std::bit_cast<float>(sign | 0x7f800000 | (mantissa << 13));
    if (exponent) return std::bit_cast<float>(sign | ((exponent + 112) << 23) | (mantissa << 13));
    return std::copysign(std::ldexp(float(mantissa), -24), std::bit_cast<float>(sign | 0x3f800000));
}
// Decode a flat EXR into RGBA floats as tinyexr's LoadEXRFromMemory does (one channel is gray,
// alpha defaults to one), but write the output directly from half planes: an 8K dome then needs one
// float image, not two plus float planes.
void decodeExr(EXRHeader &header, const std::vector<uint8_t> &bytes, LinearImage &result) {
    int r = -1, g = -1, b = -1, a = -1;
    for (int c = 0; c < header.num_channels; ++c) {
        const std::string_view name = header.channels[c].name;
        if (name == "R")
            r = c;
        else if (name == "G")
            g = c;
        else if (name == "B")
            b = c;
        else if (name == "A")
            a = c;
    }
    if (header.num_channels == 1)
        r = g = b = a = 0;
    else if (r < 0 || g < 0 || b < 0)
        throw std::runtime_error("Environment EXR needs R, G and B channels");
    for (int c : {r, g, b, a})
        if (c >= 0 && header.pixel_types[c] == TINYEXR_PIXELTYPE_UINT)
            throw std::runtime_error("Environment EXR color channels must be half or float");
    struct Image {
        EXRImage value;
        Image() { InitEXRImage(&value); }
        ~Image() { FreeEXRImage(&value); }
    } image;
    // Load before reading the message: argument evaluation order is unspecified,
    // so passing the load and its message to one call can read the message first.
    const char *message = nullptr;
    const int code =
        LoadEXRImageFromMemory(&image.value, &header, bytes.data(), bytes.size(), &message);
    exrError(code, message);
    const auto &decoded = image.value;
    dimensions(decoded.width, decoded.height);
    result.width = uint32_t(decoded.width);
    result.height = uint32_t(decoded.height);
    result.rgba.resize(size_t(result.width) * result.height * 4);
    const int channels[4]{r, g, b, a};
    const auto read = [&](unsigned char *const *planes, int channel, size_t index) {
        return header.requested_pixel_types[channel] == TINYEXR_PIXELTYPE_HALF
                   ? halfToFloat(reinterpret_cast<const uint16_t *>(planes[channel])[index])
                   : reinterpret_cast<const float *>(planes[channel])[index];
    };
    const auto store = [&](unsigned char *const *planes, size_t source, size_t target) {
        for (unsigned c = 0; c < 4; ++c)
            result.rgba[target * 4 + c] = channels[c] < 0 ? 1.f : read(planes, channels[c], source);
    };
    if (!header.tiled) {
        for (size_t i = 0; i < size_t(result.width) * result.height; ++i)
            store(decoded.images, i, i);
        return;
    }
    const size_t tileWidth = size_t(header.tile_size_x), tileHeight = size_t(header.tile_size_y);
    for (int t = 0; t < decoded.num_tiles; ++t) {
        const auto &tile = decoded.tiles[t];
        for (size_t j = 0; j < tileHeight; ++j)
            for (size_t i = 0; i < tileWidth; ++i) {
                const size_t x = size_t(tile.offset_x) * tileWidth + i,
                             y = size_t(tile.offset_y) * tileHeight + j;
                if (x < result.width && y < result.height)
                    store(tile.images, i + j * tileWidth, x + y * result.width);
            }
    }
}
} // namespace
LinearImage loadEnvironmentImage(const std::string &path) {
  constexpr size_t maxBytes = 512u * 1024u * 1024u;
  std::vector<uint8_t> bytes;
  std::string error;
  const auto bracket = path.find('[');
  if (bracket != std::string::npos && path.back() == ']') {
    ovgl::detail::UsdzArchiveCache archive;
    if (!archive.read_entry(path.substr(0, bracket),
                            path.substr(bracket + 1, path.size() - bracket - 2),
                            bytes, error, maxBytes, 60000, maxBytes))
      throw std::runtime_error("Environment " + path + ": " + error);
  } else if (!ovgl::detail::read_asset_bytes(path, bytes, error, maxBytes)) {
    throw std::runtime_error("Environment " + path + ": " + error);
  }
  LinearImage result;
  int w{}, h{}, channels{};
  if (bytes.size() >= 4 && bytes[0] == 0x76 && bytes[1] == 0x2f &&
      bytes[2] == 0x31 && bytes[3] == 0x01) {
    EXRVersion version{};
    exrError(ParseEXRVersionFromMemory(&version, bytes.data(), bytes.size()),
             nullptr);
    if (version.multipart || version.non_image)
      throw std::runtime_error(
          "Environment EXR must be a flat, single-part image: " + path);
    struct Header {
      EXRHeader value;
      Header() { InitEXRHeader(&value); }
      ~Header() { FreeEXRHeader(&value); }
    } header;
    const char *message = nullptr;
    int code = ParseEXRHeaderFromMemory(&header.value, &version, bytes.data(),
                                        bytes.size(), &message);
    exrError(code, message);
    auto &window = header.value.data_window;
    int64_t width = int64_t(window.max_x) - window.min_x + 1;
    int64_t height = int64_t(window.max_y) - window.min_y + 1;
    if (width > 16384 || height > 16384 || width <= 0 || height <= 0)
      throw std::runtime_error("Invalid EXR environment data window");
    dimensions(int(width), int(height));
    decodeExr(header.value, bytes, result);
    w = int(result.width);
    h = int(result.height);
  } else {
    if (!stbi_info_from_memory(bytes.data(), int(bytes.size()), &w, &h,
                               &channels))
      throw std::runtime_error("Cannot read environment image: " + path);
    dimensions(w, h);
    if (stbi_is_hdr_from_memory(bytes.data(), int(bytes.size()))) {
      std::unique_ptr<float, decltype(&stbi_image_free)> pixels(
          stbi_loadf_from_memory(bytes.data(), int(bytes.size()), &w, &h,
                                 &channels, 4),
          stbi_image_free);
      if (!pixels)
        throw std::runtime_error("Cannot decode HDR environment: " + path);
      result.rgba.assign(pixels.get(), pixels.get() + size_t(w) * h * 4);
    } else {
      std::unique_ptr<stbi_uc, decltype(&stbi_image_free)> pixels(
          stbi_load_from_memory(bytes.data(), int(bytes.size()), &w, &h,
                                &channels, 4),
          stbi_image_free);
      if (!pixels)
        throw std::runtime_error("Cannot decode environment: " + path);
      result.rgba.resize(size_t(w) * h * 4);
      for (size_t i = 0; i < result.rgba.size(); ++i) {
        float x = pixels.get()[i] / 255.f;
        result.rgba[i] = i % 4 == 3     ? x
                         : x <= .04045f ? x / 12.92f
                                        : std::pow((x + .055f) / 1.055f, 2.4f);
      }
    }
  }
  std::vector<uint8_t>().swap(bytes); // The encoded file is no longer needed.
  result.width = uint32_t(w);
  result.height = uint32_t(h);
  for (size_t i = 0; i < result.rgba.size(); ++i) {
    if (i % 4 == 3) {
      result.rgba[i] = 1;
      continue;
    }
    if (!std::isfinite(result.rgba[i]))
      throw std::runtime_error("Non-finite environment radiance: " + path);
    // EXR reconstruction can contain negative ringing; light cannot emit it.
    result.rgba[i] = std::max(0.f, result.rgba[i]);
  }
  return result;
}
} // namespace ovr::lighting
