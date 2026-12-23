// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdio>
#include <cstring>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <string>

namespace ovr {
// Existing OVGL cache layout. Base-only entries use the same header with zero
// mip bytes, under a separate filename so GL's complete-chain cache stays valid.
struct TextureCacheHeader {
  char magic[4];
  uint32_t version;
  int32_t width, height;
  uint64_t level0_bytes, mip_bytes;
};
static_assert(sizeof(TextureCacheHeader) == 32);

// Read the base image from either a complete legacy entry or a base-only entry.
// Validate the complete file extent even when its mip payload is not consumed.
inline bool readTextureBaseCache(const std::string& path, int width, int height,
                                 std::span<uint8_t> pixels, uint64_t legacyMipBytes) {
  const auto close = [](std::FILE* file) { std::fclose(file); };
  std::unique_ptr<std::FILE, decltype(close)> file(
      std::fopen(path.c_str(), "rb"), close);
  if (!file) return false;
  TextureCacheHeader header{};
  if (std::fread(&header, sizeof header, 1, file.get()) != 1 ||
      std::memcmp(header.magic, "OVTX", 4) || header.version != 1 ||
      header.width != width || header.height != height ||
      header.level0_bytes != pixels.size() ||
      (header.mip_bytes != 0 && header.mip_bytes != legacyMipBytes)) return false;
  constexpr uint64_t limit = std::numeric_limits<uint64_t>::max();
  if (header.mip_bytes > limit - sizeof header ||
      header.level0_bytes > limit - sizeof header - header.mip_bytes) return false;
  const uint64_t expected = sizeof header + header.level0_bytes + header.mip_bytes;
  if (std::fseek(file.get(), 0, SEEK_END) != 0) return false;
  const long extent = std::ftell(file.get());
  if (extent < 0 || uint64_t(extent) != expected ||
      std::fseek(file.get(), sizeof header, SEEK_SET) != 0) return false;
  return pixels.empty() ||
      std::fread(pixels.data(), 1, pixels.size(), file.get()) == pixels.size();
}
} // namespace ovr
