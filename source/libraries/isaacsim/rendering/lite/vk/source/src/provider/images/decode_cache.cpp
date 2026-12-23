// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Persistent cache of reduced texture decodes (Phase 4 preparation cache).
// Only images that decode() reduces are cached: decoding an 8192x8192 PNG to
// 2048x2048 costs about 0.8 s, while reading the cached pixels costs a few ms.
// The key hashes the encoded bytes, the size cap and a decoder version.
#include "rgba8.h"
#include "core/content_cache.h"
#include <atomic>
#include <cstdio>

namespace ovr::images {
namespace {
// Bump when decode(), its PNG path or boxDownsample change output.
constexpr uint64_t decoderVersion = 1;
constexpr char magic[8] = {'O', 'V', 'R', 'R', 'G', 'B', 'A', '1'};

struct Cache {
  std::filesystem::path directory;
  uint64_t budget{};
  std::atomic<uint64_t> stored{};
};
Cache *instance() {
  static Cache *cache = []() -> Cache * {
    const char *enabled = std::getenv("OVR_TEXTURE_CACHE");
    if (enabled && std::strcmp(enabled, "0") == 0) return nullptr;
    auto directory = content::userDirectory("OVR_TEXTURE_CACHE_DIR", "textures");
    if (directory.empty()) return nullptr;
    uint64_t budget = 4ull << 30;
    if (const char *value = std::getenv("OVR_TEXTURE_CACHE_BYTES"))
      budget = std::strtoull(value, nullptr, 10);
    try {
      content::prune(directory, budget);
      auto *cache = new Cache; // Leaked: decoders may run during shutdown.
      cache->directory = std::move(directory);
      cache->budget = budget;
      return cache;
    } catch (...) {
      return nullptr;
    }
  }();
  return cache;
}
template <class T> void put(std::vector<uint8_t> &out, const T &value) {
  const auto *p = reinterpret_cast<const uint8_t *>(&value);
  out.insert(out.end(), p, p + sizeof(T));
}
} // namespace

Rgba8Image decodeCached(std::span<const uint8_t> bytes, int cap) {
  int width = 0, height = 0;
  auto *cache = instance();
  if (!cache || cap <= 0 || !ovgl_image_layout(bytes.data(), bytes.size(), 4, &width, &height) ||
      (width <= cap && height <= cap))
    return decode(bytes, cap);
  while (width > cap || height > cap) {
    width = (width + 1) / 2;
    height = (height + 1) / 2;
  }
  content::Hasher hasher;
  hasher.word(decoderVersion);
  hasher.word(content::buildIdentity());
  hasher.word(uint64_t(cap));
  hasher.bytes(bytes.data(), bytes.size());
  const auto key = hasher.finish();
  const auto path = content::entryPath(cache->directory, key, ".rgba");
  const size_t pixelBytes = size_t(width) * height * 4;
  constexpr size_t header = 8 + 8 + 8 + 4 + 4 + 8;
  std::vector<uint8_t> file;
  if (content::readFile(path, file, header + pixelBytes) && file.size() == header + pixelBytes &&
      std::memcmp(file.data(), magic, 8) == 0) {
    uint64_t keyA, keyB, sum;
    uint32_t fileWidth, fileHeight;
    std::memcpy(&keyA, file.data() + 8, 8);
    std::memcpy(&keyB, file.data() + 16, 8);
    std::memcpy(&fileWidth, file.data() + 24, 4);
    std::memcpy(&fileHeight, file.data() + 28, 4);
    std::memcpy(&sum, file.data() + 32, 8);
    const std::span<const uint8_t> pixels(file.data() + header, pixelBytes);
    if (keyA == key[0] && keyB == key[1] && fileWidth == uint32_t(width) &&
        fileHeight == uint32_t(height) && content::checksum(pixels) == sum) {
      Rgba8Image result{uint32_t(width), uint32_t(height), {pixels.begin(), pixels.end()}};
      if (std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr, "OVR texture-cache hit width=%d height=%d\n", width, height);
      return result;
    }
  }
  auto result = decode(bytes, cap);
  if (result.width == uint32_t(width) && result.height == uint32_t(height) &&
      result.pixels.size() == pixelBytes &&
      cache->stored.load(std::memory_order_relaxed) + header + pixelBytes <= cache->budget) {
    try {
      std::vector<uint8_t> out(magic, magic + 8);
      out.reserve(header + pixelBytes);
      put(out, key[0]);
      put(out, key[1]);
      put(out, result.width);
      put(out, result.height);
      put(out, content::checksum(result.pixels));
      out.insert(out.end(), result.pixels.begin(), result.pixels.end());
      if (content::writeAtomic(path, out))
        cache->stored.fetch_add(out.size(), std::memory_order_relaxed);
    } catch (...) {
    }
  }
  return result;
}
} // namespace ovr::images
