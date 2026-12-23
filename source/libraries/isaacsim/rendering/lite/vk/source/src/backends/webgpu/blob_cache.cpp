// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "blob_cache.h"

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <system_error>
#include <vector>
#if defined(_WIN32)
#include <process.h>
#define OVR_PROCESS_ID _getpid
#else
#include <unistd.h>
#define OVR_PROCESS_ID getpid
#endif

namespace ovr::webgpu {
namespace {
std::filesystem::path defaultDirectory() {
  if (const char *path = std::getenv("OVR_WEBGPU_PIPELINE_CACHE_DIR"); path && *path) {
    std::filesystem::path directory(path);
    return directory.is_absolute() ? directory : std::filesystem::path{};
  }
  if (const char *xdg = std::getenv("XDG_CACHE_HOME"); xdg && *xdg) {
    std::filesystem::path directory(xdg);
    if (directory.is_absolute())
      return directory / "ov-raster-engine/webgpu";
  }
#if defined(_WIN32)
  if (const char *local = std::getenv("LOCALAPPDATA"); local && *local)
    return std::filesystem::path(local) / "ov-raster-engine/webgpu";
#endif
  if (const char *home = std::getenv("HOME"); home && *home) {
    std::filesystem::path directory(home);
    if (directory.is_absolute()) {
#if defined(__APPLE__)
      return directory / "Library/Caches/ov-raster-engine/webgpu";
#else
      return directory / ".cache/ov-raster-engine/webgpu";
#endif
    }
  }
  return {};
}

uint64_t fnv1a(const void *bytes, size_t size) {
  uint64_t hash = 1469598103934665603ull;
  for (size_t i = 0; i < size; ++i) {
    hash ^= static_cast<const uint8_t *>(bytes)[i];
    hash *= 1099511628211ull;
  }
  return hash;
}

// An entry stores its full key so hash collisions read as misses.
struct Header {
  char magic[8]{'o', 'v', 'r', 'w', 'g', 'p', 'u', '1'};
  uint64_t keySize{}, valueSize{};
};
} // namespace

BlobCache::BlobCache() {
  const char *enabled = std::getenv("OVR_WEBGPU_PIPELINE_CACHE");
  if (enabled && std::strcmp(enabled, "0") == 0)
    return;
  auto directory = defaultDirectory();
  std::error_code error;
  if (directory.empty() || (std::filesystem::create_directories(directory, error), error))
    return;
  directory_ = std::move(directory);
}

std::filesystem::path BlobCache::entry(const void *key, size_t keySize) const {
  char name[32];
  std::snprintf(name, sizeof(name), "%016llx.bin",
                static_cast<unsigned long long>(fnv1a(key, keySize)));
  return directory_ / name;
}

size_t BlobCache::load(const void *key, size_t keySize, void *value, size_t valueSize) const {
  if (!enabled())
    return 0;
  std::ifstream file(entry(key, keySize), std::ios::binary);
  Header header;
  const Header expected;
  if (!file.read(reinterpret_cast<char *>(&header), sizeof(header)) ||
      std::memcmp(header.magic, expected.magic, sizeof(header.magic)) || header.keySize != keySize)
    return 0;
  std::vector<char> stored(keySize);
  if (!file.read(stored.data(), std::streamsize(keySize)) ||
      std::memcmp(stored.data(), key, keySize))
    return 0;
  if (!value || !valueSize)
    return size_t(header.valueSize);
  if (valueSize != header.valueSize ||
      !file.read(static_cast<char *>(value), std::streamsize(valueSize)))
    return 0;
  return valueSize;
}

void BlobCache::store(const void *key, size_t keySize, const void *value, size_t valueSize) const {
  if (!enabled())
    return;
  // Write a private file, then rename it into place atomically.
  static std::atomic<uint64_t> sequence{};
  const auto target = entry(key, keySize);
  auto temporary = target;
  // Unique across processes and threads sharing the cache directory.
  temporary += ".tmp" + std::to_string(OVR_PROCESS_ID()) + "." + std::to_string(sequence++);
  {
    std::ofstream file(temporary, std::ios::binary | std::ios::trunc);
    Header header;
    header.keySize = keySize;
    header.valueSize = valueSize;
    file.write(reinterpret_cast<const char *>(&header), sizeof(header));
    file.write(static_cast<const char *>(key), std::streamsize(keySize));
    file.write(static_cast<const char *>(value), std::streamsize(valueSize));
    if (!file) {
      std::error_code ignored;
      std::filesystem::remove(temporary, ignored);
      return;
    }
  }
  std::error_code error;
  std::filesystem::rename(temporary, target, error);
  if (error)
    std::filesystem::remove(temporary, error);
}
} // namespace ovr::webgpu
