// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "pipeline_cache.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>
#if defined(__unix__)
#include <fcntl.h>
#include <unistd.h>
#elif defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace ovr::detail {

namespace {
constexpr size_t maxBytes = 128u * 1024u * 1024u;
std::filesystem::path cacheDirectory();
std::string cacheName(const VkPhysicalDeviceProperties &);
std::vector<uint8_t> read(const std::filesystem::path &,
                          const VkPhysicalDeviceProperties &);
uint64_t hash(const std::vector<uint8_t> &);
bool writeAtomic(const std::filesystem::path &, const std::vector<uint8_t> &);
} // namespace

PipelineCache::PipelineCache(VkPhysicalDevice physical, VkDevice device)
    : device_(device) {
  const char *enabled = std::getenv("OVR_VK_PIPELINE_CACHE");
  if (enabled && std::strcmp(enabled, "0") == 0)
    return;
  try {
    VkPhysicalDeviceProperties properties{};
    vkGetPhysicalDeviceProperties(physical, &properties);
    auto directory = cacheDirectory();
    if (directory.empty())
      return;
    path_ = directory / cacheName(properties);
    auto bytes = read(path_, properties);
    if (!bytes.empty())
      loadedHash_ = hash(bytes);
    VkPipelineCacheCreateInfo info{
        VK_STRUCTURE_TYPE_PIPELINE_CACHE_CREATE_INFO};
    info.initialDataSize = bytes.size();
    info.pInitialData = bytes.empty() ? nullptr : bytes.data();
    VkResult status = vkCreatePipelineCache(device_, &info, nullptr, &handle_);
    if (status != VK_SUCCESS && !bytes.empty()) {
      // Driver cache formats may change even when a header still matches.
      info.initialDataSize = 0;
      info.pInitialData = nullptr;
      loadedHash_ = 0;
      status = vkCreatePipelineCache(device_, &info, nullptr, &handle_);
    }
    if (status != VK_SUCCESS)
      path_.clear();
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr, "OVR Vulkan pipeline-cache loaded=%zu enabled=%u\n",
                   bytes.size(), unsigned(handle_ != VK_NULL_HANDLE));
  } catch (const std::exception &) {
    path_.clear();
  }
}
PipelineCache::~PipelineCache() {
  flush();
  if (handle_)
    vkDestroyPipelineCache(device_, handle_, nullptr);
}

void PipelineCache::flush() noexcept {
  if (!dirty_.load(std::memory_order_relaxed) || !handle_ || path_.empty())
    return;
  try {
    size_t size = 0;
    if (vkGetPipelineCacheData(device_, handle_, &size, nullptr) !=
            VK_SUCCESS ||
        size < sizeof(VkPipelineCacheHeaderVersionOne))
      return;
    // Driver cache blobs cannot be evicted entry by entry. If the imported
    // generation grows past the budget, retire its on-disk copy atomically.
    // Otherwise each future process imports the same nearly full generation
    // and can never save newly compiled pipelines. A zero-byte tombstone is
    // read as an empty cache; the next generation can persist normally.
    const bool rollover = size > maxBytes;
    std::vector<uint8_t> bytes(rollover ? 0 : size);
    if (!rollover && (vkGetPipelineCacheData(device_, handle_, &size,
                                             bytes.data()) != VK_SUCCESS ||
                      size != bytes.size()))
      return;
    const uint64_t digest = rollover ? 0 : hash(bytes);
    if (!rollover && digest == loadedHash_) {
      dirty_.store(false, std::memory_order_relaxed);
      return;
    }
    std::error_code error;
    std::filesystem::create_directories(path_.parent_path(), error);
    if (error || !writeAtomic(path_, bytes))
      return;
    loadedHash_ = digest;
    dirty_.store(false, std::memory_order_relaxed);
    if (std::getenv("OVR_PROFILE_LOAD")) {
      if (rollover)
        std::fprintf(stderr,
                     "OVR Vulkan pipeline-cache rollover=%zu limit=%zu\n", size,
                     maxBytes);
      else
        std::fprintf(stderr, "OVR Vulkan pipeline-cache saved=%zu\n",
                     bytes.size());
    }
  } catch (const std::exception &) {
    // Shader preparation must not depend on cache storage availability.
  }
}

namespace {
std::filesystem::path cacheDirectory() {
  if (const char *overridePath = std::getenv("OVR_VK_PIPELINE_CACHE_DIR");
      overridePath && *overridePath) {
    std::filesystem::path path(overridePath);
    return path.is_absolute() ? path : std::filesystem::path{};
  }
  if (const char *xdg = std::getenv("XDG_CACHE_HOME"); xdg && *xdg) {
    std::filesystem::path path(xdg);
    if (path.is_absolute())
      return path / "ov-raster-engine/vulkan";
  }
#if defined(_WIN32)
  // Windows profile paths can contain characters outside the process code
  // page. Read the native UTF-16 environment value before opening the cache.
  const DWORD length = GetEnvironmentVariableW(L"LOCALAPPDATA", nullptr, 0);
  if (length > 1 && length < 32768) {
    std::wstring local(length, L'\0');
    const DWORD written =
        GetEnvironmentVariableW(L"LOCALAPPDATA", local.data(), length);
    if (written > 0 && written < length) {
      local.resize(written);
      std::filesystem::path path(local);
      if (path.is_absolute())
        return path / "ov-raster-engine/vulkan";
    }
  }
#endif
  if (const char *home = std::getenv("HOME"); home && *home) {
    std::filesystem::path path(home);
    if (path.is_absolute()) {
#if defined(__APPLE__)
      return path / "Library/Caches/ov-raster-engine/vulkan";
#else
      return path / ".cache/ov-raster-engine/vulkan";
#endif
    }
  }
  return {};
}

std::string cacheName(const VkPhysicalDeviceProperties &properties) {
  constexpr char hex[] = "0123456789abcdef";
  std::string name;
  name.reserve(72);
  for (const uint8_t byte : properties.pipelineCacheUUID) {
    name.push_back(hex[byte >> 4]);
    name.push_back(hex[byte & 15]);
  }
  // Preserve the historic suffix so existing driver caches remain usable.
  name += "-" + std::to_string(properties.vendorID) + "-" +
          std::to_string(properties.deviceID) + "-" +
          std::to_string(properties.driverVersion) + "-material.bin";
  return name;
}

std::vector<uint8_t> read(const std::filesystem::path &path,
                          const VkPhysicalDeviceProperties &properties) {
  std::error_code error;
  if (!std::filesystem::is_regular_file(path, error) || error)
    return {};
  const auto fileSize = std::filesystem::file_size(path, error);
  if (error || fileSize < sizeof(VkPipelineCacheHeaderVersionOne) ||
      fileSize > maxBytes)
    return {};
  std::vector<uint8_t> bytes(static_cast<size_t>(fileSize));
  std::ifstream input(path, std::ios::binary);
  if (!input.read(reinterpret_cast<char *>(bytes.data()),
                  std::streamsize(bytes.size())))
    return {};
  VkPipelineCacheHeaderVersionOne header{};
  std::memcpy(&header, bytes.data(), sizeof(header));
  if (header.headerSize < sizeof(header) || header.headerSize > bytes.size() ||
      header.headerVersion != VK_PIPELINE_CACHE_HEADER_VERSION_ONE ||
      header.vendorID != properties.vendorID ||
      header.deviceID != properties.deviceID ||
      std::memcmp(header.pipelineCacheUUID, properties.pipelineCacheUUID,
                  VK_UUID_SIZE) != 0)
    return {};
  return bytes;
}

uint64_t hash(const std::vector<uint8_t> &bytes) {
  // This fingerprint only compares a loaded cache with this process's later
  // snapshot; it is never persisted. Mix whole words so a large driver cache
  // does not put a byte-at-a-time dependency chain on the startup path.
  uint64_t value = 14695981039346656037ull;
  size_t offset = 0;
  for (; bytes.size() - offset >= sizeof(uint64_t);
       offset += sizeof(uint64_t)) {
    uint64_t word;
    std::memcpy(&word, bytes.data() + offset, sizeof(word));
    value = (value ^ word) * 1099511628211ull;
  }
  for (; offset < bytes.size(); ++offset)
    value = (value ^ bytes[offset]) * 1099511628211ull;
  value ^= bytes.size();
  value ^= value >> 32;
  value *= 0xd6e8feb86659fd93ull;
  value ^= value >> 32;
  return value;
}

bool writeAtomic(const std::filesystem::path &path,
                 const std::vector<uint8_t> &bytes) {
  static std::atomic<uint64_t> serial{0};
  auto temporary = path;
  temporary +=
      "." +
      std::to_string(
          std::chrono::steady_clock::now().time_since_epoch().count()) +
      "." + std::to_string(++serial) + ".tmp";
#if defined(__unix__)
  const int fd = ::open(temporary.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0600);
  if (fd < 0)
    return false;
  bool complete = true;
  size_t offset = 0;
  while (offset < bytes.size()) {
    const ssize_t written =
        ::write(fd, bytes.data() + offset, bytes.size() - offset);
    if (written < 0 && errno == EINTR)
      continue;
    if (written <= 0) {
      complete = false;
      break;
    }
    offset += size_t(written);
  }
  if (::close(fd) != 0)
    complete = false;
  if (!complete) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    return false;
  }
#elif defined(_WIN32)
  HANDLE file = CreateFileW(temporary.c_str(), GENERIC_WRITE, 0, nullptr,
                            CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
  if (file == INVALID_HANDLE_VALUE)
    return false;
  bool complete = true;
  size_t offset = 0;
  while (offset < bytes.size()) {
    const DWORD chunk =
        DWORD(std::min<size_t>(bytes.size() - offset, 1u << 20));
    DWORD written = 0;
    if (!WriteFile(file, bytes.data() + offset, chunk, &written, nullptr) ||
        written == 0) {
      complete = false;
      break;
    }
    offset += written;
  }
  if (!CloseHandle(file))
    complete = false;
  if (!complete) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    return false;
  }
#else
  std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
  if (!bytes.empty())
    output.write(reinterpret_cast<const char *>(bytes.data()),
                 std::streamsize(bytes.size()));
  output.close();
  if (!output) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    return false;
  }
#endif
  bool replaced = false;
#if defined(_WIN32)
  replaced =
      MoveFileExW(temporary.c_str(), path.c_str(),
                  MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) != 0;
#else
  std::error_code error;
  std::filesystem::rename(temporary, path, error);
  replaced = !error;
#endif
  if (!replaced) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    return false;
  }
  return true;
}

} // namespace
} // namespace ovr::detail
