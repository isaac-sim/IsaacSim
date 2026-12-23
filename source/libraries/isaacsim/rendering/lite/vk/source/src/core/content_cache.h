// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
// Shared pieces of the persistent preparation caches: a 128-bit content hash,
// per-user cache directory resolution, atomic file writes and startup pruning.
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <span>
#include <string>
#include <system_error>
#include <vector>
#if !defined(_WIN32)
#include <cerrno>
#include <dlfcn.h>
#include <fcntl.h>
#include <unistd.h>
#else
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace ovr::content {
constexpr uint64_t rotl(uint64_t x, int r) { return (x << r) | (x >> (64 - r)); }
constexpr uint64_t fmix(uint64_t x) {
  x ^= x >> 33;
  x *= 0xff51afd7ed558ccdull;
  x ^= x >> 33;
  x *= 0xc4ceb9fe1a85ec53ull;
  x ^= x >> 33;
  return x;
}
using Key = std::array<uint64_t, 2>;
// Two independent 64-bit lanes (xxh64-style rounds with different seeds and
// multipliers). The 128-bit result addresses cache files.
struct Hasher {
  uint64_t a = 0x9e3779b97f4a7c15ull, b = 0x632be59bd9b4e019ull, length = 0;
  void word(uint64_t w) {
    a = rotl(a + w * 0xc2b2ae3d27d4eb4full, 31) * 0x9e3779b185ebca87ull;
    b = rotl(b ^ fmix(w + 0x165667b19e3779f9ull), 27) * 0x85ebca77c2b2ae63ull +
        0x27d4eb2f165667c5ull;
    ++length;
  }
  void bytes(const void *data, size_t size) {
    const auto *p = static_cast<const uint8_t *>(data);
    size_t i = 0;
    for (; i + 8 <= size; i += 8) {
      uint64_t w;
      std::memcpy(&w, p + i, 8);
      word(w);
    }
    uint64_t tail = 0;
    std::memcpy(&tail, p + i, size - i);
    word(tail ^ (uint64_t(size - i) << 56));
    word(size);
  }
  Key finish() const {
    return {fmix(a ^ rotl(b, 17) ^ length), fmix(b + a * 0x9e3779b97f4a7c15ull)};
  }
};
// Identity of the binary containing this code (path, size, modification
// time). Mixed into every cache key, so a rebuilt renderer never reuses a
// result its own preparation code might now compute differently.
inline uint64_t buildIdentity() {
  static const uint64_t identity = [] {
    Hasher h;
#if !defined(_WIN32)
    Dl_info info{};
    if (dladdr(reinterpret_cast<void *>(&buildIdentity), &info) && info.dli_fname) {
      std::error_code error;
      const std::filesystem::path path(info.dli_fname);
      const std::string text = path.string();
      h.bytes(text.data(), text.size());
      h.word(uint64_t(std::filesystem::file_size(path, error)));
      h.word(uint64_t(std::filesystem::last_write_time(path, error).time_since_epoch().count()));
    }
#endif
    return h.finish()[0];
  }();
  return identity;
}
inline uint64_t checksum(std::span<const uint8_t> payload) {
  Hasher h;
  h.bytes(payload.data(), payload.size());
  return h.finish()[0];
}
// overrideVariable (absolute path) wins; otherwise the per-user cache root
// shared with the Vulkan pipeline cache, under `leaf`. WebAssembly has no
// per-user cache: its file system is memory, where a cache would only hold a
// second copy of what it caches, so only an explicit directory enables one.
inline std::filesystem::path userDirectory(const char *overrideVariable, const char *leaf) {
  if (const char *value = std::getenv(overrideVariable); value && *value) {
    std::filesystem::path path(value);
    return path.is_absolute() ? path : std::filesystem::path{};
  }
#if defined(__EMSCRIPTEN__)
  (void)leaf;
  return {};
#endif
  if (const char *xdg = std::getenv("XDG_CACHE_HOME"); xdg && *xdg) {
    std::filesystem::path path(xdg);
    if (path.is_absolute()) return path / "ov-raster-engine" / leaf;
  }
  if (const char *home = std::getenv("HOME"); home && *home) {
    std::filesystem::path path(home);
    if (path.is_absolute()) {
#if defined(__APPLE__)
      return path / "Library/Caches/ov-raster-engine" / leaf;
#else
      return path / ".cache/ov-raster-engine" / leaf;
#endif
    }
  }
  return {};
}
inline std::filesystem::path entryPath(const std::filesystem::path &directory, const Key &key,
                                       const char *extension) {
  static constexpr char hex[] = "0123456789abcdef";
  std::string name;
  for (const uint64_t part : key)
    for (int shift = 60; shift >= 0; shift -= 4) name.push_back(hex[(part >> shift) & 15]);
  return directory / name.substr(0, 2) / (name + extension);
}
enum class WriteResult { Written, Exists, Failed };
// Create only a new file; an existing file or symlink is never opened or removed.
inline WriteResult writeExclusive(const std::filesystem::path &path, std::span<const uint8_t> bytes) {
#if defined(_WIN32)
  HANDLE file = CreateFileW(path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
  if (file == INVALID_HANDLE_VALUE)
    return GetLastError() == ERROR_FILE_EXISTS ? WriteResult::Exists : WriteResult::Failed;
#else
  const int file = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
  if (file < 0) return errno == EEXIST ? WriteResult::Exists : WriteResult::Failed;
#endif
  bool complete = true;
  size_t offset = 0;
  while (offset < bytes.size()) {
    const auto chunk = std::min<size_t>(bytes.size() - offset, 1u << 20);
#if defined(_WIN32)
    DWORD written = 0;
    if (!WriteFile(file, bytes.data() + offset, DWORD(chunk), &written, nullptr) || written == 0) {
#else
    const ssize_t written = ::write(file, bytes.data() + offset, chunk);
    if (written < 0 && errno == EINTR) continue;
    if (written <= 0) {
#endif
      complete = false;
      break;
    }
    offset += size_t(written);
  }
#if defined(_WIN32)
  if (!CloseHandle(file)) complete = false;
#else
  if (::close(file) != 0) complete = false;
#endif
  if (!complete) {
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
  }
  return complete ? WriteResult::Written : WriteResult::Failed;
}
// Best effort; a partial file never becomes visible under the entry name.
inline bool writeAtomic(const std::filesystem::path &target, std::span<const uint8_t> bytes) {
  std::error_code error;
  std::filesystem::create_directories(target.parent_path(), error);
  if (error) return false;
  // Exclusive creation is the safety guarantee: a name that already exists,
  // whether a stale temporary or a planted file or symlink, is never written
  // through. A random suffix keeps the name unpredictable; a collision retries.
  thread_local std::mt19937_64 random{std::random_device{}()};
  std::filesystem::path temporary;
  WriteResult written = WriteResult::Exists;
  for (int attempt = 0; attempt < 4 && written == WriteResult::Exists; ++attempt) {
    temporary = target;
    temporary += ".tmp" + std::to_string(random());
    written = writeExclusive(temporary, bytes);
  }
  if (written != WriteResult::Written) return false;
#if defined(_WIN32)
  const bool replaced =
      MoveFileExW(temporary.c_str(), target.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) != 0;
#else
  std::filesystem::rename(temporary, target, error);
  const bool replaced = !error;
#endif
  if (!replaced) std::filesystem::remove(temporary, error);
  return replaced;
}
inline bool readFile(const std::filesystem::path &path, std::vector<uint8_t> &bytes, uint64_t limit) {
  std::ifstream input(path, std::ios::binary | std::ios::ate);
  if (!input) return false;
  const auto size = input.tellg();
  if (size <= 0 || uint64_t(size) > limit) return false;
  bytes.resize(size_t(size));
  input.seekg(0);
  return bool(input.read(reinterpret_cast<char *>(bytes.data()), size));
}
// Drop the least recently written entries until under 3/4 of the budget.
inline void prune(const std::filesystem::path &directory, uint64_t budget) {
  std::error_code error;
  if (!std::filesystem::is_directory(directory, error)) return;
  struct File { std::filesystem::file_time_type time; uint64_t bytes; std::filesystem::path path; };
  std::vector<File> files;
  uint64_t total = 0;
  for (std::filesystem::recursive_directory_iterator it(directory, error), end;
       !error && it != end; it.increment(error)) {
    if (!it->is_regular_file(error) || error) continue;
    const auto bytes = it->file_size(error);
    if (error) continue;
    files.push_back({it->last_write_time(error), bytes, it->path()});
    total += bytes;
  }
  if (total <= budget) return;
  std::sort(files.begin(), files.end(), [](const File &x, const File &y) { return x.time < y.time; });
  for (const auto &file : files) {
    if (total <= budget / 4 * 3) break;
    if (std::filesystem::remove(file.path, error)) total -= file.bytes;
  }
}
} // namespace ovr::content
