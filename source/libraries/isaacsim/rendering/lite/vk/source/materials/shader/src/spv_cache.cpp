// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "spv_cache.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <glslang/build_info.h>
#include <iterator>
#include <spirv-tools/libspirv.hpp>
#include <string>
#if defined(__unix__) || defined(__APPLE__)
#include <cerrno>
#include <fcntl.h>
#include <unistd.h>
#elif defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace ovr::shader::detail {
namespace {
constexpr size_t maxKeyBytes = 16u * 1024u * 1024u;
constexpr size_t maxSpirvBytes = 16u * 1024u * 1024u;
constexpr uintmax_t maxDirectoryBytes = 512u * 1024u * 1024u;
constexpr std::array<char, 8> magic{'O', 'V', 'R', 'S', 'P', 'V', '1', '\0'};
// Bump this when compilation options or the post-compilation precision pass
// change. The glslang version and all virtual include bytes are also keyed.
constexpr std::string_view compilerSchema = "material-spv-v1-precision-v1";

void append64(std::string &bytes, uint64_t value) {
  for (unsigned i = 0; i < 8; ++i)
    bytes.push_back(char(value >> (8 * i)));
}
uint64_t read64(const char *bytes) {
  uint64_t value = 0;
  for (unsigned i = 0; i < 8; ++i)
    value |= uint64_t(uint8_t(bytes[i])) << (8 * i);
  return value;
}
void appendField(std::string &bytes, std::string_view field) {
  append64(bytes, field.size());
  bytes.append(field);
}
std::string keyFor(std::string_view source, Stage stage,
                   std::span<const IncludeSource> includes,
                   std::string_view sourceName) {
  size_t length = 8 + compilerSchema.size() + 5 * 8;
  const auto addField = [&](std::string_view field) {
    if (length > maxKeyBytes - 8 || field.size() > maxKeyBytes - length - 8)
      return false;
    length += 8 + field.size();
    return true;
  };
  if (!addField(sourceName) || !addField(source) ||
      includes.size() > (maxKeyBytes - length) / 16)
    return {};
  length += includes.size() * 16;
  for (const auto &include : includes) {
    if (include.name.size() > maxKeyBytes - length)
      return {};
    length += include.name.size();
    if (include.source.size() > maxKeyBytes - length)
      return {};
    length += include.source.size();
  }
  std::string key;
  key.reserve(length);
  appendField(key, compilerSchema);
  append64(key, GLSLANG_VERSION_MAJOR);
  append64(key, GLSLANG_VERSION_MINOR);
  append64(key, GLSLANG_VERSION_PATCH);
  append64(key, static_cast<uint64_t>(stage));
  appendField(key, sourceName);
  appendField(key, source);
  append64(key, includes.size());
  for (const auto &include : includes) {
    appendField(key, include.name);
    appendField(key, include.source);
  }
  return key;
}
void pruneDirectory(const std::filesystem::path &directory) {
  struct Entry {
    std::filesystem::path path;
    std::filesystem::file_time_type age;
    uintmax_t bytes;
  };
  std::vector<Entry> entries;
  uintmax_t total = 0;
  std::error_code error;
  std::filesystem::recursive_directory_iterator iterator(
      directory, std::filesystem::directory_options::skip_permission_denied,
      error);
  for (const auto end = std::filesystem::recursive_directory_iterator{};
       !error && iterator != end; iterator.increment(error)) {
    const auto &path = iterator->path();
    if (path.extension() != ".spv" || !iterator->is_regular_file(error) ||
        error) {
      error.clear();
      continue;
    }
    const auto bytes = iterator->file_size(error);
    if (error) {
      error.clear();
      continue;
    }
    const auto age = iterator->last_write_time(error);
    if (error) {
      error.clear();
      continue;
    }
    entries.push_back({path, age, bytes});
    total += bytes;
  }
  if (total <= maxDirectoryBytes)
    return;
  std::sort(entries.begin(), entries.end(),
            [](const Entry &a, const Entry &b) { return a.age < b.age; });
  for (const auto &entry : entries) {
    if (total <= maxDirectoryBytes * 3 / 4)
      break;
    std::filesystem::remove(entry.path, error);
    if (!error)
      total -= entry.bytes;
    error.clear();
  }
}
uint64_t hash(std::string_view bytes) {
  uint64_t result = 14695981039346656037ull;
  for (unsigned char byte : bytes)
    result = (result ^ byte) * 1099511628211ull;
  return result;
}
std::string hex(uint64_t value) {
  constexpr char digits[] = "0123456789abcdef";
  std::string name(16, '0');
  for (int i = 15; i >= 0; --i, value >>= 4)
    name[i] = digits[value & 15u];
  return name;
}
std::filesystem::path cacheDirectory() {
  if (const char *enabled = std::getenv("OVR_SHADER_CACHE");
      enabled && std::strcmp(enabled, "0") == 0)
    return {};
  if (const char *overridePath = std::getenv("OVR_SHADER_CACHE_DIR");
      overridePath && *overridePath) {
    std::filesystem::path path(overridePath);
    return path.is_absolute() ? path : std::filesystem::path{};
  }
  if (const char *xdg = std::getenv("XDG_CACHE_HOME"); xdg && *xdg) {
    std::filesystem::path path(xdg);
    if (path.is_absolute())
      return path / "ov-raster-engine/shaders";
  }
#if defined(_WIN32)
  const DWORD length = GetEnvironmentVariableW(L"LOCALAPPDATA", nullptr, 0);
  if (length > 1 && length < 32768) {
    std::wstring local(length, L'\0');
    const DWORD written =
        GetEnvironmentVariableW(L"LOCALAPPDATA", local.data(), length);
    if (written > 0 && written < length) {
      local.resize(written);
      std::filesystem::path path(local);
      if (path.is_absolute())
        return path / "ov-raster-engine/shaders";
    }
  }
#endif
  if (const char *home = std::getenv("HOME"); home && *home) {
    std::filesystem::path path(home);
    if (path.is_absolute()) {
#if defined(__APPLE__)
      return path / "Library/Caches/ov-raster-engine/shaders";
#else
      return path / ".cache/ov-raster-engine/shaders";
#endif
    }
  }
  return {};
}
std::filesystem::path pathFor(const std::filesystem::path &directory,
                              std::string_view key) {
  const auto name = hex(hash(key));
  return directory / name.substr(0, 2) / (name + ".spv");
}
std::string wordsAsBytes(std::span<const uint32_t> words) {
  std::string bytes;
  bytes.reserve(words.size() * 4);
  for (uint32_t word : words)
    for (unsigned i = 0; i < 4; ++i)
      bytes.push_back(char(word >> (8 * i)));
  return bytes;
}
bool writeAtomic(const std::filesystem::path &path, std::string_view bytes) {
  static std::atomic<uint64_t> serial{0};
  auto temporary = path;
  temporary +=
      "." +
      std::to_string(
          std::chrono::steady_clock::now().time_since_epoch().count()) +
      "." + std::to_string(++serial) + ".tmp";
#if defined(__unix__) || defined(__APPLE__)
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
  output.write(bytes.data(), std::streamsize(bytes.size()));
  output.close();
  if (!output) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    return false;
  }
#endif
#if defined(_WIN32)
  const bool replaced =
      MoveFileExW(temporary.c_str(), path.c_str(),
                  MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) != 0;
#else
  std::error_code error;
  std::filesystem::rename(temporary, path, error);
  const bool replaced = !error;
#endif
  if (!replaced) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
  }
  return replaced;
}
} // namespace

std::optional<std::vector<uint32_t>>
loadSpirv(std::string_view source, Stage stage,
          std::span<const IncludeSource> includes,
          std::string_view sourceName) noexcept {
  try {
    const auto directory = cacheDirectory();
    if (directory.empty())
      return std::nullopt;
    const auto key = keyFor(source, stage, includes, sourceName);
    if (key.empty())
      return std::nullopt;
    const auto path = pathFor(directory, key);
    std::error_code error;
    if (!std::filesystem::is_regular_file(path, error) || error)
      return std::nullopt;
    const auto length = std::filesystem::file_size(path, error);
    if (error || length < 32 || length > 32 + maxKeyBytes + maxSpirvBytes)
      return std::nullopt;
    std::string bytes(size_t(length), '\0');
    std::ifstream input(path, std::ios::binary);
    if (!input.read(bytes.data(), std::streamsize(bytes.size())))
      return std::nullopt;
    if (!std::equal(magic.begin(), magic.end(), bytes.begin()))
      return std::nullopt;
    const auto keyLength = read64(bytes.data() + 8);
    const auto wordCount = read64(bytes.data() + 16);
    if (keyLength != key.size() || wordCount < 5 ||
        wordCount > maxSpirvBytes / 4 ||
        length != 32 + keyLength + wordCount * 4 ||
        std::memcmp(bytes.data() + 32, key.data(), key.size()) != 0)
      return std::nullopt;
    const std::string_view wordBytes(bytes.data() + 32 + keyLength,
                                     size_t(wordCount * 4));
    if (hash(wordBytes) != read64(bytes.data() + 24))
      return std::nullopt;
    std::vector<uint32_t> words(static_cast<size_t>(wordCount), 0u);
    for (size_t i = 0; i < words.size(); ++i)
      words[i] = uint32_t(uint8_t(wordBytes[i * 4])) |
                 (uint32_t(uint8_t(wordBytes[i * 4 + 1])) << 8) |
                 (uint32_t(uint8_t(wordBytes[i * 4 + 2])) << 16) |
                 (uint32_t(uint8_t(wordBytes[i * 4 + 3])) << 24);
    spvtools::SpirvTools validator(SPV_ENV_VULKAN_1_1);
    if (!validator.Validate(words))
      return std::nullopt;
    return words;
  } catch (...) {
    return std::nullopt;
  }
}

void saveSpirv(std::string_view source, Stage stage,
               std::span<const IncludeSource> includes,
               std::string_view sourceName,
               std::span<const uint32_t> words) noexcept {
  try {
    const auto directory = cacheDirectory();
    if (directory.empty() || words.size() < 5 ||
        words.size() > maxSpirvBytes / 4)
      return;
    const auto key = keyFor(source, stage, includes, sourceName);
    if (key.empty())
      return;
    const auto path = pathFor(directory, key);
    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    if (error)
      return;
    const auto wordBytes = wordsAsBytes(words);
    std::string bytes;
    bytes.reserve(32 + key.size() + wordBytes.size());
    bytes.append(magic.data(), magic.size());
    append64(bytes, key.size());
    append64(bytes, words.size());
    append64(bytes, hash(wordBytes));
    bytes += key;
    bytes += wordBytes;
    if (!writeAtomic(path, bytes))
      return;
    // Cap storage without scanning the directory on every material. The first
    // write in each process handles caches accumulated by earlier launches.
    static std::atomic<unsigned> saves{0};
    const unsigned count = ++saves;
    if (count == 1 || count % 64 == 0)
      pruneDirectory(directory);
  } catch (...) {
    // Compilation and rendering do not require a writable cache.
  }
}
} // namespace ovr::shader::detail
