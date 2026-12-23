// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "fallback_asset.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace ovr::lighting {
namespace {
constexpr char magic[] = "OVRFBE01";
constexpr char lutMagic[] = "OVRBLT01";
constexpr size_t maxAssetBytes = 8u * 1024u * 1024u;
static_assert(sizeof(magic) == 9);
static_assert(sizeof(lutMagic) == 9);

void append32(std::vector<uint8_t> &out, uint32_t value) {
  for (int shift = 0; shift < 32; shift += 8)
    out.push_back(uint8_t(value >> shift));
}
void append64(std::vector<uint8_t> &out, uint64_t value) {
  for (int shift = 0; shift < 64; shift += 8)
    out.push_back(uint8_t(value >> shift));
}
uint64_t checksum(const uint8_t *data, size_t count) {
  uint64_t hash = 14695981039346656037ull;
  for (size_t i = 0; i < count; ++i) {
    hash ^= data[i];
    hash *= 1099511628211ull;
  }
  return hash;
}
struct Reader {
  std::span<const uint8_t> bytes;
  size_t cursor{};
  uint32_t read32() {
    if (cursor > bytes.size() || bytes.size() - cursor < 4)
      throw std::runtime_error("Truncated fallback environment asset");
    uint32_t value{};
    for (int shift = 0; shift < 32; shift += 8)
      value |= uint32_t(bytes[cursor++]) << shift;
    return value;
  }
  uint64_t read64() {
    uint64_t value{};
    for (int shift = 0; shift < 64; shift += 8)
      value |= uint64_t(readByte()) << shift;
    return value;
  }
  uint8_t readByte() {
    if (cursor >= bytes.size())
      throw std::runtime_error("Truncated fallback environment asset");
    return bytes[cursor++];
  }
  std::vector<uint8_t> readBytes(size_t count) {
    if (cursor > bytes.size() || count > bytes.size() - cursor)
      throw std::runtime_error("Truncated fallback environment asset");
    std::vector<uint8_t> result(bytes.begin() + cursor,
                                bytes.begin() + cursor + count);
    cursor += count;
    return result;
  }
};
uint64_t mipBytes(uint32_t width, uint32_t height) {
  uint64_t result{};
  while (width > 1 || height > 1) {
    width = std::max(1u, width / 2);
    height = std::max(1u, height / 2);
    result += uint64_t(width) * height * 8;
  }
  return result;
}
std::filesystem::path moduleAssetPath(const void *moduleSymbol,
                                      const char *filename) {
#ifdef _WIN32
  HMODULE module{};
  if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                              GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                          reinterpret_cast<LPCWSTR>(moduleSymbol), &module))
    return {};
  std::vector<wchar_t> path(32768);
  const DWORD length =
      GetModuleFileNameW(module, path.data(), DWORD(path.size()));
  if (!length || length >= path.size())
    return {};
  return std::filesystem::path(std::wstring(path.data(), length))
             .parent_path() /
         filename;
#else
  Dl_info info{};
  if (!dladdr(moduleSymbol, &info) || !info.dli_fname)
    return {};
  std::error_code error;
  const auto module = std::filesystem::absolute(info.dli_fname, error);
  return error ? std::filesystem::path{}
               : module.parent_path() / filename;
#endif
}
} // namespace

std::filesystem::path fallbackAssetPath(const void *moduleSymbol) {
  return moduleAssetPath(moduleSymbol, "fallback_environment.bin");
}
std::filesystem::path brdfLutAssetPath(const void *moduleSymbol) {
  return moduleAssetPath(moduleSymbol, "brdf_lut.bin");
}

std::shared_ptr<const PackedEnvironment>
loadFallbackAsset(const std::filesystem::path &path) {
  if (path.empty())
    return {};
  std::ifstream stream(path, std::ios::binary | std::ios::ate);
  if (!stream)
    return {};
  const auto size = stream.tellg();
  if (size < 0 || uint64_t(size) > maxAssetBytes)
    return {};
  std::vector<uint8_t> bytes(size_t(size), 0);
  stream.seekg(0);
  stream.read(reinterpret_cast<char *>(bytes.data()), size);
  if (!stream)
    return {};
  return loadFallbackAsset(bytes);
}

std::shared_ptr<const PackedEnvironment>
loadFallbackAsset(std::span<const uint8_t> bytes) {
  if (bytes.size() > maxAssetBytes || bytes.size() < 200)
    return {};
  try {
    if (std::memcmp(bytes.data(), magic, 8) != 0)
      return {};
    Reader read{bytes, 8};
    auto result = std::make_shared<PackedEnvironment>();
    result->width = read.read32();
    result->height = read.read32();
    const uint32_t baseSize = read.read32(), mipsSize = read.read32();
    auto irradiance = std::make_shared<PackedIrradiance>();
    irradiance->width = read.read32();
    irradiance->height = read.read32();
    const uint32_t diffuseSize = read.read32(), coatSize = read.read32();
    if (!result->width || !result->height || !irradiance->width ||
        !irradiance->height || result->width > 4096 || result->height > 2048 ||
        irradiance->width > 4096 || irradiance->height > 2048 ||
        uint64_t(baseSize) != uint64_t(result->width) * result->height * 8 ||
        uint64_t(mipsSize) != mipBytes(result->width, result->height) ||
        uint64_t(diffuseSize) !=
            uint64_t(irradiance->width) * irradiance->height * 8 ||
        coatSize != diffuseSize)
      return {};
    for (auto &row : result->sh)
      for (auto &value : row) {
        value = std::bit_cast<float>(read.read32());
        if (!std::isfinite(value))
          return {};
      }
    result->maxLod = std::bit_cast<float>(read.read32());
    result->scale = std::bit_cast<float>(read.read32());
    if (!std::isfinite(result->maxLod) || !std::isfinite(result->scale) ||
        result->scale <= 0)
      return {};
    result->base = read.readBytes(baseSize);
    result->mips = read.readBytes(mipsSize);
    irradiance->diffuse = read.readBytes(diffuseSize);
    irradiance->coatTransmission = read.readBytes(coatSize);
    const size_t payloadEnd = read.cursor;
    if (bytes.size() - payloadEnd != 8 ||
        read.read64() != checksum(bytes.data(), payloadEnd))
      return {};
    result->irradiance = std::move(irradiance);
    return result;
  } catch (const std::exception &) {
    return {};
  }
}

void writeFallbackAsset(const std::filesystem::path &path,
                        const PackedEnvironment &environment) {
  if (!environment.irradiance || environment.base.size() > UINT32_MAX ||
      environment.mips.size() > UINT32_MAX ||
      environment.irradiance->diffuse.size() > UINT32_MAX ||
      environment.irradiance->coatTransmission.size() > UINT32_MAX)
    throw std::invalid_argument("Invalid fallback environment for packing");
  std::vector<uint8_t> bytes(magic, magic + 8);
  append32(bytes, environment.width);
  append32(bytes, environment.height);
  append32(bytes, uint32_t(environment.base.size()));
  append32(bytes, uint32_t(environment.mips.size()));
  append32(bytes, environment.irradiance->width);
  append32(bytes, environment.irradiance->height);
  append32(bytes, uint32_t(environment.irradiance->diffuse.size()));
  append32(bytes, uint32_t(environment.irradiance->coatTransmission.size()));
  for (const auto &row : environment.sh)
    for (float value : row)
      append32(bytes, std::bit_cast<uint32_t>(value));
  append32(bytes, std::bit_cast<uint32_t>(environment.maxLod));
  append32(bytes, std::bit_cast<uint32_t>(environment.scale));
  for (const auto *part :
       {&environment.base, &environment.mips, &environment.irradiance->diffuse,
        &environment.irradiance->coatTransmission})
    bytes.insert(bytes.end(), part->begin(), part->end());
  append64(bytes, checksum(bytes.data(), bytes.size()));
  if (bytes.size() > maxAssetBytes)
    throw std::runtime_error("Fallback environment asset exceeds size limit");
  std::ofstream stream(path, std::ios::binary | std::ios::trunc);
  if (!stream)
    throw std::runtime_error("Cannot open fallback environment asset");
  stream.write(reinterpret_cast<const char *>(bytes.data()), bytes.size());
  if (!stream)
    throw std::runtime_error("Cannot write fallback environment asset");
}

std::shared_ptr<const PackedEnvironment>
loadBrdfLutAsset(const std::filesystem::path &path) {
  if (path.empty()) return {};
  std::ifstream stream(path, std::ios::binary | std::ios::ate);
  if (!stream) return {};
  const auto size = stream.tellg();
  if (size < 0 || uint64_t(size) > maxAssetBytes) return {};
  std::vector<uint8_t> bytes(size_t(size), 0);
  stream.seekg(0);
  stream.read(reinterpret_cast<char *>(bytes.data()), size);
  if (!stream) return {};
  return loadBrdfLutAsset(bytes);
}

std::shared_ptr<const PackedEnvironment>
loadBrdfLutAsset(std::span<const uint8_t> bytes) {
  if (bytes.size() < 28 || bytes.size() > maxAssetBytes) return {};
  try {
    if (std::memcmp(bytes.data(), lutMagic, 8) != 0) return {};
    Reader read{bytes, 8};
    auto result = std::make_shared<PackedEnvironment>();
    result->width = read.read32();
    result->height = read.read32();
    const uint32_t baseSize = read.read32();
    if (!result->width || !result->height || result->width > 4096 ||
        result->height > 4096 ||
        uint64_t(baseSize) != uint64_t(result->width) * result->height * 8)
      return {};
    result->base = read.readBytes(baseSize);
    const size_t payloadEnd = read.cursor;
    if (bytes.size() - payloadEnd != 8 ||
        read.read64() != checksum(bytes.data(), payloadEnd))
      return {};
    return result;
  } catch (const std::exception &) {
    return {};
  }
}

void writeBrdfLutAsset(const std::filesystem::path &path,
                       const PackedEnvironment &lut) {
  if (!lut.width || !lut.height || lut.width > 4096 || lut.height > 4096 ||
      lut.base.size() != uint64_t(lut.width) * lut.height * 8 ||
      !lut.mips.empty() || lut.irradiance)
    throw std::invalid_argument("Invalid BRDF LUT for packing");
  std::vector<uint8_t> bytes(lutMagic, lutMagic + 8);
  append32(bytes, lut.width);
  append32(bytes, lut.height);
  append32(bytes, uint32_t(lut.base.size()));
  bytes.insert(bytes.end(), lut.base.begin(), lut.base.end());
  append64(bytes, checksum(bytes.data(), bytes.size()));
  if (bytes.size() > maxAssetBytes)
    throw std::runtime_error("BRDF LUT asset exceeds size limit");
  std::ofstream stream(path, std::ios::binary | std::ios::trunc);
  if (!stream) throw std::runtime_error("Cannot open BRDF LUT asset");
  stream.write(reinterpret_cast<const char *>(bytes.data()), bytes.size());
  if (!stream) throw std::runtime_error("Cannot write BRDF LUT asset");
}
} // namespace ovr::lighting
