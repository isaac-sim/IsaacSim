// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "lod_cache.h"
#include "../core/content_cache.h"
#include <meshoptimizer.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <random>
#include <string>
#include <system_error>

namespace ovr::geometry::detail {
namespace {
// Bump whenever prepareLod, its welding, clustering or the file layout change.
constexpr uint64_t formatVersion = 1;
constexpr char magic[8] = {'O', 'V', 'R', 'L', 'O', 'D', 'C', '1'};

using content::Hasher;
uint64_t checksum(const std::vector<uint8_t> &payload) { return content::checksum(payload); }
template <class T> void put(std::vector<uint8_t> &out, const T &value) {
  const auto *p = reinterpret_cast<const uint8_t *>(&value);
  out.insert(out.end(), p, p + sizeof(T));
}
template <class T> bool get(std::span<const uint8_t> &in, T &value) {
  if (in.size() < sizeof(T)) return false;
  std::memcpy(&value, in.data(), sizeof(T));
  in = in.subspan(sizeof(T));
  return true;
}
std::filesystem::path defaultDirectory() {
  return content::userDirectory("OVR_GEOMETRY_CACHE_DIR", "geometry-lod");
}
} // namespace

struct LodCache::Counters {
  std::atomic<uint64_t> hits{}, misses{}, stores{}, storedBytes{};
};

LodCache *LodCache::instance() {
  static LodCache *cache = []() -> LodCache * {
    const char *enabled = std::getenv("OVR_GEOMETRY_CACHE");
    if (enabled && std::strcmp(enabled, "0") == 0) return nullptr;
    auto directory = defaultDirectory();
    if (directory.empty()) return nullptr;
    uint64_t budget = 2ull << 30;
    if (const char *value = std::getenv("OVR_GEOMETRY_CACHE_BYTES"))
      budget = std::strtoull(value, nullptr, 10);
    try {
      // Intentionally leaked: workers may outlive static destruction order.
      return new LodCache(std::move(directory), budget);
    } catch (...) {
      return nullptr;
    }
  }();
  return cache;
}

LodCache::LodCache(std::filesystem::path directory, uint64_t budgetBytes)
    : directory_(std::move(directory)), budgetBytes_(budgetBytes),
      counters_(std::make_shared<Counters>()) {
  prune();
}

void LodCache::prune() { content::prune(directory_, budgetBytes_); }

LodCacheKey LodCache::key(std::span<const Vertex> vertices,
                          std::span<const uint32_t> local, const LodOptions &options) {
  Hasher h;
  h.word(formatVersion);
  h.word(content::buildIdentity());
  h.word(MESHOPTIMIZER_VERSION);
  uint32_t ratio, error;
  std::memcpy(&ratio, &options.triangleRatio, 4);
  std::memcpy(&error, &options.relativeError, 4);
  h.word((uint64_t(ratio) << 32) | error);
  h.word((uint64_t(options.levels) << 2) | (uint64_t(options.lockBorders) << 1) |
         uint64_t(options.sloppyFallback));
  h.word(local.size());
  h.bytes(local.data(), local.size_bytes());
  // Output indices address the original numbering, so the referenced vertex
  // records are hashed in sorted index order, each with its index.
  std::vector<uint32_t> used(local.begin(), local.end());
  std::sort(used.begin(), used.end());
  used.erase(std::unique(used.begin(), used.end()), used.end());
  for (const auto index : used) {
    if (index >= vertices.size()) return {}; // prepareLod rejects it anyway.
    h.word(index);
    h.bytes(&vertices[index], sizeof(Vertex));
  }
  return {h.finish()};
}

std::filesystem::path LodCache::path(const LodCacheKey &key) const {
  return content::entryPath(directory_, key.hash, ".lod");
}

std::optional<LodCacheEntry> LodCache::load(const LodCacheKey &key, size_t vertexCount,
                                            size_t indexCount) const {
  const auto miss = [&]() -> std::optional<LodCacheEntry> {
    counters_->misses.fetch_add(1, std::memory_order_relaxed);
    return std::nullopt;
  };
  if (key.hash == LodCacheKey{}.hash) return miss();
  std::ifstream input(path(key), std::ios::binary | std::ios::ate);
  if (!input) return miss();
  const auto size = input.tellg();
  if (size <= 0 || size > (1ll << 31)) return miss();
  std::vector<uint8_t> bytes(static_cast<size_t>(size));
  input.seekg(0);
  if (!input.read(reinterpret_cast<char *>(bytes.data()), size)) return miss();
  std::span<const uint8_t> in(bytes);
  char fileMagic[8];
  uint64_t version, sum, keyA, keyB, inputIndices;
  if (in.size() < sizeof(fileMagic)) return miss();
  std::memcpy(fileMagic, in.data(), 8);
  in = in.subspan(8);
  if (std::memcmp(fileMagic, magic, 8) || !get(in, version) || version != formatVersion ||
      !get(in, sum) || !get(in, keyA) || !get(in, keyB) ||
      keyA != key.hash[0] || keyB != key.hash[1])
    return miss();
  const std::vector<uint8_t> payload(in.begin(), in.end());
  if (checksum(payload) != sum || !get(in, inputIndices) || inputIndices != indexCount)
    return miss();
  LodCacheEntry entry;
  uint8_t present;
  if (!get(in, present) || present > 1) return miss();
  if (present) {
    Lod lod;
    uint64_t indexTotal, levelCount;
    if (!get(in, lod.error) || !std::isfinite(lod.error) || lod.error < 0 ||
        !get(in, indexTotal) || indexTotal % 3 || indexTotal > indexCount * 8ull ||
        !get(in, levelCount) || levelCount > 7 || in.size() < indexTotal * 4)
      return miss();
    lod.indices.resize(indexTotal);
    std::memcpy(lod.indices.data(), in.data(), indexTotal * 4);
    in = in.subspan(indexTotal * 4);
    for (const auto index : lod.indices)
      if (index >= vertexCount) return miss();
    uint64_t next = 0;
    for (uint64_t i = 0; i < levelCount; ++i) {
      Lod::Level level;
      if (!get(in, level.first) || !get(in, level.count) || !get(in, level.error) ||
          level.first != next || !level.count || level.count % 3 ||
          !std::isfinite(level.error) || level.error < 0)
        return miss();
      next += level.count;
      lod.levels.push_back(level);
    }
    if (levelCount && next != indexTotal) return miss();
    entry.lod = std::move(lod);
  }
  uint64_t nodes;
  if (!get(in, nodes) || in.size() != nodes * sizeof(HierarchyNode)) return miss();
  entry.hierarchy.resize(nodes);
  std::memcpy(entry.hierarchy.data(), in.data(), in.size());
  counters_->hits.fetch_add(1, std::memory_order_relaxed);
  return entry;
}

void LodCache::store(const LodCacheKey &key, size_t indexCount, const LodCacheEntry &entry) {
  if (key.hash == LodCacheKey{}.hash) return;
  try {
    std::vector<uint8_t> payload;
    put(payload, uint64_t(indexCount));
    put(payload, uint8_t(entry.lod.has_value()));
    if (entry.lod) {
      put(payload, entry.lod->error);
      put(payload, uint64_t(entry.lod->indices.size()));
      put(payload, uint64_t(entry.lod->levels.size()));
      const auto *p = reinterpret_cast<const uint8_t *>(entry.lod->indices.data());
      payload.insert(payload.end(), p, p + entry.lod->indices.size() * 4);
      for (const auto &level : entry.lod->levels) {
        put(payload, level.first);
        put(payload, level.count);
        put(payload, level.error);
      }
    }
    put(payload, uint64_t(entry.hierarchy.size()));
    const auto *h = reinterpret_cast<const uint8_t *>(entry.hierarchy.data());
    payload.insert(payload.end(), h, h + entry.hierarchy.size() * sizeof(HierarchyNode));
    std::vector<uint8_t> file(magic, magic + 8);
    put(file, formatVersion);
    put(file, checksum(payload));
    put(file, key.hash[0]);
    put(file, key.hash[1]);
    file.insert(file.end(), payload.begin(), payload.end());
    if (counters_->storedBytes.load(std::memory_order_relaxed) + file.size() > budgetBytes_)
      return;
    if (!content::writeAtomic(path(key), file)) return;
    counters_->stores.fetch_add(1, std::memory_order_relaxed);
    counters_->storedBytes.fetch_add(file.size(), std::memory_order_relaxed);
  } catch (...) {
  }
}

LodCache::Statistics LodCache::statistics() const {
  return {counters_->hits.load(), counters_->misses.load(), counters_->stores.load(),
          counters_->storedBytes.load()};
}
} // namespace ovr::geometry::detail
