// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
// Persistent, content-addressed cache of whole-range LOD preparation.
//
// prepareLod is a deterministic function of the referenced vertex records,
// the local index list and the options. The key hashes exactly those inputs
// (plus a format version and the meshoptimizer version), so a relaunch or a
// repeated prototype can skip simplification and clustering. Entries are
// independent files written atomically; any read, validation or checksum
// failure is a miss, never an error. OVR_GEOMETRY_CACHE=0 disables it and
// OVR_GEOMETRY_CACHE_DIR overrides the directory.
#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <vector>
#include <ovr/geometry.h>
#include <ovr/geometry_lod.h>

namespace ovr::geometry::detail {
struct LodCacheKey {
  std::array<uint64_t, 2> hash{};
};
struct LodCacheEntry {
  // Absent: preparation found no useful reduction (also worth caching).
  std::optional<Lod> lod;
  std::vector<HierarchyNode> hierarchy;
};

class LodCache {
public:
  // Null when disabled or no cache directory can be resolved.
  static LodCache *instance();
  explicit LodCache(std::filesystem::path directory, uint64_t budgetBytes);

  // Hashes options, local indices and the vertex records they reference.
  static LodCacheKey key(std::span<const Vertex> vertices,
                         std::span<const uint32_t> local, const LodOptions &);
  // Validates against the caller's vertex count and input index count.
  std::optional<LodCacheEntry> load(const LodCacheKey &, size_t vertexCount,
                                    size_t indexCount) const;
  // Best effort: failures leave the cache unchanged.
  void store(const LodCacheKey &, size_t indexCount, const LodCacheEntry &);

  struct Statistics {
    uint64_t hits{}, misses{}, stores{}, storedBytes{};
  };
  Statistics statistics() const;

private:
  std::filesystem::path path(const LodCacheKey &) const;
  void prune();
  std::filesystem::path directory_;
  uint64_t budgetBytes_;
  struct Counters;
  std::shared_ptr<Counters> counters_;
};
} // namespace ovr::geometry::detail
