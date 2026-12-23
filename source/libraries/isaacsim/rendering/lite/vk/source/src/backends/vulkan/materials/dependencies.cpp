// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "dependencies.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace ovr::detail {
namespace {
size_t combine(size_t hash, size_t value) {
  return hash ^ (value + size_t(0x9e3779b9u) + (hash << 6) + (hash >> 2));
}
bool sameOwner(const std::shared_ptr<const void>& a, const std::shared_ptr<const void>& b) {
  return a.get() == b.get() && !a.owner_before(b) && !b.owner_before(a);
}
struct Mapping {
  uint32_t record;
  std::array<uint32_t, 4> uv;
  bool operator==(const Mapping&) const = default;
};
struct MappingHash {
  size_t operator()(const Mapping& value) const {
    size_t hash = value.record;
    for (auto word : value.uv) hash = combine(hash, word);
    return hash;
  }
};
} // namespace
MaterialDependencies::MaterialDependencies(const CommonMaterialDependencies& records,
    std::span<const std::array<float, 4>> uv,
    std::span<const std::shared_ptr<const void>> images,
    const MaterialDependencies* previous) {
  if (!uv.empty() && uv.size() != records.instances.size())
    throw std::invalid_argument("Material dependency UV table size differs");
  // Resolve and hash each distinct record once, not once per placement.
  std::vector<Binding> roots;
  roots.reserve(records.records.size());
  for (const auto& record : records.records) {
    Binding root;
    root.kind = record.kind;
    root.words = record.words;
    root.hash = record.kind;
    for (const auto word : record.words) root.hash = combine(root.hash, word);
    for (const auto image : record.images) {
      if (image != UINT32_MAX && (image >= images.size() || !images[image]))
        throw std::invalid_argument("Material dependency image has no immutable owner");
      root.images.push_back(image == UINT32_MAX ? nullptr : images[image]);
      root.hash = combine(root.hash, std::hash<const void*>{}(root.images.back().get()));
    }
    roots.push_back(std::move(root));
  }
  std::unordered_multimap<size_t, Identity> pool;
  if (previous) for (const auto& binding : previous->unique_)
    pool.emplace(binding->hash, binding);
  std::unordered_map<Mapping, uint32_t, MappingHash> mappings;
  std::unordered_map<const Binding*, uint32_t> used;
  instances_.reserve(records.instances.size());
  for (size_t i = 0; i < records.instances.size(); ++i) {
    const auto record = records.instances[i];
    if (record >= roots.size())
      throw std::invalid_argument("Material dependency record outside table");
    const auto transform = uv.empty() ? std::array<float,4>{1,1,0,0} : uv[i];
    for (auto value : transform) if (!std::isfinite(value))
      throw std::invalid_argument("Material dependency UV must be finite");
    const Mapping mapping{record, std::bit_cast<std::array<uint32_t,4>>(transform)};
    auto [entry, inserted] = mappings.try_emplace(mapping);
    if (inserted) {
      const auto& root = roots[record];
      size_t hash = root.hash;
      for (const auto word : mapping.uv) hash = combine(hash, word);
      Identity identity;
      const auto [first, end] = pool.equal_range(hash);
      for (auto found = first; found != end; ++found) {
        const auto& binding = found->second;
        if (binding->kind == root.kind && binding->uv == mapping.uv &&
            binding->words == root.words && binding->images.size() == root.images.size() &&
            std::equal(binding->images.begin(), binding->images.end(), root.images.begin(), sameOwner)) {
          identity = binding;
          break;
        }
      }
      if (!identity) {
        auto binding = std::make_shared<Binding>(root);
        binding->uv = mapping.uv;
        binding->hash = hash;
        identity = std::move(binding);
        pool.emplace(hash, identity);
      }
      if (unique_.size() >= UINT32_MAX)
        throw std::length_error("Material dependency binding count exceeds index range");
      const auto [slot, fresh] = used.try_emplace(identity.get(), uint32_t(unique_.size()));
      if (fresh) unique_.push_back(std::move(identity));
      entry->second = slot->second;
    }
    instances_.push_back(entry->second);
  }
}
} // namespace ovr::detail
