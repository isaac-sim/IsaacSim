// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/detail/material_records.h>
#include <array>
#include <memory>
#include <span>

namespace ovr::detail {
// Immutable material-publication identities for derived scene resources.
// Exact payload/image-owner comparisons follow hashing, so a collision cannot
// admit stale data. Old identities survive through referencing frame/source
// owners; unchanged bindings share identities across replacement publications.
// Legacy Instance properties are separate dependencies of the source plan.
class MaterialDependencies {
public:
  struct Binding {
    uint32_t kind{};
    std::vector<uint32_t> words;
    std::vector<std::shared_ptr<const void>> images;
    std::array<uint32_t, 4> uv{};
    size_t hash{};
  };
  using Identity = std::shared_ptr<const Binding>;
  MaterialDependencies(const CommonMaterialDependencies&,
      std::span<const std::array<float, 4>> uv,
      std::span<const std::shared_ptr<const void>> images,
      const MaterialDependencies* previous = nullptr);
  // Compact per-placement indices; ownership/content is stored once per binding.
  std::span<const uint32_t> instances() const { return instances_; }
  const Identity& binding(size_t instance) const { return unique_.at(instances_.at(instance)); }
  size_t uniqueCount() const { return unique_.size(); }
private:
  std::vector<uint32_t> instances_;
  std::vector<Identity> unique_;
};
} // namespace ovr::detail
