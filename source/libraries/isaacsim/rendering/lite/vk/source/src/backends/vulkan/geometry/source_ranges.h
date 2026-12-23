// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/scene.h>

namespace ovr::detail {
// Immutable geometry-generation inventory shared by optional preparation
// consumers. Owned chunks retain their original storage. Borrowed inputs are
// copied once within an explicit budget; unsupported ranges keep source draws.
class GeometrySources {
public:
  struct Range {
    uint32_t vertex{}, index{}, count{};
    std::shared_ptr<const GeometryStorage> owner;
  };
  GeometrySources(std::span<const GeometryChunk>, size_t borrowedBytes);
  // Only ranges wholly contained in one retained source are supported.
  const Range* find(uint32_t firstIndex, uint32_t indexCount) const;
private:
  std::vector<Range> ranges_;
};
} // namespace ovr::detail
