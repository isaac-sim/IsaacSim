// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
namespace ovr::detail {
// Published vertex/triangle addresses are absolute within their descriptors.
// Nodes/groups retain local addresses interpreted through
// RegionalWork::Request. Visibility x stores bit31 | (cluster << 7) |
// localTriangle; y is the source instance. Reserve the final cluster value to
// keep UINT32_MAX as background. Publication must reject larger cluster IDs and
// source/derived vertex refs
// >=2^31. IDs remain valid only within their published geometry generation.
inline constexpr uint32_t regionalVisibilityClusterLimit = 0x00ffffffu;
// Raster bindings. Requests is the existing RegionalWork::Request array.
// PassData contains bins followed by the per-selected-work offsets.
// Reconstruction instead binds clusters/references/positions/triangle words
// at set 4 bindings 6..9 and reuses ordinary source vertex/instance buffers.
enum class RegionalVertexBinding : uint32_t {
  Clusters,
  References,
  Positions,
  Requests,
  Selected,
  Source,
  Instances,
  PassData
};
} // namespace ovr::detail
