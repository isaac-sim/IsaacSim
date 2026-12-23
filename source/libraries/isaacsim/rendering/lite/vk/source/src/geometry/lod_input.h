// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <optional>
#include <ovr/scene.h>
#include <stop_token>
#include <vector>

namespace ovr::geometry::detail {
struct LodInput {
  std::vector<Vertex> vertices;
  std::vector<uint32_t> indices, source;
  std::vector<uint8_t> protectedVertices;
};
bool validateLodInput(std::span<const Vertex>, std::span<const uint32_t>,
                      std::stop_token);
// Validate all input attributes, weld complete records and retain a
// deterministic original representative for every welded vertex. nullopt means
// cancellation.
std::optional<LodInput> weldLodInput(std::span<const Vertex>,
                                     std::span<const uint32_t>,
                                     std::stop_token,
                                     std::span<const uint8_t> protectedVertices = {});
} // namespace ovr::geometry::detail
