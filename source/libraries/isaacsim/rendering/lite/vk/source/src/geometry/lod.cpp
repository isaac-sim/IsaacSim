// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <ovr/geometry_lod.h>
#include "lod_input.h"
#include <meshoptimizer.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ovr::geometry {
namespace {
// One simplification step over welded compact vertices. Returns compact
// indices and the step's relative error, or nothing when it cannot reduce.
std::optional<std::pair<std::vector<uint32_t>, float>> simplifyStep(
    const std::vector<Vertex> &compact, std::span<const uint32_t> input,
    size_t target, const LodOptions &options, std::stop_token stop) {
  std::vector<uint32_t> output(input.size());
  constexpr float weights[]{1, 1, 1, 0.5f, 0.5f, 0.5f, 10, 10};
  float error = 0;
  size_t retained = meshopt_simplifyWithAttributes(output.data(),
      input.data(), input.size(), compact[0].position, compact.size(), sizeof(Vertex),
      compact[0].color, sizeof(Vertex), weights, 8, nullptr, target,
      options.relativeError, options.lockBorders ? meshopt_SimplifyLockBorder : 0, &error);
  if (options.sloppyFallback && !stop.stop_requested() && (!retained || retained > 2 * target)) {
    std::vector<uint32_t> sloppy(input.size());
    float sloppyError = 0;
    const size_t clustered = meshopt_simplifySloppy(sloppy.data(), input.data(), input.size(),
        compact[0].position, compact.size(), sizeof(Vertex), nullptr, target,
        options.relativeError, &sloppyError);
    if (clustered && clustered < (retained ? retained : input.size())) {
      output.swap(sloppy);
      retained = clustered;
      error = sloppyError;
    }
  }
  if (stop.stop_requested() || !retained || retained >= input.size() || !std::isfinite(error))
    return std::nullopt;
  output.resize(retained);
  return std::make_pair(std::move(output), error);
}
std::optional<Lod> prepareLodChain(std::span<const Vertex> vertices,
                                   std::span<const uint32_t> indices,
                                   const LodOptions &options, std::stop_token stop) {
  if (indices.empty() || options.triangleRatio == 1) {
    detail::validateLodInput(vertices, indices, stop);
    return std::nullopt;
  }
  auto input = detail::weldLodInput(vertices, indices, stop);
  if (!input) return std::nullopt;
  const auto &compact = input->vertices;
  const float scale = meshopt_simplifyScale(compact[0].position, compact.size(), sizeof(Vertex));
  const size_t triangles = indices.size() / 3;
  Lod result;
  // Every level simplifies the original, so each reports its own error
  // against the source. Simplifying from the previous level is cheaper, but
  // the summed step errors overstate the coarse levels and push selection
  // toward finer ones at middle distances.
  const std::span<const uint32_t> original(input->indices);
  size_t previous = original.size();
  for (uint32_t level = 1; level <= options.levels && !stop.stop_requested(); ++level) {
    const double ratio = std::pow(double(options.triangleRatio), double(level) / options.levels);
    const size_t target = std::max(size_t(1), size_t(double(triangles) * ratio)) * 3;
    if (target >= previous) continue;
    auto step = simplifyStep(compact, original, target, options, stop);
    if (!step) break;
    // A level that barely reduces its predecessor only adds selection work.
    if (step->first.size() * 10 > previous * 9) {
      if (level < options.levels) continue;
      break;
    }
    previous = step->first.size();
    // Coarser levels report at least the finer level's error, so selection of
    // the coarsest passing level stays conservative.
    const float error = std::max(step->second * scale,
                                 result.levels.empty() ? 0.f : result.levels.back().error);
    result.levels.push_back({uint32_t(result.indices.size()), uint32_t(step->first.size()), error});
    for (uint32_t index : step->first) result.indices.push_back(input->source[index]);
  }
  if (stop.stop_requested() || result.levels.empty()) return std::nullopt;
  for (const auto &level : result.levels)
    if (!std::isfinite(level.error)) return std::nullopt;
  result.error = result.levels.back().error;
  result.indices.shrink_to_fit();
  return result;
}
} // namespace
std::optional<Lod> prepareLod(std::span<const Vertex> vertices,
                             std::span<const uint32_t> indices,
                             LodOptions options, std::stop_token stop) {
  if (!std::isfinite(options.triangleRatio) || options.triangleRatio <= 0 ||
      options.triangleRatio > 1 || !std::isfinite(options.relativeError) ||
      options.relativeError < 0 || vertices.size() > UINT32_MAX ||
      indices.size() > UINT32_MAX || indices.size() % 3 || !options.levels ||
      options.levels > 7)
    throw std::invalid_argument("LOD requires valid error/ratio/levels and 32-bit triangles");
  if (options.levels > 1)
    return prepareLodChain(vertices, indices, options, stop);
  if (indices.empty() || options.triangleRatio == 1) {
    detail::validateLodInput(vertices, indices, stop);
    return std::nullopt;
  }
  auto input = detail::weldLodInput(vertices, indices, stop);
  if (!input) return std::nullopt;
  const size_t target = std::max(size_t(1), size_t(double(indices.size() / 3) *
                                                options.triangleRatio)) * 3;
  if (target >= indices.size()) return std::nullopt;
  const auto &compact = input->vertices;
  const auto &welded = input->indices;
  const size_t count = compact.size();
  const float scale = meshopt_simplifyScale(compact[0].position, count, sizeof(Vertex));

  Lod result;
  result.indices.resize(indices.size()); // Upstream requires worst-case capacity.
  constexpr float weights[]{1, 1, 1, 0.5f, 0.5f, 0.5f, 10, 10};
  float relativeError = 0;
  size_t retained = meshopt_simplifyWithAttributes(result.indices.data(),
      welded.data(), welded.size(), compact[0].position, count, sizeof(Vertex),
      compact[0].color, sizeof(Vertex), weights, 8, nullptr, target,
      options.relativeError, options.lockBorders ? meshopt_SimplifyLockBorder : 0,
      &relativeError);
  if (options.sloppyFallback && !stop.stop_requested() && (!retained || retained > 2 * target)) {
    std::vector<uint32_t> sloppy(indices.size());
    float sloppyError = 0;
    const size_t clustered = meshopt_simplifySloppy(sloppy.data(), welded.data(), welded.size(),
        compact[0].position, count, sizeof(Vertex), nullptr, target, options.relativeError,
        &sloppyError);
    if (clustered && clustered < (retained ? retained : indices.size())) {
      std::copy_n(sloppy.begin(), clustered, result.indices.begin());
      retained = clustered;
      relativeError = sloppyError;
    }
  }
  if (stop.stop_requested() || !retained || retained >= indices.size()) return std::nullopt;
  result.error = relativeError * scale;
  if (!std::isfinite(result.error)) return std::nullopt;
  result.indices.resize(retained);
  for (auto &index : result.indices) index = input->source[index];
  // Do not retain a source-sized allocation in a background publication queue.
  result.indices.shrink_to_fit();
  return result;
}
} // namespace ovr::geometry
