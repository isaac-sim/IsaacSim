// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <cstring>
#include <cstdlib>
#include "lod_input.h"
#include "regional_error.h"
#include "regional_boundaries.h"
#include "regional_storage.h"
#include <meshoptimizer.h>
#include <ovr/geometry_regional_lod.h>
#define CLUSTERLOD_IMPLEMENTATION
#include <algorithm>
#include <clusterlod.h>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace ovr::geometry {
namespace {
struct Canceled {};
void checkStop(std::stop_token stop) {
  if (stop.stop_requested())
    throw Canceled{};
}
std::array<float, 4> sphere(const clodBounds &bounds) {
  std::array<float, 4> result{bounds.center[0], bounds.center[1],
                              bounds.center[2], bounds.radius};
  for (float value : result)
    if (!std::isfinite(value))
      throw std::invalid_argument("Nonfinite regional LOD bounds");
  if (bounds.radius < 0 || !std::isfinite(bounds.error) || bounds.error < 0)
    throw std::invalid_argument("Invalid regional LOD bounds/error");
  return result;
}
} // namespace

std::optional<RegionalLod>
prepareRegionalLod(std::span<const Vertex> vertices,
                   std::span<const uint32_t> indices, RegionalLodOptions limits,
                   std::stop_token stop,
                   RegionalBoundaryConstraints boundaries) {
  if (!limits.inputBytes || !limits.outputBytes ||
      (limits.policy != RegionalLodPolicy::Surface &&
       limits.policy != RegionalLodPolicy::Aggregate &&
       limits.policy != RegionalLodPolicy::Contour))
    throw std::invalid_argument(
        "Invalid regional LOD policy or storage limits");
  if (limits.policy == RegionalLodPolicy::Contour &&
      (!std::isfinite(limits.contour.widthFraction) ||
       limits.contour.widthFraction < 0 || limits.contour.widthFraction > 1))
    throw std::invalid_argument("Invalid contour width fraction");
  if (stop.stop_requested())
    return std::nullopt;
  if (vertices.size() >= regionalDerivedVertex ||
      vertices.size() > limits.inputBytes / sizeof(Vertex) ||
      indices.size() >
          (limits.inputBytes - vertices.size_bytes()) / sizeof(uint32_t))
    throw std::length_error("Regional LOD input limit");
  if (!boundaries.ownershipKnown && !boundaries.protectedVertices.empty())
    throw std::invalid_argument("Protected boundaries require known ownership");
  if (boundaries.protectedVertices.size() >
      limits.inputBytes - vertices.size_bytes() - indices.size_bytes())
    throw std::length_error("Regional boundary input limit");
  if (limits.policy == RegionalLodPolicy::Aggregate &&
      std::any_of(boundaries.protectedVertices.begin(),
                  boundaries.protectedVertices.end(),
                  [](uint8_t lock) { return lock != 0; }))
    throw std::invalid_argument(
        "Aggregate LOD cannot preserve shared material boundaries");
  auto input = detail::weldLodInput(vertices, indices, stop,
                                    boundaries.protectedVertices);
  if (!input || indices.empty())
    return std::nullopt;
  try {
    const bool aggregate = limits.policy == RegionalLodPolicy::Aggregate;
    const auto policy = limits.policy == RegionalLodPolicy::Contour &&
                                !boundaries.ownershipKnown
                            ? RegionalLodPolicy::Surface
                            : limits.policy;
    std::vector<unsigned char> locks;
    if (!aggregate) {
      auto preparedLocks =
          detail::regionalBoundaryLocks(*input, policy, limits.contour, stop);
      if (!preparedLocks)
        return std::nullopt;
      locks = std::move(*preparedLocks);
    }
    // Experimental (OVR_REGIONAL_UNLOCKED=1): drop policy locks and seam
    // protection and allow clusterlod's sloppy fallback, as whole-range LOD
    // does. Assembly-like prototypes otherwise never coarsen (plan finding).
    static const bool unlocked = std::getenv("OVR_REGIONAL_UNLOCKED") &&
        std::strcmp(std::getenv("OVR_REGIONAL_UNLOCKED"), "1") == 0;
    if (unlocked) locks.clear();
    auto config = clodDefaultConfig(128);
    config.simplify_fallback_sloppy = aggregate || unlocked;
    config.simplify_error_clamped = aggregate || unlocked;
    config.simplify_dilate_borders = aggregate;
    constexpr float weights[]{1, 1, 1, .5f, .5f, .5f, 10, 10};
    clodMesh mesh{};
    mesh.indices = input->indices.data();
    mesh.index_count = input->indices.size();
    mesh.vertex_count = input->vertices.size();
    mesh.vertex_positions = input->vertices[0].position;
    mesh.vertex_positions_stride = sizeof(Vertex);
    mesh.vertex_attributes = input->vertices[0].color;
    mesh.vertex_attributes_stride = sizeof(Vertex);
    mesh.attribute_weights = weights;
    mesh.attribute_count = 8;
    mesh.attribute_protect_mask = unlocked ? 0u : 0xc7u;
    mesh.vertex_lock = locks.empty() ? nullptr : locks.data();
    RegionalLod result;
    detail::RegionalStorage storage(result, limits.outputBytes, vertices,
                                    input->source, aggregate);
    std::vector<clodGroup> groups;
    clodBuild(
        config, mesh,
        [&](clodGroup group, const clodCluster *clusters, size_t count) {
          checkStop(stop);
          if (result.groups.size() >= INT32_MAX ||
              count > UINT32_MAX - result.clusters.size())
            throw std::length_error("Regional LOD record addressing limit");
          detail::reserveRegional(result.groups, result.groups.size() + 1,
                                  result, limits.outputBytes);
          detail::reserveRegional(result.clusters,
                                  result.clusters.size() + count, result,
                                  limits.outputBytes);

          const auto id = uint32_t(result.groups.size());
          result.groups.push_back({sphere(group.simplified),
                                   group.simplified.error,
                                   uint32_t(result.clusters.size()),
                                   uint32_t(count), uint32_t(group.depth)});

          result.levelCount =
              std::max(result.levelCount, uint32_t(group.depth) + 1);
          for (size_t i = 0; i < count; ++i) {
            const auto &cluster = clusters[i];
            if (cluster.refined >= int(id) || cluster.refined < -1 ||
                cluster.index_count % 3 || !cluster.vertex_count ||
                cluster.vertex_count > 128)
              throw std::runtime_error("Invalid regional LOD dependency");
            LodRegionCluster record{};
            record.sphere = sphere(cluster.bounds);
            record.group = id;
            record.refinedGroup = uint32_t(cluster.refined);
            storage.append(record, {cluster.indices, cluster.index_count},
                           input->vertices);
            result.clusters.push_back(record);
            // Include the snapshot geometry, including outward-rounded dilation
            // bounds, in this group's forest bounds before building the forest.
            detail::includeRegionalSphere(result.groups[id].sphere,
                                          record.sphere);
          }
          group.simplified.radius = result.groups[id].sphere[3];
          groups.push_back(group);
          return int(id);
        });
    checkStop(stop);
    if (groups.empty())
      return std::nullopt;
    if (aggregate) {
      if (!detail::accountRegionalDisplacement(result, vertices, stop))
        return std::nullopt;
      for (size_t i = 0; i < groups.size(); ++i) {
        std::copy_n(result.groups[i].sphere.begin(), 3,
                    groups[i].simplified.center);
        groups[i].simplified.radius = result.groups[i].sphere[3];
        groups[i].simplified.error = result.groups[i].error;
      }
    }
    const size_t capacity =
        clodBuildHierarchyBound(groups.size(), 8, result.levelCount);
    if (capacity > UINT32_MAX)
      throw std::length_error("Regional LOD hierarchy addressing limit");
    detail::reserveRegional(result.nodes, capacity, result, limits.outputBytes);
    std::vector<clodNode> nodes(capacity);
    const size_t count = clodBuildHierarchy(
        nodes.data(), groups.data(), groups.size(), 8, result.levelCount);
    for (size_t i = 0; i < count; ++i) {
      const auto &node = nodes[i];
      result.nodes.push_back({sphere(node.bounds), node.bounds.error,
                              node.child_offset, node.child_count,
                              uint32_t(node.group)});
    }
    // Pinned clusterlod emits nonroot nodes bottom-up, then reserved roots.
    // Refit outward after float sphere merging so no derived position is lost
    // by a rounded-down ancestor bound. Reject incompatible upstream ordering.
    const auto refit = [&](size_t i, size_t end) {
      auto &node = result.nodes[i];
      if (node.group != UINT32_MAX)
        return;
      if (!node.childCount || node.firstChild < result.levelCount ||
          uint64_t(node.firstChild) + node.childCount > end)
        throw std::runtime_error("Invalid regional forest order");
      for (uint32_t j = 0; j < node.childCount; ++j)
        detail::includeRegionalSphere(node.sphere,
                                      result.nodes[node.firstChild + j].sphere);
    };
    for (size_t i = result.levelCount; i < result.nodes.size(); ++i) {
      if ((i & 4095) == 0)
        checkStop(stop);
      refit(i, i);
    }
    for (uint32_t i = 0; i < result.levelCount; ++i)
      refit(i, result.nodes.size());
    checkStop(stop);
    result.triangleWords.shrink_to_fit();
    result.vertexReferences.shrink_to_fit();
    result.derivedPositions.shrink_to_fit();
    result.groups.shrink_to_fit();
    result.clusters.shrink_to_fit();
    result.nodes.shrink_to_fit();
    return result;
  } catch (const Canceled &) {
    return std::nullopt;
  }
}
} // namespace ovr::geometry
