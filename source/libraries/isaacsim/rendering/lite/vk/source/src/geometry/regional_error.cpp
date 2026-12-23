// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_error.h"
#include "regional_storage.h"
#include <cmath>
#include <limits>

namespace ovr::geometry::detail {
namespace {
struct Snapshot {
  uint32_t source;
  const float *position;
};
double addUpper(double a, double b) {
  if (a == 0) return b;
  if (b == 0) return a;
  return std::nextafter(a + b, std::numeric_limits<double>::infinity());
}
double displacementUpper(const float *a, const float *b) {
  constexpr double infinity = std::numeric_limits<double>::infinity();
  double squared = 0;
  for (unsigned axis = 0; axis < 3; ++axis) {
    double d = std::abs(double(a[axis]) - b[axis]);
    if (d != 0) {
      d = std::nextafter(d, infinity);
      squared = addUpper(squared, std::nextafter(d * d, infinity));
    }
  }
  return squared == 0 ? 0 : std::nextafter(std::sqrt(squared), infinity);
}
Snapshot snapshot(const RegionalLod &lod, std::span<const Vertex> source,
                  uint32_t reference) {
  if (reference & regionalDerivedVertex) {
    const auto &derived =
        lod.derivedPositions.at(reference & ~regionalDerivedVertex);
    if (derived.sourceVertex >= source.size())
      throw std::runtime_error("Invalid regional displacement source");
    return {derived.sourceVertex, derived.position.data()};
  }
  if (reference >= source.size())
    throw std::runtime_error("Invalid regional displacement reference");
  return {reference, source[reference].position};
}
float correctedError(float raw, double displacement) {
  constexpr float maximum = std::numeric_limits<float>::max();
  if (!std::isfinite(raw) || raw < 0 || !std::isfinite(displacement) ||
      displacement < 0)
    throw std::runtime_error("Invalid regional displacement error");
  if (raw == maximum || displacement == 0)
    return raw;
  // A positive term can be smaller than one double ULP of the other term.
  // Bound the addition before rounding to float so that term is not lost.
  const double value = addUpper(raw, displacement);
  if (value >= maximum)
    return maximum; // Retain detail; never publish an infinite shader error.
  float rounded = float(value);
  if (double(rounded) < value)
    rounded = std::nextafter(rounded, maximum);
  return rounded;
}
} // namespace

bool accountRegionalDisplacement(RegionalLod &lod,
                                 std::span<const Vertex> source,
                                 std::stop_token stop) {
  if (stop.stop_requested())
    return false;
  // The callback precedes dilation. A group's outgoing replacement is found
  // in later clusters that refer back to it, potentially in several groups.
  std::vector<uint32_t> outgoing(lod.groups.size(), UINT32_MAX),
      next(lod.clusters.size(), UINT32_MAX);
  for (size_t i = 0; i < lod.clusters.size(); ++i) {
    if ((i & 4095) == 0 && stop.stop_requested())
      return false;
    const auto &cluster = lod.clusters[i];
    if (cluster.group >= lod.groups.size() ||
        (cluster.refinedGroup != UINT32_MAX &&
         cluster.refinedGroup >= cluster.group))
      throw std::runtime_error("Invalid regional displacement dependency");
    if (cluster.refinedGroup != UINT32_MAX) {
      next[i] = outgoing[cluster.refinedGroup];
      outgoing[cluster.refinedGroup] = uint32_t(i);
    }
  }
  std::vector<double> accumulated(lod.groups.size());
  std::vector<Snapshot> fine;
  for (size_t id = 0; id < lod.groups.size(); ++id) {
    if (stop.stop_requested())
      return false;
    auto &group = lod.groups[id];
    if (!group.clusterCount ||
        uint64_t(group.firstCluster) + group.clusterCount > lod.clusters.size())
      throw std::runtime_error("Invalid regional displacement group");
    fine.clear();
    double inherited = 0;
    for (size_t i = group.firstCluster;
         i < size_t(group.firstCluster) + group.clusterCount; ++i) {
      const auto &cluster = lod.clusters[i];
      if (cluster.group != id ||
          uint64_t(cluster.firstVertex) + cluster.vertexCount >
              lod.vertexReferences.size())
        throw std::runtime_error("Invalid regional displacement cluster");
      if (cluster.refinedGroup != UINT32_MAX) {
        inherited = std::max(inherited, accumulated[cluster.refinedGroup]);
        // Keep projection bounds nested across the refinement DAG after
        // accounting for each predecessor's outgoing geometry and rounding.
        includeRegionalSphere(group.sphere,
                              lod.groups[cluster.refinedGroup].sphere);
      }
      for (uint32_t j = 0; j < cluster.vertexCount; ++j)
        fine.push_back(snapshot(lod, source,
                                lod.vertexReferences[cluster.firstVertex + j]));
    }
    std::sort(fine.begin(), fine.end(), [](Snapshot a, Snapshot b) {
      return a.source < b.source;
    });
    for (size_t i = 1; i < fine.size(); ++i)
      if (fine[i - 1].source == fine[i].source &&
          !std::equal(fine[i - 1].position, fine[i - 1].position + 3,
                      fine[i].position))
        throw std::runtime_error("Ambiguous regional displacement snapshot");

    double delta = 0;
    for (uint32_t at = outgoing[id]; at != UINT32_MAX; at = next[at]) {
      if (stop.stop_requested())
        return false;
      const auto &cluster = lod.clusters[at];
      // The derivative used for projected error must enclose both endpoints,
      // including dilation toward the camera, before the forest is built.
      includeRegionalSphere(group.sphere, cluster.sphere);
      for (uint32_t j = 0; j < cluster.vertexCount; ++j) {
        const auto coarse = snapshot(
            lod, source, lod.vertexReferences.at(cluster.firstVertex + j));
        const auto found = std::lower_bound(
            fine.begin(), fine.end(), coarse.source,
            [](Snapshot p, uint32_t key) { return p.source < key; });
        if (found == fine.end() || found->source != coarse.source)
          throw std::runtime_error("Missing regional displacement correspondence");
        const double distance =
            displacementUpper(coarse.position, found->position);
        if (!std::isfinite(distance))
          throw std::runtime_error("Nonfinite regional displacement");
        delta = std::max(delta, distance);
      }
    }
    // Summing transition lengths retains movement that reverses direction at
    // a later level. Net distance to an original vertex would undercount it.
    accumulated[id] = addUpper(inherited, delta);
    group.error = correctedError(group.error, accumulated[id]);
  }
  return !stop.stop_requested();
}
} // namespace ovr::geometry::detail
