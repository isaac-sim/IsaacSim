// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
// Host side of the GPU-built software ray scene (software_scene_build.comp), shared by the GPU
// backends: per-mesh bottom-level layouts, per-instance object records, the scene arena header and
// the build dispatch schedule. A backend owns the buffers, uploads these records and runs the
// dispatches with a barrier after each.
#include <ovr/scene.h>

#include <array>
#include <compare>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace ovr::detail {
struct SoftwareRange {
  uint32_t first{}, count{};
  auto operator<=>(const SoftwareRange &) const = default;
};
struct SoftwareObject {
  uint32_t mesh{}, instance{}, flags{}, reserved{};
  bool operator==(const SoftwareObject &) const = default;
};
// Push constants of one build dispatch.
struct SoftwareBuild {
  uint32_t mode{}, kind{}, level{}, count{}, k{}, j{};
};
static_assert(sizeof(SoftwareObject) == 16 && sizeof(SoftwareBuild) == 24);
// The vertex and index inputs a geometry layout was built for (backend buffer identities and
// counts).
struct SoftwareGeometryKey {
  uint64_t vertices{}, indices{};
  uint32_t vertexCount{}, indexCount{};
  bool split{};
  bool operator==(const SoftwareGeometryKey &) const = default;
};
// The bottom-level hierarchies of every distinct mesh range: upload these metadata words to the
// start of the geometry arena (arenaBytes) and construct kind 0 over count leaves.
struct SoftwareGeometry {
  SoftwareGeometryKey key;
  std::vector<SoftwareRange> ranges;
  // Mesh id of each range (ranges sorted by descending leaf count).
  std::vector<uint32_t> ids;
  std::vector<uint32_t> metadata;
  uint32_t count{}, maximum{};
  uint64_t arenaBytes{};
};
// Leaves of a hierarchy over count items (a power of two).
uint32_t softwareLeaves(uint32_t count);
// The scene arena: 16 header words, then nodes, object bounds and sort keys.
struct SoftwareSceneLayout {
  std::array<uint32_t, 16> header{};
  uint32_t leaves{};
  uint64_t arenaBytes{};
  // Where the object records go in the arena, and the upload size (header plus records).
  uint64_t objectOffset{};
  uint64_t uploadBytes{};
};
SoftwareSceneLayout softwareSceneLayout(uint32_t objects, uint32_t instanceCount,
                                        const std::array<float, 4> &origin);
// Build schedules: a full construction (sort and reduce) of kind 0 (geometry) or 1 (scene), or a
// scene refit.
void softwareConstruct(std::vector<SoftwareBuild> &, uint32_t kind, uint32_t count,
                       uint32_t maximum);
void softwareRefit(std::vector<SoftwareBuild> &, uint32_t leaves);
// A geometry refit: leaf bounds recomputed in the existing (sorted) leaf order, then reduced, for
// new vertex positions in the same layout (a deforming mesh's re-upload) instead of a sort.
void softwareRefitGeometry(std::vector<SoftwareBuild> &, uint32_t count, uint32_t maximum);

// Draws to software scene records, memoized while the draws and material mappings are unchanged.
class SoftwareSceneRecords {
public:
  explicit SoftwareSceneRecords(bool trackMembership = false) : trackMembership_(trackMembership) {}
  // This frame's geometry (the previous one while its ranges and key are unchanged) and object
  // records. commonKinds and materialBlending are empty or one entry per instance.
  std::shared_ptr<const SoftwareGeometry> prepare(const SoftwareGeometryKey &,
                                                  std::span<const Draw>, uint32_t instanceCount,
                                                  std::span<const uint32_t> commonKinds,
                                                  std::span<const uint8_t> materialBlending);
  const std::vector<SoftwareObject> &objects() const { return objects_; }
  // Changes when the scene's membership (geometry or objects) changes; with trackMembership only.
  uint64_t membershipGeneration() const { return membershipGeneration_; }
  void reset();

private:
  std::shared_ptr<const SoftwareGeometry> geometry_;
  std::vector<SoftwareRange> ranges_;
  std::vector<SoftwareObject> objects_;
  std::vector<Draw> memoDraws_;
  std::vector<uint32_t> memoKinds_;
  std::vector<uint8_t> memoBlending_;
  uint32_t memoInstanceCount_{}, memoIndexCount_{};
  std::shared_ptr<const SoftwareGeometry> memoGeometry_;
  bool memoValid_{};
  bool trackMembership_{};
  uint64_t membershipGeneration_{1};
  std::shared_ptr<const SoftwareGeometry> previousGeometry_;
  std::vector<SoftwareObject> previousObjects_;
};
} // namespace ovr::detail
