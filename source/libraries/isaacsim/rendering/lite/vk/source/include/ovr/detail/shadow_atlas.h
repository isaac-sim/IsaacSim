// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdlib>
#include <optional>
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <span>
#include <vector>
#include <ovr/detail/cluster.h>
#include <ovr/detail/draw_order.h>
#include <ovr/detail/shadow_metadata.h>
#include <ovr/scene.h>
#include <ovr/instance_view.h>
#include <ovr/detail/instance_changes.h>

namespace ovr::detail {
// A shared atlas, ordered with color passes on the graphics queue. Per-frame
// matrices remain in protected slots; the depth image needs no host wait.
inline constexpr uint32_t shadowGridSize = OVR_SHADOW_ATLAS_GRID;
inline constexpr uint32_t shadowAtlasSize = OVR_SHADOW_ATLAS_SIDE;
inline constexpr uint32_t shadowTileSize = shadowAtlasSize / shadowGridSize;
static_assert(std::has_single_bit(shadowAtlasSize) &&
              std::has_single_bit(shadowGridSize) && shadowAtlasSize >= shadowGridSize);
inline constexpr uint32_t shadowViewLimit = shadowGridSize * shadowGridSize;
using ShadowMatrix = std::array<float, 16>;
using ShadowVector = std::array<double, 3>;
struct ShadowBounds {
  ShadowVector lo{INFINITY, INFINITY, INFINITY},
      hi{-INFINITY, -INFINITY, -INFINITY};
  bool valid() const {
    for (int c = 0; c < 3; ++c)
      if (!std::isfinite(lo[c]) || !std::isfinite(hi[c]) || lo[c] > hi[c])
        return false;
    return true;
  }
  void add(ShadowVector p) {
    for (int c = 0; c < 3; ++c) {
      lo[c] = std::min(lo[c], p[c]);
      hi[c] = std::max(hi[c], p[c]);
    }
  }
  ShadowVector corner(uint32_t i) const {
    return {i & 1 ? hi[0] : lo[0], i & 2 ? hi[1] : lo[1],
            i & 4 ? hi[2] : lo[2]};
  }
};
inline double shadowDot(ShadowVector a, ShadowVector b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline ShadowVector shadowCross(ShadowVector a, ShadowVector b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}
inline ShadowVector shadowUnit(ShadowVector a) {
  double n = std::sqrt(shadowDot(a, a));
  for (auto &x : a)
    x /= n;
  return a;
}
inline ShadowVector shadowProject(const ShadowMatrix &m, ShadowVector p) {
  double q[4]{};
  for (int r = 0; r < 4; ++r) {
    q[r] = m[12 + r];
    for (int c = 0; c < 3; ++c)
      q[r] += m[c * 4 + r] * p[c];
  }
  if (!std::isfinite(q[3]) || std::abs(q[3]) < 1e-20)
    throw std::invalid_argument("Shadow projection has a point at infinity");
  return {q[0] / q[3], q[1] / q[3], q[2] / q[3]};
}
struct ShadowCaster {
  Draw draw;
  ShadowBounds bounds;
  bool opacity{};
};
struct ShadowScene {
  ShadowBounds geometry, bounds;
  // Material records are shared independently of the authoritative world stream.
  // Their transform prefix is deliberately ignored by all retained comparisons.
  std::vector<Instance> previousInstances;
  std::vector<InstanceTransform> previousTransforms;
  InstanceView::Version previousVersion{};
  bool previousTracked{};
  std::vector<InstanceView::Range> snapshotRanges;
  std::vector<Draw> previousDraws;
  std::vector<uint8_t> previousMaterialBlending;
  std::vector<ShadowCaster> casters;
  // Visibility depends on positions, topology and alpha coverage. Appearance
  // has a separate revision for consumers retaining material-dependent results.
  uint64_t revision{1}, staticRevision{1}, appearanceRevision{1};
  std::vector<bool> dynamicInstances;
  // Retained draw populations, not instance populations: one instance can
  // contribute several caster draws. Update alongside the caster transaction.
  size_t dynamicCasterCount{};
  // Dependency payload for an advanced revision, guarded by changesFromRevision.
  // Consumers missing a revision must invalidate broadly; these bounds never
  // stand in for a change history, including after a rejected update.
  uint64_t changesFromRevision{};
  bool allChanged{true};
  std::vector<ShadowBounds> changedBounds, changedStaticBounds;
  std::vector<uint8_t> instanceChanges, instanceChangeScratch;
  std::vector<uint32_t> casterIndices, nextCasterIndices;
  std::vector<ShadowCaster> casterScratch;
  std::vector<bool> dynamicScratch;
  // Each instance's caster draws (casterIndices entries) in draw order, CSR: sources of instance i
  // are instanceSources[instanceSourceStarts[i] .. instanceSourceStarts[i + 1]). Built with the
  // caster list. sourceDraws holds each caster draw's index in the draw list.
  std::vector<uint32_t> instanceSourceStarts, instanceSources, sourceDraws;
  bool invalidated{true};
  static bool sameVisibility(const Instance &a, const Instance &b,
                             const ShadowMatrix& world, const ShadowMatrix& oldWorld) {
    return !std::memcmp(world.data(),oldWorld.data(),sizeof(world)) &&
        a.opacity==b.opacity && a.opacityThreshold==b.opacityThreshold &&
        a.tint[3]==b.tint[3] && a.opacityTexture==b.opacityTexture &&
        a.opacityChannel==b.opacityChannel;
  }
  void upload(std::span<const GeometryChunk> chunks) {
    geometry = {};
    for (const auto &chunk : chunks)
      for (const auto &v : chunk.vertices)
        geometry.add({v.position[0], v.position[1], v.position[2]});
    invalidated = true;
  }
  void invalidate() { invalidated = true; }
  void update(InstanceView instances,
              std::span<const Draw> draws,
              std::span<const uint8_t> materialBlending = {}) {
    if (!materialBlending.empty() && materialBlending.size() != instances.size())
      throw std::invalid_argument("Shadow material mapping differs from instances");
    const bool sameMaterials =
        materialBlending.size() == previousMaterialBlending.size() &&
        std::equal(materialBlending.begin(), materialBlending.end(),
                   previousMaterialBlending.begin());
    // Once an instance moves, keep it out of the static depth cache until
    // topology is replaced. An opacity edit at the same pose instead refreshes
    // static depth; classifying it as motion would redraw that caster forever.
    const bool sameLayout = instances.size() == previousInstances.size() &&
                            instances.size() == previousTransforms.size() &&
                            sameDraws(draws, previousDraws);
    if (!invalidated && sameLayout && sameMaterials) {
      const auto sameRecord = [&](size_t i) {
        return !std::memcmp(instances.transform(i).data(), previousTransforms[i].matrix.data(),
                            sizeof(InstanceTransform)) &&
               !std::memcmp(reinterpret_cast<const std::byte*>(&instances.material(i))+instanceMaterialBytes.offset,
                            reinterpret_cast<const std::byte*>(&previousInstances[i])+instanceMaterialBytes.offset,
                            instanceMaterialBytes.size);
      };
      bool sameRecords = true;
      if (previousTracked && instances.tracked() &&
          instances.changesSince(previousVersion, snapshotRanges)) {
        for (auto range : snapshotRanges) {
          for (size_t i=range.first; i<range.first+range.count && sameRecords; ++i)
            sameRecords = sameRecord(i);
          if (!sameRecords) break;
        }
      } else {
        for (size_t i=0; i<instances.size() && sameRecords; ++i)
          sameRecords = sameRecord(i);
      }
      if (sameRecords) {
        previousVersion = instances.version();
        previousTracked = instances.tracked();
        return;
      }
    }
    if (!invalidated && sameLayout && sameMaterials && updateMovedCasters(instances, draws)) return;
    bool visibilityChanged=invalidated || !sameLayout || !sameMaterials;
    instanceChangeScratch.resize(instances.size());
    if (sameLayout)
      for (size_t i = 0; i < instances.size(); ++i) {
        instanceChangeScratch[i]=!sameVisibility(instances.material(i),previousInstances[i],
                                                    instances.transform(i),previousTransforms[i].matrix) ||
            materialBlending.empty()!=previousMaterialBlending.empty() ||
            (!materialBlending.empty() && !previousMaterialBlending.empty() &&
             materialBlending[i]!=previousMaterialBlending[i]);
        visibilityChanged|=instanceChangeScratch[i]!=0;
      }
    if(!visibilityChanged) {
      // Do not replace the last geometry dependency payload: a consumer may
      // still need that revision after skipping a frame. Keep current material
      // records while retaining caster bounds, static classification and views.
      retainInputs(instances);
      ++appearanceRevision;
      return;
    }
    changesFromRevision = revision;
    allChanged = invalidated || !sameLayout;
    changedBounds.clear();
    changedStaticBounds.clear();
    instanceChanges.swap(instanceChangeScratch);
    if (!allChanged)
      for (const auto &caster : casters) {
        const uint32_t index = caster.draw.firstInstance;
        if (!instanceChanges[index])
          continue;
        changedBounds.push_back(caster.bounds);
        // The first edit removes the old pose from the static image.
        if (!dynamicInstances[index])
          changedStaticBounds.push_back(caster.bounds);
      }
    bool staticChanged = invalidated || !sameLayout;
    if (!sameLayout)
      dynamicScratch.assign(instances.size(), false);
    else
      dynamicScratch = dynamicInstances;
    if (sameLayout)
      for (size_t i = 0; i < instances.size(); ++i)
        if (!dynamicScratch[i] && instanceChanges[i]) {
          staticChanged = true;
          if (std::memcmp(instances.transform(i).data(),
                          previousTransforms[i].matrix.data(),
                          sizeof(InstanceTransform)))
            dynamicScratch[i] = true;
        }
    auto &next = casterScratch;
    next.clear();
    next.reserve(casters.size());
    nextCasterIndices.clear();
    nextCasterIndices.reserve(casterIndices.size());
    size_t ordinal = 0;
    size_t nextDynamicCasterCount = 0;
    ShadowBounds total;
    for (const auto &draw : draws)
      for (uint32_t j = 0; j < draw.instanceCount; ++j) {
        auto index = draw.firstInstance + j;
        const size_t source = ordinal++;
        nextCasterIndices.push_back(UINT32_MAX);
        if (!allChanged && !instanceChanges[index]) {
          const uint32_t retained = casterIndices[source];
          if (retained != UINT32_MAX) {
            nextCasterIndices.back() = uint32_t(next.size());
            next.push_back(casters[retained]);
            nextDynamicCasterCount += size_t(dynamicScratch[index]);
            total.add(casters[retained].bounds.lo);
            total.add(casters[retained].bounds.hi);
          }
          continue;
        }
        const auto &instance = instances.material(index);
        // A depth atlas cannot represent partial transmission. Match camera
        // depth/AO and geometry visibility: cutouts cast, blended surfaces do
        // not become fully opaque occluders.
        const bool blended=instance.opacityThreshold<=0 &&
            (instance.opacity<.999f || instance.tint[3]<.999f || instance.opacityTexture>=0 ||
             (!materialBlending.empty() && materialBlending[index]));
        // OVR_BLEND_SHADOWS (default on): blended surfaces cast through the
        // opacity pipeline, where shadow.frag keeps a hashed `coverage`
        // fraction of their texels; the filtered map then transmits about
        // 1 - opacity per layer, as RTX's partial-opacity shadows do
        // (core/materials/opacity_blend). =0 restores "blended never casts".
        static const bool blendShadows = [] {
          const char *value = std::getenv("OVR_BLEND_SHADOWS");
          return !(value && *value == '0');
        }();
        if (instance.opacity <= 0 || instance.tint[3] <= 0 || !draw.indexCount ||
            (blended && !blendShadows))
          continue;
        const auto &m = instances.transform(index);
        ShadowBounds object;
        for (int c = 0; c < 3; ++c) {
          object.lo[c] = draw.boundsMin[c];
          object.hi[c] = draw.boundsMax[c];
        }
        if (!object.valid())
          object = geometry;
        if (!object.valid())
          continue;
        ShadowCaster caster{
            draw,
            {},
            !materialBlending.empty() || instance.opacity != 1 || instance.opacityThreshold > 0 ||
                instance.tint[3] != 1 || instance.opacityTexture >= 0};
        caster.draw.firstInstance = index;
        caster.draw.instanceCount = 1;
        double minW = INFINITY, maxW = -INFINITY;
        for (uint32_t k = 0; k < 8; ++k) {
          auto p = object.corner(k);
          double w = m[15];
          for (int c = 0; c < 3; ++c)
            w += m[c * 4 + 3] * p[c];
          minW = std::min(minW, w);
          maxW = std::max(maxW, w);
          auto point = shadowProject(m, p);
          for (auto x : point)
            if (!std::isfinite(x))
              throw std::invalid_argument("Non-finite shadow caster");
          caster.bounds.add(point);
        }
        if (minW <= 0 && maxW >= 0)
          throw std::invalid_argument(
              "Shadow caster crosses projective infinity");
        const double determinant =
            double(m[0]) * (double(m[5]) * m[10] - double(m[6]) * m[9]) -
            double(m[1]) * (double(m[4]) * m[10] - double(m[6]) * m[8]) +
            double(m[2]) * (double(m[4]) * m[9] - double(m[5]) * m[8]);
        caster.draw.frontFaceClockwise ^= determinant < 0;
        total.add(caster.bounds.lo);
        total.add(caster.bounds.hi);
        if (!allChanged) {
          changedBounds.push_back(caster.bounds);
          // A newly visible static caster has no old bounds to invalidate.
          // An existing static caster may change cutout coverage in place.
          if (!dynamicScratch[index])
            changedStaticBounds.push_back(caster.bounds);
        }
        nextCasterIndices.back() = uint32_t(next.size());
        next.push_back(caster);
        nextDynamicCasterCount += size_t(dynamicScratch[index]);
      }
    retainInputs(instances);
    previousMaterialBlending.assign(materialBlending.begin(), materialBlending.end());
    previousDraws.assign(draws.begin(), draws.end());
    casters.swap(next);
    casterIndices.swap(nextCasterIndices);
    indexInstanceSources(instances.size(), draws);
    dynamicInstances.swap(dynamicScratch);
    dynamicCasterCount = nextDynamicCasterCount;
    bounds = total;
    invalidated = false;
    if (staticChanged)
      ++staticRevision;
    ++revision;
    ++appearanceRevision;
  }
  void update(std::span<const Instance> instances, std::span<const Draw> draws,
              std::span<const uint8_t> materialBlending = {}) {
    update(InstanceView(instances), draws, materialBlending);
  }
private:
  void indexInstanceSources(size_t instanceCount, std::span<const Draw> draws) {
    instanceSourceStarts.assign(instanceCount + 1, 0);
    for (const auto &draw : draws)
      for (uint32_t j = 0; j < draw.instanceCount; ++j)
        ++instanceSourceStarts[draw.firstInstance + j + 1];
    for (size_t i = 1; i < instanceSourceStarts.size(); ++i)
      instanceSourceStarts[i] += instanceSourceStarts[i - 1];
    instanceSources.resize(instanceSourceStarts.back());
    sourceDraws.resize(instanceSourceStarts.back());
    std::vector<uint32_t> fill(instanceSourceStarts.begin(), instanceSourceStarts.end() - 1);
    uint32_t source = 0;
    for (size_t d = 0; d < draws.size(); ++d)
      for (uint32_t j = 0; j < draws[d].instanceCount; ++j) {
        sourceDraws[source] = uint32_t(d);
        instanceSources[fill[draws[d].firstInstance + j]++] = source++;
      }
  }

  // The common moving-scene update: only tracked instances changed, and only their transforms.
  // Their casters are reprojected in place instead of rebuilding and copying every caster and
  // instance record. Returns false, having changed nothing, when the update needs the complete path
  // (no change history, or an edit beyond a transform).
  bool updateMovedCasters(InstanceView instances, std::span<const Draw> draws) {
    if (!previousTracked || !instances.tracked() ||
        instanceSourceStarts.size() != instances.size() + 1 ||
        casterIndices.size() != instanceSources.size() ||
        dynamicInstances.size() != instances.size() ||
        !instances.changesSince(previousVersion, snapshotRanges))
      return false;
    std::vector<uint32_t> moved;
    for (auto range : snapshotRanges)
      for (size_t i = range.first; i < range.first + range.count; ++i) {
        const auto &material = instances.material(i);
        const auto &previous = previousInstances[i];
        if (std::memcmp(
                reinterpret_cast<const std::byte *>(&material) + instanceMaterialBytes.offset,
                reinterpret_cast<const std::byte *>(&previous) + instanceMaterialBytes.offset,
                instanceMaterialBytes.size))
          return false;
        if (std::memcmp(instances.transform(i).data(), previousTransforms[i].matrix.data(),
                        sizeof(InstanceTransform)))
          moved.push_back(uint32_t(i));
      }
    // Whether a draw casts depends on its material and geometry, not its transform: a moved
    // instance's draws that did not cast still do not, and only its casters are reprojected.
    std::vector<ShadowBounds> reprojected;
    for (const uint32_t index : moved) {
      const auto &m = instances.transform(index);
      for (uint32_t k = instanceSourceStarts[index]; k < instanceSourceStarts[index + 1]; ++k) {
        if (casterIndices[instanceSources[k]] == UINT32_MAX) continue;
        const auto &caster = casters[casterIndices[instanceSources[k]]];
        ShadowBounds object;
        for (int c = 0; c < 3; ++c) {
          object.lo[c] = caster.draw.boundsMin[c];
          object.hi[c] = caster.draw.boundsMax[c];
        }
        if (!object.valid()) object = geometry;
        ShadowBounds projected;
        double minW = INFINITY, maxW = -INFINITY;
        for (uint32_t corner = 0; corner < 8; ++corner) {
          auto p = object.corner(corner);
          double w = m[15];
          for (int c = 0; c < 3; ++c) w += m[c * 4 + 3] * p[c];
          minW = std::min(minW, w);
          maxW = std::max(maxW, w);
          auto point = shadowProject(m, p);
          for (auto x : point)
            if (!std::isfinite(x)) return false;
          projected.add(point);
        }
        if (minW <= 0 && maxW >= 0) return false;
        reprojected.push_back(projected);
      }
    }
    if (moved.empty()) {
      // Nothing that casts moved: as the complete path, keep the dependency payload and refresh the
      // records.
      retainInputs(instances);
      ++appearanceRevision;
      return true;
    }
    changesFromRevision = revision;
    allChanged = false;
    changedBounds.clear();
    changedStaticBounds.clear();
    bool staticChanged = false;
    size_t next = 0;
    for (const uint32_t index : moved) {
      const auto &m = instances.transform(index);
      const double determinant = double(m[0]) * (double(m[5]) * m[10] - double(m[6]) * m[9]) -
                                 double(m[1]) * (double(m[4]) * m[10] - double(m[6]) * m[8]) +
                                 double(m[2]) * (double(m[4]) * m[9] - double(m[5]) * m[8]);
      const bool wasStatic = !dynamicInstances[index];
      for (uint32_t k = instanceSourceStarts[index]; k < instanceSourceStarts[index + 1]; ++k) {
        const uint32_t source = instanceSources[k];
        if (casterIndices[source] == UINT32_MAX) continue;
        auto &caster = casters[casterIndices[source]];
        // The first move removes the old pose from the static image.
        changedBounds.push_back(caster.bounds);
        if (wasStatic) changedStaticBounds.push_back(caster.bounds);
        caster.bounds = reprojected[next++];
        // The source draw's winding, flipped by a mirroring transform.
        caster.draw.frontFaceClockwise =
            draws[sourceDraws[source]].frontFaceClockwise ^ (determinant < 0);
        changedBounds.push_back(caster.bounds);
        if (wasStatic) ++dynamicCasterCount;
      }
      if (wasStatic) {
        staticChanged = true;
        dynamicInstances[index] = true;
      }
    }
    ShadowBounds total;
    for (const auto &caster : casters) {
      total.add(caster.bounds.lo);
      total.add(caster.bounds.hi);
    }
    bounds = total;
    retainInputs(instances);
    if (staticChanged) ++staticRevision;
    ++revision;
    ++appearanceRevision;
    return true;
  }
  void retainInputs(InstanceView instances) {
    const bool history = previousTracked && instances.tracked() &&
        previousInstances.size()==instances.size() && previousTransforms.size()==instances.size();
    if (history && instances.changesSince(previousVersion, snapshotRanges, instanceMaterialBytes)) {
      for (auto range : snapshotRanges)
        std::copy_n(instances.records().begin()+range.first,range.count,
                    previousInstances.begin()+range.first);
    } else previousInstances.assign(instances.records().begin(),instances.records().end());
    if (!history || !instances.changesSince(previousVersion, snapshotRanges, instanceTransformBytes)) {
      snapshotRanges.clear();
      if (!instances.empty()) snapshotRanges.push_back({0,instances.size()});
    }
    previousTransforms.resize(instances.size());
    for (auto range : snapshotRanges) {
      if (!instances.transforms().empty())
        std::memcpy(previousTransforms.data()+range.first,instances.transforms().data()+range.first,
                    range.count*sizeof(InstanceTransform));
      else
        for (size_t i=range.first;i<range.first+range.count;++i)
          previousTransforms[i].matrix=instances.transform(i);
    }
    previousVersion=instances.version();
    previousTracked=instances.tracked();
  }

};
// Keep perspective depth A + B / w separate from the world translation.
// Point/spot views use reversed depth (B > 0); other views retain matrix depth.
// The third component carries the receiver-plane raster guard in texels.
using ShadowDepth = std::array<float, 4>;
struct ShadowPushConstants {
  ShadowMatrix matrix;
  ShadowDepth depth{};
};
static_assert(sizeof(ShadowPushConstants) == 80);
struct ShadowPlan {
  std::array<ShadowMatrix, shadowViewLimit> matrices{};
  std::array<ShadowDepth, shadowViewLimit> depth{};
  std::vector<LightRecord> lights;
  uint32_t count{}, omittedLights{}, tileSize{shadowTileSize};
};
static_assert(sizeof(ShadowPlan::matrices) ==
              16384); // minimum Vulkan UBO limit
// Shadow-bounded light ranges (guide H54, shadow_range.comp): after a local light's shadow views
// are redrawn, the farthest blocker over them bounds where clusters.comp assigns the light, since
// beyond it the light's own maps report occlusion in every direction. OVR_SHADOW_RANGES=0 disables
// it.
inline bool shadowRangesEnabled() {
  static const bool enabled = [] {
    const char *value = std::getenv("OVR_SHADOW_RANGES");
    return !value || std::strcmp(value, "0") != 0;
  }();
  return enabled;
}
// Per cluster cell (H56): a light is also skipped in each cell its measured views show wholly
// occluded (rooms behind walls). OVR_SHADOW_CELLS=0 disables it. Native RTX A6000, 1080p Lit: Moore
// Lane's kitchen 21.6 -> 15.3 ms of GPU time (colour 19.6 -> 12.9) within 2/255; the factory and
// warehouse perf scenes change by -0.09 and +0.10 ms.
inline bool shadowCellsEnabled() {
  static const bool enabled = [] {
    const char *value = std::getenv("OVR_SHADOW_CELLS");
    return !value || std::strcmp(value, "0") != 0;
  }();
  return enabled && shadowRangesEnabled();
}
// The light buffer's shadow-range region (lighting/light_buffer.h): after the records and four
// header words, each view's farthest blocker (256 words), its 16x16 blocker grids (256 x 256), then
// each view's axes (256 x 12); the unused w of view 0's first axis is the per-cell switch.
inline uint32_t shadowRangeRegion(size_t lights) {
  return uint32_t(lights * (sizeof(LightRecord) / 4)) + 4;
}
inline uint32_t shadowRangeAxes(uint32_t region, uint32_t view) {
  return region + 256 + 65536 + view * 12;
}
// shadow_range.comp's parameters for one view: tile origin, size and (w) range word; stored-depth
// coefficients and far plane; the lateral axes over the projection scale; the axis; a rectangle's
// emitting normal; (grid.x) the first word of the view's blocker grid. Point and spot views store
// reversed (plan) depth; rectangles keep the matrix depth, whose coefficients the record carries in
// params.
struct ShadowRangePush {
  uint32_t tile[4];
  float depth[4], x[4], y[4], z[4], emission[4];
  uint32_t grid[4];
};
inline ShadowRangePush shadowRangePush(const LightRecord &light, const ShadowPlan &shadows,
                                       uint32_t view, uint32_t region) {
  const auto &m = shadows.matrices[view];
  const bool rectangle = light.intensityType[3] > 2.5f;
  const float a = rectangle ? light.params[0] : shadows.depth[view][0];
  const float b = rectangle ? light.params[1] : shadows.depth[view][1];
  // Cleared texels: forward depth 1, reversed depth 0; both give w = far.
  const float far = rectangle ? b / (1.f - a) : -b / a;
  // Rows of the view matrix: x and y times the projection scale, z the axis.
  const float scale = std::sqrt(m[0] * m[0] + m[4] * m[4] + m[8] * m[8]);
  const float inverse = scale > 0 ? 1.f / (scale * scale) : 0.f;
  const uint32_t tile = shadows.tileSize, grid = shadowAtlasSize / tile;
  return {{view % grid * tile, view / grid * tile, tile, region + view},
          {a, b, far, scale},
          {m[0] * inverse, m[4] * inverse, m[8] * inverse, 0},
          {m[1] * inverse, m[5] * inverse, m[9] * inverse, 0},
          {m[3], m[7], m[11], 0},
          {light.directionOuter[0], light.directionOuter[1], light.directionOuter[2],
           rectangle ? 1.f : 0.f},
          {region + 256 + view * 256, 0, 0, 0}};
}
// For each shadow view, the local light that owns it (null: none, or a directional light).
inline std::array<const LightRecord *, shadowViewLimit>
shadowViewOwners(const ShadowPlan &shadows) {
  std::array<const LightRecord *, shadowViewLimit> owner{};
  for (const auto &light : shadows.lights) {
    if (light.intensityType[3] < .5f || light.axisU[3] <= 0) continue;
    const uint32_t first = uint32_t(light.axisU[3]) - 1;
    const uint32_t count = uint32_t(light.axisV[3]) & OVR_SHADOW_VIEW_MASK;
    for (uint32_t v = first; v < first + count && v < owner.size(); ++v) owner[v] = &light;
  }
  return owner;
}
// Which views of one frame slot's light buffer hold a measured range, and with which matrix.
// Measurement reads the slot's atlas at its next frame, so a pending one is lost when the atlas or
// light layout changes meanwhile; a slot therefore measures every local view its atlas holds that
// it has not measured with the current matrix, as well as every view it redraws, and forgets them
// all when its range region is rewritten.
struct ShadowRangeState {
  std::array<ShadowMatrix, shadowViewLimit> matrices{};
  std::array<bool, shadowViewLimit> measured{};
  void reset() { measured.fill(false); }
  void record(uint32_t view, const ShadowMatrix &matrix, bool bounded) {
    if (view >= measured.size()) return;
    measured[view] = bounded;
    matrices[view] = matrix;
  }
  std::vector<uint32_t> pending(const ShadowPlan &shadows,
                                std::span<const uint32_t> redrawn) const {
    const auto owner = shadowViewOwners(shadows);
    std::array<bool, shadowViewLimit> queued{};
    for (uint32_t view : redrawn)
      if (view < queued.size()) queued[view] = true;
    std::vector<uint32_t> views;
    for (uint32_t view = 0; view < shadows.count && view < owner.size(); ++view)
      if (owner[view] &&
          (queued[view] || !measured[view] || matrices[view] != shadows.matrices[view]))
        views.push_back(view);
    return views;
  }
};
// Clip planes of a shadow matrix. Evaluate once per view when testing many
// bounds; the plane overload performs exactly the matrix test's arithmetic.
struct ShadowPlanes {
  std::array<std::array<double, 4>, 6> value{};
};
inline ShadowPlanes shadowPlanes(const ShadowMatrix &m) {
  ShadowPlanes planes;
  for (int plane = 0; plane < 6; ++plane)
    for (int c = 0; c < 4; ++c)
      planes.value[plane][c] =
          plane == 4   ? m[c * 4 + 2]
          : plane == 5 ? m[c * 4 + 3] - double(m[c * 4 + 2])
                       : m[c * 4 + 3] + (plane % 2 ? -1. : 1.) *
                                            m[c * 4 + plane / 2];
  return planes;
}
inline bool shadowIntersects(const ShadowPlanes &planes,
                             const ShadowBounds &b) {
  for (int plane = 0; plane < 6; ++plane) {
    double maximum = 0, magnitude = 0;
    for (int c = 0; c < 4; ++c) {
      const double value = planes.value[plane][c];
      double center = c == 3 ? 1 : (b.lo[c] + b.hi[c]) * .5,
             radius = c == 3 ? 0 : (b.hi[c] - b.lo[c]) * .5;
      maximum += value * center + std::abs(value) * radius;
      magnitude += std::abs(value) * (std::abs(center) + radius);
    }
    if (maximum < -1e-5 * std::max(1., magnitude))
      return false;
  }
  return true;
}
inline bool shadowIntersects(const ShadowMatrix &m, const ShadowBounds &b) {
  return shadowIntersects(shadowPlanes(m), b);
}
// A caster's half-extent in a shadow view's normalized device coordinates: exact for an
// orthographic (sun cascade) view, and for a perspective (local light) view the bound (h.xy + |c.xy
// / c.w| h.w) / (c.w - h.w) over a box wholly in front of the light; infinity for one that reaches
// the light's plane. capture_cull.comp tests the same.
inline double shadowCasterHalfExtent(const ShadowMatrix &m, const ShadowBounds &b) {
  double value[4]{}, range[4]{};
  for (int row : {0, 1, 3}) {
    for (int c = 0; c < 3; ++c) {
      value[row] += double(m[c * 4 + row]) * (b.lo[c] + b.hi[c]) * .5;
      range[row] += std::abs(double(m[c * 4 + row])) * (b.hi[c] - b.lo[c]) * .5;
    }
    value[row] += m[12 + row];
  }
  if (m[3] == 0 && m[7] == 0 && m[11] == 0 && m[15] == 1) return std::max(range[0], range[1]);
  const double w = value[3], depth = range[3];
  if (!(w - depth > 0)) return std::numeric_limits<double>::infinity();
  return std::max(range[0] + std::abs(value[0] / w) * depth,
                  range[1] + std::abs(value[1] / w) * depth) /
         (w - depth);
}
// Shadow views of scenes with at least shadowSmallCasterScene casters skip casters narrower than
// this many texels of their tile (OVR_SHADOW_MIN_CASTER_TEXELS, default 32; 0 draws all): a view
// cannot resolve them, yet pays all of their vertex work. Moore Lane, animated sun, 1080p Lit: 0 /
// 1 / 4 texels give 593 / 151 / 65.5 ms per frame with identical graded captures; 4 / 8 / 16 / 32
// texels give sun shadow maps of 34 / 25.7 / 15.3 / 8.7 ms at identical RMSE, and the Lit suites
// are unchanged at 32. Below that size the GPU shadow path never runs, and dropping casters lost
// the sun shadows of the small native_instancing and point_instancer fixtures. Local light views
// use a sixteenth of it (shadowMinimumCasterHalf): at 32 texels of a 256-texel cube face, the
// SimReady warehouse's robots, rack beams and fence posts cast no shadow under its ceiling lights.
inline constexpr size_t shadowSmallCasterScene = 8192;
inline double shadowMinimumCasterTexels() {
  static const double texels = [] {
    const char *value = std::getenv("OVR_SHADOW_MIN_CASTER_TEXELS");
    const double parsed = value && *value ? std::strtod(value, nullptr) : 32.;
    return std::isfinite(parsed) && parsed > 0 ? parsed : 0.;
  }();
  return texels;
}
// The half-extent in NDC below which shadow view `m` (a tile of `tile` texels) skips a caster; 0
// draws all.
inline double shadowMinimumCasterHalf(const ShadowMatrix &m, uint32_t tile, size_t casterCount) {
  if (casterCount < shadowSmallCasterScene) return 0;
  const bool orthographic = m[3] == 0 && m[7] == 0 && m[11] == 0 && m[15] == 1;
  return shadowMinimumCasterTexels() / (orthographic ? 1. : OVR_SHADOW_LOCAL_CASTER_DIVISOR) /
         double(std::max<uint32_t>(tile, 1));
}
inline ShadowMatrix shadowPerspective(ShadowVector origin,
                                      ShadowVector direction, double near,
                                      double far, double scale = 1) {
  const ShadowVector z = shadowUnit(direction);
  const auto x = shadowUnit(shadowCross(
      std::abs(z[1]) < .9 ? ShadowVector{0, 1, 0} : ShadowVector{0, 0, 1}, z));
  const auto y = shadowCross(z, x);
  ShadowMatrix m{};
  for (int c = 0; c < 3; ++c) {
    m[c * 4] = float(x[c] * scale);
    m[c * 4 + 1] = float(y[c] * scale);
    m[c * 4 + 2] = float(z[c] * far / (far - near));
    m[c * 4 + 3] = float(z[c]);
  }
  m[12] = float(-shadowDot(x, origin) * scale);
  m[13] = float(-shadowDot(y, origin) * scale);
  m[14] = float((-shadowDot(z, origin) - near) * far / (far - near));
  m[15] = float(-shadowDot(z, origin));
  return m;
}
// Snapped directional cascades. With padding > 0, cascades 1-3 round their
// radius up to a power of 1 + padding and their centre to a step inside that
// margin, and the light direction to a fixed angular grid, so small camera
// and sun motions keep the same matrices (cached maps) while the fit stays a
// function of the current view (fresh renders match sequences).
// With retain (large scenes), cascades 1-3 instead keep the previous frame's
// matrix while the new slice still fits inside it (fitted `padding` larger),
// the light direction and depth range are unchanged, and the slice has not
// shrunk below 1 / (1 + padding)^2 of it. A camera sweep then re-renders far
// cascades rarely: on DSX one far cascade costs ~155 ms to redraw, and
// snapped centres crossed steps every few frames (H57).
struct ShadowCascadeHistory {
  struct Entry {
    ShadowVector direction{};
    double loZ{}, hiZ{}, radius{}, cx{}, cy{};
    ShadowMatrix matrix{};
    bool valid{};
  };
  double padding = 0;
  bool retain = false;
  std::vector<std::array<Entry, 4>> lights; // By light record index.
};
// The cascade policy both backends use. Far cascades pad by 10% and the sun direction snaps to 0.25
// degrees, so a moving camera or sun keeps the cached maps (Moore Lane: sun maps ~7 -> ~1.5 ms of
// GPU; 0.25 lost accuracy at its second capture, 0.0626 -> 0.0646; 0.1 gives 0.0629. H42).
// OVR_SHADOW_CASCADE_PADDING overrides; 0 disables (exact fits per frame). Large scenes keep the
// pre-H42 retention instead (25% padding, previous matrix kept while the slice fits): DSX's far
// cascades cost ~155 ms each to redraw, and snapped centres re-rendered them every few frames of a
// camera sweep (H57). OVR_SHADOW_CASCADE_RETAIN=0/1 overrides.
inline ShadowCascadeHistory shadowCascadeHistory(bool largeScene) {
  ShadowCascadeHistory history;
  history.retain = largeScene;
  if (const char *value = std::getenv("OVR_SHADOW_CASCADE_RETAIN"); value && *value)
    history.retain = *value != '0';
  history.padding = history.retain ? .25 : .1;
  if (const char *value = std::getenv("OVR_SHADOW_CASCADE_PADDING"); value && *value) {
    const double padding = std::strtod(value, nullptr);
    if (padding >= 0 && padding <= 4) history.padding = padding;
  }
  return history;
}
// The default guard assumes eight raster subpixel bits. Vulkan supplies its
// queried device precision; the Metal path still needs hardware qualification.
inline ShadowPlan prepareShadows(const LightRecords &input, const ShadowScene &scene,
                                 const ClusterParams &clusters, const ShadowMatrix &inverse,
                                 bool areaMultiview = false, float subpixelGuard = 1.f / 64,
                                 ShadowCascadeHistory *cascadeHistory = nullptr,
                                 double visibleFar = -1, bool sharedSunFit = false,
                                 bool traceRectangles = false, bool traceSpheres = false,
                                 bool traceSuns = false,
                                 const std::vector<uint8_t> *pointSelection = nullptr) {
  // traceSpheres, traceSuns: shadowed sphere and spot lights, and distant lights, are ray traced
  // too and, like traced rectangles, get no views; with pointSelection (by record), only those it
  // marks.
  const auto traced = [&](const LightRecord &light, size_t index) {
    const float type = light.intensityType[3];
    if (type > 2.5f) return traceRectangles;
    if (!(type < .5f ? traceSuns : traceSpheres && type > .5f)) return false;
    return !pointSelection || (index < pointSelection->size() && (*pointSelection)[index] != 0);
  };
  // traceRectangles: rectangle visibility is ray traced (OVR_AREA_SHADOW_RAY_SAMPLES) in the
  // visibility pass, which reads no shadow map. Shadowed rectangles keep a positive view marker
  // with no views, so the atlas neither draws them nor spends tiles on them.
  if (cascadeHistory && cascadeHistory->retain && cascadeHistory->padding > 0 &&
      cascadeHistory->lights.size() != input.records.size())
    cascadeHistory->lights.assign(input.records.size(), {});
  ShadowPlan plan;
  plan.lights = input.records;
  // Keep the atlas memory bound fixed while giving sparse scenes more texels.
  // Count all enabled requests, including temporarily black/disabled-lobe lights,
  // so exposure or lobe animation alone does not switch resolution tiers.
  uint32_t requestedViews = 0, rectangleRequests = 0;
  for (size_t index = 0; index < input.records.size(); ++index) {
    const auto &light = input.records[index];
    if (light.axisU[3] >= 0) continue;
    if (traced(light, index)) continue;
    const uint32_t count =
        light.intensityType[3] < .5f                                    ? 4
        : light.intensityType[3] == 2 && light.directionOuter[3] > .01f ? 1
                                                                        : 6;
    requestedViews = std::min(shadowViewLimit, requestedViews + count);
    rectangleRequests += light.intensityType[3] > 2.5f;
  }
  // Reserve every light's original allocation before upgrading rectangles.
  // Extra origins must never evict a light that fits with its normal views.
  // Black lights participate so exposure edits preserve this quality policy.
  uint32_t upgradedRectangles =
      areaMultiview
          ? std::min(rectangleRequests, (shadowViewLimit - requestedViews) / 18)
          : 0;
  requestedViews += upgradedRectangles * 18;
  while (plan.tileSize < shadowAtlasSize / 2 && requestedViews &&
         requestedViews <= (shadowAtlasSize / (plan.tileSize * 2)) *
                               (shadowAtlasSize / (plan.tileSize * 2)))
    plan.tileSize *= 2;
  // OVR_SHADOW_RANK=1: when the enabled lights request more views than the
  // atlas holds, give them to the lights with the most irradiance at the
  // camera (power over squared distance from the eye) instead of the first in
  // record order (DSX: 884 lamps, about 42 fit, chosen by order). Lights are
  // still visited in record order, so a light keeps its slot while the
  // selected set is unchanged and its cached views stay valid.
  std::vector<bool> outranked;
  static const bool rankShadows = [] {
    const char *value = std::getenv("OVR_SHADOW_RANK");
    return value && *value == '1';
  }();
  if (rankShadows) {
    uint32_t total = 0;
    for (const auto &light : input.records)
      if (light.axisU[3] < 0)
        total += light.intensityType[3] < .5f ? 4
                 : light.intensityType[3] == 2 && light.directionOuter[3] > .01f ? 1 : 6;
    std::optional<ShadowVector> eye;
    if (total > shadowViewLimit) {
      try {
        const auto cn = shadowProject(inverse, {0, 0, .25}), cf = shadowProject(inverse, {0, 0, .75});
        const auto en = shadowProject(inverse, {1, 0, .25}), ef = shadowProject(inverse, {1, 0, .75});
        const auto length = [](ShadowVector a, ShadowVector b) {
          return std::sqrt(shadowDot({a[0] - b[0], a[1] - b[1], a[2] - b[2]},
                                     {a[0] - b[0], a[1] - b[1], a[2] - b[2]}));
        };
        const double wn = length(en, cn), wf = length(ef, cf);
        if (wf - wn > 1e-9 * wf) {
          const double t = wn / (wf - wn);
          eye = ShadowVector{cn[0] + (cn[0] - cf[0]) * t, cn[1] + (cn[1] - cf[1]) * t,
                             cn[2] + (cn[2] - cf[2]) * t};
        }
      } catch (const std::invalid_argument &) {
      }
    }
    if (eye) {
      std::vector<std::pair<double, size_t>> ranked;
      uint32_t used = 0;
      for (size_t i = 0; i < input.records.size(); ++i) {
        const auto &light = input.records[i];
        if (light.axisU[3] >= 0) continue;
        if (light.intensityType[3] < .5f) { used += 4; continue; } // Suns always cast.
        double power = std::max({light.intensityType[0], light.intensityType[1], light.intensityType[2]}) *
                       std::max(light.params[2], light.params[3]);
        if (light.intensityType[3] > 2.5f) {
          const ShadowVector u{light.axisU[0], light.axisU[1], light.axisU[2]},
              v{light.axisV[0], light.axisV[1], light.axisV[2]};
          const auto c = shadowCross(u, v);
          power *= 4 * std::sqrt(shadowDot(c, c)) / 3.14159265358979323846;
        }
        const ShadowVector d{light.positionRange[0] - (*eye)[0], light.positionRange[1] - (*eye)[1],
                             light.positionRange[2] - (*eye)[2]};
        const double radius = std::max<double>(light.params[1], 1e-3);
        ranked.emplace_back(power / std::max(shadowDot(d, d), radius * radius), i);
      }
      std::stable_sort(ranked.begin(), ranked.end(),
                       [](const auto &a, const auto &b) { return a.first > b.first; });
      outranked.assign(input.records.size(), false);
      for (const auto &[importance, i] : ranked) {
        const auto &light = input.records[i];
        const uint32_t count = light.intensityType[3] == 2 && light.directionOuter[3] > .01f ? 1 : 6;
        if (used + count <= shadowViewLimit) used += count;
        else outranked[i] = true;
      }
    }
  }
  for (size_t lightIndex = 0; lightIndex < plan.lights.size(); ++lightIndex) {
    auto &light = plan.lights[lightIndex];
    const bool enabled = light.axisU[3] < 0 &&
        (outranked.empty() || !outranked[lightIndex]);
    if (light.axisU[3] < 0 && !enabled) ++plan.omittedLights;
    light.axisU[3] = 0;
    light.axisV[3] = 0;
    const bool rectangle = light.intensityType[3] > 2.5f;
    const bool multipleOrigins = enabled && rectangle && upgradedRectangles > 0;
    if (multipleOrigins)
      --upgradedRectangles;
    if (!enabled || !scene.bounds.valid() ||
        (light.params[2] == 0 && light.params[3] == 0) ||
        (light.intensityType[0] == 0 && light.intensityType[1] == 0 &&
         light.intensityType[2] == 0))
      continue;
    if (traced(light, lightIndex)) {
      light.axisU[3] = 1;
      light.axisV[3] = float(plan.tileSize << OVR_SHADOW_VIEW_BITS);
      continue;
    }
    const bool directional = light.intensityType[3] < .5f;
    const bool spot =
        light.intensityType[3] == 2 && light.directionOuter[3] > .01f;
    const uint32_t count = directional       ? 4
                           : spot            ? 1
                           : multipleOrigins ? 24
                                             : 6;
    if (plan.count + count > shadowViewLimit) {
      ++plan.omittedLights;
      continue;
    }
    light.axisU[3] = float(plan.count + 1);
    // Shared packed metadata retains all views of a logical light.
    light.axisV[3] = float(count + (plan.tileSize << OVR_SHADOW_VIEW_BITS));
    ShadowVector direction{light.directionOuter[0], light.directionOuter[1],
                           light.directionOuter[2]};
    if (directional) {
      auto z = shadowUnit(direction);
      // With snapped cascades (padding > 0), quantize the light direction to
      // a fixed grid of OVR_SHADOW_SUN_STEP_DEGREES (default 0.25; 0 keeps it
      // exact): a slowly moving sun (Moore Lane: 0.014 degrees a frame) then
      // keeps its cascade matrices for many frames, and the direction depends
      // on the current light alone, so a fresh render matches a sequence (H42).
      if (cascadeHistory && cascadeHistory->padding > 0) {
        static const double step = [] {
          const char *value = std::getenv("OVR_SHADOW_SUN_STEP_DEGREES");
          const double parsed = value ? std::strtod(value, nullptr) : .25;
          return parsed >= 0 && parsed < 10 ? parsed * 3.14159265358979323846 / 180 : 0.;
        }();
        if (step > 0) {
          const double elevation = std::round(std::asin(std::clamp(z[1], -1., 1.)) / step) * step;
          const double ring = std::cos(elevation);
          const double around = ring > 1e-6 ? step / ring : 0;
          double azimuth = std::atan2(z[2], z[0]);
          if (around > 0)
            azimuth = std::round(azimuth / around) * around;
          z = ShadowVector{ring * std::cos(azimuth), std::sin(elevation), ring * std::sin(azimuth)};
        }
      }
      const auto x = shadowUnit(shadowCross(
          std::abs(z[1]) < .9 ? ShadowVector{0, 1, 0} : ShadowVector{0, 0, 1},
          z));
      const auto y = shadowCross(z, x);
      double near = clusters.slice[0], far = near, loZ = INFINITY,
             hiZ = -INFINITY;
      for (uint32_t k = 0; k < 8; ++k) {
        auto p = scene.bounds.corner(k);
        double depth = clusters.depthRow[3];
        for (int c = 0; c < 3; ++c)
          depth += clusters.depthRow[c] * p[c];
        far = std::max(far, depth);
        loZ = std::min(loZ, shadowDot(z, p));
        hiZ = std::max(hiZ, shadowDot(z, p));
      }
      far = std::clamp(far, near + (double(clusters.slice[1]) - near) * 1e-5,
                       double(clusters.slice[1]));
      // Fit to the farthest depth the camera recently saw (visible_depth.cpp),
      // with a margin for the frames in flight. The observation is one to two
      // frames old: in a moving sequence it differs from what a fresh render
      // of the same frame sees, and every step it moves re-fits the cascades
      // (lod_dolly 5.8%, occlusion_reveal 0.12% of pixels against fresh
      // renders; 0 without the cap). Apply it only where it matters, a view
      // that sees a small part of the scene (Moore Lane's kitchen in a 3 km
      // site: ~200x), in 10% steps so a still camera keeps its cached maps.
      // OVR_SHADOW_VISIBLE_DEPTH_RATIO sets the gate (default 16; 0: always).
      if (visibleFar > near) {
        static const double gate = [] {
          const char *value = std::getenv("OVR_SHADOW_VISIBLE_DEPTH_RATIO");
          return value ? std::strtod(value, nullptr) : 16.0;
        }();
        const double fit = near * std::pow(1.1, std::ceil(std::log(visibleFar * 1.25 / near) /
                                                          std::log(1.1)));
        if (fit * gate <= far)
          far = std::min(far, std::max(fit, near * 2));
      }
      double pad = std::max(.001, (hiZ - loZ) * .01);
      loZ -= pad;
      hiZ += pad;
      if (sharedSunFit) {
        // Several views alternate frame by frame (sensor rigs): a per-view
        // fit changes every cascade on every view switch, so each view
        // re-renders the sun's atlas tiles. Fit once to the caster bounds
        // instead: every view then reads the same cached map, and cascade 0
        // serves all depths (open splits; the other three views repeat it).
        double lo[2]{INFINITY, INFINITY}, hi[2]{-INFINITY, -INFINITY};
        for (uint32_t k = 0; k < 8; ++k) {
          const auto p = scene.bounds.corner(k);
          const double px = shadowDot(x, p), py = shadowDot(y, p);
          lo[0] = std::min(lo[0], px); hi[0] = std::max(hi[0], px);
          lo[1] = std::min(lo[1], py); hi[1] = std::max(hi[1], py);
        }
        const double radius =
            std::max(.001, std::ceil(.5 * std::max(hi[0] - lo[0], hi[1] - lo[1]) * 16) / 16) *
            (1 + 4. / plan.tileSize);
        const double texel = 2 * radius / plan.tileSize;
        const double cx = std::round(.5 * (lo[0] + hi[0]) / texel) * texel,
                     cy = std::round(.5 * (lo[1] + hi[1]) / texel) * texel;
        ShadowMatrix m{};
        for (int c = 0; c < 3; ++c) {
          m[c * 4] = float(x[c] / radius);
          m[c * 4 + 1] = float(y[c] / radius);
          m[c * 4 + 2] = float(z[c] / (hiZ - loZ));
        }
        m[12] = float(-cx / radius);
        m[13] = float(-cy / radius);
        m[14] = float(-loZ / (hiZ - loZ));
        m[15] = 1;
        for (uint32_t cascade = 0; cascade < 3; ++cascade)
          light.axisU[cascade] = light.axisV[cascade] = 3.0e38f;
        for (uint32_t cascade = 0; cascade < 4; ++cascade)
          plan.matrices[plan.count++] = m;
        continue;
      }
      double previous = near;
      for (uint32_t cascade = 0; cascade < 4; ++cascade) {
        double t = double(cascade + 1) / 4;
        // Logarithmic/linear split weight (OVR_SHADOW_SPLIT_LAMBDA, H35). With
        // 0.6 a deep view's nearest cascade reached ~110 m (lod_dolly: 0.2 m
        // texels, rock shadows lost); 0.9 keeps it near the camera (RMSE
        // 0.071 -> 0.052) without changing the shadow fixtures.
        static const double lambda = [] {
          const char *value = std::getenv("OVR_SHADOW_SPLIT_LAMBDA");
          const double parsed = value ? std::strtod(value, nullptr) : .9;
          return parsed >= 0 && parsed <= 1 ? parsed : .9;
        }();
        double end = clusters.slice[3] > .5
                         ? lambda * near * std::pow(far / near, t) +
                               (1 - lambda) * (near + (far - near) * t)
                         : near + (far - near) * t;
        // Directional lights do not use rectangle half-edges. Store the three
        // interval ends and overlap starts in those existing record fields,
        // keeping the matrix UBO within the minimum 16 KiB Vulkan limit.
        if (cascade < 3) {
          light.axisU[cascade] = float(end);
          light.axisV[cascade] = float(end - (end - previous) * .1);
        }
        const double start = cascade ? light.axisV[cascade - 1] : near;
        ShadowVector center{};
        std::array<ShadowVector, 8> corners;
        for (uint32_t k = 0; k < 8; ++k) {
          auto a =
              shadowProject(inverse, {k & 1 ? 1. : -1., k & 2 ? 1. : -1., 0});
          auto b =
              shadowProject(inverse, {k & 1 ? 1. : -1., k & 2 ? 1. : -1., 1});
          double target = k & 4 ? end : start;
          double f = (target - clusters.slice[0]) /
                     (clusters.slice[1] - clusters.slice[0]);
          for (int c = 0; c < 3; ++c) {
            corners[k][c] = a[c] + (b[c] - a[c]) * f;
            center[c] += corners[k][c] / 8;
          }
        }
        double radius = 0;
        for (auto corner : corners) {
          for (int c = 0; c < 3; ++c)
            corner[c] -= center[c];
          radius = std::max(radius, std::sqrt(shadowDot(corner, corner)));
        }
        radius = std::max(.001, std::ceil(radius * 16) / 16) *
                 (1 + 4. / plan.tileSize);
        // Snapped cascades (padding > 0, cascades 1-3): the radius rounds up
        // to a power of 1 + padding and the centre to a step that keeps the
        // slice inside, so small camera motions reproduce the same matrix
        // (no re-render) and the fit stays a function of the current view: a
        // fresh render matches a sequence. Retaining the previous frame's
        // matrix instead failed lod_dolly's fresh check (0.049% -> 0.93%).
        // The nearest cascade carries contact detail: exact fit every frame.
        double texel, cx, cy;
        ShadowCascadeHistory::Entry *retained = nullptr;
        if (cascadeHistory && cascadeHistory->padding > 0 && cascade > 0 &&
            cascadeHistory->retain) {
          auto &entry = cascadeHistory->lights[size_t(&light - plan.lights.data())][cascade];
          const double px = shadowDot(x, center), py = shadowDot(y, center);
          const double grow = 1 + cascadeHistory->padding;
          if (entry.valid && entry.direction == z && entry.loZ == loZ &&
              entry.hiZ == hiZ &&
              std::hypot(px - entry.cx, py - entry.cy) + radius <= entry.radius &&
              entry.radius <= radius * grow * grow) {
            plan.matrices[plan.count++] = entry.matrix;
            previous = end;
            continue;
          }
          radius *= grow;
          retained = &entry;
          texel = 2 * radius / plan.tileSize;
          cx = std::round(px / texel) * texel;
          cy = std::round(py / texel) * texel;
        } else if (cascadeHistory && cascadeHistory->padding > 0 && cascade > 0) {
          const double grow = 1 + cascadeHistory->padding;
          radius = std::pow(grow, std::ceil(std::log(radius * grow) / std::log(grow)));
          texel = 2 * radius / plan.tileSize;
          // A centre offset of up to step / sqrt(2) must fit in the
          // radius - radius / grow margin.
          const double step = std::max(texel, std::floor(radius * (1 - 1 / grow) / texel) * texel);
          cx = std::round(shadowDot(x, center) / step) * step;
          cy = std::round(shadowDot(y, center) / step) * step;
        } else {
          texel = 2 * radius / plan.tileSize;
          cx = std::round(shadowDot(x, center) / texel) * texel;
          cy = std::round(shadowDot(y, center) / texel) * texel;
        }
        ShadowMatrix m{};
        for (int c = 0; c < 3; ++c) {
          m[c * 4] = float(x[c] / radius);
          m[c * 4 + 1] = float(y[c] / radius);
          m[c * 4 + 2] = float(z[c] / (hiZ - loZ));
        }
        m[12] = float(-cx / radius);
        m[13] = float(-cy / radius);
        m[14] = float(-loZ / (hiZ - loZ));
        m[15] = 1;
        if (retained)
          *retained = {z, loZ, hiZ, radius, cx, cy, m, true};
        plan.matrices[plan.count++] = m;
        previous = end;
      }
    } else {
      ShadowVector origin{light.positionRange[0], light.positionRange[1],
                          light.positionRange[2]};
      double far = 0;
      for (uint32_t k = 0; k < 8; ++k) {
        auto p = scene.bounds.corner(k);
        for (int c = 0; c < 3; ++c)
          p[c] -= origin[c];
        far = std::max(far, std::sqrt(shadowDot(p, p)));
      }
      far = std::min(far * 1.01, double(light.positionRange[3]));
      if (multipleOrigins) {
        // One pair of depth coefficients serves all four origins. Enclose the
        // original range sphere even when an origin moves toward its boundary.
        double largestOffset = 0;
        for (int u : {-1, 1})
          for (int v : {-1, 1}) {
            ShadowVector offset{};
            for (int c = 0; c < 3; ++c)
              offset[c] = .5 * (u * double(light.axisU[c]) +
                                v * double(light.axisV[c]));
            largestOffset =
                std::max(largestOffset, std::sqrt(shadowDot(offset, offset)));
          }
        far += largestOffset;
      }
      far = std::max(.001, far);
      const double near = std::max(1e-6, std::min(.01, far * .001));
      const ShadowDepth depth{float(far / (far - near)),
                              float(-near * far / (far - near)), 0, 0};
      // Near=1, far=0 preserves floating-point precision at distant contacts.
      const ShadowDepth reversedDepth{float(-near / (far - near)),
                                      float(near * far / (far - near)),
                                      subpixelGuard, 0};
      const uint32_t firstView = plan.count;
      if (light.intensityType[3] <= 2.5f) {
        // Point/spot half-edges are unused by lighting. Directional lights
        // retain cascade intervals and rectangles retain their emitter axes.
        light.axisU[0] = reversedDepth[0];
        light.axisU[1] = reversedDepth[1];
        light.axisU[2] = reversedDepth[2];
      }
      if (light.intensityType[3] > 2.5f) {
        // Rectangles do not use spot-cone/radius fields. Keep perspective
        // depth coefficients independent of world-space matrix translation.
        light.params[0] = depth[0];
        light.params[1] = depth[1];
      }
      if (spot) {
        double cosine = light.directionOuter[3];
        plan.matrices[plan.count++] = shadowPerspective(
            origin, direction, near, far,
            cosine / std::sqrt(std::max(1e-8, 1 - cosine * cosine)) *
                (1 - 4. / plan.tileSize));
      } else
        for (unsigned source = 0; source < (multipleOrigins ? 4u : 1u);
             ++source) {
          auto sourceOrigin = origin;
          if (multipleOrigins)
            for (int c = 0; c < 3; ++c)
              sourceOrigin[c] += ((source & 1u) ? .5 : -.5) * light.axisU[c] +
                                 ((source & 2u) ? .5 : -.5) * light.axisV[c];
          for (int axis = 0; axis < 3; ++axis)
            for (int sign : {1, -1}) {
              ShadowVector d{};
              d[axis] = sign;
              plan.matrices[plan.count++] = shadowPerspective(
                  sourceOrigin, d, near, far, 1 - 4. / plan.tileSize);
            }
        }
      // Area filtering retains its established raster depth until its layered
      // and near-coplanar receivers qualify with the separate coefficients.
      if (light.intensityType[3] <= 2.5f)
        for (uint32_t view = firstView; view < plan.count; ++view)
          plan.depth[view] = reversedDepth;
    }
  }
  return plan;
}
} // namespace ovr::detail
