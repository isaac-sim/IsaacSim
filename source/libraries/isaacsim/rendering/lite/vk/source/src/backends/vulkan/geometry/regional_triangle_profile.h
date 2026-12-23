// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "regional_draw.h"
#include "regional_work.h"
#include <optional>

namespace ovr::detail {
// Optional, observational 1x camera diagnostic. Inputs are the FINAL successful
// request masks, immutable published arena, and the same current GPU matrices
// and source positions used by rasterization. No input is modified. Run after
// rasterization; consume the caller-owned copied counters after its frame fence.
class RegionalTriangleProfile {
public:
  struct Limits {
    uint32_t requests{}, maskWords{}, bins{}, vertexCount{}, positionStrideWords{};
    bool transformClasses{}, gpuRequestCount{};
  };
  enum Binding { Arena, Source, Instances, DrawRequests, Control, Specifications,
                 BinFlags, Counters, BindingCount };
  enum RasterFlag : uint32_t { CullBack = 1, Clockwise = 2, NeedsCoverage = 4 };
  enum Counter : uint32_t {
    Requests, FailedRequests, InvalidRequests, Clusters, InvalidClusters,
    RealTriangles, PaddingTriangles, InvalidTriangles, Degenerate3D,
    NonFinite, EyeCrossing, Outside, Clipped, Inside, ProjectedDegenerate,
    FrontFacing, BackFacing, CulledFacing, RasterCandidates, CoverageTriangles,
    ZeroCenterBoxes, TinyBoxTriangles, AllTinyClusters, MixedClusters, AllTinyTriangles,
    // Histograms cover RasterCandidates only (fully inside, finite, positive
    // area, accepted facing). Area is pixels squared; edge is longest edge;
    // width/height are continuous pixel bbox extents. Bins use <= upper limits.
    AreaFirst, EdgeFirst = AreaFirst + 9, WidthFirst = EdgeFirst + 9,
    HeightFirst = WidthFirst + 9, CentersFirst = HeightFirst + 9,
    ClusterVertices = CentersFirst + 9,
    // Joint declared-output histogram over valid selected clusters, independent
    // of projected coverage. Vertex row first, triangle column second.
    ClusterSizeFirst = ClusterVertices + 1,
    ClusterSizeVerticesFirst = ClusterSizeFirst + 16,
    ClusterSizeTrianglesFirst = ClusterSizeVerticesFirst + 16,
    CounterCount = ClusterSizeTrianglesFirst + 16
  };
  static constexpr std::array<float, 8> sizeUpper{.25f,.5f,1.f,2.f,4.f,8.f,16.f,64.f};
  static constexpr std::array<uint32_t, 8> centerUpper{0,1,4,16,64,256,1024,4096};
  static constexpr std::array<uint32_t, 4> vertexUpper{32,64,96,128};
  static constexpr std::array<uint32_t, 4> triangleUpper{32,64,84,128};
  static constexpr VkDeviceSize counterBytes = VkDeviceSize(CounterCount) * 8;
  // Each counter is low uint32 followed by high uint32. TinyBox is a potential
  // workload, NOT measured coverage: closed bbox contains <=4x4 pixel centers.
  // No sample-edge rule/alpha evaluation or rejection is performed. AllTiny
  // requires every real triangle to be a RasterCandidate with a tiny bbox.
  // Clip categories (NonFinite/EyeCrossing/Outside/Clipped/Inside) partition
  // valid decoded triangles; degenerate/facing counters are additional views.
  // Window Y follows the renderer's negative-height viewport. Positive signed
  // window-space cross product is clockwise. EyeCrossing is any clip w<=0;
  // remaining categories use Vulkan's six homogeneous clip planes (0<=z<=w).
  // PaddingTriangles reconstructs the final Indirect runs: padding between
  // adjacent selected clusters is counted only inside the same64-cluster
  // block; each run endpoint contributes no trailing padding.
  static bool supported(VkPhysicalDevice);
  RegionalTriangleProfile(VkPhysicalDevice, VkDevice);
  ~RegionalTriangleProfile();
  void prepare(unsigned slot, const std::array<VkDescriptorBufferInfo, BindingCount>&,
               Limits);
  void record(VkCommandBuffer, unsigned slot, const RegionalWork::Camera&);
  // Called only after the recorded slot's fence. Empty means unsupported or
  // unavailable timestamp data; histogram correctness does not depend on time.
  std::optional<double> milliseconds(unsigned slot) const;
  static const char* counterName(uint32_t);
private:
  VkDevice device_{};
  ComputeProgram program_;
  VkQueryPool queries_{};
  float timestampPeriod_{};
  uint32_t timestampBits_{};
  struct Slot { VkDescriptorBufferInfo control{}, counters{}; Limits limits{}; bool ready{}, recorded{}; };
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
