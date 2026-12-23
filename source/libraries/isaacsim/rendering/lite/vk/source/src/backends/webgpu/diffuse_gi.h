// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "camera_lod.h"
#include "geometry/software_scene_records.h"
#include "lighting/diffuse_probe_schedule.h"

#include <ovr/instance_view.h>
#include <ovr/scene.h>
#include <webgpu/webgpu_cpp.h>

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace ovr::webgpu {
// Scene-probe diffuse GI on WebGPU (IndirectLightingMode::SceneProbesFast): the software ray scene,
// a hierarchy the GPU builds over the renderer's vertex, index and instance buffers, and the probe
// field updated from it. Both run the Vulkan backend's shaders translated to WGSL, scheduled by the
// shared host code (detail::SoftwareSceneRecords, detail::DiffuseProbeSchedule). One copy of each
// buffer serves every frame slot: the queue orders the frames.
class DiffuseGi {
public:
  struct Shaders {
    wgpu::ShaderModule sceneBuild, update;
    // WGSL sources, to set only the override constants a module kept (translation drops unused
    // ones).
    const char *sceneBuildSource{};
    const char *updateSource{};
    // The scene also holds partially covering blended instances (software_scene_build.comp
    // includeBlended), for the ray-traced area shadows' transmittance; every WebGPU query of it
    // tests coverage at the hit.
    bool includeBlended{};
  };
  // This frame's renderer resources the update reads.
  struct Frame {
    wgpu::Buffer lighting, lights, clusters, shadowParameters;
    wgpu::TextureView shadowAtlas;
    wgpu::BindGroup textures;
    wgpu::Buffer vertices, indices;
    uint32_t vertexCount{}, indexCount{};
    // The software scene's camera-relative origin.
    std::array<float, 4> origin{};
  };
  // The gather's connectivity mode (mesh.frag constant 53): filtered probe distances with
  // captured-mesh tests.
  static constexpr uint32_t kConnectivity =
      uint32_t(detail::DiffuseConnectivity::FilteredMeshWitness);
  // options: a scene-probe mode's (detail::sceneProbeOptions); the WebGPU field runs the fused
  // update.
  DiffuseGi(const wgpu::Device &, const wgpu::Queue &, detail::DiffuseIrradianceOptions options,
            const Shaders &, const wgpu::BindGroupLayout &textureLayout,
            const wgpu::Sampler &comparison);
  ~DiffuseGi();
  // The software scene's geometry: a copy of draws where each draw with camera LOD levels uses the
  // coarsest one whose object-space error, times the draw's largest instance scale (scales), stays
  // within tolerance (world units), and where, while the distinct ranges' arena would exceed budget
  // bytes, the draws of the smallest ranges (largest instance scale times bounds diagonal) have no
  // indices. Diffuse probes see little of a detailed or small mesh's shape, and WebGPU binds at
  // most maxStorageBufferBindingSize (2 GB) of the arena.
  struct ProxyStats {
    uint64_t bytes{}, sourceBytes{}, triangles{}, sourceTriangles{};
    uint32_t ranges{}, coarsened{}, dropped{};
  };
  static std::vector<Draw> proxyDraws(
      std::span<const Draw> draws, std::span<const std::span<const WebGpuCameraLods::Level>> levels,
      std::span<const float> scales, float tolerance, uint64_t budget, ProxyStats *stats = nullptr);
  DiffuseGi(const DiffuseGi &) = delete;
  DiffuseGi &operator=(const DiffuseGi &) = delete;
  detail::DiffuseProbeSchedule &schedule();
  detail::DiffuseLightTracker &lights();
  // Before record: this frame's draws and instances, and whether the instance records changed since
  // the previous frame's. The software scene reads instances from its own copy in the Vulkan
  // backend's packed table layout (detail::packInstanceTable: every matrix, then every material
  // record).
  void prepare(std::span<const Draw>, const Frame &, const InstanceView &, bool instancesChanged);
  // Sky portals: world boxes (low, high pairs) of the clear openings the environment reaches the
  // scene through (the panes of transmissive instances). mesh.frag tests reflections against them
  // (gather binding 5).
  void skyPortals(std::span<const std::array<float, 3>> boxes);
  // Build or refit the software scene and record the field's update passes.
  void record(const wgpu::CommandEncoder &, const Frame &, uint32_t updateBudget);
  // The recorded frame was submitted.
  void submitted();
  // The gather's inputs: the field and dependency arena (frame group bindings 21 and 22) and the
  // software scene (group 3, read in the fragment stage).
  const wgpu::Buffer &field() const;
  const wgpu::Buffer &dependencies() const;
  const wgpu::BindGroupLayout &sceneLayout() const;
  wgpu::BindGroup sceneGroup(const Frame &) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl;
};
} // namespace ovr::webgpu
