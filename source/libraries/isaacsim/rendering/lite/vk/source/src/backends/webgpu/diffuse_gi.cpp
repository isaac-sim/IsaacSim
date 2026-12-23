// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "diffuse_gi.h"

#include <ovr/detail/instance_table.h>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>

namespace ovr::webgpu {
namespace {
using BU = wgpu::BufferUsage;
constexpr auto kCompute = wgpu::ShaderStage::Compute;
// Push records: one 256-byte uniform record per dispatch, bound with a dynamic offset (as the
// renderer's PushRing).
constexpr uint64_t kPushStride = 256;
// Up to four catch-up passes a frame (DiffuseProbeSchedule::beginFrame), each with its own staged
// uploads and indirect arguments.
constexpr uint32_t kMaxPasses = 4;
constexpr uint64_t kHeaderBytes = 80;
constexpr uint64_t kLightBytes = 16 + uint64_t(detail::diffuse_layout::lightChangeCapacity) * 4;
constexpr uint64_t kStageStride = (kHeaderBytes + kLightBytes + 255) / 256 * 256;
constexpr uint32_t kMaxWorkgroups = 65535;

wgpu::Buffer buffer(const wgpu::Device &device, uint64_t size, wgpu::BufferUsage usage,
                    const char *label) {
  wgpu::BufferDescriptor descriptor{};
  descriptor.size = std::max<uint64_t>((size + 3) / 4 * 4, 16);
  descriptor.usage = usage;
  descriptor.label = label;
  return device.CreateBuffer(&descriptor);
}
wgpu::BindGroupLayoutEntry storage(uint32_t binding, bool readOnly,
                                   wgpu::ShaderStage stages = kCompute) {
  wgpu::BindGroupLayoutEntry entry{};
  entry.binding = binding;
  entry.visibility = stages;
  entry.buffer.type =
      readOnly ? wgpu::BufferBindingType::ReadOnlyStorage : wgpu::BufferBindingType::Storage;
  return entry;
}
wgpu::BindGroupLayoutEntry uniform(uint32_t binding, bool dynamic = false) {
  wgpu::BindGroupLayoutEntry entry{};
  entry.binding = binding;
  entry.visibility = kCompute;
  entry.buffer.type = wgpu::BufferBindingType::Uniform;
  entry.buffer.hasDynamicOffset = dynamic;
  return entry;
}
wgpu::BindGroupLayout layout(const wgpu::Device &device,
                             const std::vector<wgpu::BindGroupLayoutEntry> &entries) {
  wgpu::BindGroupLayoutDescriptor descriptor{};
  descriptor.entryCount = entries.size();
  descriptor.entries = entries.data();
  return device.CreateBindGroupLayout(&descriptor);
}
wgpu::BindGroupEntry bind(uint32_t binding, const wgpu::Buffer &buffer,
                          uint64_t size = WGPU_WHOLE_SIZE) {
  wgpu::BindGroupEntry entry{};
  entry.binding = binding;
  entry.buffer = buffer;
  entry.size = size;
  return entry;
}
wgpu::BindGroup group(const wgpu::Device &device, const wgpu::BindGroupLayout &layout,
                      const std::vector<wgpu::BindGroupEntry> &entries) {
  wgpu::BindGroupDescriptor descriptor{};
  descriptor.layout = layout;
  descriptor.entryCount = entries.size();
  descriptor.entries = entries.data();
  return device.CreateBindGroup(&descriptor);
}
wgpu::ConstantEntry constant(const char *key, double value) {
  wgpu::ConstantEntry entry{};
  entry.key = key;
  entry.value = value;
  return entry;
}
// The constants a WGSL module declares (@id(key) override): a pipeline may not set any other.
std::vector<wgpu::ConstantEntry> declared(std::vector<wgpu::ConstantEntry> constants,
                                          const char *source) {
  const std::string text = source ? source : "";
  std::erase_if(constants, [&](const wgpu::ConstantEntry &entry) {
    return text.find("@id(" + std::string(std::string_view(entry.key)) + ")") == std::string::npos;
  });
  return constants;
}
} // namespace

struct DiffuseGi::Impl {
  wgpu::Device device;
  wgpu::Queue queue;
  detail::DiffuseProbeSchedule schedule;
  detail::DiffuseLightTracker lights;
  detail::SoftwareSceneRecords records;
  const detail::DiffuseIrradianceOptions &options;
  wgpu::Sampler comparison;
  wgpu::BindGroupLayout buildLayout, emptyLayout, buildPushLayout, updateLayout, updatePushLayout,
      updateSceneLayout, gatherLayout;
  wgpu::ComputePipeline buildPipeline, updatePipeline;
  // Sky portals (skyPortals): a count word, then low and high corners as vec4 pairs.
  wgpu::Buffer portals;
  // Field, dependency arena, transport orders, the change counter (diffuseChangeCounter), indirect
  // arguments, staged uploads and push records.
  wgpu::Buffer field, dependency, transport, counter, indirect, staging, push, environmentSamples,
      placeholder;
  uint64_t fieldBytes{}, dependencyBytes{}, pushBytes{};
  uint32_t objectCapacity{};
  // Software scene arenas.
  std::shared_ptr<const detail::SoftwareGeometry> geometry;
  wgpu::Buffer geometryArena, sceneArena;
  uint64_t sceneArenaBytes{};
  // The instance records in the packed table layout, and their count.
  wgpu::Buffer instanceTable;
  uint64_t instanceTableBytes{};
  uint32_t instanceCount{};
  std::vector<std::byte> packed;
  std::vector<detail::SoftwareObject> builtObjects;
  detail::SoftwareSceneLayout scene;
  bool geometryBuilt{}, sceneBuilt{}, refit{};
  // The geometry arena holds the previous layout's hierarchies and the new layout differs only in
  // its buffers (a deforming mesh's re-upload): refit them instead of sorting (OVR_RAY_REFIT=0
  // rebuilds).
  bool geometryRefit{};

  Impl(const wgpu::Device &d, const wgpu::Queue &q, detail::DiffuseIrradianceOptions source,
       const Shaders &shaders, const wgpu::BindGroupLayout &textureLayout,
       const wgpu::Sampler &comparisonSampler)
      : device(d), queue(q), schedule([&] {
          // One fused update pipeline: the staged producers' indirect ray queues need atomics on
          // vector components and their own pipelines; the fused path is their parity oracle.
          source.stagedUpdates = false;
          if (source.connectivity != detail::DiffuseConnectivity::FilteredMeshWitness)
            throw std::invalid_argument(
                "WebGPU scene-probe GI supports only scene_probes_fast connectivity");
          return source;
        }()),
        options(schedule.options()), comparison(comparisonSampler) {
    fieldBytes = detail::diffuse_layout::fieldBytes(options.axis);
    field = buffer(device, fieldBytes, BU::Storage | BU::CopyDst | BU::CopySrc, "diffuse field");
    if (options.lightBounces > 1)
      transport = buffer(device,
                         uint64_t(options.axis) * options.axis * options.axis *
                             detail::diffuse_layout::transportProbeBytes,
                         BU::Storage, "diffuse transport");
    else
      transport = buffer(device, 16, BU::Storage, "diffuse transport placeholder");
    counter = buffer(device, 16, BU::Storage, "diffuse change counter");
    indirect = buffer(device, kMaxPasses * 256, BU::Indirect | BU::CopyDst, "diffuse indirect");
    staging =
        buffer(device, kMaxPasses * kStageStride, BU::CopySrc | BU::CopyDst, "diffuse uploads");
    // The update reads no environment importance samples (only diffuseSky's direct dome lookup),
    // but the translated shader still declares them.
    environmentSamples = buffer(device, 16, BU::Storage, "environment samples placeholder");
    // Bound for the software scene's buffers before its first build (an empty scene draws no GI).
    placeholder = buffer(device, 256, BU::Storage, "software scene placeholder");

    buildLayout = layout(device, {storage(0, false), storage(1, false), storage(2, true),
                                  storage(3, true), storage(4, true)});
    emptyLayout = layout(device, {});
    buildPushLayout = layout(device, {uniform(0, true)});
    wgpu::BindGroupLayoutEntry atlas{};
    atlas.binding = 14;
    atlas.visibility = kCompute;
    atlas.texture.sampleType = wgpu::TextureSampleType::Depth;
    wgpu::BindGroupLayoutEntry compare{};
    compare.binding = 114;
    compare.visibility = kCompute;
    compare.sampler.type = wgpu::SamplerBindingType::Comparison;
    updateLayout = layout(device, {uniform(0), storage(8, true), storage(208, true), uniform(11),
                                   uniform(13), atlas, compare, storage(21, false),
                                   storage(22, false), storage(40, false), storage(41, false)});
    updatePushLayout = layout(device, {uniform(0, true), storage(6, true)});
    updateSceneLayout = layout(device, {storage(0, true), storage(1, true), storage(2, true),
                                        storage(3, true), storage(4, true), storage(204, true)});
    // The fragment gather and the area-visibility compute pass (area_visibility.comp) both query
    // the scene.
    const auto fragment = wgpu::ShaderStage::Fragment | wgpu::ShaderStage::Compute;
    gatherLayout = layout(device, {storage(0, true, fragment), storage(1, true, fragment),
                                   storage(2, true, fragment), storage(3, true, fragment),
                                   storage(4, true, fragment), storage(5, true, fragment)});
    // The header and one element: a runtime-sized array binds at least that (a zero header reads no
    // portals).
    portals = buffer(device, 32, BU::Storage | BU::CopyDst, "sky portals");

    const auto pipelineLayout = [&](std::vector<wgpu::BindGroupLayout> groups) {
      wgpu::PipelineLayoutDescriptor descriptor{};
      descriptor.bindGroupLayoutCount = groups.size();
      descriptor.bindGroupLayouts = groups.data();
      return device.CreatePipelineLayout(&descriptor);
    };
    {
      // GI also sees potential opaque texels of blend-mode materials; its queries test actual
      // coverage.
      const auto constants = declared({constant("52", 1), constant("53", shaders.includeBlended)},
                                      shaders.sceneBuildSource);
      wgpu::ComputePipelineDescriptor descriptor{};
      descriptor.layout = pipelineLayout({buildLayout, emptyLayout, buildPushLayout});
      descriptor.compute.module = shaders.sceneBuild;
      descriptor.compute.entryPoint = "main";
      descriptor.compute.constantCount = constants.size();
      descriptor.compute.constants = constants.data();
      buildPipeline = device.CreateComputePipeline(&descriptor);
    }
    {
      // The Vulkan field's specialization constants (diffuse_irradiance_field.cpp createPipelines).
      std::vector<wgpu::ConstantEntry> constants{
          constant("50", 0),
          constant("55", options.cooperativeDependencies),
          constant("54", 0),
          constant("56", 0),
          constant("57", 0),
          constant("58", options.candidatesPerCell),
          constant("60", options.hierarchicalCandidates),
          constant("61", options.sourceLightSamples),
          constant("62", options.reuseRays),
          constant("63", 0),
          constant("66", 0),
      };
      if (options.lightBounces > 1) {
        constants.push_back(constant("64", options.lightBounces));
        const char *tail = std::getenv("OVR_GI_BOUNCE_TAIL");
        constants.push_back(
            constant("69", tail ? std::clamp(std::strtod(tail, nullptr), 0.0, 0.95) : 0.0));
      }
      constants = declared(std::move(constants), shaders.updateSource);
      wgpu::ComputePipelineDescriptor descriptor{};
      descriptor.layout =
          pipelineLayout({updateLayout, textureLayout, updatePushLayout, updateSceneLayout});
      descriptor.compute.module = shaders.update;
      descriptor.compute.entryPoint = "main";
      descriptor.compute.constantCount = constants.size();
      descriptor.compute.constants = constants.data();
      updatePipeline = device.CreateComputePipeline(&descriptor);
    }
  }

  void ensureDependencies(uint32_t objects) {
    if (dependency && objects <= objectCapacity) return;
    const uint64_t capacity = dependency ? std::max<uint64_t>(objects, uint64_t(objectCapacity) * 2)
                                         : std::max<uint64_t>(objects, 1);
    if (capacity > UINT32_MAX) throw std::runtime_error("Diffuse dependency object count overflow");
    objectCapacity = uint32_t(capacity);
    dependencyBytes =
        detail::diffuse_layout::dependencyBytes(options.axis, objectCapacity, false, 0);
    // In-flight frames keep the replaced arena alive.
    dependency = buffer(device, dependencyBytes, BU::Storage | BU::CopyDst, "diffuse dependencies");
    schedule.dependenciesReallocated();
  }

  void packInstances(const InstanceView &instances, bool changed) {
    const uint64_t bytes = uint64_t(instances.size()) * sizeof(Instance);
    if (!changed && instanceTable && instances.size() == instanceCount) return;
    if (!instanceTable || instanceTableBytes < bytes) {
      instanceTableBytes = std::max<uint64_t>(bytes, instanceTableBytes * 2);
      instanceTable =
          buffer(device, instanceTableBytes, BU::Storage | BU::CopyDst, "software scene instances");
    }
    instanceCount = uint32_t(instances.size());
    packed.resize(bytes);
    if (bytes) {
      detail::packInstanceTable(packed.data(), instances);
      queue.WriteBuffer(instanceTable, 0, packed.data(), bytes);
    }
  }
  // The packed table's binding: its length gives the shaders the record count
  // (surface_instance.glsl).
  wgpu::BindGroupEntry instanceBinding(uint32_t binding) const {
    return instanceCount ? bind(binding, instanceTable, uint64_t(instanceCount) * sizeof(Instance))
                         : bind(binding, placeholder);
  }

  void prepareScene(std::span<const Draw> draws, const Frame &frame, bool instancesChanged) {
    const detail::SoftwareGeometryKey key{
        uint64_t(reinterpret_cast<uintptr_t>(frame.vertices.Get())),
        uint64_t(reinterpret_cast<uintptr_t>(frame.indices.Get())), frame.vertexCount,
        frame.indexCount, false};
    auto layout = records.prepare(key, draws, instanceCount, {}, {});
    if (layout != geometry) {
      static const bool refitGeometry = [] {
        const char *value = std::getenv("OVR_RAY_REFIT");
        return !value || std::strcmp(value, "0") != 0;
      }();
      // Queue order puts the refit after every earlier read of the arena.
      geometryRefit = refitGeometry && geometry && geometryBuilt && geometryArena &&
                      geometry->ranges == layout->ranges && geometry->ids == layout->ids &&
                      geometry->metadata == layout->metadata && geometry->count == layout->count &&
                      geometry->maximum == layout->maximum;
      geometry = std::move(layout);
      if (std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr, "OVR gi-geometry %s\n", geometryRefit ? "refit" : "build");
      if (!geometryRefit) {
        geometryArena =
            buffer(device, geometry->arenaBytes, BU::Storage | BU::CopyDst, "software geometry");
        queue.WriteBuffer(geometryArena, 0, geometry->metadata.data(),
                          geometry->metadata.size() * 4);
      }
      geometryBuilt = false;
      sceneBuilt = false;
    }
    const auto &objects = records.objects();
    if (objects != builtObjects) sceneBuilt = false;
    scene = detail::softwareSceneLayout(uint32_t(objects.size()), instanceCount, frame.origin);
    if (!sceneArena || sceneArenaBytes < scene.arenaBytes) {
      sceneArenaBytes = scene.arenaBytes;
      sceneArena = buffer(device, sceneArenaBytes, BU::Storage | BU::CopyDst, "software scene");
      sceneBuilt = false;
    }
    refit = instancesChanged;
  }

  // Write this frame's push records and return the first record's offset.
  uint64_t pushRecords(const std::vector<uint8_t> &bytes) {
    if (bytes.size() > pushBytes) {
      pushBytes = std::max<uint64_t>(bytes.size(), pushBytes * 2);
      push = buffer(device, pushBytes, BU::Uniform | BU::CopyDst, "diffuse push records");
    }
    if (!bytes.empty()) queue.WriteBuffer(push, 0, bytes.data(), bytes.size());
    return 0;
  }
};

DiffuseGi::DiffuseGi(const wgpu::Device &device, const wgpu::Queue &queue,
                     detail::DiffuseIrradianceOptions options, const Shaders &shaders,
                     const wgpu::BindGroupLayout &textureLayout, const wgpu::Sampler &comparison)
    : impl(std::make_unique<Impl>(device, queue, options, shaders, textureLayout, comparison)) {}
DiffuseGi::~DiffuseGi() = default;

std::vector<Draw> DiffuseGi::proxyDraws(
    std::span<const Draw> draws, std::span<const std::span<const WebGpuCameraLods::Level>> levels,
    std::span<const float> scales, float tolerance, uint64_t budget, ProxyStats *stats) {
  // Arena bytes of one range (layoutGeometry in software_scene_records.cpp): 8 metadata words, 8
  // words per node of a hierarchy over a power-of-two leaf count, 2 sort words per leaf.
  const auto rangeBytes = [](uint32_t indexCount) {
    const uint64_t leaves = detail::softwareLeaves(indexCount / 3);
    return (8 + (leaves * 2 - 1) * 8 + leaves * 2) * 4;
  };
  ProxyStats result;
  std::vector<Draw> out(draws.begin(), draws.end());
  struct Range {
    uint64_t bytes{};
    float size{};
    std::vector<uint32_t> draws;
  };
  std::map<std::pair<uint32_t, uint32_t>, Range> ranges, sources;
  for (size_t i = 0; i < out.size(); ++i) {
    auto &draw = out[i];
    if (!draw.indexCount) continue;
    const float scale = i < scales.size() ? scales[i] : 1.f;
    sources[{draw.firstIndex, draw.indexCount}].bytes = rangeBytes(draw.indexCount);
    result.sourceTriangles += draw.indexCount / 3;
    if (i < levels.size())
      for (auto level = levels[i].rbegin(); level != levels[i].rend(); ++level)
        if (level->indexCount && level->error * scale <= tolerance) {
          draw.firstIndex = level->firstIndex;
          draw.indexCount = level->indexCount;
          ++result.coarsened;
          break;
        }
    float size = std::numeric_limits<float>::infinity();
    if (draw.boundsMin[0] <= draw.boundsMax[0] && draw.boundsMin[1] <= draw.boundsMax[1] &&
        draw.boundsMin[2] <= draw.boundsMax[2]) {
      float squared = 0;
      for (int c = 0; c < 3; ++c)
        squared +=
            (draw.boundsMax[c] - draw.boundsMin[c]) * (draw.boundsMax[c] - draw.boundsMin[c]);
      size = std::sqrt(squared) * scale;
      if (!std::isfinite(size)) size = std::numeric_limits<float>::infinity();
    }
    auto &range = ranges[{draw.firstIndex, draw.indexCount}];
    range.bytes = rangeBytes(draw.indexCount);
    range.size = std::max(range.size, size);
    range.draws.push_back(uint32_t(i));
  }
  for (const auto &[key, range] : sources) result.sourceBytes += range.bytes;
  std::vector<const Range *> order;
  for (const auto &[key, range] : ranges) {
    result.bytes += range.bytes;
    order.push_back(&range);
  }
  std::stable_sort(order.begin(), order.end(),
                   [](const Range *a, const Range *b) { return a->size < b->size; });
  for (const Range *range : order) {
    if (result.bytes <= budget) break;
    result.bytes -= range->bytes;
    for (uint32_t i : range->draws) out[i].indexCount = 0;
    ++result.dropped;
  }
  result.ranges = uint32_t(ranges.size()) - result.dropped;
  for (const auto &draw : out) result.triangles += draw.indexCount / 3;
  if (stats) *stats = result;
  return out;
}
detail::DiffuseProbeSchedule &DiffuseGi::schedule() { return impl->schedule; }
detail::DiffuseLightTracker &DiffuseGi::lights() { return impl->lights; }
const wgpu::Buffer &DiffuseGi::field() const { return impl->field; }
const wgpu::Buffer &DiffuseGi::dependencies() const { return impl->dependency; }
const wgpu::BindGroupLayout &DiffuseGi::sceneLayout() const { return impl->gatherLayout; }
wgpu::BindGroup DiffuseGi::sceneGroup(const Frame &frame) const {
  auto &p = *impl;
  const auto or_ = [&](const wgpu::Buffer &buffer) -> const wgpu::Buffer & {
    return buffer ? buffer : p.placeholder;
  };
  return group(p.device, p.gatherLayout,
               {bind(0, or_(p.geometryArena)), bind(1, or_(p.sceneArena)),
                bind(2, or_(frame.vertices)), bind(3, or_(frame.indices)), p.instanceBinding(4),
                bind(5, p.portals)});
}

void DiffuseGi::prepare(std::span<const Draw> draws, const Frame &frame,
                        const InstanceView &instances, bool instancesChanged) {
  auto &p = *impl;
  uint64_t objects = 0;
  for (const auto &draw : draws) objects += draw.instanceCount;
  if (objects > UINT32_MAX) throw std::runtime_error("Diffuse dependency object count overflow");
  p.ensureDependencies(uint32_t(objects));
  p.packInstances(instances, instancesChanged);
  p.prepareScene(draws, frame, instancesChanged);
}

void DiffuseGi::record(const wgpu::CommandEncoder &encoder, const Frame &frame,
                       uint32_t updateBudget) {
  auto &p = *impl;
  std::vector<uint8_t> records;
  const auto record = [&](const void *data, size_t bytes, size_t at = 0) {
    const uint64_t offset = records.size();
    records.resize(offset + kPushStride);
    std::memcpy(records.data() + offset + at, data, bytes);
    return uint32_t(offset);
  };

  // The software scene: upload changed records, then construct or refit
  // (software_scene_build.comp).
  const auto &objects = p.records.objects();
  const bool sceneWork = !p.geometryBuilt || !p.sceneBuilt || p.refit;
  std::vector<detail::SoftwareBuild> jobs;
  if (sceneWork) {
    p.queue.WriteBuffer(p.sceneArena, 0, p.scene.header.data(), sizeof(p.scene.header));
    if (!p.sceneBuilt && !objects.empty())
      p.queue.WriteBuffer(p.sceneArena, p.scene.objectOffset, objects.data(),
                          objects.size() * sizeof(detail::SoftwareObject));
    if (!p.geometryBuilt && p.geometry->count) {
      if (p.geometryRefit)
        detail::softwareRefitGeometry(jobs, p.geometry->count, p.geometry->maximum);
      else
        detail::softwareConstruct(jobs, 0, p.geometry->count, p.geometry->maximum);
    }
    if (!p.sceneBuilt)
      detail::softwareConstruct(jobs, 1, p.scene.leaves, p.scene.leaves);
    else
      detail::softwareRefit(jobs, p.scene.leaves);
  }
  std::vector<uint32_t> jobOffsets;
  for (const auto &job : jobs) jobOffsets.push_back(record(&job, sizeof(job)));

  // The field's update passes, planned before any is recorded (each plan follows the previous
  // pass's host state).
  struct PlannedPass {
    detail::DiffuseUpdatePass plan;
    std::vector<uint32_t> lightChanges;
    std::vector<uint32_t> offsets;
  };
  std::vector<PlannedPass> passes;
  const uint32_t passCount = std::min(p.schedule.beginFrame(0, false), kMaxPasses);
  for (uint32_t pass = 0; pass < passCount; ++pass) {
    if (pass && !p.schedule.continuePasses()) break;
    auto plan = p.schedule.beginPass(p.objectCapacity, updateBudget);
    if (!plan) break;
    PlannedPass planned{std::move(*plan)};
    planned.lightChanges.assign(planned.plan.lightChanges.begin(), planned.plan.lightChanges.end());
    for (const auto &step : planned.plan.steps) {
      // Update push constants (diffuse_irradiance_update.comp): phase, budget, changed, axis at
      // byte 80 and the placement box at 96.
      std::array<uint8_t, 128> bytes{};
      const uint32_t words[]{step.kind == detail::DiffuseUpdateStep::Kind::Phase ? step.phase : 1u,
                             planned.plan.budget, planned.plan.changed, planned.plan.axis};
      std::memcpy(bytes.data() + 80, words, sizeof(words));
      std::memcpy(bytes.data() + 96, planned.plan.focusBox.data(), sizeof(planned.plan.focusBox));
      planned.offsets.push_back(record(bytes.data(), bytes.size()));
    }
    passes.push_back(std::move(planned));
  }
  p.pushRecords(records);
  const auto pushGroup = [&](const wgpu::BindGroupLayout &layout, bool samples) {
    std::vector<wgpu::BindGroupEntry> entries{bind(0, p.push, 128)};
    if (samples) entries.push_back(bind(6, p.environmentSamples));
    return group(p.device, layout, entries);
  };

  if (!jobs.empty()) {
    const auto sceneGroup =
        group(p.device, p.buildLayout,
              {bind(0, p.geometryArena), bind(1, p.sceneArena), bind(2, frame.vertices),
               bind(3, frame.indices), p.instanceBinding(4)});
    const auto push = pushGroup(p.buildPushLayout, false);
    auto pass = encoder.BeginComputePass();
    pass.SetPipeline(p.buildPipeline);
    pass.SetBindGroup(0, sceneGroup);
    pass.SetBindGroup(1, group(p.device, p.emptyLayout, {}));
    for (size_t i = 0; i < jobs.size(); ++i) {
      if (!jobs[i].count) continue;
      const uint32_t groups = (jobs[i].count + 63) / 64;
      const uint32_t x = std::min(groups, kMaxWorkgroups);
      const uint32_t y = (groups + x - 1) / x;
      if (y > kMaxWorkgroups)
        throw std::runtime_error("Software scene exceeds compute dispatch limits");
      pass.SetBindGroup(2, push, 1, &jobOffsets[i]);
      pass.DispatchWorkgroups(x, y, 1);
    }
    pass.End();
    p.geometryBuilt = p.sceneBuilt = true;
    p.builtObjects = objects;
  }
  if (passes.empty()) return;

  const auto frameGroup = [&] {
    std::vector<wgpu::BindGroupEntry> entries{bind(0, frame.lighting), bind(8, frame.lights),
                                              bind(208, frame.lights), bind(11, frame.clusters),
                                              bind(13, frame.shadowParameters)};
    wgpu::BindGroupEntry atlas{};
    atlas.binding = 14;
    atlas.textureView = frame.shadowAtlas;
    wgpu::BindGroupEntry compare{};
    compare.binding = 114;
    compare.sampler = p.comparison;
    entries.push_back(atlas);
    entries.push_back(compare);
    for (const auto &entry :
         {bind(21, p.field), bind(22, p.dependency), bind(40, p.transport), bind(41, p.counter)})
      entries.push_back(entry);
    return group(p.device, p.updateLayout, entries);
  }();
  const auto sceneGroup =
      group(p.device, p.updateSceneLayout,
            {bind(0, p.geometryArena), bind(1, p.sceneArena), bind(2, frame.vertices),
             bind(3, frame.indices), p.instanceBinding(4), p.instanceBinding(204)});
  const auto push = pushGroup(p.updatePushLayout, true);
  for (uint32_t index = 0; index < passes.size(); ++index) {
    const auto &planned = passes[index];
    const auto &plan = planned.plan;
    const uint64_t stage = index * kStageStride;
    // Uploads go through the staging buffer, so they land after this pass's clears in encoder order
    // (queue writes precede the whole command buffer).
    if (plan.resetDependencies)
      p.queue.WriteBuffer(p.staging, stage, plan.dependencyHeader.data(), kHeaderBytes);
    p.queue.WriteBuffer(p.staging, stage + kHeaderBytes, plan.lightHeader.data(), 16);
    if (!planned.lightChanges.empty())
      p.queue.WriteBuffer(p.staging, stage + kHeaderBytes + 16, planned.lightChanges.data(),
                          planned.lightChanges.size() * 4);
    if (plan.clearField) encoder.ClearBuffer(p.field, 0, p.fieldBytes);
    if (plan.resetDependencies) {
      encoder.ClearBuffer(p.dependency, 0, p.dependencyBytes);
      encoder.CopyBufferToBuffer(p.staging, stage, p.dependency, 0, kHeaderBytes);
    }
    encoder.CopyBufferToBuffer(p.staging, stage + kHeaderBytes, p.dependency,
                               plan.lightChangeOffset, 16);
    if (!planned.lightChanges.empty())
      encoder.CopyBufferToBuffer(p.staging, stage + kHeaderBytes + 16, p.dependency,
                                 plan.lightChangeOffset + 16, planned.lightChanges.size() * 4);
    const auto begin = [&] {
      auto pass = encoder.BeginComputePass();
      pass.SetPipeline(p.updatePipeline);
      pass.SetBindGroup(0, frameGroup);
      pass.SetBindGroup(1, frame.textures);
      pass.SetBindGroup(3, sceneGroup);
      return pass;
    };
    auto pass = begin();
    for (size_t i = 0; i < plan.steps.size(); ++i) {
      const auto &step = plan.steps[i];
      const uint32_t offset = planned.offsets[i];
      if (step.kind == detail::DiffuseUpdateStep::Kind::Phase) {
        // Phases index their work by the global invocation x alone.
        if (step.groups > kMaxWorkgroups)
          throw std::runtime_error("Diffuse update phase exceeds compute dispatch limits");
        pass.SetBindGroup(2, push, 1, &offset);
        pass.DispatchWorkgroups(step.groups, 1, 1);
        continue;
      }
      // The fused update dispatches from the arguments the schedule wrote into the field header. A
      // buffer cannot be read as indirect arguments while it is bound for writing, so they move to
      // their own buffer.
      pass.End();
      encoder.CopyBufferToBuffer(p.field, step.indirectOffset, p.indirect, index * 256, 16);
      pass = begin();
      pass.SetBindGroup(2, push, 1, &offset);
      pass.DispatchWorkgroupsIndirect(p.indirect, index * 256);
    }
    pass.End();
  }
}

void DiffuseGi::skyPortals(std::span<const std::array<float, 3>> boxes) {
  // Panes stand in rows along walls: group them by plane (thinnest axis, its centre to 30 cm), so a
  // ray tests a few group boxes and, inside one it crosses, the plane once and each pane's
  // rectangle in 2D. Layout: a header (group count), then per group three vec4 (low corner and
  // axis; high corner and plane; first member and member count), then per member one vec4 rectangle
  // (u0, v0, u1, v1) in the plane's other two axes.
  struct Member {
    int axis;
    float plane;
    std::array<float, 4> rectangle;
  };
  std::vector<Member> members;
  for (size_t i = 0; i + 1 < boxes.size(); i += 2) {
    const auto &low = boxes[i];
    const auto &high = boxes[i + 1];
    const float extent[3]{high[0] - low[0], high[1] - low[1], high[2] - low[2]};
    const int axis = extent[0] <= extent[1] && extent[0] <= extent[2] ? 0
                     : extent[1] <= extent[2]                         ? 1
                                                                      : 2;
    const int u = (axis + 1) % 3, v = (axis + 2) % 3;
    members.push_back({axis, .5f * (low[axis] + high[axis]), {low[u], low[v], high[u], high[v]}});
  }
  std::stable_sort(members.begin(), members.end(), [](const Member &a, const Member &b) {
    return a.axis != b.axis ? a.axis < b.axis
                            : std::round(a.plane / .3f) < std::round(b.plane / .3f);
  });
  std::vector<float> groups, rectangles;
  for (size_t first = 0; first < members.size();) {
    size_t end = first + 1;
    while (end < members.size() && members[end].axis == members[first].axis &&
           std::round(members[end].plane / .3f) == std::round(members[first].plane / .3f))
      ++end;
    const int axis = members[first].axis, u = (axis + 1) % 3, v = (axis + 2) % 3;
    std::array<float, 3> low{}, high{};
    float plane = 0;
    low[u] = low[v] = 1e30f;
    high[u] = high[v] = -1e30f;
    for (size_t k = first; k < end; ++k) {
      const auto &r = members[k].rectangle;
      low[u] = std::min(low[u], r[0]);
      low[v] = std::min(low[v], r[1]);
      high[u] = std::max(high[u], r[2]);
      high[v] = std::max(high[v], r[3]);
      plane += members[k].plane / float(end - first);
      rectangles.insert(rectangles.end(), r.begin(), r.end());
    }
    low[axis] = plane - .2f;
    high[axis] = plane + .2f;
    groups.insert(groups.end(), {low[0], low[1], low[2], float(axis), high[0], high[1], high[2],
                                 plane, float(first), float(end - first), 0, 0});
    first = end;
  }
  const uint32_t count = uint32_t(groups.size() / 12);
  std::vector<float> words(4, 0.f);
  std::memcpy(words.data(), &count, sizeof(count));
  words.insert(words.end(), groups.begin(), groups.end());
  words.insert(words.end(), rectangles.begin(), rectangles.end());
  words.resize(std::max<size_t>(words.size(), 8), 0.f);
  auto &p = *impl;
  const uint64_t bytes = words.size() * sizeof(float);
  if (p.portals.GetSize() < bytes)
    p.portals = buffer(p.device, bytes, BU::Storage | BU::CopyDst, "sky portals");
  p.queue.WriteBuffer(p.portals, 0, words.data(), bytes);
}
void DiffuseGi::submitted() { impl->schedule.submitted(); }
} // namespace ovr::webgpu
