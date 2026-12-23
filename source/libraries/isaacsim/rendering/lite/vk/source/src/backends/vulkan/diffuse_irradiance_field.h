// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "diffuse_receiver_cache.h"
#include "lighting/diffuse_probe_schedule.h"
#include "prepared_compute_pipelines.h"
#include <array>
#include <cstdint>
#include <optional>
#include <ovr/scene.h>
#include <span>
#include <vector>
#include <vulkan/vulkan.h>

namespace ovr::detail {
bool usesBoundedCameraGather(const DiffuseIrradianceOptions &options);

// Runtime world-space preparation uses ordinary GPU scene records, without RT
// extensions or host geometry reads. Private controls retain independent
// single-order and uncached references for transport qualification.
class DiffuseIrradianceField {
public:
  using Probe = diffuse_layout::Probe;
  struct Snapshot {
    std::array<uint32_t, 4> counts, schedule, work;
    std::array<uint32_t, 4> dependencies;
    std::array<uint32_t, 4> cells, cellQueries;
    std::array<float, 4> origin, spacing;
    std::vector<Probe> probes;
  };
  DiffuseIrradianceField(VkPhysicalDevice, VkDevice, VkPipelineLayout,
                         VkPipelineCache,
                         DiffuseIrradianceOptions, uint32_t frameCount);
  ~DiffuseIrradianceField();
  DiffuseIrradianceField(const DiffuseIrradianceField &) = delete;
  DiffuseIrradianceField &operator=(const DiffuseIrradianceField &) = delete;
  // Prepare only the selected material family on first use. Provisional
  // callers may render without GI while driver compilation runs.
  // Only the submitting thread publishes handles and selects a material family.
  bool prepareMaterials(bool common, bool provisional);
  void bind(VkDescriptorSet lighting);
  // Host scheduling (invalidation, focus, budgets), shared with the other GPU backends.
  DiffuseProbeSchedule &schedule() { return schedule_; }
  const DiffuseProbeSchedule &schedule() const { return schedule_; }
  void invalidate(bool placement = false) { schedule_.invalidate(placement); }
  void invalidateGeometry() { schedule_.invalidateGeometry(); }
  // Allocate full records on first GI evaluation and bind only this retired
  // slot. Dependency bounds and comparisons
  // consume GPU records; the host supplies only a conservative object count.
  void prepare(uint32_t slot, VkDescriptorSet lighting, uint32_t objects);
  bool needsScene() const { return schedule_.needsScene(); }
  bool converging() const { return schedule_.converging(); }
  bool updatesDependencies() const { return schedule_.updatesDependencies(); }
  bool profiling() const { return schedule_.profiling(); }
  uint32_t probeCapacity() const { return schedule_.probeCapacity(); }
  uint64_t updateSerial() const { return schedule_.updateSerial(); }
  bool geometryAnimated() const { return schedule_.geometryAnimated(); }
  bool animationBudgetActive() const { return schedule_.animationBudgetActive(); }
  bool resetsPlacement() const { return schedule_.resetsPlacement(); }
  bool resetsConnectivity() const { return schedule_.resetsConnectivity(); }
  bool relightOnly() const { return schedule_.relightOnly(); }
  void record(VkCommandBuffer, std::span<const VkDescriptorSet>, uint32_t slot,
              VkQueryPool profilingQueries = VK_NULL_HANDLE,
              uint32_t scheduleQuery = 0, uint32_t updateBudget = 0);
  void submitted() { schedule_.submitted(); }

private:
  void recordPass(VkCommandBuffer, std::span<const VkDescriptorSet>, uint32_t slot,
                  VkQueryPool profilingQueries, uint32_t scheduleQuery,
                  uint32_t updateBudget);
public:
  void captureCellStatistics(VkCommandBuffer, uint32_t slot);
  Snapshot snapshot(uint32_t slot, bool includeProbes = true) const; // After this slot's fence; opt-in.
private:
  struct Buffer {
    VkBuffer handle{};
    VkDeviceMemory memory{};
    void *mapped{};
  };
  Buffer allocate(VkBufferUsageFlags, bool mapped = false,
                  VkDeviceSize bytes = 0);
  void allocateResources(uint32_t objects);
  void bindDependencies(VkDescriptorSet);
  void release(Buffer &);
  void destroy();
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkPipelineLayout layout_{};
  using PipelinePreparation = PreparedComputePipelines<4>;
  using Pipelines = PipelinePreparation::Handles;
  Pipelines createPipelines(bool common) const;
  VkPipelineCache cache_{};
  std::array<PipelinePreparation, 2> pipelines_;
  bool commonMaterials_{};
  Buffer placeholder_;
  Buffer field_;
  Buffer dependency_;
  Buffer transport_;
  VkDeviceSize transportBytes_{};
  struct Retired {
    Buffer buffer;
    uint32_t slots;
  };
  std::vector<Retired> retired_;
  VkDeviceSize dependencyBytes_{};
  uint32_t objectCapacity_{1}, dependencySlots_{}, resourceSlots_{};
  std::vector<Buffer> snapshots_;
  VkDeviceSize bytes_{};
  DiffuseProbeSchedule schedule_;
  // The schedule's validated options (with environment overrides applied).
  const DiffuseIrradianceOptions &options_;
  // Per slot: GPU time of the slot's last record() (two timestamps).
  VkQueryPool updateQueries_{};
  uint32_t updateTimed_{};
  // OVR_PROFILE_GI_SCHEDULE: per-dispatch stamps of the change schedule.
  VkQueryPool scheduleQueries_{};
  uint32_t scheduleTimed_{};
  uint32_t scheduleStamps_[8]{};
  int scheduleSlot_{-1};
  const char *scheduleNames_[8][24]{};
  double lastUpdateMs_{};
  float timestampPeriod_{};
};
} // namespace ovr::detail
