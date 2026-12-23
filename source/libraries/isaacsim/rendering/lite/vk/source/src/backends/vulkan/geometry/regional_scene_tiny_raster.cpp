// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_scene.h"
#include <cstdio>
#include <stdexcept>

namespace ovr::detail {
bool RegionalScene::prepareTinyRaster(unsigned index, VkDescriptorBufferInfo source,
    uint32_t vertexCount, uint32_t positionStrideWords, uint32_t width, uint32_t height) {
  auto& s = slots_.at(index);
  s.tinyPrepared = s.tinyRecorded = false;
  if (!profileTinyRaster_ || tinyRasterUnavailable_ || !s.active) return false;
  try {
    if (!tinyRaster_)
      tinyRaster_ = std::make_unique<RegionalTinyRaster>(physical_, device_, allocate_);
    if (s.tinyRevision != s.revision || s.tinyClassified != s.classified) {
      s.tinyBins.clear();
      s.tinyBins.reserve(s.batches.size());
      for (size_t i = 0; i < s.batches.size(); ++i) {
        const auto& b = s.batches[i];
        const uint32_t flags = (b.cull ? RegionalTriangleProfile::CullBack : 0u) |
            (b.clockwise ? RegionalTriangleProfile::Clockwise : 0u) |
            (b.needsCoverage ? RegionalTriangleProfile::NeedsCoverage : 0u);
        s.tinyBins.push_back({s.slices.at(i), flags});
      }
      s.tinyRevision = s.revision;
      s.tinyClassified = s.classified;
    }
    s.tinyPrepared = tinyRaster_->prepare(index,
        {residency_.arena(), source, s.diagnosticInstances, s.drawRequests.buffer,
         s.control.buffer, s.specifications.buffer, s.commands.buffer, s.counts.buffer},
        s.draw, s.tinyBins, vertexCount, positionStrideWords, width, height);
  } catch (const ComputeProgram::Unavailable&) {
    tinyRasterUnavailable_ = true;
  } catch (const std::bad_alloc&) {
    tinyRasterUnavailable_ = true;
  }
  return s.tinyPrepared;
}

void RegionalScene::recordTinyRaster(VkCommandBuffer cmd, unsigned index,
    const RegionalWork::Camera& camera, uint64_t serial) {
  auto& s = slots_.at(index);
  if (!s.active || !s.tinyPrepared || serial < firstTinyRasterSerial_) return;
  if (!s.finalized || s.tinyRecorded)
    throw std::logic_error("Regional tiny raster must follow final raster work once");
  tinyRaster_->record(cmd, index, camera);
  s.tinyRecorded = true;
  s.tinySerial = serial;
}

void RegionalScene::reportTinyRaster(unsigned index, uint64_t serial) const {
  const auto& s = slots_.at(index);
  if (!s.active || !s.tinyRecorded || s.tinySerial != serial) return;
  const auto result = tinyRaster_->result(index);
  static constexpr std::array counterNames{
      "selected-clusters", "selected-triangles", "compute-clusters", "compute-triangles",
      "hardware-clusters", "ambiguous-clusters", "invalid-inputs", "queue-overflow",
      "pixel-writes", "reference-pixels", "hybrid-pixels", "clear-mask-mismatch",
      "depth-mismatch", "depth-bit-mismatch", "max-abs-depth-bits", "max-depth-ulp",
      "invalid-bins"};
  static constexpr std::array timingNames{
      "hardware-reference", "hybrid-total", "routing", "commands", "resolve",
      "remaining-hardware", "comparison"};
  static_assert(counterNames.size() == RegionalTinyRaster::CounterCount);
  static_assert(timingNames.size() == RegionalTinyRaster::TimingCount);
  std::fprintf(stderr, "OVRREGIONALTINY serial=%llu sampled=1 samples=1 "
      "coverage=unevaluated private-depth=1 valid=%u timing-valid=%u reference-first=%u max-abs-depth=%.9g",
      static_cast<unsigned long long>(serial), unsigned(result.valid),
      unsigned(result.timingValid), unsigned(result.referenceFirst), double(result.maxAbsDepth));
  for (size_t i = 0; i < counterNames.size(); ++i)
    std::fprintf(stderr, " %s=%llu", counterNames[i],
        static_cast<unsigned long long>(result.counters[i]));
  for (size_t i = 0; i < timingNames.size(); ++i)
    std::fprintf(stderr, " %s-ms=%.6f", timingNames[i], result.milliseconds[i]);
  std::fputc('\n', stderr);
}
} // namespace ovr::detail
