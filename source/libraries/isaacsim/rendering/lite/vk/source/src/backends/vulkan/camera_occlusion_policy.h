// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "camera_work.h"
#include <cstdint>
#include <limits>

namespace ovr::detail {
enum class CameraOcclusionAdmission {
  Admit,
  InvalidExtent,
  UnsupportedSamples,
  TooFewCandidates,
  NoEligibleSeeds,
  TooLittleGeometry,
  ViewportWorkOverflow,
  TooLittleWorkPerPixel,
};

// Conservative admission for optional current-frame depth preparation. These
// are source-work floors, not a prediction of visible geometry or GPU savings:
// at least one 64-record workgroup, four million source triangles, and four
// source triangles per sample-pixel. Small scenes retain ordinary culling.
inline constexpr uint64_t cameraOcclusionMinimumRecords = 64;
inline constexpr uint64_t cameraOcclusionMinimumIndices = 12'000'000;
inline constexpr uint64_t cameraOcclusionIndicesPerSamplePixel = 12;

inline CameraOcclusionAdmission cameraOcclusionAdmission(
    const CameraWork::WorkEstimate& work, uint32_t width, uint32_t height,
    uint32_t samples) {
  using Decision = CameraOcclusionAdmission;
  if (!width || !height) return Decision::InvalidExtent;
  if (samples != 1 && samples != 4) return Decision::UnsupportedSamples;
  if (work.candidateRecords < cameraOcclusionMinimumRecords)
    return Decision::TooFewCandidates;
  // The 4x seed raster omits uncertain coverage. 1x can use its matching
  // material coverage program, so a cutout-only scene is not excluded there.
  const auto seedIndices = samples == 4 ? work.opaqueSeedIndices : work.seedIndices;
  const auto seedRecords = samples == 4 ? work.opaqueSeedRecords : work.seedRecords;
  if (!seedIndices || !seedRecords) return Decision::NoEligibleSeeds;
  if (work.candidateIndices < cameraOcclusionMinimumIndices)
    return Decision::TooLittleGeometry;
  // Two uint32 dimensions multiply exactly in uint64. Saturate the remaining
  // product and fail closed on overflow, even if the source count saturated.
  const uint64_t pixels = uint64_t(width) * height;
  const uint64_t scale = cameraOcclusionIndicesPerSamplePixel * samples;
  constexpr auto maximum = std::numeric_limits<uint64_t>::max();
  const bool overflow = pixels > maximum / scale;
  const uint64_t requiredIndices = overflow ? maximum : pixels * scale;
  if (overflow) return Decision::ViewportWorkOverflow;
  return work.candidateIndices >= requiredIndices
      ? Decision::Admit : Decision::TooLittleWorkPerPixel;
}

inline const char* cameraOcclusionAdmissionName(CameraOcclusionAdmission decision) {
  switch (decision) {
  case CameraOcclusionAdmission::Admit: return "admit";
  case CameraOcclusionAdmission::InvalidExtent: return "invalid-extent";
  case CameraOcclusionAdmission::UnsupportedSamples: return "unsupported-samples";
  case CameraOcclusionAdmission::TooFewCandidates: return "few-candidates";
  case CameraOcclusionAdmission::NoEligibleSeeds: return "no-seeds";
  case CameraOcclusionAdmission::TooLittleGeometry: return "small-geometry";
  case CameraOcclusionAdmission::ViewportWorkOverflow: return "viewport-overflow";
  case CameraOcclusionAdmission::TooLittleWorkPerPixel: return "small-work-per-pixel";
  }
  return "unknown";
}
} // namespace ovr::detail
