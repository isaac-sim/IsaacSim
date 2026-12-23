// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <limits>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <ovr/light.h>
#include <ovr/photometry.h>
#include <span>
#include <stdexcept>
#include <vector>

namespace ovr::detail {
// GPU layouts shared by the Vulkan and Metal implementations.
struct LightRecord {
  std::array<float, 4> positionRange{}, intensityType{}, directionOuter{},
      params{}, axisU{}, axisV{};
  // Shaping (src/shaders/cluster.h lightShaping): focus, focus tint;
  // photometric azimuth axis; rectangle cone cosines (outer, inner).
  std::array<float, 4> shapingFocus{0, 0, 0, 0}, shapingAxis{0, 0, 0, 0},
      shapingCone{-1, -1, 0, 0};
};
struct ClusterParams {
  std::array<float, 16> viewProjection{};
  std::array<float, 4> depthRow{}, slice{};
  std::array<uint32_t, 4> grid{}, counts{};
};
static_assert(sizeof(LightRecord) == 144 && sizeof(ClusterParams) == 128);
// Whether the backends reduce the camera depth to the farthest covered depth (visibleClusterDepth)
// to fit sun cascades and the scene-probe grid; OVR_SHADOW_VISIBLE_DEPTH=0 disables it.
inline bool visibleDepthEnabled() {
  static const bool enabled = [] {
    const char *value = std::getenv("OVR_SHADOW_VISIBLE_DEPTH");
    return !value || std::strcmp(value, "0") != 0;
  }();
  return enabled;
}
// The farthest covered camera depth a visible-depth reduction found, in cluster depth units
// (depthRow), for fitting sun cascades and the scene-probe grid to what the camera sees. bits: the
// reduction's word, the smallest covered reverse-Z raster depth as float bits (all ones: nothing
// covered); forwardInverse: the frame's forward-depth inverse view-projection (column-major).
// Negative: no constraint.
inline double visibleClusterDepth(uint32_t bits, const std::array<float, 16> &forwardInverse,
                                  const std::array<float, 4> &depthRow) {
  if (bits == 0xffffffffu) return -1;
  float z;
  std::memcpy(&z, &bits, sizeof(z));
  // The reduction read reverse-Z raster depth; the forward inverse expects the forward value.
  const double depth = 1.0 - double(z);
  double p[4];
  for (int r = 0; r < 4; ++r) p[r] = forwardInverse[8 + r] * depth + forwardInverse[12 + r];
  if (!(std::abs(p[3]) > 1e-30)) return -1;
  double linear = depthRow[3];
  for (int c = 0; c < 3; ++c) linear += depthRow[c] * (p[c] / p[3]);
  return std::isfinite(linear) && linear > 0 ? linear : -1;
}
struct LightRecords {
  std::vector<LightRecord> records;
  uint32_t directional{}, rectangles{};
  // Rectangles drawn to the camera (dome_background.frag).
  uint32_t cameraEmitters{};
};
// The largest multiplier a light's IES profile applies in any direction (1
// without a profile): a normalized downlight peaks at several times its mean.
inline float photometricPeak(const Light &light) {
  if (!light.photometry) return 1.f;
  float peak = 0;
  for (float v : light.photometry->samples()) peak = std::max(peak, v);
  return peak;
}
// OVR_LIGHT_CUTOFF when set, else `defaultCutoff` (the large-scene policy).
inline float lightCutoffFraction(float defaultCutoff) {
  const char *setting = std::getenv("OVR_LIGHT_CUTOFF");
  return setting && *setting ? std::strtof(setting, nullptr) : defaultCutoff;
}
// The irradiance the cutoff fraction is relative to in a scene without a directional light
// (OVR_LIGHT_CUTOFF_IRRADIANCE, in a distant light's intensity units: intensity x 2^exposure x
// color), else 0, which leaves such a scene unbounded. An interior lit by many local lights can
// then drop a sun its roof blocks, keeping the bounds the sun gave it.
inline float lightCutoffIrradiance() {
  const char *setting = std::getenv("OVR_LIGHT_CUTOFF_IRRADIANCE");
  const float value = setting && *setting ? std::strtof(setting, nullptr) : 0.f;
  return std::isfinite(value) && value > 0 ? value : 0.f;
}
// Energy cutoff (fraction > 0): bound each local light's influence where its
// irradiance in its brightest direction falls below `fraction` times the
// brightest directional irradiance, or lightCutoffIrradiance() without one. USD falloff is
// unbounded, so without it every local light reaches every cluster. Authored smaller ranges remain.
// `peak[i]` is record i's photometricPeak. `skip[i]` leaves a record as it is
// (lights the far field already split at their near range).
inline void boundLightRanges(std::vector<LightRecord> &records, std::span<const float> peak,
                             float fraction, std::span<const bool> skip = {}) {
  float sun = 0;
  for (const auto &record : records)
    if (record.intensityType[3] == 0)
      sun = std::max({sun, record.intensityType[0], record.intensityType[1],
                      record.intensityType[2]});
  if (!(sun > 0)) sun = lightCutoffIrradiance();
  if (!(std::isfinite(fraction) && fraction > 0 && sun > 0)) return;
  const float threshold = fraction * sun;
  for (size_t i = 0; i < records.size(); ++i) {
    auto &record = records[i];
    if (record.intensityType[3] == 0 || (i < skip.size() && skip[i])) continue;
    float power = std::max({record.intensityType[0], record.intensityType[1],
                            record.intensityType[2]}) *
                  std::max(record.params[2], record.params[3]) *
                  (i < peak.size() ? peak[i] : 1.f);
    if (record.intensityType[3] == float(LightType::Rectangle)) {
      const auto &u = record.axisU, &v = record.axisV;
      const float cross[3]{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
                           u[0] * v[1] - u[1] * v[0]};
      power *= 4.f * std::sqrt(cross[0] * cross[0] + cross[1] * cross[1] +
                               cross[2] * cross[2]) / 3.14159265f;
    }
    const float range = std::sqrt(power / threshold);
    if (std::isfinite(range))
      record.positionRange[3] = std::min(record.positionRange[3],
                                         std::max(range, record.params[1]));
  }
}
// defaultCutoff applies when OVR_LIGHT_CUTOFF is unset (large-scene policy).
// deferCutoff leaves every range unbounded for a caller that splits lights
// into near and far parts first (lighting/light_far_field.h) and bounds the
// rest afterwards with boundLightRanges.
inline LightRecords prepareLights(std::span<const Light> lights, float defaultCutoff = 0,
                                  bool deferCutoff = false) {
  if (lights.size() > 65535)
    throw std::invalid_argument("Too many lights (maximum 65535)");
  LightRecords result;
  result.records.reserve(lights.size());
  for (const auto &l : lights) {
    if (l.type != LightType::Directional && l.type != LightType::Point &&
        l.type != LightType::Spot && l.type != LightType::Rectangle)
      throw std::invalid_argument("Unknown light type");
    for (auto v : l.position)
      if (!std::isfinite(v))
        throw std::invalid_argument("Non-finite light position");
    for (auto v : l.intensity)
      if (!std::isfinite(v) || v < 0)
        throw std::invalid_argument("Invalid light intensity");
    double norm = 0;
    for (auto v : l.direction) {
      if (!std::isfinite(v))
        throw std::invalid_argument("Non-finite light direction");
      norm += double(v) * v;
    }
    if (norm < 1e-20)
      throw std::invalid_argument("Degenerate light direction");
    if (!std::isfinite(l.range) || l.range <= 0 || !std::isfinite(l.radius) ||
        l.radius <= 0)
      throw std::invalid_argument(
          "Light range and radius must be finite and positive");
    if (!std::isfinite(l.innerConeCos) || !std::isfinite(l.outerConeCos) ||
        l.outerConeCos < -1 || l.innerConeCos > 1 ||
        l.innerConeCos < l.outerConeCos)
      throw std::invalid_argument("Invalid light cone");
    for (auto v : l.axisU)
      if (!std::isfinite(v))
        throw std::invalid_argument("Non-finite light edge");
    for (auto v : l.axisV)
      if (!std::isfinite(v))
        throw std::invalid_argument("Non-finite light edge");
    if (!std::isfinite(l.diffuse) || l.diffuse < 0 ||
        !std::isfinite(l.specular) || l.specular < 0)
      throw std::invalid_argument("Invalid light lobe scale");
    if (l.type == LightType::Rectangle) {
      double cross[3]{
          double(l.axisU[1]) * l.axisV[2] - double(l.axisU[2]) * l.axisV[1],
          double(l.axisU[2]) * l.axisV[0] - double(l.axisU[0]) * l.axisV[2],
          double(l.axisU[0]) * l.axisV[1] - double(l.axisU[1]) * l.axisV[0]};
      double area = 0, parallel = 0;
      for (int c = 0; c < 3; ++c) {
        area += cross[c] * cross[c];
        parallel += cross[c] * l.direction[c];
      }
      if (area < 1e-20 || std::abs(parallel) / std::sqrt(area * norm) < .9999)
        throw std::invalid_argument("Rectangle needs non-collinear edges and a "
                                    "perpendicular emitting direction");
    }
    const float inv = float(1 / std::sqrt(norm));
    result.records.push_back(
        {{l.position[0], l.position[1], l.position[2], l.range},
         {l.intensity[0], l.intensity[1], l.intensity[2], float(l.type)},
         {l.direction[0] * inv, l.direction[1] * inv, l.direction[2] * inv,
          l.outerConeCos},
         {l.innerConeCos, l.radius, l.diffuse, l.specular},
         {l.axisU[0], l.axisU[1], l.axisU[2], l.castShadows ? -1.f : 0.f},
         {l.axisV[0], l.axisV[1], l.axisV[2], 0},
         {std::max(l.focus, 0.f), l.focusTint[0], l.focusTint[1], l.focusTint[2]},
         // w: camera-visible rectangle: renderer texture + 1, or -1 untextured.
         {l.photometricAxis[0], l.photometricAxis[1], l.photometricAxis[2],
          l.cameraVisible && l.type == LightType::Rectangle
              ? (l.cameraTexture >= 0 ? float(l.cameraTexture + 1) : -1.f) : 0.f},
         // z: emitted radiance over intensity (Light::cameraScale).
         {l.areaOuterConeCos, l.areaInnerConeCos, l.cameraScale, l.areaConePerPoint ? 1.f : 0.f}});
    // A black local light (a switched-off lamp: intensity 0, or no diffuse
    // and no specular) reaches nothing: give it a vanishing range so no
    // cluster lists it. lamp_hall_switch: 240 of 480 lamps animated to 0
    // kept their shadow flag, so the far field skipped them and every pixel
    // looped over all 240 (colour pass 4.1 -> 9.7 ms).
    if (l.type != LightType::Directional &&
        ((l.intensity[0] == 0 && l.intensity[1] == 0 && l.intensity[2] == 0) ||
         (l.diffuse == 0 && l.specular == 0)))
      result.records.back().positionRange[3] = 1e-6f;
    result.cameraEmitters += l.cameraVisible && l.type == LightType::Rectangle;
    result.directional += l.type == LightType::Directional;
    result.rectangles += l.type == LightType::Rectangle;
  }
  if (!deferCutoff) {
    std::vector<float> peaks(lights.size(), 1.f);
    for (size_t i = 0; i < lights.size(); ++i) peaks[i] = photometricPeak(lights[i]);
    boundLightRanges(result.records, peaks, lightCutoffFraction(defaultCutoff));
  }
  std::stable_partition(result.records.begin(), result.records.end(),
                        [](const auto &l) { return l.intensityType[3] == 0; });
  return result;
}
// lightsPerCell sizes the light index list (cells x lightsPerCell entries).
// A cell beyond that capacity evaluates every local light instead, so callers
// grow it from the observed assignment total (see clusters_groups.comp).
inline ClusterParams prepareClusters(const std::array<float, 16> &vp,
                                     const std::array<float, 16> &inverse,
                                     uint32_t width, uint32_t height,
                                     const LightRecords &lights,
                                     uint32_t lightsPerCell = 64) {
  ClusterParams p;
  for (auto v : vp)
    if (!std::isfinite(v))
      throw std::invalid_argument("Non-finite cluster camera");
  for (auto v : inverse)
    if (!std::isfinite(v))
      throw std::invalid_argument("Non-finite inverse cluster camera");
  p.viewProjection = vp;
  p.counts = {uint32_t(lights.records.size()), lights.directional, width,
              height};
  if (!width || !height)
    throw std::invalid_argument("Cluster viewport is empty");
  // Keep the cell count bounded (the 64-per-cell list stays below 64 MiB even
  // at very large resolutions); lightsPerCell then scales only the list.
  uint32_t tile = 32;
  do {
    p.grid = {(width - 1) / tile + 1, (height - 1) / tile + 1, 24, 64};
    tile *= 2;
  } while (uint64_t(p.grid[0]) * p.grid[1] * p.grid[2] * p.grid[3] >
           16 * 1024 * 1024);
  p.grid[3] = std::max(lightsPerCell, 1u);
  double norm = 0;
  for (int c = 0; c < 3; ++c)
    norm += double(vp[c * 4 + 3]) * vp[c * 4 + 3];
  const bool perspective = norm > 1e-16;
  const int row = perspective ? 3 : 2;
  norm = 0;
  for (int c = 0; c < 3; ++c)
    norm += double(vp[c * 4 + row]) * vp[c * 4 + row];
  if (!std::isfinite(norm) || norm < 1e-30)
    throw std::invalid_argument("Degenerate cluster camera");
  for (int c = 0; c < 4; ++c)
    p.depthRow[c] = float(vp[c * 4 + row] / std::sqrt(norm));
  auto depth = [&](double z, bool allowInfinite) {
    double w = inverse[11] * z + inverse[15], d = p.depthRow[3];
    if (!std::isfinite(w) || std::abs(w) < 1e-20) {
      // A far/near ratio beyond float precision (luxtest: 0.001 to 1e6)
      // rounds the projection to an infinite far plane.
      if (allowInfinite && perspective)
        return std::numeric_limits<double>::infinity();
      throw std::invalid_argument("Cluster camera requires finite clip planes");
    }
    for (int c = 0; c < 3; ++c)
      d += p.depthRow[c] * (inverse[8 + c] * z + inverse[12 + c]) / w;
    return d;
  };
  double near = depth(0, false), far = depth(1, true);
  // Slices are logarithmic: give a float-degenerate (infinite) far plane a
  // finite range. Pixels beyond it clamp into the last slice, which stays
  // conservative. Finite far planes are kept: shadow cascades read them.
  if (perspective && near > 0 && !std::isfinite(far))
    far = near * 1e7;
  if (!std::isfinite(near) || !std::isfinite(far) || far <= near ||
      (perspective && near <= 0))
    throw std::invalid_argument(
        "Cluster camera requires increasing finite depth");
  // Spend the depth slices where local lights can reach. Only the slice
  // scale changes: near/far stay the camera range that shadow cascades read.
  // A pixel beyond every light's reach clamps into the last slice, whose
  // lights then fail their own range test, so membership stays conservative.
  // Directional lights are evaluated outside the clusters.
  double sliceFar = far;
  if (lights.records.size() > lights.directional) {
    double reach = near;
    for (size_t i = lights.directional; i < lights.records.size(); ++i) {
      const auto &l = lights.records[i];
      const double d = double(p.depthRow[0]) * l.positionRange[0] +
                       double(p.depthRow[1]) * l.positionRange[1] +
                       double(p.depthRow[2]) * l.positionRange[2] + p.depthRow[3];
      reach = std::max(reach, d + double(l.positionRange[3]));
    }
    // Keep a nondegenerate range when every light sits next to the camera.
    if (std::isfinite(reach))
      sliceFar = std::min(far, std::max(reach * 1.01, perspective ? near * 2 : near + 1e-3));
  }
  p.slice = {float(near), float(far),
             float(perspective ? 24 / std::log(sliceFar / near) : 24 / (sliceFar - near)),
             perspective ? 1.f : 0.f};
  for (auto v : p.slice)
    if (!std::isfinite(v))
      throw std::invalid_argument("Invalid cluster depth range");
  return p;
}
} // namespace ovr::detail
