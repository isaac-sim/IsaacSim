// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "diffuse_probe_schedule.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

namespace ovr::detail {
DiffuseIrradianceOptions sceneProbeOptions(const IndirectLightingOptions &lighting,
                                           RasterPreset preset) {
  if (!usesSceneProbes(lighting.mode))
    throw std::invalid_argument("Scene probe options require a scene-probe indirect lighting mode");
  DiffuseIrradianceOptions gi;
  gi.axis = lighting.probeAxis;
  gi.probesPerFrame = lighting.probeUpdates;
  // Reuse prepared surface connections for two additional finite transport
  // orders. Camera shading reads the same field; unchanged scenes schedule no
  // extra source evaluation, and no frame-to-frame radiance feedback is used.
  gi.lightBounces = 3;
  // OVR_GI_BOUNCES=1..3 overrides the transport orders (experiments).
  if (const char *bounces = std::getenv("OVR_GI_BOUNCES")) {
    if (bounces[0] < '1' || bounces[0] > '3' || bounces[1])
      throw std::invalid_argument("OVR_GI_BOUNCES must be 1..3");
    gi.lightBounces = uint32_t(bounces[0] - '0');
  }
  gi.connectivity = lighting.mode == IndirectLightingMode::SceneProbesFast
                        ? DiffuseConnectivity::FilteredMeshWitness
                        : DiffuseConnectivity::CellCandidates;
  gi.visibilityPreparation = lighting.mode == IndirectLightingMode::SceneProbes;
  // Bound the costly secondary light-visibility work in the Fast preset.
  // Quality retains exhaustive source evaluation. Primary/sky rays, probe
  // dependencies and direct material lighting keep their existing policies.
  gi.sourceLightSamples = resolveRasterPreset(preset) == RasterPreset::Fast ? 2u : 0u;
  return gi;
}

namespace diffuse_layout {
uint64_t fieldBytes(uint32_t axis) {
  return headerBytes + uint64_t(axis) * axis * axis * sizeof(Probe);
}
uint64_t dependencyScratchOffset(uint32_t axis, uint32_t objects) {
  return (5ull + uint64_t(axis) * axis * axis * 1026 + uint64_t(objects) * 20) * 16;
}
uint64_t cellOffset(uint32_t axis, uint32_t objects, bool staged) {
  return dependencyScratchOffset(axis, objects) +
         (staged ? (4ull + uint64_t(axis) * axis * axis * 288) * 16 : 0);
}
uint64_t rayQueueOffset(uint32_t axis, uint32_t objects) {
  return dependencyScratchOffset(axis, objects) + (1ull + uint64_t(axis) * axis * axis * 256) * 16;
}
uint64_t changeTreeOffset(uint32_t axis, uint32_t objects, bool staged, uint32_t cellCapacity) {
  return cellOffset(axis, objects, staged) +
         (cellCapacity ? (1ull + uint64_t(axis - 1) * (axis - 1) * (axis - 1) *
                                     (1ull + (uint64_t(cellCapacity) * 2 - 1) * 2)) *
                             16
                       : 0);
}
uint64_t dependencyBytes(uint32_t axis, uint32_t objects, bool staged, uint32_t cellCapacity) {
  return changeTreeOffset(axis, objects, staged, cellCapacity) +
         (std::bit_ceil(uint64_t(objects)) * 4 - 1) * 16 + lightChangeBytes;
}
std::array<uint32_t, 20> dependencyHeader(uint32_t axis, uint32_t objects, bool staged,
                                          uint32_t cellCapacity) {
  const uint32_t probes = axis * axis * axis;
  const uint32_t previous = 5 + probes * 1026;
  return {objects,
          probes,
          previous,
          previous + objects * 15,
          5,
          5 + probes,
          5 + probes * 2,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          0,
          uint32_t(changeTreeOffset(axis, objects, staged, cellCapacity) / 16)};
}
} // namespace diffuse_layout

DiffuseProbeSchedule::DiffuseProbeSchedule(DiffuseIrradianceOptions options) : options_(options) {
  // OVR_GI_CELL_CANDIDATES: objects listed per connectivity cell (power of
  // two, 1..128). A cell with more falls back to a whole-scene ray (H29).
  if (const char *candidates = std::getenv("OVR_GI_CELL_CANDIDATES")) {
    const unsigned long value = std::strtoul(candidates, nullptr, 10);
    if (value && value <= 128 && !(value & (value - 1)))
      options_.candidatesPerCell = uint32_t(value);
  }
  if (const char *samples = std::getenv("OVR_DIFFUSE_SOURCE_LIGHT_SAMPLES")) {
    if (samples[0] < '0' || samples[0] > '4' || samples[1] != '\0')
      throw std::invalid_argument("OVR_DIFFUSE_SOURCE_LIGHT_SAMPLES must be 0..4");
    options_.sourceLightSamples = uint32_t(samples[0] - '0');
  }
  if (options_.axis < 4 || options_.axis > 32 || !options_.probesPerFrame ||
      options_.probesPerFrame > options_.axis * options_.axis * options_.axis ||
      options_.sourceLightSamples > 4 || options_.lightBounces < 1 || options_.lightBounces > 3 ||
      uint32_t(options_.connectivity) > uint32_t(DiffuseConnectivity::FilteredMeshWitness) ||
      !options_.candidatesPerCell || options_.candidatesPerCell > 128 ||
      (options_.candidatesPerCell & (options_.candidatesPerCell - 1)))
    throw std::invalid_argument("Diffuse irradiance requires axis 4..32 and a "
                                "bounded positive probe budget and valid connectivity mode");
  if (options_.receiverCache && options_.connectivity != DiffuseConnectivity::TriangleWitness)
    throw std::invalid_argument(
        "Mesh and scene connectivity currently require uncached diffuse gathers");
  // After a lighting, material or geometry change, the configured per-frame
  // budget would serve stale bounce light for up to axis^3 * 4 / budget
  // frames (a hidden light kept lighting the room). While invalidated work
  // is pending, schedule up to the whole grid per frame instead, so a change
  // is replaced after one frame and refined over the next three. Geometry
  // edits still update only the probes whose retained rays cross the change.
  // OVR_GI_CATCH_UP=0 restores the configured budget; N sets the limit.
  catchUpBudget_ = probeCapacity();
  if (const char *catchUp = std::getenv("OVR_GI_CATCH_UP")) {
    char *end = nullptr;
    const unsigned long value = std::strtoul(catchUp, &end, 10);
    if (!*catchUp || *end || value > catchUpBudget_)
      throw std::invalid_argument("OVR_GI_CATCH_UP must be 0..axis^3");
    catchUpBudget_ = uint32_t(value);
  }
  if (const char *focus = std::getenv("OVR_GI_FOCUS")) {
    if (std::strcmp(focus, "0") && std::strcmp(focus, "1"))
      throw std::invalid_argument("OVR_GI_FOCUS must be 0 or 1");
    focusEnabled_ = !std::strcmp(focus, "1");
  }
  // Complete a changed probe's four captures within the frame. Fast
  // connectivity needs it for every change: probes near moving geometry are
  // invalidated every frame (guide H21). Scene probes need it after a
  // lighting change: luxtest's animated lights left 0.2-3.2% of pixels behind
  // fresh renders (rect frame 25 3.2%) with one pass and 0% with four, at no
  // measurable cost (moore-lane 26.5 vs 27.1 ms). A camera-driven re-placement
  // of the focus grid keeps one pass: four raised dsx-interior's p95 from 435
  // to 525 ms and did not settle occlusion_reveal. OVR_GI_CATCH_UP_PASSES=N
  // forces N passes for every change.
  catchUpPasses_ = 4;
  relightPassesOnly_ = options_.connectivity != DiffuseConnectivity::FilteredMeshWitness;
  if (const char *passes = std::getenv("OVR_GI_CATCH_UP_PASSES")) {
    relightPassesOnly_ = false;
    if (passes[0] < '1' || passes[0] > '4' || passes[1])
      throw std::invalid_argument("OVR_GI_CATCH_UP_PASSES must be 1..4");
    catchUpPasses_ = uint32_t(passes[0] - '0');
  }
  const char *profile = std::getenv("OVR_PROFILE_DIFFUSE_GI");
  if (profile && std::strcmp(profile, "0") && std::strcmp(profile, "1"))
    throw std::invalid_argument("OVR_PROFILE_DIFFUSE_GI must be 0 or 1");
  profile_ = profile && !std::strcmp(profile, "1");
}
// A light edit used to reset every retained probe ray: Moore Lane's moving
// sun re-traced 4096 x 64 primary rays against 143M triangles each frame
// (97 ms). Hits do not depend on lighting; keep them and the cell candidates,
// and re-evaluate only the radiance at those hits.
void DiffuseProbeSchedule::relight(bool gentle) {
  static const bool enabled = [] {
    const char *value = std::getenv("OVR_GI_RELIGHT");
    return !value || std::strcmp(value, "0") != 0;
  }();
  // Opt-in (OVR_GI_GENTLE_RELIGHT=1): Moore Lane p95 117 -> 89 ms but mean
  // 67 -> 74 ms, the spread refresh paying per-frame update costs longer.
  static const bool spread = [] {
    const char *value = std::getenv("OVR_GI_GENTLE_RELIGHT");
    return value && std::strcmp(value, "1") == 0;
  }();
  // A first non-gentle invalidation in this frame cancels a pending spread.
  gentle_ = spread && gentle && (!dirty_ || gentle_);
  spreadRefinement_ = false;
  dirty_ = true;
  hitsDirty_ |= !enabled;
}
void DiffuseProbeSchedule::lightsChanged(uint32_t count, std::span<const uint32_t> changed,
                                         bool all) {
  lightChanged_.resize(diffuse_layout::lightChangeCapacity, 0);
  // The update that consumes this marks; beginPass advances updates_ first.
  const uint32_t serial = uint32_t((updates_ + 1) & 0x7fff);
  if (all)
    std::fill(lightChanged_.begin(), lightChanged_.end(), serial);
  else
    for (uint32_t index : changed)
      if (index < diffuse_layout::lightChangeCapacity) lightChanged_[index] = serial;
  (void)count;
  lightUpload_ = true;
}
void DiffuseProbeSchedule::invalidate(bool placement) {
  if (!placement) spreadRefinement_ = false;
  dirty_ = true;
  hitsDirty_ = true;
  gentle_ = false;
  placement_ |= placement;
  geometryDirty_ |= placement;
}
// The grid was fitted to the whole scene. Moore Lane's kitchen sits inside a
// site three kilometres across: 16 probes per axis put the whole house inside
// one ~200 m cell, every probe behind a wall, and the connectivity mask then
// (correctly) rejected them all, so GI returned nothing and the frame got
// darker than without it. Clip the scene bounds to a box around the cameras
// sized by the farthest visible depth (visible_depth.cpp). Hysteresis: grow
// when a view's box leaves the placement (to the union of the views seen
// since it, so alternating views share one volume) and shrink only when the
// views seen over several frames fit a third of it. OVR_GI_FOCUS=0 disables.
namespace {
// OVR_GI_AMORTIZE_ANIMATION=1 (opt-in): while lighting changes on consecutive
// frames, keep the amortized budget and a single update pass.
bool amortizeAnimation() {
  static const bool enabled = [] {
    const char *value = std::getenv("OVR_GI_AMORTIZE_ANIMATION");
    return value && std::strcmp(value, "1") == 0;
  }();
  return enabled;
}
// OVR_GI_ANIMATION_BUDGET_MS (default 1.5; 0 disables): GPU time for the
// field update past which geometry changing on consecutive frames switches
// the field to a fixed budget. Moving geometry re-invalidates the same probes
// every frame (Pyramid: all 1,280, ~3 ms of recapture per frame, each
// superseded by the next), so once an update takes longer than this, updates
// run on a fixed per-frame probe budget (DDGI-style: round-robin over the
// pending probes, scaled toward OVR_GI_ANIMATION_TARGET_MS) and the grid
// placement holds instead of following the moving bounds. Both end in the
// first frame without a geometry change, which catches up completely. Cheap
// motion (the harness's temporal fixtures: instancer_animated updates in
// 0.8-1.2 ms) never engages it, so their sequences keep matching fresh renders.
double animationBudgetMs() {
  static const double budget = [] {
    const char *value = std::getenv("OVR_GI_ANIMATION_BUDGET_MS");
    return value && *value ? std::strtod(value, nullptr) : 1.5;
  }();
  return budget;
}
// OVR_GI_ANIMATION_TARGET_MS (default 1.0, at most the budget): the update
// time the probe budget is scaled toward once engaged. Below the engagement
// threshold so that schedule savings shorten frames rather than buy more
// probes per frame (Pyramid holds the 64-probe floor at ~1.3 ms).
double animationTargetMs() {
  static const double target = [] {
    const char *value = std::getenv("OVR_GI_ANIMATION_TARGET_MS");
    return value && *value ? std::strtod(value, nullptr) : 1.0;
  }();
  return std::min(target, animationBudgetMs());
}
} // namespace
bool DiffuseProbeSchedule::focus(const std::array<float, 3> &eye, double visibleFar,
                                 const std::array<float, 3> &worldLo,
                                 const std::array<float, 3> &worldHi, bool sharedViews) {
  if (!focusEnabled_) return false;
  if (!(visibleFar > 0) || !std::isfinite(visibleFar)) {
    // No visible depth yet (or an all-sky view): give up waiting after a few
    // frames and keep the whole-scene grid.
    if (++focusWaits_ >= 8) focusDecided_ = true;
    return false;
  }
  focusDecided_ = true;
  for (int c = 0; c < 3; ++c)
    if (!std::isfinite(eye[c]) || !std::isfinite(worldLo[c]) || !std::isfinite(worldHi[c]) ||
        worldLo[c] > worldHi[c])
      return false;
  // A visible depth along the view axis reaches farther at the frustum corners.
  // One camera: the box is a function of the current view alone, snapped so
  // that small motions keep it (the reach rounds up to a power of two, the
  // centre to half-reach steps; the box covers eye +- reach from any point of
  // its step). A sequence then places the grid where a fresh render of the
  // same view would; growing a union over the views seen made a dolly's
  // sequence diverge from fresh renders (lod_dolly 5.8% -> 16.8%, guide H22).
  const float reach = float(visibleFar * 1.5);
  // The placement uses the previous frame's visible depth, so a frame whose
  // far depth crosses a rounding boundary is placed one frame late and a
  // sequence differs from a fresh render (occlusion_reveal 0.44%, F8). Where
  // the scene is small against the view (extent <= 8x the power-of-two
  // reach), round to powers of four: fewer boundaries, and the box clamps to
  // the scene anyway (occlusion_reveal 0.000%, Lit realtime 79 -> 80 pass).
  // Large sites keep powers of two: four everywhere cost dsx-interior 0.135
  // -> 0.168 RMSE and dsx-overview 0.244 -> 0.372. OVR_GI_FOCUS_SNAP=2 or 4
  // forces one base; OVR_GI_FOCUS_COARSE_RATIO sets the extent ratio.
  const float clampedReach = std::max(reach, 1e-6f);
  const float snapped2 = std::exp2(std::ceil(std::log2(clampedReach)));
  static const float forcedBase = [] {
    const char *value = std::getenv("OVR_GI_FOCUS_SNAP");
    const float base = value ? std::strtof(value, nullptr) : 0.f;
    return base == 2.f || base == 4.f ? base : 0.f;
  }();
  static const float coarseRatio = [] {
    const char *value = std::getenv("OVR_GI_FOCUS_COARSE_RATIO");
    return value ? std::strtof(value, nullptr) : 8.f;
  }();
  const float extent =
      std::max({worldHi[0] - worldLo[0], worldHi[1] - worldLo[1], worldHi[2] - worldLo[2]});
  const bool coarse =
      forcedBase ? forcedBase == 4.f : std::isfinite(extent) && extent <= coarseRatio * snapped2;
  float snapped =
      coarse ? std::pow(4.f, std::ceil(std::log(clampedReach) / std::log(4.f))) : snapped2;
  // P4: on large sites the far depth wanders across a power of two as the
  // camera sweeps, and every flip re-placed the whole grid (dsx-interior: all
  // ten placements were 32 <-> 64 <-> 128 flips, each a full field, receiver
  // and shadow rebuild that set the p95). Keep the current reach when the new
  // one is one power of two smaller; growth still re-places at once. Only
  // the power-of-two branch: small scenes (the fixtures) stay a function of
  // the current view, so sequences keep matching fresh renders there.
  // OVR_GI_FOCUS_HYSTERESIS=0 disables it.
  static const bool hysteresis = [] {
    const char *value = std::getenv("OVR_GI_FOCUS_HYSTERESIS");
    return !value || std::strcmp(value, "0") != 0;
  }();
  // A larger drop shrinks one power of two per placement: the remaining
  // swings (128 -> 32 -> 64 -> 128 on dsx-interior) then skip the regrowth.
  if (hysteresis && !coarse && !sharedViews && focusBox_[3] != 0 && focusSnapped_ > snapped)
    snapped = snapped * 2 >= focusSnapped_ ? focusSnapped_ : focusSnapped_ * .5f;
  const float step = snapped * .5f;
  std::array<float, 6> desired;
  for (int c = 0; c < 3; ++c) {
    const float centre = sharedViews ? eye[c] : std::round(eye[c] / step) * step;
    const float half = sharedViews ? reach : snapped * 1.25f;
    desired[c] = std::max(centre - half, worldLo[c]);
    desired[c + 3] = std::min(centre + half, worldHi[c]);
    if (desired[c] > desired[c + 3])
      return false; // Camera outside the scene's reach: keep the placement.
  }
  if (!sharedViews) {
    // Optionally focus only where the scene dwarfs the view (Moore Lane:
    // ~75x). Gating at 8x keeps lod_dolly's dolly from re-placing the grid
    // every frame (temporal 13.6% -> 5.8%, failing either way) but costs the
    // finer fixture grids: Lit realtime 67 -> 66, fast GI 63 -> 56 (H22).
    const float world =
        std::max({worldHi[0] - worldLo[0], worldHi[1] - worldLo[1], worldHi[2] - worldLo[2]});
    // OVR_GI_FOCUS_RATIO: the scene-to-view ratio below which the grid fits
    // the scene (default 0: always focus; fast GI needs the finer grid of
    // small scenes, 69 against 67 / 87 with a 16x gate).
    static const float ratio = [] {
      const char *value = std::getenv("OVR_GI_FOCUS_RATIO");
      return value ? std::strtof(value, nullptr) : 0.0f;
    }();
    if (world <= ratio * 2.5f * snapped) {
      if (focusBox_[3] == 0) return false;
      focusBox_ = {};
      focusSnapped_ = 0;
      invalidate(true);
      return true;
    }
    bool same = focusBox_[3] != 0;
    for (int c = 0; c < 3 && same; ++c)
      same = focusBox_[c] == desired[c] && focusBox_[c + 4] == desired[c + 3];
    if (same) return false;
    // Expensive continuous motion (animationBudgetMs()): the placement is
    // the camera's; moving geometry only re-places it when it leaves the
    // grid, which then grows by a sixteenth of its extent per side so the
    // next nudges stay inside. The first frame at rest places it exactly.
    bool held = false;
    if (animationBudget_ && geometryStreak_ > 0 && focusBox_[3] != 0 && snapped == focusSnapped_) {
      held = true;
      for (int c = 0; c < 3 && held; ++c)
        held = desired[c] >= focusBox_[c] && desired[c + 3] <= focusBox_[c + 4];
      if (held) return false;
      float longest = 0;
      for (int c = 0; c < 3; ++c) longest = std::max(longest, desired[c + 3] - desired[c]);
      for (int c = 0; c < 3; ++c) {
        desired[c] -= longest / 16;
        desired[c + 3] += longest / 16;
      }
    }
    const bool grownForMotion =
        animationBudget_ && geometryStreak_ > 0 && focusBox_[3] != 0 && snapped == focusSnapped_;
    // OVR_GI_FOCUS_LOG=1: one line per placement (P4 diagnosis).
    static const bool focusLog = std::getenv("OVR_GI_FOCUS_LOG") != nullptr;
    if (focusLog)
      std::fprintf(stderr,
                   "OVRGIFOCUS reach=%.6g snapped=%.6g coarse=%d old=%.6g,%.6g,%.6g,%.6g,%.6g,%.6g "
                   "new=%.6g,%.6g,%.6g,%.6g,%.6g,%.6g\n",
                   reach, snapped, int(coarse), focusBox_[0], focusBox_[1], focusBox_[2],
                   focusBox_[4], focusBox_[5], focusBox_[6], desired[0], desired[1], desired[2],
                   desired[3], desired[4], desired[5]);
    for (int c = 0; c < 3; ++c) {
      focusBox_[c] = desired[c];
      focusBox_[c + 4] = desired[c + 3];
    }
    // 3: the GPU fit uses the grown box as is (diffusePlaceGrid), not
    // clipped back to this frame's exact bounds.
    focusBox_[3] = 1;
    focusBox_[7] = grownForMotion ? 3.f : 1.f;
    focusSnapped_ = snapped;
    focusSeen_ = desired;
    focusFrames_ = 0;
    invalidate(true);
    // P4: on large sites the three refinement captures after the replacing
    // one run at a quarter of the grid per frame (OVR_GI_SPREAD_REFINEMENT=0:
    // whole grid). dsx-interior paid ~80 ms in each of them.
    static const bool spread = [] {
      const char *value = std::getenv("OVR_GI_SPREAD_REFINEMENT");
      return !value || std::strcmp(value, "0") != 0;
    }();
    spreadRefinement_ = spread && !coarse;
    return true;
  }
  auto longest = [](const std::array<float, 6> &b) {
    return std::max({b[3] - b[0], b[4] - b[1], b[5] - b[2]});
  };
  auto contains = [](const std::array<float, 8> &outer, const std::array<float, 6> &inner) {
    for (int c = 0; c < 3; ++c)
      if (inner[c] < outer[c] || inner[c + 3] > outer[c + 4]) return false;
    return true;
  };
  auto place = [&](const std::array<float, 6> &region) {
    // Margin for camera motion, still within the scene.
    for (int c = 0; c < 3; ++c) {
      const float centre = (region[c] + region[c + 3]) * .5f;
      const float half = (region[c + 3] - region[c]) * .5f * 1.25f;
      focusBox_[c] = std::max(centre - half, worldLo[c]);
      focusBox_[c + 4] = std::min(centre + half, worldHi[c]);
    }
    focusBox_[3] = focusBox_[7] = 1;
    focusSeen_ = desired;
    focusFrames_ = 0;
    invalidate(true);
    return true;
  };
  if (focusBox_[3] == 0) return place(desired);
  for (int c = 0; c < 3; ++c) {
    focusSeen_[c] = std::min(focusSeen_[c], desired[c]);
    focusSeen_[c + 3] = std::max(focusSeen_[c + 3], desired[c + 3]);
  }
  ++focusFrames_;
  if (!contains(focusBox_, desired)) return place(focusSeen_);
  const std::array<float, 6> current{focusBox_[0], focusBox_[1], focusBox_[2],
                                     focusBox_[4], focusBox_[5], focusBox_[6]};
  if (focusFrames_ >= 16 && longest(focusSeen_) * 3 < longest(current)) return place(focusSeen_);
  return false;
}
void DiffuseProbeSchedule::topology(std::span<const Draw> draws) {
  bool changed = draws_.size() != draws.size();
  draws_.resize(draws.size());
  for (size_t i = 0; i < draws.size(); ++i) {
    const auto &draw = draws[i];
    const std::array<uint32_t, 6> record{draw.firstIndex,
                                         draw.indexCount,
                                         draw.firstInstance,
                                         draw.instanceCount,
                                         uint32_t(draw.cullBackFaces),
                                         uint32_t(draw.frontFaceClockwise)};
    changed |= draws_[i] != record;
    draws_[i] = record;
  }
  if (changed) invalidate(true); // Cached primitive addresses belong to this topology.
}
// While catching up, run up to catchUpPasses_ complete updates in the frame,
// each after the host-side state change a submitted frame would make, so the
// later passes continue the captures instead of restarting them; the field
// after four passes equals the field after four frames (guide H19, H21).
// OVR_GI_CATCH_UP_PASSES=1..4 overrides the mode default.
uint32_t DiffuseProbeSchedule::beginFrame(double lastUpdateMs, bool timed) {
  // Lighting animated frame after frame (Moore Lane's sun) re-invalidates
  // every probe each frame, so extra passes quadruple the relight cost (fast
  // GI 313 ms there, 136 ms without). Sequences must still match fresh
  // renders (luxtest lights animate: rect 0 -> 13.5% with one pass), so this
  // is part of the amortize-animation opt-in.
  // The streak counts this frame too (before passes clear dirty_).
  const uint32_t previousStreak = lightingStreak_;
  lightingStreak_ = dirty_ && !geometryDirty_ && !placement_ ? previousStreak + 1 : 0;
  geometryStreak_ = (geometryDirty_ || placement_) && initialized_ ? geometryStreak_ + 1 : 0;
  {
    const double budget = animationBudgetMs();
    const uint32_t capacity = probeCapacity();
    if (budget <= 0 || geometryStreak_ <= 1 || !timed) {
      animationBudget_ = false;
      animationProbes_ = 0;
    } else if (animationBudget_ || lastUpdateMs > budget) {
      // Scale the probe budget toward the time budget; the measurement is a
      // slot (frames in flight) old, so steps are damped.
      const uint32_t base = animationBudget_ ? animationProbes_ : capacity;
      const double ratio = std::clamp(animationTargetMs() / std::max(lastUpdateMs, 1e-3),
                                      animationBudget_ ? .5 : .25, 2.);
      animationProbes_ = std::clamp(uint32_t(double(base) * ratio),
                                    std::max(64u, options_.probesPerFrame), capacity);
      animationBudget_ = true;
    }
  }
  static const bool budgetLog = std::getenv("OVR_GI_FOCUS_LOG") != nullptr;
  if (budgetLog)
    std::fprintf(stderr, "OVRGIBUDGET streak=%u last_ms=%.3f active=%d probes=%u placement=%d\n",
                 geometryStreak_, lastUpdateMs, int(animationBudget_), animationProbes_,
                 int(placement_));
  const bool animatedLight = amortizeAnimation() && relightOnly() && previousStreak > 0;
  return animatedLight ? 1u : relightPassesOnly_ && !relightOnly() ? 1u : catchUpPasses_;
}
bool DiffuseProbeSchedule::continuePasses() {
  if (recordedBudget_ != catchUpBudget_ || catchUpBudget_ == 0)
    return false; // Not catching up: one budgeted update per frame.
  advance();
  return needsScene();
}
std::optional<DiffuseUpdatePass> DiffuseProbeSchedule::beginPass(uint32_t objectCapacity,
                                                                 uint32_t updateBudget) {
  const uint32_t capacity = probeCapacity();
  if (updateBudget > capacity)
    throw std::invalid_argument("Diffuse update budget exceeds the configured probe capacity");
  // Retained light visibility compares 15-bit update serials; a full
  // invalidation every 16384 updates keeps every retained stamp recent.
  if (needsScene() && ((updates_ + 1) & 0x3fff) == 0) invalidate();
  recordedBudget_ = updateBudget ? updateBudget : options_.probesPerFrame;
  // OVR_GI_AMORTIZE_ANIMATION=1: while lighting changes every frame keep the
  // amortized budget (Moore Lane's slow sun: same error at 144 vs 228 ms).
  // Opt-in: sequences then lag a moving light (light_move, iesTest fail the
  // fresh-render check); the harness waits only on a sequence's first frame.
  const bool animatedLighting = amortizeAnimation() && dirty_ && lightingStreak_ > 1 &&
                                !placement_ && !geometryDirty_ && initialized_;
  // H30: a relight caused only by slow sun drift (H27's threshold just
  // crossed) is spread over about four frames instead of one burst: Moore
  // Lane's relight frames set its p95. The field mixes sun directions within
  // twice the relight threshold meanwhile. Opt-in (OVR_GI_GENTLE_RELIGHT=1).
  if (gentle_ && (geometryDirty_ || placement_ || hitsDirty_)) gentle_ = false;
  if (catchUpBudget_ > recordedBudget_ && needsScene() && !animatedLighting)
    recordedBudget_ = gentle_ ? std::max(recordedBudget_, catchUpBudget_ / 4) : catchUpBudget_;
  if (animationBudget_ && !placement_ && initialized_)
    recordedBudget_ = std::min(recordedBudget_, animationProbes_);
  // Refinement after a large-site placement: every probe was replaced by the
  // placement frame's capture; the later ones only refine it.
  if (spreadRefinement_ && !placement_ && !dirty_ && !geometryDirty_)
    recordedBudget_ =
        std::min(recordedBudget_, std::max(catchUpBudget_ / 4, options_.probesPerFrame));
  if (!profile_ && !needsScene()) return std::nullopt;
  DiffuseUpdatePass pass;
  pass.clearField = !initialized_ || placement_;
  pass.resetDependencies = !dependencyInitialized_ || placement_;
  const uint32_t cells = cellCapacity();
  if (pass.resetDependencies) {
    pass.dependencyHeader = diffuse_layout::dependencyHeader(options_.axis, objectCapacity,
                                                             options_.stagedUpdates, cells);
    lightUpload_ = true; // The fill clears the light change serials too.
  }
  // Light change serials (diffuseLightCurrent). The region was cleared with
  // the records on a reset, so it is rewritten then.
  ++updates_;
  pass.lightChangeOffset = diffuse_layout::dependencyBytes(options_.axis, objectCapacity,
                                                           options_.stagedUpdates, cells) -
                           diffuse_layout::lightChangeBytes;
  pass.lightHeader = {uint32_t(updates_ & 0x7fff), diffuse_layout::lightChangeCapacity, 0, 0};
  if (lightUpload_) {
    lightChanged_.resize(diffuse_layout::lightChangeCapacity, 0);
    pass.lightChanges = lightChanged_;
    lightUpload_ = false;
  }
  pass.budget = recordedBudget_;
  pass.changed =
      uint32_t(dirty_) | (uint32_t(geometryDirty_) << 1) | (uint32_t(relightOnly()) << 2);
  pass.axis = options_.axis;
  pass.focusBox = focusBox_;
  auto &steps = pass.steps;
  const auto phase = [&](uint32_t value, uint32_t groups) {
    steps.push_back({DiffuseUpdateStep::Kind::Phase, value, groups});
  };
  phase(0, 1);
  phase(3, (objectCapacity + 63) / 64);
  phase(6, 1);
  if (geometryDirty_ && !dirty_) {
    // Reuse the current GPU TLAS leaf ordering, including invisible objects.
    // Each leaf retains old/new changed bounds, not a whole-scene dirty box.
    const auto leaves = std::bit_ceil(uint64_t(objectCapacity));
    phase(9, uint32_t((leaves + 63) / 64));
    uint32_t level = 0;
    auto parents = leaves / 2;
    for (; parents > 64; parents /= 2, ++level) phase(10 + level, uint32_t((parents + 63) / 64));
    // The levels of 64 parents or fewer: one workgroup (phase 40 + level).
    if (parents) phase(40 + level, 1);
  }
  const uint32_t cellGroups = (options_.axis - 1) * (options_.axis - 1) * (options_.axis - 1);
  if (options_.connectivity == DiffuseConnectivity::CellCandidates) phase(7, cellGroups);
  if (options_.connectivity == DiffuseConnectivity::CellCandidates &&
      options_.hierarchicalCandidates)
    phase(8, cellGroups);
  phase(4, options_.cooperativeDependencies ? capacity : (capacity + 63) / 64);
  phase(5, 1);
  if (options_.stagedUpdates && options_.reuseRays) {
    // The GPU copies retained records and schedules only fresh ray work.
    phase(64, recordedBudget_);
    phase(65, 1);
  }
  if (options_.stagedUpdates)
    for (uint32_t stage = 0; stage < 3; ++stage) {
      DiffuseUpdateStep step{DiffuseUpdateStep::Kind::StagedIndirect, 1, 0, stage + 1};
      step.fromDependencies = stage < 2;
      step.indirectOffset =
          stage < 2 ? (options_.reuseRays
                           ? diffuse_layout::rayQueueOffset(options_.axis, objectCapacity) +
                                 (stage + 1u) * 16
                           : diffuse_layout::dependencyScratchOffset(options_.axis, objectCapacity))
                    : diffuse_layout::dispatchOffset;
      steps.push_back(step);
    }
  else
    steps.push_back(
        {DiffuseUpdateStep::Kind::FusedIndirect, 1, 0, 0, false, diffuse_layout::dispatchOffset});
  if (options_.lightBounces > 1) {
    // Each finite order reads a distinct retained irradiance input. Camera
    // shading consumes only the final field, with its original lookup cost.
    phase(66, capacity);
    if (options_.lightBounces > 2) phase(67, capacity);
  }
  phase(2, 1);
  return pass;
}
void DiffuseProbeSchedule::advance() {
  if (gentle_ && pending_ <= recordedBudget_ && !dirty_)
    gentle_ = false; // This relight's refresh completes with this update.
  if (dirty_ || geometryDirty_) pending_ = probeCapacity() * 4;
  pending_ = pending_ > recordedBudget_ ? pending_ - recordedBudget_ : 0;
  initialized_ = true;
  dependencyInitialized_ = true;
  dirty_ = placement_ = geometryDirty_ = hitsDirty_ = false;
}

void DiffuseLightTracker::trackChanges(DiffuseProbeSchedule &schedule,
                                       std::span<const LightRecord> records) {
  // Which lights changed: probe hits keep their shadow visibility toward
  // the others on a relight (guide H20).
  const bool all = !snapshotValid_ || snapshot_.size() != records.size();
  std::vector<uint32_t> changed;
  // A distant light's visibility depends only on its direction (its
  // record also carries the camera's cascade splits and atlas views,
  // which change every frame). Within OVR_GI_SUN_RETAIN_DEGREES (default
  // 2) of the direction it was traced with, probe hits outside the sun's
  // cascades keep that visibility; its radiance is always current (H26).
  // At 1 degree, equal to the relight threshold (H49), every relight
  // retraced the sun at every hit: Moore Lane p95 60 -> 31 ms at 2 (H52).
  static const double retainCosine = [] {
    const char *value = std::getenv("OVR_GI_SUN_RETAIN_DEGREES");
    const double degrees = value ? std::strtod(value, nullptr) : 2.0;
    return std::cos(std::max(0.0, degrees) * 3.14159265358979 / 180);
  }();
  bool snapshotChanged = all;
  if (!all)
    for (uint32_t i = 0; i < records.size(); ++i) {
      const auto &now = records[i], &then = snapshot_[i];
      if (now.intensityType[3] == 0 && then.intensityType[3] == 0) {
        const double cosine = double(now.directionOuter[0]) * then.directionOuter[0] +
                              double(now.directionOuter[1]) * then.directionOuter[1] +
                              double(now.directionOuter[2]) * then.directionOuter[2];
        if (cosine < retainCosine || (now.axisU[3] > 0) != (then.axisU[3] > 0)) {
          changed.push_back(i);
          snapshot_[i] = now;
        }
        continue;
      }
      if (std::memcmp(&now, &then, sizeof(LightRecord)) != 0) {
        changed.push_back(i);
        snapshot_[i] = now;
      }
    }
  snapshotChanged = snapshotChanged || !changed.empty();
  if (snapshotChanged) {
    schedule.lightsChanged(uint32_t(records.size()), changed, all);
    if (all) snapshot_.assign(records.begin(), records.end());
    snapshotValid_ = true;
  }
}
void DiffuseLightTracker::relight(DiffuseProbeSchedule &schedule,
                                  std::span<const LightRecord> records, uint64_t lightRevision,
                                  const Lighting &lighting) {
  // Relight only for a material light change (H27). A distant light moving
  // less than OVR_GI_RELIGHT_DEGREES (default 1; 0.25 until H49) since the
  // field was last relit keeps the field: Moore Lane's sun moves 0.014
  // degrees a frame, and relighting every probe hit each frame cost ~27 ms
  // for no visible change. 1 degree: Moore Lane 31.5 -> 30.4 ms, RMSE equal
  // or lower; Lit suites unchanged (H49).
  // Direct lighting always uses the current light; only the bounce may lag.
  bool lightsMaterial = false, driftOnly = false;
  if (revision_ != lightRevision) {
    static const double relightCosine = [] {
      const char *value = std::getenv("OVR_GI_RELIGHT_DEGREES");
      const double degrees = value ? std::strtod(value, nullptr) : 1.0;
      return std::cos(std::max(0.0, degrees) * 3.14159265358979 / 180);
    }();
    static const double driftCosine = [] {
      const char *value = std::getenv("OVR_GI_RELIGHT_DEGREES");
      const double degrees = value ? std::strtod(value, nullptr) : 1.0;
      return std::cos(2 * std::max(0.0, degrees) * 3.14159265358979 / 180);
    }();
    auto &snapshot = relightSnapshot_;
    lightsMaterial = snapshot.size() != records.size();
    driftOnly = !lightsMaterial;
    for (size_t i = 0; !lightsMaterial && i < records.size(); ++i) {
      const auto &now = records[i], &then = snapshot[i];
      if (now.intensityType[3] == 0 && then.intensityType[3] == 0) {
        const double cosine = double(now.directionOuter[0]) * then.directionOuter[0] +
                              double(now.directionOuter[1]) * then.directionOuter[1] +
                              double(now.directionOuter[2]) * then.directionOuter[2];
        const bool other = now.intensityType != then.intensityType || now.params != then.params ||
                           (now.axisU[3] != 0) != (then.axisU[3] != 0);
        lightsMaterial = cosine < relightCosine || other;
        driftOnly = driftOnly && !other && cosine >= driftCosine;
      } else {
        lightsMaterial = std::memcmp(&now, &then, sizeof(LightRecord)) != 0;
        driftOnly = driftOnly && !lightsMaterial;
      }
    }
    if (lightsMaterial) snapshot.assign(records.begin(), records.end());
  }
  const bool uniformRelight =
      !ready_ || lighting_.keyRadiance != lighting.keyRadiance ||
      lighting_.fillRadiance != lighting.fillRadiance ||
      lighting_.keyDirection != lighting.keyDirection ||
      lighting_.fillDirection != lighting.fillDirection ||
      lighting_.renderControl[3] != lighting.renderControl[3] ||
      lighting_.environmentControl != lighting.environmentControl ||
      lighting_.environmentTint != lighting.environmentTint ||
      lighting_.environmentRotation != lighting.environmentRotation ||
      lighting_.environmentDiffuseRadiance != lighting.environmentDiffuseRadiance ||
      lighting_.environmentLobes[0] != lighting.environmentLobes[0];
  if (lightsMaterial || uniformRelight)
    schedule.relight(lightsMaterial && driftOnly && !uniformRelight);
}
} // namespace ovr::detail
