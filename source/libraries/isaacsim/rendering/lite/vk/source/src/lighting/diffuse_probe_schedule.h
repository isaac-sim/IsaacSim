// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
// Host side of the scene-probe diffuse irradiance field, shared by the GPU backends: the update
// options, the GPU buffer layouts the update shaders share (diffuse_irradiance.glsl,
// diffuse_dependencies.glsl, diffuse_transport.glsl), the per-frame probe budget and grid
// placement, the dispatch plan of one update pass, and the light-change bookkeeping that decides
// which retained probe radiance is stale. A backend owns the buffers and pipelines and records the
// plan with its own barriers.
#include <ovr/backend.h>
#include <ovr/detail/cluster.h>
#include <ovr/indirect_lighting.h>
#include <ovr/scene.h>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace ovr::detail {
enum class DiffuseConnectivity : uint32_t {
  TriangleWitness,
  // Private uncached gather modes. A witness can prove occlusion, while
  // SceneReference queries the complete scene for the same coarse field.
  MeshWitness,
  SceneReference,
  // Complete conservative cell support, with full-scene overflow fallback.
  CellCandidates,
  // Filterable probe distances with bounded neighboring captured mesh queries.
  FilteredMeshWitness
};
// Private world-surface irradiance cache (Vulkan diffuse_receiver_cache.h).
struct DiffuseReceiverOptions {
  uint32_t entries{16384};
  uint32_t patchesPerFrame{512};
  float patchSize{.5f};
  uint32_t resolveStride{1}; // Private screen gather; 1 keeps direct gathering.
  bool pageLookup{false};    // Private compact surface-page indirection screen.
};
struct DiffuseIrradianceOptions {
  uint32_t axis{8};
  uint32_t probesPerFrame{32};
  std::optional<DiffuseReceiverOptions> receiverCache;
  DiffuseConnectivity connectivity{DiffuseConnectivity::TriangleWitness};
  // Legacy controls remain for native scheduling/transport parity checks.
  bool cooperativeDependencies{true};
  bool stagedUpdates{true};
  // Cell support retains a balanced GPU BVH; overflow queries the full scene.
  // Overflowing cells fall back to whole-scene rays (over half of Moore
  // Lane's connectivity mask). 256 halved the mask but changed results
  // (near_clipping 0.026 -> 0.094): the candidate path is not equivalent
  // beyond 128 entries (guide H29). Keep 128.
  uint32_t candidatesPerCell{128};
  bool hierarchicalCandidates{true};
  // Exact current-frame connectivity in compute, before material shading.
  // Requires uncached CellCandidates; transparent surfaces keep inline rays.
  bool visibilityPreparation{false};
  // Zero traces every scene light. 1..4 importance samples bound expensive
  // shadow connections per bounced surface ray; unshadowed lights stay exact.
  uint32_t sourceLightSamples{0};
  bool visibilityHistory{false};
  // Private full-evaluation oracle for native retained-ray qualification.
  bool reuseRays{true};
  // Finite diffuse transport orders. Additional orders use retained surface
  // connections, without adding visibility queries to camera shading.
  uint32_t lightBounces{1}; // 1..3; public scene-probe modes select three.
};

// Options of a public scene-probe mode (IndirectLightingMode::SceneProbes or SceneProbesFast) under
// a raster preset. OVR_GI_BOUNCES=1..3 overrides the transport orders.
DiffuseIrradianceOptions sceneProbeOptions(const IndirectLightingOptions &, RasterPreset);

// GPU layout of the field (binding 21), dependency arena (22) and transport (40) buffers.
namespace diffuse_layout {
// Field header: counts, origin, spacing, schedule, work, dispatch (the fused update's indirect
// arguments at byte 80), dependency statistics, cells.
inline constexpr uint64_t headerBytes = 128;
inline constexpr uint64_t dispatchOffset = 80;
// One probe record (diffuse_irradiance.glsl DiffuseProbe).
struct Probe {
  std::array<std::array<float, 4>, 64> irradiance;
  std::array<std::array<float, 2>, 64> distance;
  std::array<std::array<uint32_t, 4>, 64> candidates;
  std::array<uint32_t, 4> state;
  // Nearest blocker per direction (diffuse_connectivity_map.glsl) and the
  // grid fingerprint it was traced for in connectivityState[0].
  std::array<float, 1024> connectivity;
  std::array<uint32_t, 4> connectivityState;
};
static_assert(sizeof(Probe) == 6688);
// Four captures of 64 two-vector links, plus direct and intermediate fields
// containing 64 vectors each (8x8 irradiance). Must match diffuse_transport.glsl.
inline constexpr uint64_t transportProbeBytes = (4 * 64 * 2 + 2 * 64) * 16;
// Light change serials (diffuse_dependencies.glsl diffuseLightCurrent): one header vector (current
// update serial, light capacity) and a 32-bit serial per light, at the end of the dependency arena.
inline constexpr uint32_t lightChangeCapacity = 4096;
inline constexpr uint64_t lightChangeBytes = (1 + lightChangeCapacity / 4) * 16;
uint64_t fieldBytes(uint32_t axis);
// Five header vectors, request/queue vectors, four captures of 64
// four-vector ray records per probe, and previous/change records per object.
uint64_t dependencyScratchOffset(uint32_t axis, uint32_t objects);
uint64_t cellOffset(uint32_t axis, uint32_t objects, bool staged);
uint64_t rayQueueOffset(uint32_t axis, uint32_t objects);
uint64_t changeTreeOffset(uint32_t axis, uint32_t objects, bool staged, uint32_t cellCapacity);
uint64_t dependencyBytes(uint32_t axis, uint32_t objects, bool staged, uint32_t cellCapacity);
// The arena's first five header vectors (written when the arena is reset).
std::array<uint32_t, 20> dependencyHeader(uint32_t axis, uint32_t objects, bool staged,
                                          uint32_t cellCapacity);
} // namespace diffuse_layout

// One step of an update pass. Every step reads the previous steps' writes.
struct DiffuseUpdateStep {
  enum class Kind : uint8_t {
    // dispatch(groups) of the schedule pipeline at this phase.
    Phase,
    // A staged producer pipeline (stage 1..3) dispatched indirectly from the dependency arena or
    // the field.
    StagedIndirect,
    // The fused update (phase 1) dispatched indirectly from the field header.
    FusedIndirect,
  };
  Kind kind{};
  uint32_t phase{};
  uint32_t groups{};
  // Indirect steps: the pipeline stage and the indirect arguments (field when !fromDependencies).
  uint32_t stage{};
  bool fromDependencies{};
  uint64_t indirectOffset{};
};
// Everything a backend records for one update pass, in order: optionally clear the field;
// optionally fill the dependency arena with zeros and write dependencyHeader; write lightHeader
// (and lightChanges when non-empty) at lightChangeOffset; then run the steps with push constants
// {phase, budget, changed, axis} at byte 80 and the focus box at byte 96.
struct DiffuseUpdatePass {
  bool clearField{};
  bool resetDependencies{};
  std::array<uint32_t, 20> dependencyHeader{};
  uint64_t lightChangeOffset{};
  std::array<uint32_t, 4> lightHeader{};
  std::span<const uint32_t> lightChanges;
  uint32_t budget{};
  uint32_t changed{};
  uint32_t axis{};
  std::array<float, 8> focusBox{};
  std::vector<DiffuseUpdateStep> steps;
};

// Host scheduling of the probe field: invalidation, camera-focused grid placement, per-frame probe
// budgets and catch-up passes. Environment overrides (OVR_GI_*) are read once at construction.
class DiffuseProbeSchedule {
public:
  // Applies the OVR_GI_CELL_CANDIDATES and OVR_DIFFUSE_SOURCE_LIGHT_SAMPLES overrides to options
  // and validates them.
  explicit DiffuseProbeSchedule(DiffuseIrradianceOptions options);
  const DiffuseIrradianceOptions &options() const { return options_; }
  uint32_t cellCapacity() const {
    return options_.connectivity == DiffuseConnectivity::CellCandidates ? options_.candidatesPerCell
                                                                        : 0;
  }
  void invalidate(bool placement = false);
  // Light or environment edit: captured hits and receiver connectivity stay
  // valid; only radiance is re-evaluated (OVR_GI_RELIGHT=0: full invalidate).
  // gentle: only slow distant-light drift; spread the refresh (H30).
  void relight(bool gentle = false);
  // Lights whose records changed this frame (all: count changed or unknown).
  // Probe hits keep their shadow visibility toward the other lights.
  void lightsChanged(uint32_t count, std::span<const uint32_t> changed, bool all);
  void invalidateGeometry() {
    geometryDirty_ = true;
    spreadRefinement_ = false;
  }
  void topology(std::span<const Draw>);
  // Fit the probe grid to the region the cameras see rather than the whole
  // scene. eye: camera position; visibleFar: farthest covered camera depth
  // (negative: unknown); worldLo/Hi: scene bounds (invalid: unknown). Views
  // seen since the last placement accumulate when several saved views share
  // the volume (sharedViews); a single camera's box depends on its view only. Re-placing
  // invalidates the field; returns true then.
  bool focus(const std::array<float, 3> &eye, double visibleFar,
             const std::array<float, 3> &worldLo, const std::array<float, 3> &worldHi,
             bool sharedViews);
  // The dependency arena was reallocated (and must be reset before its next use).
  void dependenciesReallocated() {
    dependencyInitialized_ = false;
    invalidate(true);
  }
  bool needsScene() const { return pending_ != 0 || dirty_ || geometryDirty_; }
  // Invalidated work remains: served irradiance still mixes stale lighting.
  // Also while camera focus has not placed the grid yet: a render that waits
  // for convergence must not settle on the provisional whole-scene grid.
  bool converging() const { return needsScene() || (focusEnabled_ && !focusDecided_); }
  bool profiling() const { return profile_; }
  bool updatesDependencies() const { return profile_ || needsScene(); }
  // Probe record capacity (the placed grid may use fewer).
  uint32_t probeCapacity() const { return options_.axis * options_.axis * options_.axis; }
  // Recorded field updates; connectivity maps can go stale only in one.
  uint64_t updateSerial() const { return updates_; }
  // Geometry (or placement) changed in this frame's update and the previous
  // frame's: continuous motion, which re-invalidates the same connectivity
  // maps every frame (diffuse_visibility_pass.cpp defers their retrace).
  bool geometryAnimated() const { return geometryStreak_ > 1; }
  // Expensive continuous geometry motion (OVR_GI_ANIMATION_BUDGET_MS): probe
  // updates run on a fixed per-frame budget and the placement holds.
  bool animationBudgetActive() const { return animationBudget_; }
  bool resetsPlacement() const { return !initialized_ || placement_; }
  bool resetsConnectivity() const { return resetsPlacement() || (dirty_ && !relightOnly()); }
  bool relightOnly() const {
    return dirty_ && !hitsDirty_ && !geometryDirty_ && !placement_ && initialized_;
  }
  // Start a frame's update: lastUpdateMs is the GPU time of an earlier update (timed false:
  // unmeasured, which disables the animation budget). Returns the number of update passes to
  // record; between passes call continuePasses(), which advances the host state as a submitted
  // frame would and returns false when the remaining passes have nothing to do.
  uint32_t beginFrame(double lastUpdateMs, bool timed);
  bool continuePasses();
  // The plan of the next update pass, or nothing when the field needs no work (never when
  // profiling). objectCapacity: the dependency arena's object capacity; updateBudget: a caller's
  // probe budget (0: options).
  std::optional<DiffuseUpdatePass> beginPass(uint32_t objectCapacity, uint32_t updateBudget);
  // The frame's update was submitted.
  void submitted() { advance(); }

private:
  void advance();
  DiffuseIrradianceOptions options_;
  uint32_t catchUpPasses_{1};
  bool relightPassesOnly_{};
  uint32_t passes_{1};
  bool animatedLight_{};
  std::vector<std::array<uint32_t, 6>> draws_;
  uint32_t pending_{};
  uint32_t recordedBudget_{};
  // Placement box pushed to the update (lo.w > 0: active) and the union of
  // the views' desired boxes since that placement.
  std::array<float, 8> focusBox_{};
  std::array<float, 6> focusSeen_{};
  // Reach the current single-view placement was snapped to (P4 hysteresis).
  float focusSnapped_{};
  // Large-site placement whose refinement captures are budgeted (P4).
  bool spreadRefinement_{};
  uint32_t focusFrames_{};
  // Consecutive submitted frames with a lighting-only invalidation.
  uint32_t lightingStreak_{};
  // Consecutive frames whose update changed geometry or placement.
  uint32_t geometryStreak_{};
  // DDGI-style budget while expensive geometry motion lasts: probes per frame.
  bool animationBudget_{};
  uint32_t animationProbes_{};
  // An invalidation this frame other than relight(): hits must be retraced.
  bool hitsDirty_{true};
  // A drift-only relight's refresh is still pending (H30).
  bool gentle_{};
  // Per-light update serial of its last change (lightChangeBytes) and the
  // serial of the current update; uploaded with the dependency records.
  std::vector<uint32_t> lightChanged_;
  uint64_t updates_{};
  bool lightUpload_{true};
  bool focusEnabled_{true};
  bool focusDecided_{};
  uint32_t focusWaits_{};
  // Fresh-work limit while invalidated work is pending (OVR_GI_CATCH_UP).
  uint32_t catchUpBudget_{};
  bool dependencyInitialized_{};
  bool profile_{}, initialized_{}, dirty_{true}, placement_{true}, geometryDirty_{true};
};

// The light state the field was last updated with. Decides which lights' retained probe radiance is
// stale and when the field relights, from the renderer's light records and lighting.
class DiffuseLightTracker {
public:
  // Before the update: report lights whose records changed since the field traced them (a distant
  // light within OVR_GI_SUN_RETAIN_DEGREES of its traced direction keeps its retained visibility).
  void trackChanges(DiffuseProbeSchedule &, std::span<const LightRecord> records);
  // After the frame's invalidations: relight the field for a material light change (a distant light
  // moving less than OVR_GI_RELIGHT_DEGREES keeps the field) or a change of the uniform lighting
  // terms.
  void relight(DiffuseProbeSchedule &, std::span<const LightRecord> records, uint64_t lightRevision,
               const Lighting &);
  // The update was submitted with this light state.
  void submitted(uint64_t lightRevision, const Lighting &lighting) {
    revision_ = lightRevision;
    lighting_ = lighting;
    ready_ = true;
  }
  bool ready() const { return ready_; }
  const Lighting &lighting() const { return lighting_; }

private:
  std::vector<LightRecord> snapshot_, relightSnapshot_;
  bool snapshotValid_{};
  uint64_t revision_{};
  Lighting lighting_{};
  bool ready_{};
};
} // namespace ovr::detail
