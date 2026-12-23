// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <memory>
#include <ovr/detail/factor_admission.h>
#include <ovr/instance_view.h>

namespace ovr::detail {
// Transform semantics, independent of material flags and raw matrix revisions.
// Publication/queries are serialized with the authoritative transform source.
class TransformClassState {
public:
  static constexpr size_t leafSize = 64;
  struct PrecisionPolicy {
    FactorArithmetic arithmetic{FactorArithmetic::Baseline};
    // Collect certificates without enabling GPU matrix ownership by default.
    bool diagnosticsOnly{true};
    // StrictRte bounds additional composition error before final FP32 matrix
    // quantization; Baseline uses complete CPU/GPU error. It must fit
    // absolute + relative*size. Size is
    // a conservative lower bound on the transformed local bounds' maximum extent.
    // Callers choose units/tolerances after qualifying their supported devices.
    double absolutePositionError{}, relativePositionError{};
    // An automatic memory bound. Parents that cannot fit use ordinary CPU reads;
    // many tiny parents never cause an unbounded per-parent allocation tree.
    size_t maxLeaves{8192};
    // Resource limit, including the caller. Small/unsupported-arithmetic work
    // stays serial. This changes scheduling only, never numerical admission.
    unsigned maxParticipants{4};
    // Require the geometry-relative position budget in addition to arithmetic
    // range, construction and winding safety. Renderers may disable this for
    // ordinary raster quality without changing the GPU arithmetic contract.
    bool strictPositionPrecision{true};
    bool operator==(const PrecisionPolicy&) const = default;
  };
  struct Certificate {
    uint32_t first{}, count{}, parent{};
    FactorAdmission arithmetic;
    // When positionPrecisionChecked is false, positionError/allowedError are
    // NaN: no geometric error budget was evaluated. Otherwise positionError
    // follows the policy above. Complete CPU/GPU bounds, including final FP32
    // rounding, remain in arithmetic in both modes.
    double localCoordinateSum{}, localExtent{}, positionError{}, allowedError{};
    bool gpu{}, positionPrecisionChecked{};
  };
  struct Stats {
    size_t parentsAnalyzed{}, localsAnalyzed{}, leafRebuilds{}, envelopeRecoveries{};
    size_t prototypesAnalyzed{};
    // Full analysis includes both categories; translation-only edits reuse
    // bounded linear certificates, including typed pose orientation/scale proof.
    // Typed pose leaves use one shared construction proof per changed leaf.
    size_t parentsLinearAnalyzed{}, parentsTranslationAnalyzed{};
    unsigned analysisParticipants{};
    size_t localsLinearAnalyzed{}, localsTranslationAnalyzed{}, factorClassifications{};
    size_t cpuClassifications{}, worldsResolved{}, flagsChanged{};
    size_t cachedLeaves{}, capacityFallbackInstances{}, certifiedInstances{}, gpuInstances{};
    size_t storageBytes{};
    // Maximum over checked position certificates only; zero if none were checked.
    double maximumPositionError{};
  };
  TransformClassState();
  ~TransformClassState();
  TransformClassState(const TransformClassState&) = delete;
  TransformClassState& operator=(const TransformClassState&) = delete;
  void prepare(InstanceView, std::span<const Draw>, const PrecisionPolicy&);
  void prepare(InstanceView instances, std::span<const Draw> draws) {
    prepare(instances, draws, PrecisionPolicy{});
  }
  // Only DrawInstanceReversed/Collapsed/TranslationDependent bits are stored.
  // A failed prepare invalidates access; partial class edits are never consumed.
  const RetainedRecords<uint8_t>& classes() const;
  std::span<const InstanceTransformSource::ParentRange> gpuRanges() const;
  std::span<const Certificate> certificates() const;
  Stats stats() const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
