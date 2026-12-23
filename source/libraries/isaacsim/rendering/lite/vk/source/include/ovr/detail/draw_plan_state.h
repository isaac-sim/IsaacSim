// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>
#include <memory>
#include <ovr/retained_records.h>
#include <ovr/detail/instance_changes.h>
#include <ovr/scene.h>
#include <ovr/instance_view.h>

namespace ovr::detail {
enum DrawInstanceFlags : uint8_t {
  DrawInstanceHidden = 1,
  DrawInstanceCollapsed = 2,
  DrawInstanceReversed = 4,
  DrawInstanceBlended = 8,
  DrawInstanceCoverage = 16,
  DrawInstanceTranslationDependent = 32,
};
inline constexpr uint8_t drawTransformClassMask =
    DrawInstanceCollapsed | DrawInstanceReversed | DrawInstanceTranslationDependent;
// Semantic transform bits have their own source/history. Material preparation
// and full plan rebuilding can consume them without resolving a world matrix.
inline uint8_t drawInstanceClass(const Instance& instance, uint8_t transformFlags,
                                 bool materialBlending, bool coverage) {
  const bool blended = instance.opacityThreshold <= 0 &&
                       (materialBlending || instance.opacity < .999f ||
                        instance.tint[3] < .999f || instance.opacityTexture >= 0);
  return (transformFlags & drawTransformClassMask) |
         ((instance.opacity <= 0 || instance.tint[3] <= 0) ? DrawInstanceHidden : 0) |
         (blended ? DrawInstanceBlended : 0) |
         (coverage ? DrawInstanceCoverage : 0);
}
// These are the instance-dependent decisions in CPU draw classification.
// Positions, bounds and transparent depth are evaluated separately using the
// current records. Keep the full builder and retained-plan checks on this one
// definition so a new classification rule cannot silently bypass invalidation.
inline uint8_t drawInstanceClass(const Instance &instance, const std::array<float,16>& m,
                                 bool materialBlending, bool coverage) {
  const double determinant =
      double(m[0]) * (double(m[5]) * m[10] - double(m[6]) * m[9]) -
      double(m[1]) * (double(m[4]) * m[10] - double(m[6]) * m[8]) +
      double(m[2]) * (double(m[4]) * m[9] - double(m[5]) * m[8]);
  // Only an exact affine point collapse. Singular planes, tiny scales and
  // projective transforms retain their ordinary raster treatment.
  const bool point = m[15] == 1 &&
      std::all_of(m.begin(), m.begin() + 12, [](float v) { return v == 0; });
  const bool collapsed = point && std::isfinite(m[12]) && std::isfinite(m[13]) &&
                         std::isfinite(m[14]);
  const uint8_t transform = (collapsed ? DrawInstanceCollapsed : 0) |
      (determinant < 0 ? DrawInstanceReversed : 0) |
      (point ? DrawInstanceTranslationDependent : 0);
  return drawInstanceClass(instance, transform, materialBlending, coverage);
}
inline uint8_t drawInstanceClass(const Instance& instance, bool blending, bool coverage) {
  return drawInstanceClass(instance, instance.transform, blending, coverage);
}
inline uint8_t drawInstanceClass(InstanceView instances, size_t i, bool blending, bool coverage) {
  return drawInstanceClass(instances.material(i), instances.transform(i), blending, coverage);
}
// Dependencies of a completed CPU draw plan. Geometry contents are deliberately
// absent: only draw ranges/bounds and instance/material records affect this
// plan. GPU culling always receives the current view and geometry. Borrowed
// instance snapshots cannot prove unchanged state and therefore rebuild every
// time.
class DrawPlanState {
public:
  using TransformClasses = RetainedRecords<uint8_t>;
  struct Inputs {
    bool depthOnly{}, gpuCamera{}, cullCollapsed{}, hasOpacity{};
    bool keyShadow{}, orderOpaque{}, finiteFrusta{};
    std::array<float, 16> camera{}, shadow{};
    // GPU work generation selects winding/collapse bins from current worlds.
    // The retained CPU plan then depends only on material classification.
    bool gpuTransformClassification{};
  };
  // Optional semantic records must describe the current transform source;
  // refresh their owner before this call. classify then combines those bits
  // with material properties. CPU bounds and ordering retain matrix dependencies.
  template <class Classify>
  bool reuse(std::span<const Draw> draws, InstanceView instances,
             const std::shared_ptr<const void> &material, const Inputs &input,
             Classify classify, const TransformClasses* transformClasses = nullptr,
             const std::shared_ptr<const void> &drawsIdentity = {}) {
    checked_ = 0;
    if (transformClasses && transformClasses->size()!=instances.size()) {
      ready_ = false;
      throw std::invalid_argument("Transform classification count differs from instances");
    }
    const bool same = ready_ && instances.tracked() &&
        semantic_ == bool(transformClasses) &&
        !material_.owner_before(material) &&
        !material.owner_before(material_) && sameOptions(input) &&
        draws.size() == draws_.size() &&
        ((drawsIdentity && drawsIdentity == drawsIdentity_) ||
         std::equal(draws.begin(), draws.end(), draws_.begin(), sameDraw)) &&
        (!cameraDependent_ || input.camera == inputs_.camera) &&
        (!input.keyShadow || input.shadow == inputs_.shadow);
    const auto transformVersion = transformClasses ? transformClasses->version()
                                                   : TransformClasses::Version{};
    if (same && version_ == instances.version() && transformVersion_ == transformVersion)
      return true;
    // Caller may now overwrite its output buffers. A failure anywhere before
    // commit leaves the partial plan unusable, including on a retry.
    ready_ = false;
    // With CPU bounds tests/sorting disabled, a changed transform need not
    // change any draw ranges. Check only changed records' classification;
    // GPU culling and transparent evaluation still consume current transforms.
    bool known = false;
    if (same && canRetainClasses(input) && classes_.size() == instances.size()) {
      if (input.gpuTransformClassification) {
        known = instances.changesSince(version_, changed_, instanceMaterialBytes);
      } else if (transformClasses) {
        // Matrix versions remain conservative for other consumers. Only this
        // plan's semantic dependency substitutes class history for matrix bytes.
        // Point-collapse translation finiteness is included in that history.
        known = instances.changesSince(version_, changed_, instanceMaterialBytes) &&
                transformClasses->changesSince(transformVersion_, semanticChanges_);
        if (known) {
          for (auto range : semanticChanges_) changed_.push_back({range.first,range.count});
          merge(changed_);
        }
      } else {
        known = instances.changesSinceAny(version_, changed_, instanceClassBytes);
      }
    }
    if (known) {
      // Only exact affine point transforms depend on translation finiteness.
      // Intersect those retained identities with changed position ranges rather
      // than scanning every translated instance. Ordinary finite worlds retain
      // winding/collapse classification without reading their matrix payloads.
      if (!input.gpuTransformClassification && !transformClasses && !translationDependent_.empty()) {
        if (!instances.changesSince(version_, translated_, instanceTranslationBytes))
          throw std::logic_error("Inconsistent retained classification history");
        bool appended = false;
        for (auto range : translated_) {
          auto point = std::lower_bound(translationDependent_.begin(), translationDependent_.end(), range.first);
          for (; point != translationDependent_.end() && *point-range.first < range.count; ++point) {
            changed_.push_back({*point,1}); appended = true;
          }
        }
        if (appended) merge(changed_);
      }
      bool unchanged = true;
      for (const auto range : changed_) {
        for (size_t i = range.first; i < range.first + range.count; ++i) {
          ++checked_;
          if (classes_[i] != classify(i)) {
            unchanged = false;
            break;
          }
        }
        if (!unchanged) break;
      }
      if (unchanged) {
        version_ = instances.version();
        transformVersion_ = transformVersion;
        ready_ = true;
        return true;
      }
    }
    // The full builder consumes this same classification, avoiding a second
    // determinant/coverage pass merely to establish the retained baseline.
    classes_.resize(instances.tracked() && canRetainClasses(input) ? instances.size() : 0);
    translationDependent_.clear();
    for (size_t i = 0; i < classes_.size(); ++i) {
      classes_[i] = classify(i);
      if (!input.gpuTransformClassification && !transformClasses && (classes_[i] & DrawInstanceTranslationDependent)) translationDependent_.push_back(i);
      ++checked_;
    }
    return false;
  }
  template<class Classify>
  bool reuse(std::span<const Draw> draws, std::span<const Instance> instances,
             const RetainedRecords<Instance>* retained,
             const std::shared_ptr<const void>& material, const Inputs& input, Classify classify,
             const TransformClasses* transformClasses = nullptr) {
    return reuse(draws, InstanceView(instances, retained), material, input, classify, transformClasses);
  }
  void commit(std::span<const Draw> draws, InstanceView instances,
              std::weak_ptr<const void> material, const Inputs &input,
              const TransformClasses* transformClasses = nullptr,
              std::shared_ptr<const void> drawsIdentity = {}) {
    ready_ = false;
    if (transformClasses && transformClasses->size()!=instances.size())
      throw std::invalid_argument("Transform classification count differs from instances");
    draws_.assign(draws.begin(), draws.end());
    drawsIdentity_ = std::move(drawsIdentity);
    version_ =
        instances.tracked() ? instances.version() : InstanceView::Version{};
    semantic_ = transformClasses != nullptr;
    transformVersion_ = transformClasses ? transformClasses->version() : TransformClasses::Version{};
    material_ = std::move(material);
    inputs_ = input;
    // Transparent candidates are retained before culling; their view-dependent
    // visibility and ordering run separately after reuse.
    cameraDependent_ = !input.gpuCamera || input.orderOpaque;
    // Output draw buffers may have changed even when their storage address did
    // not. Publish a new identity only after a complete successful rebuild.
    identity_ = std::make_shared<const unsigned char>(0);
    ready_ = true;
  }
  void commit(std::span<const Draw> draws, const RetainedRecords<Instance>* retained,
              std::weak_ptr<const void> material, const Inputs& input,
              const TransformClasses* transformClasses = nullptr) {
    commit(draws, InstanceView(retained ? std::span<const Instance>(*retained) : std::span<const Instance>{}, retained),
           std::move(material), input, transformClasses);
  }
  size_t checkedInstances() const { return checked_; }
  std::span<const uint8_t> classifications() const { return classes_; }
  std::shared_ptr<const void> identity() const {
    return ready_ ? identity_ : nullptr;
  }

private:
  static void merge(std::vector<InstanceView::Range>& ranges) {
    std::sort(ranges.begin(),ranges.end(),[](auto a,auto b){return a.first<b.first;});
    size_t merged=0;
    for (auto range:ranges)
      if (merged && range.first<=ranges[merged-1].first+ranges[merged-1].count) {
        auto& prior=ranges[merged-1];
        prior.count=std::max(prior.first+prior.count,range.first+range.count)-prior.first;
      } else ranges[merged++]=range;
    ranges.resize(merged);
  }
  static bool canRetainClasses(const Inputs &input) {
    return input.gpuCamera && !input.keyShadow && !input.orderOpaque;
  }
  static bool sameDraw(const Draw &a, const Draw &b) {
    return a.firstIndex == b.firstIndex && a.indexCount == b.indexCount &&
           a.firstInstance == b.firstInstance &&
           a.instanceCount == b.instanceCount && a.boundsMin == b.boundsMin &&
           a.boundsMax == b.boundsMax && a.cullBackFaces == b.cullBackFaces &&
           a.frontFaceClockwise == b.frontFaceClockwise;
  }
  bool sameOptions(const Inputs &i) const {
    return i.depthOnly == inputs_.depthOnly &&
           i.gpuCamera == inputs_.gpuCamera &&
           i.cullCollapsed == inputs_.cullCollapsed &&
           i.hasOpacity == inputs_.hasOpacity &&
           i.keyShadow == inputs_.keyShadow &&
           i.orderOpaque == inputs_.orderOpaque &&
           i.finiteFrusta == inputs_.finiteFrusta &&
           i.gpuTransformClassification == inputs_.gpuTransformClassification;
  }
  bool ready_{}, cameraDependent_{}, semantic_{};
  std::shared_ptr<const void> drawsIdentity_;
  Inputs inputs_{};
  InstanceView::Version version_{};
  TransformClasses::Version transformVersion_{};
  std::weak_ptr<const void> material_;
  std::shared_ptr<const void> identity_;
  std::vector<Draw> draws_;
  std::vector<uint8_t> classes_;
  std::vector<RetainedRecords<Instance>::Range> changed_;
  std::vector<RetainedRecords<Instance>::Range> translated_;
  std::vector<TransformClasses::Range> semanticChanges_;
  std::vector<size_t> translationDependent_;
  size_t checked_{};
};
} // namespace ovr::detail
