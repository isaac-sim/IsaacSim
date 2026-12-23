// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/detail/udim.h>
#include <cmath>
#include <ovr/detail/instance_changes.h>
#include <memory>
#include <ovr/retained_records.h>
#include <ovr/scene.h>
#include <ovr/instance_view.h>

namespace ovr::detail {
// Validation and coverage depend on scene records/materials, not the camera.
// Only owned records provide trustworthy edit history. Borrowed snapshots are
// always checked completely. A weak material identity avoids retaining GPU
// resources beyond their owner's retirement/device lifetime.
class InstanceValidation {
public:
  template <class Coverage>
  bool prepare(InstanceView instances, uint32_t textures,
               std::weak_ptr<const void> material, Coverage coverage) {
    const bool full = !ready_ || textures != textures_ ||
                      flags_.size() != instances.size() || !instances.tracked() ||
                      !instances.changesSince(version_, changed_, instanceMaterialBytes);
    const bool classifyAll = full || material.owner_before(material_) ||
                             material_.owner_before(material);
    // Any validation/callback/allocation failure invalidates partially updated
    // scratch. Recovery must never accept a previously rejected record.
    ready_ = false;
    checked_ = classified_ = 0;
    flags_.resize(instances.size());
    using Range = RetainedRecords<Instance>::Range;
    const Range all{0, instances.size()};
    const auto validation = full ? std::span<const Range>(&all, 1) : std::span<const Range>(changed_);
    for (const auto range : validation)
      for (size_t i = range.first; i < range.first + range.count; ++i) {
        validate(instances.material(i), textures);
        ++checked_;
      }
    size_t total = classifyAll ? 0 : coverageCount_;
    const auto classification = classifyAll ? std::span<const Range>(&all, 1) : std::span<const Range>(changed_);
    for (const auto range : classification)
      for (size_t i = range.first; i < range.first + range.count; ++i) {
        const bool flag = coverage(uint32_t(i));
        if (!classifyAll) total -= flags_[i];
        flags_[i] = flag;
        total += flag;
        ++classified_;
      }
    coverageCount_ = total;
    textures_ = textures;
    material_ = std::move(material);
    version_ =
        instances.tracked() ? instances.version() : InstanceView::Version{};
    ready_ = true;
    return coverageCount_ != 0;
  }
  template<class Coverage>
  bool prepare(std::span<const Instance> instances, const RetainedRecords<Instance>* retained,
               uint32_t textures, std::weak_ptr<const void> material, Coverage coverage) {
    return prepare(InstanceView(instances, retained), textures, std::move(material), coverage);
  }
  bool needsOpacity(size_t index) const { return flags_[index] != 0; }
  size_t checkedRecords() const { return checked_; }
  size_t classifiedRecords() const { return classified_; }

private:
  static void validate(const Instance &instance, uint32_t textures) {
    if (!(instance.occlusion >= 0 && instance.occlusion <= 1))
      throw std::invalid_argument("Occlusion outside [0,1]");
    for (auto index : {instance.baseTexture, instance.roughnessTexture,
                       instance.metallicTexture, instance.normalTexture,
                       instance.occlusionTexture, instance.emissiveTexture,
                       instance.opacityTexture})
      if (!ovr::detail::validMaterialTexture(index, textures))
        throw std::invalid_argument("Texture index outside resident array");
    if (!(instance.textureParams[0] >= 0 && instance.textureParams[0] <= 3) ||
        !(instance.textureParams[1] >= 0 && instance.textureParams[1] <= 3 + 4 * 1000 &&
          instance.textureParams[1] == std::floor(instance.textureParams[1])))
        throw std::invalid_argument("Texture channel outside RGBA");
    if (!ovr::detail::validPackedTexture(instance.pbr[3], textures))
      throw std::invalid_argument("PBR texture index outside resident array");
    for (int c = 0; c < 3; ++c)
      if (!std::isfinite(instance.pbr[c]))
        throw std::invalid_argument("Non-finite PBR parameter");
    if (instance.opacityChannel < 0 || instance.opacityChannel > 3)
      throw std::invalid_argument("Opacity channel outside RGBA");
    if (!std::isfinite(instance.opacity) ||
        !std::isfinite(instance.opacityThreshold) ||
        !std::isfinite(instance.tint[3]))
      throw std::invalid_argument("Non-finite opacity parameter");
  }
  bool ready_{};
  uint32_t textures_{};
  InstanceView::Version version_{};
  std::weak_ptr<const void> material_;
  std::vector<RetainedRecords<Instance>::Range> changed_;
  std::vector<uint8_t> flags_;
  size_t coverageCount_{}, checked_{}, classified_{};
};
} // namespace ovr::detail
