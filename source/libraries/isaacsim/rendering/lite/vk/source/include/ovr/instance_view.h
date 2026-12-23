// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/scene.h>
#include <ovr/retained_records.h>
#include <ovr/instance_transform.h>
#include <ovr/instance_transform_source.h>

namespace ovr {
static_assert(sizeof(InstanceTransform) == sizeof(Instance::transform));

// A consumed view, never an owned merged copy. If a separate stream is present,
// Instance::transform in records() is ignored. All matrix consumers must use
// transform(); material() exposes the shared material/coverage properties.
// Ordinary interleaved callers retain their existing representation.
class InstanceView {
public:
  using Records = RetainedRecords<Instance>;
  using Transforms = RetainedRecords<InstanceTransform>;
  using Range = Records::Range;
  using Bytes = Records::Bytes;
  struct Version {
    Records::Version records{};
    Transforms::Version transforms{};
    bool separate{};
    InstanceTransformSource::Version source{};
    bool sourced{};
    bool operator==(const Version&) const = default;
  };
  InstanceView() = default;
  InstanceView(std::span<const Instance> records, const Records* retained = nullptr,
               std::span<const InstanceTransform> transforms = {},
               const Transforms* retainedTransforms = nullptr,
               const InstanceTransformSource* source = nullptr)
      : records_(records), transforms_(transforms), retained_(retained),
        retainedTransforms_(retainedTransforms), source_(source),
        separate_(transforms.data() != nullptr || retainedTransforms != nullptr || source != nullptr) {
    if (retained && (retained->data() != records.data() || retained->size() != records.size()))
      throw std::invalid_argument("Instance material history source mismatch");
    if (source && (transforms.data() != nullptr || retainedTransforms))
      throw std::invalid_argument("Multiple authoritative instance transform sources");
    if (separate_ && (source ? source->size() : transforms.size()) != records.size())
      throw std::invalid_argument("Instance transform count mismatch");
    if (retainedTransforms && (retainedTransforms->data() != transforms.data() ||
                              retainedTransforms->size() != transforms.size()))
      throw std::invalid_argument("Instance transform history source mismatch");
  }
  size_t size() const { return records_.size(); }
  bool empty() const { return records_.empty(); }
  const Instance& material(size_t i) const { return records_[i]; }
  const std::array<float,16>& transform(size_t i) const {
    return source_ ? source_->at(i).matrix : separate_ ? transforms_[i].matrix : records_[i].transform;
  }
  std::span<const Instance> records() const { return records_; }
  std::span<const InstanceTransform> transforms() const { return transforms_; }
  const InstanceTransformSource* transformSource() const { return source_; }
  bool separateTransforms() const { return separate_; }
  bool tracked() const { return retained_ && (!separate_ || retainedTransforms_ || source_); }
  Version version() const {
    return {retained_ ? retained_->version() : Records::Version{},
            retainedTransforms_ ? retainedTransforms_->version() : Transforms::Version{}, separate_,
            source_ ? source_->version() : InstanceTransformSource::Version{}, source_ != nullptr};
  }
  // Explicit compatibility materialization for infrequent legacy/reference
  // consumers. Normal submission consumes the two streams directly.
  Instance materialize(size_t i) const {
    auto value = material(i);
    value.transform = transform(i);
    return value;
  }
  bool changesSince(Version from, std::vector<Range>& ranges,
                    Bytes interest = {0,sizeof(Instance)}) const {
    return changesSinceAny(from, ranges, std::span(&interest,1));
  }
  bool changesSinceAny(Version from, std::vector<Range>& ranges,
                       std::span<const Bytes> interests) const {
    ranges.clear();
    for (auto bytes : interests)
      if (bytes.offset > sizeof(Instance) || bytes.size > sizeof(Instance)-bytes.offset)
        throw std::invalid_argument("Instance view interest outside record");
    if (from.separate != separate_) return false;
    if (tracked() && from == version()) return true;
    if (!separate_)
      return retained_ && retained_->changesSinceAny(from.records, ranges, interests);
    constexpr size_t boundary = sizeof(Instance::transform);
    static_assert(offsetof(Instance, transform) == 0 && offsetof(Instance, tint) == boundary);
    std::vector<Bytes> materials;
    std::vector<Transforms::Bytes> transforms;
    for (auto bytes : interests) {
      if (!bytes.size) continue;
      const auto end = bytes.offset + bytes.size;
      if (bytes.offset < boundary)
        transforms.push_back({bytes.offset, std::min(end,boundary)-bytes.offset});
      if (end > boundary)
        materials.push_back({std::max(bytes.offset,boundary), end-std::max(bytes.offset,boundary)});
    }
    if (!materials.empty() && (!retained_ ||
        !retained_->changesSinceAny(from.records, ranges, materials))) return false;
    if (!transforms.empty()) {
      std::vector<Transforms::Range> changed;
      bool known = false;
      if (source_ && from.sourced) {
        known = source_->changesSinceAny(from.source, changed, transforms);
      } else if (!source_ && !from.sourced && retainedTransforms_) {
        known = retainedTransforms_->changesSinceAny(from.transforms, changed, transforms);
      }
      if (!known) {
        ranges.clear();
        return false;
      }
      for (auto range : changed) ranges.push_back({range.first,range.count});
    }
    std::sort(ranges.begin(), ranges.end(), [](auto a, auto b) { return a.first < b.first; });
    size_t count = 0;
    for (auto range : ranges) {
      if (count && range.first <= ranges[count-1].first + ranges[count-1].count) {
        auto& prior = ranges[count-1];
        prior.count = std::max(prior.first+prior.count,range.first+range.count)-prior.first;
      } else ranges[count++] = range;
    }
    ranges.resize(count);
    return true;
  }

private:
  std::span<const Instance> records_;
  std::span<const InstanceTransform> transforms_;
  const Records* retained_{};
  const Transforms* retainedTransforms_{};
  const InstanceTransformSource* source_{};
  bool separate_{};
};
} // namespace ovr
