// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/detail/instance_changes.h>
#include <ovr/instance_view.h>

namespace ovr::detail {
// GPU-only layout: N contiguous matrices, then N contiguous material records.
// N is the descriptor's used record count, not its allocation capacity.
inline constexpr size_t instanceTransformStride = instanceTransformBytes.size;
inline constexpr size_t instanceMaterialStride = instanceMaterialBytes.size;
static_assert(sizeof(Instance) == 208 && instanceTransformStride == 64 &&
              instanceMaterialStride == 144 && sizeof(InstanceTransform) == 64);
inline size_t instanceMaterialOffset(size_t count) {
  return count * instanceTransformStride;
}
inline void packInstanceTransforms(void* destination, InstanceView source, size_t first, size_t count) {
  auto* bytes=static_cast<std::byte*>(destination);
  if (!source.transforms().empty()) {
    std::memcpy(bytes,source.transforms().data()+first,count*instanceTransformStride);
    return;
  }
  if (const auto* factors=source.transformSource()) {
    const auto& prefix=factors->ordinary();
    if (first<prefix.size()) {
      const auto ordinary=std::min(count,prefix.size()-first);
      std::memcpy(bytes,prefix.data()+first,ordinary*instanceTransformStride);
      first+=ordinary;count-=ordinary;bytes+=ordinary*instanceTransformStride;
    }
  }
  for(size_t i=0;i<count;++i)
    std::memcpy(bytes+i*instanceTransformStride,source.transform(first+i).data(),instanceTransformStride);
}
inline void packInstanceTable(void* destination, InstanceView source) {
  auto* bytes = static_cast<std::byte*>(destination);
  packInstanceTransforms(bytes,source,0,source.size());
  for (size_t i = 0; i < source.size(); ++i) {
    std::memcpy(bytes + instanceMaterialOffset(source.size()) + i * instanceMaterialStride,
                reinterpret_cast<const std::byte*>(&source.material(i)) + instanceTransformStride,
                instanceMaterialStride);
  }
}
inline void packInstanceTable(void* destination, std::span<const Instance> source) {
  packInstanceTable(destination, InstanceView(source));
}

// Fenced GPU-slot state. Owned records need only revisions, not CPU replicas.
// Borrowed inputs keep a comparison snapshot in ordinary CPU memory; its matrix
// prefix is populated from the authoritative transform view, never stale records.
class InstanceTableUpdates {
public:
  using Records = RetainedRecords<Instance>;
  using Range = Records::Range;
  using ByteRange = RetainedRecords<std::byte>::Range;
  void reset() noexcept {
    previous_.clear(); changed_.clear(); transforms_.clear(); materials_.clear();
    bytes_.clear(); gpuTransforms_.clear(); coverage_.clear();
    version_ = {}; changedCount_ = changedBytes_ = count_ = 0;
    ready_ = tracked_ = false;
  }
  size_t changedRecords() const { return changedCount_; }
  size_t changedBytes() const { return changedBytes_; }
  size_t ranges() const { return bytes_.size(); }
  std::span<const Range> changedRanges() const { return changed_; }
  std::span<const ByteRange> byteRanges() const { return bytes_; }
  // Complete initialized CPU-owned coverage, including unchanged bytes. Retry
  // uploads must use this instead of overwriting GPU-composed matrix rows.
  std::span<const ByteRange> uploadCoverage() const { return coverage_; }
  size_t size() const { return count_; }
  size_t comparisonBytes() const { return previous_.size() * sizeof(Instance); }
  bool matches(InstanceView source, std::span<const Range> gpuTransforms = {}) const {
    if (!ready_ || count_ != source.size() || !sameGpuRanges(gpuTransforms)) return false;
    if (tracked_) return source.tracked() && version_ == source.version();
    for (size_t i=0; i<source.size(); ++i)
      if (std::memcmp(previous_[i].transform.data(),source.transform(i).data(),instanceTransformStride) ||
          std::memcmp(reinterpret_cast<const std::byte*>(&previous_[i])+instanceTransformStride,
                      reinterpret_cast<const std::byte*>(&source.material(i))+instanceTransformStride,
                      instanceMaterialStride)) return false;
    return true;
  }
  bool matches(std::span<const Instance> source, const Records* retained = nullptr) const {
    return matches(InstanceView(source, retained));
  }
  void copyTo(std::span<std::byte> destination, InstanceView source,
              std::span<const Range> gpuTransforms = {}) {
    if (source.size() > destination.size() / sizeof(Instance))
      throw std::invalid_argument("Instance table destination too small");
    if (!gpuTransforms.empty() && (!source.tracked() || !source.transformSource()))
      throw std::invalid_argument("GPU transforms require an authoritative tracked factor source");
    size_t end = source.transformSource() ? source.transformSource()->firstFactoredSlot() : 0;
    for (auto range : gpuTransforms) {
      if (!range.count || range.first < end || range.first > source.size() ||
          range.count > source.size()-range.first)
        throw std::invalid_argument("Invalid GPU-owned transform range");
      end = range.first+range.count;
    }
    // Stage ownership before mutation: allocation failures must not admit a
    // changed owner while the matrix staging bytes still belong to the old one.
    const bool ownershipChanged = !sameGpuRanges(gpuTransforms);
    std::vector<Range> nextGpu;
    if (ownershipChanged) nextGpu.assign(gpuTransforms.begin(),gpuTransforms.end());
    const bool coverageChanged = !ready_ || count_ != source.size() || ownershipChanged;
    std::vector<ByteRange> nextCoverage;
    if (coverageChanged) {
      std::vector<Range> cpuTransforms;
      if (!source.empty()) cpuTransforms.push_back({0,source.size()});
      subtractGpu(cpuTransforms,gpuTransforms);
      for (auto range : cpuTransforms)
        append(nextCoverage,range.first*instanceTransformStride,range.count*instanceTransformStride);
      if (!source.empty())
        append(nextCoverage,instanceMaterialOffset(source.size()),source.size()*instanceMaterialStride);
    }
    // A lazy world read can reject after earlier staging rows were written.
    // Never retain a partial comparison snapshot or claim those bytes were
    // uploaded: the next attempt must replay complete CPU-owned coverage.
    struct Recovery {
      InstanceTableUpdates& state;
      bool committed{};
      ~Recovery() { if (!committed) state.reset(); }
    } recovery{*this};
    changed_.clear(); transforms_.clear(); materials_.clear(); bytes_.clear();
    changedCount_ = changedBytes_ = 0;
    const bool sameSize = ready_ && count_ == source.size();
    const bool tracked = sameSize && source.tracked() && source.changesSince(version_, changed_);
    if (tracked) {
      source.changesSince(version_, transforms_, instanceTransformBytes);
      source.changesSince(version_, materials_, instanceMaterialBytes);
    } else if (!sameSize || tracked_ || !gpuTransforms.empty()) {
      // Lost owned history has no comparison replica. Repack the complete
      // authoritative input; a size change also relocates the material region.
      if (!source.empty()) changed_ = transforms_ = materials_ = {{0,source.size()}};
    } else {
      for (size_t i=0; i<source.size(); ++i) {
        const auto* next = reinterpret_cast<const std::byte*>(&source.material(i));
        const auto* old = reinterpret_cast<const std::byte*>(&previous_[i]);
        const bool transform = std::memcmp(source.transform(i).data(), previous_[i].transform.data(), instanceTransformStride) != 0;
        const bool material = std::memcmp(next + instanceTransformStride,
                                         old + instanceTransformStride, instanceMaterialStride) != 0;
        if (transform) append(transforms_, i, 1);
        if (material) append(materials_, i, 1);
        if (transform || material) append(changed_, i, 1);
      }
    }
    if (ownershipChanged && !source.empty()) {
      // Rows returning from GPU authority need fresh CPU worlds even when the
      // logical source revision did not change. New GPU rows remain excluded.
      transforms_ = changed_ = {{0,source.size()}};
    }
    subtractGpu(transforms_,gpuTransforms);
    for (auto range : changed_) changedCount_ += range.count;
    for (auto range : transforms_)
      append(bytes_, range.first * instanceTransformStride, range.count * instanceTransformStride);
    const size_t materialBase = instanceMaterialOffset(source.size());
    for (auto range : materials_)
      append(bytes_, materialBase + range.first * instanceMaterialStride, range.count * instanceMaterialStride);
    for (auto range : bytes_) changedBytes_ += range.count;
    if (source.tracked()) std::vector<Instance>().swap(previous_);
    else previous_.resize(source.size());
    for (auto range : transforms_) {
      packInstanceTransforms(destination.data()+range.first*instanceTransformStride,
                             source,range.first,range.count);
      if (!source.tracked())
      for (size_t i=range.first; i<range.first+range.count; ++i) {
        previous_[i].transform = source.transform(i);
      }
    }
    for (auto range : materials_)
      for (size_t i=range.first; i<range.first+range.count; ++i) {
        const auto* value = reinterpret_cast<const std::byte*>(&source.material(i)) + instanceTransformStride;
        std::memcpy(destination.data()+materialBase+i*instanceMaterialStride,value,instanceMaterialStride);
        if (!source.tracked())
          std::memcpy(reinterpret_cast<std::byte*>(&previous_[i])+instanceTransformStride,value,instanceMaterialStride);
      }
    version_ = source.tracked() ? source.version() : InstanceView::Version{};
    tracked_ = source.tracked();
    count_ = source.size();
    if (ownershipChanged) gpuTransforms_.swap(nextGpu);
    if (coverageChanged) coverage_.swap(nextCoverage);
    ready_ = true;
    recovery.committed = true;
  }
  void copyTo(std::span<std::byte> destination, std::span<const Instance> source,
              const Records* retained = nullptr) {
    copyTo(destination, InstanceView(source, retained));
  }

private:
  bool sameGpuRanges(std::span<const Range> ranges) const {
    return ranges.size()==gpuTransforms_.size() &&
           std::equal(ranges.begin(),ranges.end(),gpuTransforms_.begin());
  }
  static void subtractGpu(std::vector<Range>& ranges, std::span<const Range> gpu) {
    if (gpu.empty() || ranges.empty()) return;
    std::vector<Range> cpu;
    size_t firstGpu=0;
    for (auto range : ranges) {
      size_t cursor=range.first, end=range.first+range.count;
      while(firstGpu<gpu.size() && gpu[firstGpu].first+gpu[firstGpu].count<=cursor) ++firstGpu;
      for (size_t i=firstGpu;i<gpu.size() && gpu[i].first<end;++i) {
        if (cursor<gpu[i].first) append(cpu,cursor,gpu[i].first-cursor);
        cursor=std::min(end,gpu[i].first+gpu[i].count);
      }
      if(cursor<end) append(cpu,cursor,end-cursor);
    }
    ranges.swap(cpu);
  }
  template<class R> static void append(std::vector<R>& ranges, size_t first, size_t count) {
    if (!ranges.empty() && ranges.back().first + ranges.back().count == first)
      ranges.back().count += count;
    else ranges.push_back({first,count});
  }
  std::vector<Instance> previous_;
  std::vector<Range> changed_, transforms_, materials_;
  std::vector<Range> gpuTransforms_;
  std::vector<ByteRange> bytes_, coverage_;
  InstanceView::Version version_{};
  size_t changedCount_{}, changedBytes_{}, count_{};
  bool ready_{}, tracked_{};
};
} // namespace ovr::detail
