// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace ovr {
// Renderer-owned records with bounded change history. All reads are const;
// publication is serialized with frame submission. This is not a source-stage
// change detector: callers first resolve authoritative scene values, then edit
// only those records. Each GPU slot can independently catch up from its
// version. Consecutive edits are stored as revision-addressable index ranges;
// the bounded history counts ranges, not expanded records. Large contiguous
// updates therefore do not retire every consumer's history within one frame.
template <class T> class RetainedRecords {
  static_assert(std::is_trivially_copyable_v<T>);

public:
  struct Version {
    uint64_t owner{}, revision{};
    bool operator==(const Version &) const = default;
  };
  struct Range {
    size_t first{}, count{};
    bool operator==(const Range&) const = default;
  };
  struct Bytes {
    size_t offset{}, size{};
    bool operator==(const Bytes&) const = default;
  };
  explicit RetainedRecords(size_t history = 65536) : historyLimit_(history) {
    if (!history)
      throw std::invalid_argument("Empty retained record history");
    auto next = nextOwner_.load(std::memory_order_relaxed);
    do {
      if (next == std::numeric_limits<uint64_t>::max())
        throw std::overflow_error("Retained record identity exhausted");
    } while (!nextOwner_.compare_exchange_weak(next, next + 1,
                                               std::memory_order_relaxed));
    owner_ = next;
  }
  RetainedRecords(const RetainedRecords &) = delete;
  RetainedRecords &operator=(const RetainedRecords &) = delete;
  RetainedRecords &operator=(std::vector<T> records) {
    replace(std::move(records));
    return *this;
  }
  void replace(std::vector<T> records) {
    advance();
    records_ = std::move(records);
    changes_.clear();
    floor_ = revision_;
  }
  bool update(size_t index, const T &record) {
    const auto &old = records_.at(index);
    if (std::memcmp(&old, &record, sizeof(T)) == 0)
      return false;
    recordChange(index, {0, sizeof(T)});
    records_[index] = record;
    return true;
  }
  // The member pointer limits what may change; callers cannot label a whole
  // record write as a narrower edit. Reserve history before publishing bytes.
  template<class Field, class Record = T>
    requires std::is_same_v<Record, T>
  bool updateField(size_t index, Field Record::* member, const Field& value) {
    static_assert(std::is_trivially_copyable_v<Field>);
    auto& record = records_.at(index);
    auto& field = record.*member;
    if (std::memcmp(&field, &value, sizeof(Field)) == 0) return false;
    const auto offset = size_t(reinterpret_cast<const unsigned char*>(&field) -
                               reinterpret_cast<const unsigned char*>(&record));
    recordChange(index, {offset, sizeof(Field)});
    std::memcpy(&field, &value, sizeof(Field));
    return true;
  }
  // Typed partial array publication. Only the supplied elements can change;
  // callers cannot hide edits elsewhere behind a narrow history range.
  template<class Element, size_t N, class Record = T>
    requires std::is_same_v<Record, T>
  bool updateElements(size_t index, std::array<Element,N> Record::* member,
                      size_t first, std::span<const Element> values) {
    static_assert(std::is_trivially_copyable_v<Element>);
    auto& record = records_.at(index);
    if (first > N || values.size() > N-first)
      throw std::out_of_range("Retained array publication outside field");
    if (values.empty()) return false;
    auto* destination = (record.*member).data()+first;
    if (std::memcmp(destination, values.data(), values.size_bytes()) == 0) return false;
    const auto offset = size_t(reinterpret_cast<const unsigned char*>(destination) -
                               reinterpret_cast<const unsigned char*>(&record));
    recordChange(index, {offset, values.size_bytes()});
    // Permit an overlapping span of this same record. History allocation has
    // already succeeded before any source/destination bytes are modified.
    std::memmove(destination, values.data(), values.size_bytes());
    return true;
  }
  template <class Edit> bool edit(size_t index, Edit &&edit) {
    T next = records_.at(index);
    edit(next);
    return update(index, next);
  }
  Version version() const { return {owner_, revision_}; }
  // False means full refresh, including owner changes, replacement, shrink,
  // reordering or a retired slot falling behind the retained history window.
  // True with an empty result is authoritative for this owned record table.
  bool changesSince(Version from, std::vector<Range> &ranges,
                    Bytes interest = {0, sizeof(T)}) const {
    return changesSinceAny(from, ranges, std::span(&interest,1));
  }
  bool changesSinceAny(Version from, std::vector<Range> &ranges,
                       std::span<const Bytes> interests) const {
    ranges.clear();
    for (auto interest : interests)
      if (interest.offset > sizeof(T) || interest.size > sizeof(T)-interest.offset)
        throw std::invalid_argument("Retained record interest outside record");
    if (from.owner != owner_ || from.revision < floor_ ||
        from.revision > revision_)
      return false;
    if (from.revision == revision_)
      return true;
    for (auto change = changes_.rbegin();
         change != changes_.rend() && change->revision > from.revision;
         ++change) {
      if (std::none_of(interests.begin(), interests.end(), [&](auto interest) {
            return interest.size && change->bytes.offset < interest.offset + interest.size &&
                   interest.offset < change->bytes.offset + change->bytes.size;
          })) continue;
      const size_t count = size_t(std::min<uint64_t>(change->range.count,
                                                   change->revision - from.revision));
      ranges.push_back({change->range.first + change->range.count - count, count});
    }
    std::sort(ranges.begin(), ranges.end(), [](auto a, auto b) { return a.first < b.first; });
    size_t merged = 0;
    for (const auto range : ranges) {
      if (merged && range.first <= ranges[merged-1].first + ranges[merged-1].count) {
        auto& prior = ranges[merged-1];
        prior.count = std::max(prior.first + prior.count, range.first + range.count) - prior.first;
      } else {
        ranges[merged++] = range;
      }
    }
    ranges.resize(merged);
    return true;
  }
  // Convenience for consumers requiring explicit indices. Render preparation
  // and uploads consume ranges directly to avoid expanding and sorting a large
  // index list for each independent frame slot and derived cache.
  bool changesSince(Version from, std::vector<size_t> &indices,
                    Bytes interest = {0, sizeof(T)}) const {
    indices.clear();
    std::vector<Range> ranges;
    if (!changesSince(from, ranges, interest)) return false;
    size_t count = 0;
    for (const auto range : ranges) count += range.count;
    indices.resize(count);
    size_t cursor = 0;
    for (const auto range : ranges)
      for (size_t i = range.first; i < range.first + range.count; ++i) indices[cursor++] = i;
    return true;
  }
  const T *data() const { return records_.data(); }
  size_t size() const { return records_.size(); }
  bool empty() const { return records_.empty(); }
  auto begin() const { return records_.begin(); }
  auto end() const { return records_.end(); }
  const T &operator[](size_t i) const { return records_[i]; }
  const T &at(size_t i) const { return records_.at(i); }
  operator std::span<const T>() const { return records_; }

private:
  void recordChange(size_t index, Bytes bytes) {
    if (revision_ == UINT64_MAX)
      throw std::overflow_error("Retained record revision exhausted");
    if (!changes_.empty() && changes_.back().bytes == bytes &&
        changes_.back().range.first + changes_.back().range.count == index) {
      ++changes_.back().range.count;
      changes_.back().revision = revision_ + 1;
    } else {
      changes_.push_back({revision_ + 1, {index, 1}, bytes});
    }
    ++revision_;
    if (changes_.size() > historyLimit_) {
      floor_ = changes_.front().revision;
      changes_.pop_front();
    }
  }
  void advance() {
    if (revision_ == UINT64_MAX)
      throw std::overflow_error("Retained record revision exhausted");
    ++revision_;
  }
  struct Change {
    uint64_t revision;
    Range range;
    Bytes bytes;
  };
  inline static std::atomic<uint64_t> nextOwner_{1};
  uint64_t owner_{}, revision_{1}, floor_{1};
  size_t historyLimit_;
  std::vector<T> records_;
  std::deque<Change> changes_;
};
} // namespace ovr
