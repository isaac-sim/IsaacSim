// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace ovr {
// An immutable byte range with independent backing-storage ownership. The
// publisher must finish writes before sharing it and keep the entire range
// immutable until its last owner releases it. No SDK read lease is implied.
// A non-null empty allocation is distinct from absent storage.
class ImmutableBytes {
public:
  using value_type = uint8_t;
  using const_iterator = std::span<const uint8_t>::iterator;
  ImmutableBytes() noexcept = default;
  ImmutableBytes(std::nullptr_t) noexcept {}
  ImmutableBytes(std::shared_ptr<const std::vector<uint8_t>> bytes) noexcept
      : owner_(bytes), bytes_(bytes ? std::span<const uint8_t>(*bytes)
                                  : std::span<const uint8_t>{}) {}
  ImmutableBytes(std::shared_ptr<std::vector<uint8_t>> bytes) noexcept
      : ImmutableBytes(std::shared_ptr<const std::vector<uint8_t>>(std::move(bytes))) {}

  // The owner must retain stable storage covering the complete span. Allocator
  // implementations may expose slices of larger allocations; consumers must
  // not infer the allocation's extent from this logical range.
  ImmutableBytes(std::shared_ptr<const void> owner, std::span<const uint8_t> bytes)
      : owner_(std::move(owner)), bytes_(bytes) {
    if ((!owner_ && !bytes_.empty()) || (!bytes_.data() && !bytes_.empty()))
      throw std::invalid_argument("Immutable byte range has no backing storage");
    if (!owner_) bytes_ = {};
  }
  ImmutableBytes(const ImmutableBytes&) noexcept = default;
  ImmutableBytes& operator=(const ImmutableBytes&) noexcept = default;
  ImmutableBytes(ImmutableBytes&& other) noexcept
      : owner_(std::move(other.owner_)), bytes_(std::exchange(other.bytes_, {})) {}
  ImmutableBytes& operator=(ImmutableBytes&& other) noexcept {
    if (this != &other) {
      owner_ = std::move(other.owner_);
      bytes_ = std::exchange(other.bytes_, {});
    }
    return *this;
  }

  const uint8_t* data() const noexcept { return bytes_.data(); }
  size_t size() const noexcept { return bytes_.size(); }
  bool empty() const noexcept { return bytes_.empty(); }
  const_iterator begin() const noexcept { return bytes_.begin(); }
  const_iterator end() const noexcept { return bytes_.end(); }
  const uint8_t& operator[](size_t index) const noexcept { return bytes_[index]; }
  std::span<const uint8_t> view() const noexcept { return bytes_; }
  const std::shared_ptr<const void>& owner() const noexcept { return owner_; }
  explicit operator bool() const noexcept { return bool(owner_); }
  void reset() noexcept { owner_.reset(); bytes_ = {}; }
  void swap(ImmutableBytes& other) noexcept {
    owner_.swap(other.owner_);std::swap(bytes_, other.bytes_);
  }

  ImmutableBytes subspan(size_t offset, size_t count = std::dynamic_extent) const {
    if (offset > size() || (count != std::dynamic_extent && count > size() - offset))
      throw std::out_of_range("Immutable byte slice outside storage");
    return {owner_, bytes_.subspan(offset, count)};
  }

  // Pointer-like access eases migration from shared_ptr<const vector>. These
  // accessors expose only the logical byte range, never mutable storage.
  const ImmutableBytes* operator->() const noexcept { return this; }
  const ImmutableBytes& operator*() const noexcept { return *this; }

  // Identity, not byte-value equality. Two different slices of an arena must
  // never share source validation merely because they own the same allocation.
  friend bool operator==(const ImmutableBytes& a, const ImmutableBytes& b) noexcept {
    return !a.owner_.owner_before(b.owner_) && !b.owner_.owner_before(a.owner_) &&
           a.data() == b.data() && a.size() == b.size();
  }
private:
  std::shared_ptr<const void> owner_;
  std::span<const uint8_t> bytes_;
};
} // namespace ovr
