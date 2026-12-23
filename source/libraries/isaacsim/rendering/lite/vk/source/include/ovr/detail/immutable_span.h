// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <memory>
#include <span>

namespace ovr::detail {
// A producer may identify an immutable publication of a span. Every content
// change must have a new ownership identity before reaching a consumer; the
// identity itself does not extend the span's storage lifetime. The span is part of the key:
// two arrays or subranges in one snapshot are not interchangeable. A weak
// control-block identity prevents address reuse from admitting a stale cache
// without retaining old scene/material resources. Borrowed spans cannot prove
// equality and must use their consumer's ordinary content comparison.
class ImmutableSpanIdentity {
public:
  template<class T>
  bool matches(const std::shared_ptr<const void>& owner,
               std::span<const T> values) const noexcept {
    return owner.use_count() != 0 && !owner_.owner_before(owner) &&
           !owner.owner_before(owner_) && data_ == values.data() &&
           count_ == values.size() && elementBytes_ == sizeof(T);
  }
  template<class T>
  void remember(const std::shared_ptr<const void>& owner,
                std::span<const T> values) noexcept {
    owner_ = owner;
    data_ = values.data();
    count_ = values.size();
    elementBytes_ = sizeof(T);
  }
private:
  std::weak_ptr<const void> owner_;
  const void* data_{};
  size_t count_{}, elementBytes_{};
};
} // namespace ovr::detail
