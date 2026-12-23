// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "attribute_snapshot.h"
#include <optional>

namespace ovr::source {
struct ColumnValueMetadata {
    DLDataType dtype{};
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    bool is_array = false;
    ovstage_ordinal_t ordinal{};
    bool deleted = false;
    bool recorded = false;
};

// Borrowed value and metadata, independent of the owner's record layout. A
// typed destination can supply its inline array or BytePayload without a
// generic owned column. The original storage must stay alive and immutable for
// the whole use of this view, including copies. Metadata is captured by value.
// No public SDK memory, source validity or change coverage is implied.
class ColumnValueView : public ColumnValueMetadata {
public:
    ColumnValueView(const BytePayload& payload, ColumnValueMetadata metadata)
        : ColumnValueMetadata(metadata), bytes_(payload.view()), payload_(&payload) {}
    ColumnValueView(BytePayload&&, ColumnValueMetadata) = delete;
    ColumnValueView(const BytePayload&&, ColumnValueMetadata) = delete;
    explicit ColumnValueView(const PulledColumn& column)
        : ColumnValueView(column.bytes, {column.dtype, column.semantic, column.is_array,
              column.ordinal, column.deleted, column.recorded}) {}
    ColumnValueView(PulledColumn&&) = delete;
    ColumnValueView(const PulledColumn&&) = delete;
    // Inline fields borrow their owning record just like BytePayload fields.
    template<size_t N>
    ColumnValueView(const std::array<uint8_t, N>& bytes, size_t count, ColumnValueMetadata metadata)
        : ColumnValueMetadata(metadata), payload_(nullptr) {
        if (count > N) throw std::out_of_range("Inline source value exceeds storage");
        bytes_ = {bytes.data(), count};
    }
    template<size_t N> ColumnValueView(std::array<uint8_t, N>&&, size_t, ColumnValueMetadata) = delete;
    template<size_t N> ColumnValueView(const std::array<uint8_t, N>&&, size_t, ColumnValueMetadata) = delete;
    std::span<const uint8_t> bytes() const { return bytes_; }

    // Explicit ownership for consumers which outlive the view. Shared immutable
    // allocations stay shared; inline/private storage is copied. Never freezes
    // or otherwise modifies the source payload.
    BytePayload retainBytes() const {
        if (payload_) return *payload_;
        BytePayload result; result.assign(bytes_.begin(), bytes_.end()); return result;
    }
    ovr::ImmutableBytes sharedBytes() const { return payload_ ? payload_->sharedOwner() : ovr::ImmutableBytes{}; }
    bool equalBytes(const ColumnValueView& other) const {
        return payload_ && other.payload_ ? *payload_ == *other.payload_
            : std::equal(bytes_.begin(), bytes_.end(), other.bytes_.begin(), other.bytes_.end());
    }
    bool equalBytes(const BytePayload& other) const {
        return payload_ ? *payload_ == other : std::equal(bytes_.begin(), bytes_.end(), other.begin(), other.end());
    }
private:
    std::span<const uint8_t> bytes_;
    const BytePayload* payload_;
};
inline std::span<const uint8_t> columnBytes(const PulledColumn& column) { return column.bytes.view(); }
inline std::span<const uint8_t> columnBytes(const ColumnValueView& column) { return column.bytes(); }
inline std::optional<ColumnValueView> columnValue(const PulledColumn* column) {
    return column ? std::optional(ColumnValueView(*column)) : std::nullopt;
}
inline std::optional<ColumnValueView> columnValue(std::optional<ColumnValueView> column) { return column; }
inline bool equalColumnValue(const ColumnValueView& a, const ColumnValueView& b) {
    return a.deleted == b.deleted && a.is_array == b.is_array &&
        a.semantic == b.semantic && a.dtype.code == b.dtype.code &&
        a.dtype.bits == b.dtype.bits && a.dtype.lanes == b.dtype.lanes && a.equalBytes(b);
}
inline bool equalColumnValue(const ColumnValueView& a, const PulledColumn& b) {
    return equalColumnValue(a, ColumnValueView(b));
}
inline bool equalColumnValue(const PulledColumn& a, const ColumnValueView& b) {
    return equalColumnValue(ColumnValueView(a), b);
}
// Ownership is explicit at changed-cell publication; metadata traversal must
// never silently copy inline or private payloads into a second snapshot.
inline PulledColumn retainColumn(const ColumnValueView& column) {
    return {column.retainBytes(), column.dtype, column.semantic, column.is_array,
        column.ordinal, column.deleted, column.recorded};
}
} // namespace ovr::source
