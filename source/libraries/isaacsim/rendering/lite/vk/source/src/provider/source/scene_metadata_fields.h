// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "column_value_view.h"
#include <cstring>

namespace ovr::source {
// Fixed metadata fields shared by ordinary prims and native placements. Raw
// bits/layout are preserved: this storage does not infer rendering semantics.
// Larger values of these fields remain in the general column store.
inline constexpr std::array<const char*, 8> sceneMetadataFields{
    "usd-prim-type", "purpose", "visibility", "_worldVisibility", "omni:rtx:skip",
    "_protoIndex", "_protoPath", "material:binding"};
struct SceneMetadataValue {
    ovstage_ordinal_t ordinal{};
    std::array<uint8_t, 8> bytes{};
    DLDataType dtype{};
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    uint8_t count{};
    bool is_array{}, deleted{}, recorded{};
    ColumnValueView view() const & {
        return {bytes, count, {dtype, semantic, is_array, ordinal, deleted, recorded}};
    }
    ColumnValueView view() const && = delete;
    void assign(std::span<const uint8_t> source, ColumnValueMetadata metadata) {
        if (source.size() > bytes.size()) throw std::out_of_range("Oversized scene metadata value");
        if (!source.empty()) std::memmove(bytes.data(), source.data(), source.size());
        count = static_cast<uint8_t>(source.size());
        dtype = metadata.dtype; semantic = metadata.semantic; is_array = metadata.is_array;
        ordinal = metadata.ordinal; deleted = metadata.deleted; recorded = metadata.recorded;
    }
};
static_assert(sizeof(SceneMetadataValue) <= 32);
} // namespace ovr::source
