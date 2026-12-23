// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "scene_read_context.h"

namespace ovr::source {
SceneReadStatus SceneReadContext::readSnapshotColumnsView(
        const std::string& path, const std::string& name,
        const SnapshotColumns* columns, SceneAttributeView& output,
        std::string& error, size_t maximum_bytes,
        std::optional<ColumnValueView>* retained_column) const {
    if (coverage && !coverage->covers(path, name)) {
        error = "snapshot attribute has not been acquired: " + path + "." + name;
        return SceneReadStatus::Invalid;
    }
    std::optional<ColumnValueView> selected;
    if (numeric_snapshot) {
        if (!numeric_snapshot->attributeInScope(name) ||
            (authoredXformAttribute(name) && numeric_snapshot->transformsSkipped(numericPath(path)))) {
            error = "snapshot attribute is outside the acquired domain: " + path + "." + name;
            return SceneReadStatus::Invalid;
        }
        const auto token = numeric_attributes->find(name);
        if (token == numeric_attributes->end()) {
            if (numeric_snapshot->complete()) return SceneReadStatus::Missing;
            error = "snapshot attribute has not been acquired: " + path + "." + name;
            return SceneReadStatus::Invalid;
        }
        const auto id = has_bound_path && path == bound_path ? bound_numeric_logical :
            has_bound_path && path == bound_backing ? bound_numeric_backing : numericPath(path);
        if (id == OVX_INVALID_PRIMPATH) {
            if (numeric_snapshot->complete()) return SceneReadStatus::Missing;
            error = "could not resolve numeric snapshot path: " + path;
            return SceneReadStatus::Invalid;
        }
        if (auto value = numeric_snapshot->value(id, token->second)) selected.emplace(*value);
    } else if (columns) {
        const auto found = columns->find(name);
        if (found != columns->end()) selected.emplace(found->second);
    }
    if (!selected) return SceneReadStatus::Missing;
    const auto& column = *selected;
    if (column.ordinal > ordinal) {
        error = "snapshot contains a future value for " + path + "." + name;
        return SceneReadStatus::Invalid;
    }
    if (column.deleted) return SceneReadStatus::Missing;
    const size_t element_bytes =
        (size_t(column.dtype.bits) * column.dtype.lanes + 7) / 8;
    if (!element_bytes || column.bytes().size() % element_bytes) {
        error = "invalid snapshot value storage for " + path + "." + name;
        return SceneReadStatus::Invalid;
    }
    if (column.bytes().size() > maximum_bytes) {
        error = path + "." + name + " exceeds attribute byte limit";
        return SceneReadStatus::Invalid;
    }
    output.bytes = column.bytes();
    output.dtype = column.dtype;
    output.semantic = column.semantic;
    output.is_array = column.is_array;
    output.element_count = column.bytes().size() / element_bytes;
    if (retained_column) retained_column->emplace(column);
    return SceneReadStatus::Valid;
}
} // namespace ovr::source
