// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "context.h"

namespace ovr::provider::stage {
// Builds an unpublished metadata snapshot. Full admission can append columns
// while validating them; incremental updates use the same representation.
// Attribute names must come from be_ctx's stable snapshot name pool.
class DiscoveryBuilder {
public:
    DiscoveryBuilder(be_ctx* be, path_dictionary_instance_t* dictionary);
    SnapPrim* begin(const std::string& path, size_t column_count);
    void column(SnapPrim* prim, std::string_view name, const ovr::source::ColumnValueView& column,
                DLDataType dtype);
    void derived_local(SnapPrim* prim, std::optional<ovr::source::ColumnValueView> local);
    void discard(const std::string& path) { result_.erase(path); }
    std::map<std::string, SnapPrim> finish();
private:
    be_ctx* be_;
    path_dictionary_instance_t* dictionary_;
    std::map<std::string, SnapPrim> result_;
    bool profile_;
    size_t type_reads_ = 0;
    double types_ms_ = 0;
};
} // namespace ovr::provider::stage
