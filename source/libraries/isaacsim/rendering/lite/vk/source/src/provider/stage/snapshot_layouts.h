// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "context.h"

namespace ovr::source { class SnapshotRecordColumns; }

namespace ovr::provider::stage {
// Build update policies during full source admission. No source values or
// borrowed record views survive column(). Publication follows successful render;
// abandoning the candidate leaves the previous policies and owner untouched.
// Attribute names supplied to column() must remain valid through end().
class SnapshotLayoutBuilder {
public:
    SnapshotLayoutBuilder(be_ctx* be, const ovr::source::SceneReadContext& source);
    SnapshotLayoutBuilder(const SnapshotLayoutBuilder&) = delete;
    SnapshotLayoutBuilder& operator=(const SnapshotLayoutBuilder&) = delete;
    void begin();
    void column(const std::string& name, const ovr::source::ColumnValueView& value,
                const ovr::source::SnapshotRecordColumns& record);
    void end(const std::string& path);
    void publish(be_ctx* be) &&;
private:
    ovstage_instance_t* owner_{};
    path_dictionary_instance_t* dictionary_{};
    size_t expected_{};
    ovr::source::SceneLayouts layouts_;
    ovr::source::ColumnPolicyPool pool_;
    std::vector<ovr::source::ColumnPolicyInput> scratch_;
    bool enabled_{}, active_{}, closed_{}, world_compatible_ = true;
};
} // namespace ovr::provider::stage
