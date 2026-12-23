// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "scene_sync.h"
#include "products.h"
#include "provider/scene/renderer_updates.h"

namespace ovr::source { class SnapshotRecordColumns; class ColumnValueView; }

struct PreparedDirectTransforms {
    std::optional<ovr::scene::TransformState> rebuilt;
    std::optional<ovr::scene::TransformTransaction> update;
    // True only after this step checked complete membership and current public
    // parent values. A world-only update or producer declaration does not prove
    // this, even when it returns a transaction with the same generation.
    bool source_structure_validated{};
    // Namespace/value coverage is independent of the native parent graph.
    bool source_membership_validated{};
    explicit PreparedDirectTransforms(ovr::scene::TransformState&& value) : rebuilt(std::move(value)) {}
    explicit PreparedDirectTransforms(ovr::scene::TransformTransaction&& value,
            bool validated_structure = false)
        : update(std::move(value)), source_structure_validated(validated_structure) {}
    const ovr::scene::TransformState& view() const {
        return update ? update->view() : *rebuilt;
    }
    void commit(ovr::scene::TransformState& target) {
        if (update) update->commit();
        else target = std::move(*rebuilt);
    }
};

extern "C" {
bool direct_scene_enabled();
bool prepare_source_path_query(ovstage_instance_t* stage, const std::vector<std::string>& paths,
                               MirrorWriteSlot& cache, const SourceQueryIdentity& identity = {});
bool validate_parent_read(be_ctx* be, ovstage_ordinal_t ordinal);
bool verify_native_worlds(be_ctx* be, ovstage_ordinal_t ordinal, const ovr::source::SceneReadContext& source,
                          const ovr::scene::TransformState& expected);
bool refresh_native_world_values(be_ctx* be, ovstage_ordinal_t ordinal, PulledScene& scene,
        PulledScene& delta, std::map<std::string, std::vector<std::string>>& changes,
        bool& changed, const PulledScene* latest_worlds,
        const PullQuery* complete_query = nullptr);
// Numeric ownership uses the same current-world read and comparison policy.
// Invalidate world_snapshot.destinations before replacing/destroying the owner.
// transform_roots (see transform_change_roots) limits the read to those
// subtrees when they cover at most a quarter of the retained world rows.
bool refresh_numeric_world_values(be_ctx* be, ovstage_ordinal_t ordinal, ovr::source::NumericSnapshotRead& scene,
        PulledScene& delta, std::map<std::string, std::vector<std::string>>& changes,
        bool& changed, const PulledScene* latest_worlds,
        const PullQuery* complete_query = nullptr,
        const std::vector<std::string>* transform_roots = nullptr);
void read_world_rows(PullQuery query, const WorldReadLayout& layout,
                    std::vector<ovr::scene::TransformEdit>& edits,
                    ovstage_ordinal_t ordinal);
void read_consumer_worlds(PullQuery query, WorldConsumerBindings& binding,
                         ovstage_ordinal_t ordinal);
PreparedDirectTransforms prepare_consumer_worlds(be_ctx* be, ovstage_ordinal_t ordinal,
        const ovr::source::SceneReadContext& source, const char* const* products, size_t product_count,
        bool prefetched, bool selective_window,
        const std::map<std::string, std::vector<std::string>>& changes);
void bind_direct_source(be_ctx* be, ovstage_ordinal_t ordinal, const ovr::source::SceneReadContext& source);
void validate_direct_source(be_ctx* be, ovstage_ordinal_t ordinal, const ovr::source::SceneReadContext& source,
                            bool owned_structure = false);
PreparedDirectTransforms rebuild_snapshot_transforms(be_ctx*,
    const ovr::source::SceneReadContext&, const ovr::source::NativeInstances&);
ovr::scene::VisibilityState prepare_direct_visibility(be_ctx* be, const ovr::source::SceneReadContext& source,
        const ovr::scene::TransformState& transforms);
bool compare_direct_transforms(be_ctx* be, ovstage_ordinal_t ordinal,
        std::optional<PreparedDirectTransforms>& candidate, std::optional<ovr::scene::VisibilityState>& visibility);
bool resolved_native_xform_metadata(const ovr::source::SnapshotRecordColumns& columns,
                                    const std::string& attribute);
void remember_snapshot_layouts(be_ctx* be, const ovr::source::SceneReadContext& source,
        const std::map<std::string, std::vector<std::string>>* changes = nullptr);
bool admit_direct_changes(be_ctx* be, const ovr::source::SceneReadContext& source,
        const std::map<std::string,std::vector<std::string>>& changes,
        path_dictionary_instance_t* dictionary, bool resolved_native,
        const char* const* products, size_t product_count);
}

// C++ linkage: MSVC refuses a C-linkage function that returns a class template.
be_ctx::DirectLayout direct_layout(const ovr::source::ColumnValueView& c);
std::optional<PreparedDirectTransforms> prepare_direct_transforms(
        be_ctx* be, ovstage_ordinal_t ordinal, const ovr::source::SceneReadContext& source,
        const std::map<std::string, std::vector<std::string>>& changes,
        const ovr::source::NativeInstances& instances, bool full,
        const SourcePathIds* source_path_ids = nullptr,
        bool owned_structure = false);
