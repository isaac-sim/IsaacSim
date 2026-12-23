// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "snapshot_layouts.h"
#include "direct_scene.h"
#include "provider/source/snapshot_records.h"

namespace ovr::provider::stage {
namespace {
void append_policy(path_dictionary_instance_t* dictionary,
        const ovr::source::SnapshotRecordColumns& columns,
        const std::string& attr, const ovr::source::ColumnValueView& column,
        bool& world_compatible, std::vector<ovr::source::ColumnPolicyInput>& scratch) {
    using Kind = be_ctx::DirectEditKind;
    if (column.deleted) return;
    // Legacy renderer aliases do not drive canonical native worlds in
    // this runtime. Retain hierarchy interpretation for these scenes.
    if (attr == "localMatrix" || attr == "worldMatrix") world_compatible = false;
    Kind kind = Kind::Unsupported;
    if (is_transform_authority_column(attr)) kind = Kind::Matrix;
    else if (is_simulation_only_column(attr) || attr == "omni:resetXformStack" ||
             attr == "omni:fabric:resetXformStack") kind = Kind::Metadata;
    else if ((attr == "extent" || attr == "_worldExtent") &&
             is_parameter_metadata_refreshable_column(columns, dictionary, attr)) kind = Kind::Metadata;
    else if (!resolved_native_xform_metadata(columns, attr)) return;
    scratch.push_back({attr, be_ctx::DirectColumn{direct_layout(column), kind}});
}
void report(const be_ctx* be, bool incremental) {
    if (std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr, "OVR admission-layouts prims=%zu cached-layouts=%zu incremental=%u\n",
            be->direct_layouts.size(), be->direct_layout_pool.cachedLayouts(), unsigned(incremental));
}
} // namespace

SnapshotLayoutBuilder::SnapshotLayoutBuilder(be_ctx* be, const ovr::source::SceneReadContext& source)
    : enabled_(direct_scene_enabled()) {
    if (!enabled_) return;
    if (source.sourceStage() != be->ext || !source.hasCompleteSnapshot())
        throw std::invalid_argument("Complete current source required for retained layouts");
    owner_ = source.sourceStage();
    dictionary_ = ovstage_get_path_dictionary(owner_);
    if (!dictionary_) throw std::invalid_argument("Missing layout source dictionary");
    expected_ = source.snapshotPrimCount();
}
void SnapshotLayoutBuilder::begin() {
    if (!enabled_) return;
    if (closed_ || active_) throw std::logic_error("Invalid layout record begin");
    active_ = true;
    scratch_.clear();
}
void SnapshotLayoutBuilder::column(const std::string& name, const ovr::source::ColumnValueView& value,
                                   const ovr::source::SnapshotRecordColumns& record) {
    if (!enabled_) return;
    if (closed_ || !active_) throw std::logic_error("Layout column outside record");
    append_policy(dictionary_, record, name, value, world_compatible_, scratch_);
}
void SnapshotLayoutBuilder::end(const std::string& path) {
    if (!enabled_) return;
    if (closed_ || !active_) throw std::logic_error("Invalid layout record end");
    // Full source visitation is ordered and unique. Reject a broken producer
    // instead of publishing incomplete policies for an equal-sized scene.
    if (!layouts_.empty() && layouts_.rbegin()->first >= path)
        throw std::logic_error("Layout records must have sorted unique identities");
    layouts_.emplace_hint(layouts_.end(), path, pool_.intern(scratch_));
    active_ = false;
}
void SnapshotLayoutBuilder::publish(be_ctx* be) && {
    if (!enabled_) return;
    if (closed_ || active_ || layouts_.size() != expected_ || be->ext != owner_ ||
        ovstage_get_path_dictionary(owner_) != dictionary_)
        throw std::logic_error("Incomplete or mismatched layout publication");
    closed_ = true;
    be->direct_layouts.swap(layouts_);
    std::swap(be->direct_layout_pool, pool_);
    be->direct_world_compatible = world_compatible_;
    be->direct_layout_owner = owner_;
    be->direct_layout_dictionary = dictionary_;
    report(be, false);
}
} // namespace ovr::provider::stage

extern "C" void remember_snapshot_layouts(be_ctx* be, const ovr::source::SceneReadContext& source,
        const std::map<std::string, std::vector<std::string>>* changes) {
    if (!direct_scene_enabled()) return;
    if (source.sourceStage() != be->ext || !source.hasCompleteSnapshot())
        throw std::invalid_argument("Complete current source required for retained layouts");
    auto* dictionary = ovstage_get_path_dictionary(be->ext);
    const bool incremental = changes && be->direct_layout_owner == be->ext &&
        be->direct_layout_dictionary == dictionary;
    ovr::source::SnapshotRecordReader records(source, incremental ? changes->size() : 0);
    if (!incremental) {
        SnapshotLayoutBuilder builder(be, source);
        records.visitAllWhile([&](const auto& path, const auto& columns) {
            builder.begin();
            for (const auto& [name, value] : columns) builder.column(name, value, columns);
            builder.end(path);
            return true;
        });
        std::move(builder).publish(be);
        return;
    }
    // Reclassify the whole changed prim: type/schema can change eligibility of
    // otherwise unchanged attributes. Preserve the policy of unrelated prims.
    // An authored alias keeps native-world reuse disabled until a full rebuild.
    std::vector<ovr::source::ColumnPolicyInput> scratch;
    for (const auto& [path, attributes] : *changes) {
        if (!records.visit(path, [&](const auto& columns) {
            scratch.clear();
            for (const auto& [name, value] : columns)
                ovr::provider::stage::append_policy(dictionary, columns, name, value,
                    be->direct_world_compatible, scratch);
            be->direct_layouts.insert_or_assign(path, be->direct_layout_pool.intern(scratch));
        })) be->direct_layouts.erase(path);
    }
    ovr::provider::stage::report(be, true);
}
