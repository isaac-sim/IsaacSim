// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "discovery.h"
#include "scene_sync.h"
#include "provider/source/snapshot_records.h"

namespace ovr::provider::stage {
DiscoveryBuilder::DiscoveryBuilder(be_ctx* be, path_dictionary_instance_t* dictionary)
    : be_(be), dictionary_(dictionary) {
    const char* setting = std::getenv("OVR_PROFILE_NATIVE_PHASES");
    profile_ = setting && std::strcmp(setting, "1") == 0;
}

SnapPrim* DiscoveryBuilder::begin(const std::string& path, size_t column_count) {
    if (path.rfind("/__ovstage_", 0) == 0 || is_viewport_light_path(path)) return nullptr;
    auto entry = result_.emplace_hint(result_.end(), path, SnapPrim{});
    auto& metadata = entry->second;
    metadata.path = path;
    metadata.attrs.reserve(column_count + 1);
    return &metadata;
}

void DiscoveryBuilder::column(SnapPrim* prim, std::string_view name,
                              const ovr::source::ColumnValueView& column, DLDataType dtype) {
    if (!prim || column.deleted) return;
    // Preserve the flattened query surface. Authoring aliases and hierarchy
    // inputs are hidden; the canonical derived local is added separately.
    if (name == "usd-schemas" || name == kWorldMatrixAttribute || name == "worldMatrix" ||
        name == kLocalMatrixAttribute || name == kResetXformStackAttribute) return;
    if (name == "usd-prim-type") {
        using Clock = std::chrono::steady_clock;
        const auto start = profile_ ? Clock::now() : Clock::time_point{};
        if (ovr::source::columnBytes(column).size() == sizeof(uint64_t))
            (void)dict_token_string(dictionary_, load_u64_at(ovr::source::columnBytes(column).data()), &prim->type);
        if (profile_) {
            types_ms_ += std::chrono::duration<double, std::milli>(Clock::now()-start).count();
            ++type_reads_;
        }
        return;
    }
    prim->attrs.push_back({name, dtype, column.is_array, be_sem_of(column.semantic)});
}

void DiscoveryBuilder::derived_local(SnapPrim* prim, std::optional<ovr::source::ColumnValueView> local) {
    if (!prim || !local || local->deleted) return;
    const auto name = be_->snapshot_name("omni:fabric:localMatrix");
    const auto position = std::lower_bound(prim->attrs.begin(), prim->attrs.end(), name,
        [](const SnapAttr& attr, std::string_view value) { return attr.name < value; });
    prim->attrs.insert(position, {name, local->dtype, local->is_array, be_sem_of(local->semantic)});
}

std::map<std::string, SnapPrim> DiscoveryBuilder::finish() {
    if (profile_) std::fprintf(stderr,
        "OVRDISCOVERY prims=%zu type-reads=%zu types_ms=%.3f\n", result_.size(), type_reads_, types_ms_);
    return std::move(result_);
}

std::map<std::string, SnapPrim> prepare_discovery(
    be_ctx* be, const ovr::source::SceneReadContext& source, path_dictionary_instance_t* dictionary,
    const std::map<std::string, std::vector<std::string>>* changes) {
    ovr::detail::WallProfile wall("discovery", 0);
    DiscoveryBuilder builder(be, dictionary);
    ovr::source::SnapshotRecordReader records(source, changes ? changes->size() : 0);
    auto add = [&](const std::string& path, const ovr::source::SnapshotRecordColumns& columns, const auto& layout) {
        auto* metadata = builder.begin(path, layout->second.size());
        if (!metadata) return;
        // Both containers are ordered. Incremental updates merge names rather
        // than searching the column tree for every admitted attribute.
        auto column = columns.begin();
        for (const auto& name : layout->second) {
            while (column != columns.end() && (*column).first < name) ++column;
            if (!(column != columns.end()) || (*column).first != name || (*column).second.deleted) continue;
            const auto& c = (*column).second;
            auto dtype = c.dtype;
            if (c.semantic == OVSTAGE_SEMANTIC_TOKEN_ID ||
                c.semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID)
                dtype = {kDLUInt, 64, 1};
            else if (c.semantic == OVSTAGE_SEMANTIC_CONNECTION_PATH_ID)
                dtype = {kDLUInt, 64, 2};
            else if (!dl_elem_bytes(dtype) || ovr::source::columnBytes(c).size() % dl_elem_bytes(dtype))
                dtype = {kDLUInt, 8, 1};
            builder.column(metadata, name, c, dtype);
        }
        const auto local = columns.find("omni:fabric:localMatrix");
        if (local && !has_source_attribute(layout->second, "omni:fabric:localMatrix"))
            builder.derived_local(metadata, local);
    };
    if (changes) {
        for (const auto& changed : *changes) {
            const auto layout = be->mirror_cols.find(changed.first);
            if (layout != be->mirror_cols.end())
                records.visit(changed.first, [&](const auto& columns) { add(changed.first, columns, layout); });
        }
    } else {
        auto layout = be->mirror_cols.begin();
        records.visitAllWhile([&](const auto& path, const auto& columns) {
            while (layout != be->mirror_cols.end() && layout->first < path) ++layout;
            if (layout != be->mirror_cols.end() && layout->first == path) add(path, columns, layout);
            return true;
        });
    }
    return builder.finish();
}
} // namespace ovr::provider::stage
