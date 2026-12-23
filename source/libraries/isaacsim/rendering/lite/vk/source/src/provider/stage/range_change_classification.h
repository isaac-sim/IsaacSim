// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "complete_snapshot_diff.h"
#include "provider/sorted_lookup.h"
#include <array>
#include <cstdlib>

namespace ovr::provider::stage {
struct RangeChangeOptions {
    bool group_rows = true;
    bool sorted_lookup = true;
    bool lazy_authority = true;
};
inline RangeChangeOptions range_change_options() {
    const auto enabled = [](const char* name) {
        const auto* value = std::getenv(name);
        return !value || std::strcmp(value, "0") != 0;
    };
    return {enabled("OVR_GROUP_CHANGE_ROWS"), enabled("OVR_SORTED_DELTA_LOOKUP"), enabled("OVR_LAZY_AUTHORITY")};
}
namespace range_change_detail {
template<class VisitRetained, class NativeProxyPredicate>
CompleteSnapshotDiff classify(const ovr::source::PulledScene& delta,
        const std::set<std::string>& mirrored, NativeProxyPredicate proxy,
        std::map<std::string, std::vector<std::string>>& effective,
        RangeChangeOptions options, VisitRetained visit_retained) {
    CompleteSnapshotDiff result;
    ovr::SortedLookup mirrored_prims(mirrored, delta.size(), options.sorted_lookup);
    for (const auto& [path, columns] : delta) {
        const bool new_prim = mirrored_prims.find(path) == mirrored.end();
        visit_retained(path, [&](const auto* known) {
            bool checked = false, authority_change = false;
            const auto authority_changed = [&] {
                if (!checked) {
                    if (known && std::any_of(columns.begin(), columns.end(),
                            [](const auto& column) { return is_transform_authority_column(column.first); })) {
                        const auto old = ovr::source::selectTransforms([&](const char* name) { return ovr::source::columnValue(known->find(name)); });
                        const auto now = ovr::source::selectTransforms([&](const char* name) {
                            const auto changed = columns.find(name);
                            // A tombstone overrides the old value; only absence
                            // from the range reuses retained input.
                            return changed == columns.end() ? ovr::source::columnValue(known->find(name)) :
                                ovr::source::columnValue(&changed->second);
                        });
                        // The proxy flag only breaks equal local/world
                        // ordinals; the ancestor walk is ~18% of classify.
                        const auto tie = [](const auto& pair) {
                            return pair.first && pair.second && pair.first->ordinal == pair.second->ordinal;
                        };
                        const bool native_proxy = (tie(old) || tie(now)) && proxy(path);
                        const auto old_world = ovr::source::worldAuthority(old.first, old.second, native_proxy);
                        const auto new_world = ovr::source::worldAuthority(now.first, now.second, native_proxy);
                        const auto a = old_world ? old_world : old.first;
                        const auto b = new_world ? new_world : now.first;
                        authority_change = bool(old_world) != bool(new_world) || bool(a) != bool(b) ||
                            (a && b && !ovr::source::equalColumnValue(*a, *b));
                    }
                    checked = true;
                }
                return authority_change;
            };
            if (!options.lazy_authority) (void)authority_changed();
            std::vector<std::string>* row = nullptr;
            for (const auto& [name, value] : columns) {
                const auto old = known ? ovr::source::columnValue(known->find(name.c_str())) : std::nullopt;
                if (old && ovr::source::equalColumnValue(*old, value) &&
                    !(is_transform_authority_column(name) && authority_changed())) continue;
                result.any_effective = true;
                if (new_prim || value.deleted || !is_transform_column(name)) result.xform_only = false;
                if (options.group_rows) {
                    if (!row) row = &effective.try_emplace(effective.end(), path)->second;
                    row->push_back(name);
                } else effective[path].push_back(name);
            }
        });
    }
    return result;
}
} // namespace range_change_detail

// Classification only: the caller establishes repaired/preserved range history
// and handles structural/population invalidation before using this result.
template<class NativeProxyPredicate>
CompleteSnapshotDiff classify_range_changes(const ovr::source::PulledScene& retained,
        const ovr::source::PulledScene& delta, const std::set<std::string>& mirrored,
        NativeProxyPredicate proxy, std::map<std::string, std::vector<std::string>>& effective,
        RangeChangeOptions options = {}) {
    ovr::SortedLookup prims(retained, delta.size(), options.sorted_lookup);
    return range_change_detail::classify(delta, mirrored, std::move(proxy), effective, options,
        [&](const std::string& path, auto visit) {
            const auto found = prims.find(path);
            if (found == retained.end()) visit(static_cast<const ovr::source::SnapshotRecordColumns*>(nullptr));
            else {
                const ovr::source::SnapshotRecordColumns columns(found->second);
                visit(&columns);
            }
        });
}

template<class NativeProxyPredicate>
CompleteSnapshotDiff classify_range_changes(const ovr::source::SceneReadContext& retained,
        const ovr::source::PulledScene& delta, const std::set<std::string>& mirrored,
        NativeProxyPredicate proxy, std::map<std::string, std::vector<std::string>>& effective,
        RangeChangeOptions options = {}) {
    if (!retained.hasCompleteSnapshot()) throw std::invalid_argument("Complete snapshot required for range classification");
    if (delta.empty()) return {};
    if (!retained.numericSnapshot()) {
        ovr::source::SnapshotRecordReader records(retained);
        return range_change_detail::classify(delta, mirrored, std::move(proxy), effective, options,
            [&](const std::string& path, auto visit) {
                if (!records.visit(path, [&](const auto& columns) { visit(&columns); }))
                    visit(static_cast<const ovr::source::SnapshotRecordColumns*>(nullptr));
            });
    }
    // Bind only compared attributes. Authority spellings are needed only when
    // the range can change matrix selection. No full prim-column sort or
    // decoding of unrelated attribute names is required.
    std::map<std::string, ovx_token_t, std::less<>> fields;
    bool needs_authority = false;
    for (const auto& [path, columns] : delta) for (const auto& [name, value] : columns) {
        fields.try_emplace(name, OVX_INVALID_TOKEN);
        needs_authority |= is_transform_authority_column(name);
    }
    if (needs_authority) for (const char* name : {"localMatrix", "omni:fabric:localMatrix", "omni:xform",
                                                 "omni:fabric:worldMatrix", "worldMatrix"})
        fields.try_emplace(name, OVX_INVALID_TOKEN);
    std::vector<ovx_string_t> names;
    names.reserve(fields.size());
    for (const auto& [name, token] : fields) names.push_back({name.data(), name.size()});
    std::vector<ovx_token_t> tokens(names.size());
    auto* dictionary = ovstage_get_path_dictionary(retained.sourceStage());
    if (!dictionary || (!names.empty() && path_dictionary_create_tokens_from_strings(dictionary,
            names.data(), names.size(), tokens.data()).status != OVX_API_SUCCESS))
        throw std::runtime_error("Range attribute bindings unavailable");
    size_t index = 0;
    for (auto& [name, token] : fields) {
        token = tokens[index++];
        if (token == OVX_INVALID_TOKEN) throw std::runtime_error("Invalid range attribute identity");
    }
    // Tokens of the transform authority spellings, matched by pointer
    // (selectTransforms passes ovr::source::kTransformNames): classification
    // compared these five names as strings twice per changed prim.
    std::array<ovx_token_t, std::size(ovr::source::kTransformNames)> transform_tokens;
    for (size_t i = 0; i < transform_tokens.size(); ++i) {
        const auto field = fields.find(ovr::source::kTransformNames[i]);
        transform_tokens[i] = field == fields.end() ? OVX_INVALID_TOKEN : field->second;
    }
    struct ColumnsLookup {
        ovr::source::NumericSnapshotRead::RecordView columns;
        const decltype(fields)& fields_by_name;
        const decltype(transform_tokens)& transform_by_pointer;
        std::optional<ovr::source::ColumnValueView> find(const char* name) const {
            for (size_t i = 0; i < transform_by_pointer.size(); ++i)
                if (name == ovr::source::kTransformNames[i])
                    return transform_by_pointer[i] == OVX_INVALID_TOKEN ? std::nullopt
                                                                        : columns.find(transform_by_pointer[i]);
            const auto field = fields_by_name.find(name);
            return field == fields_by_name.end() ? std::nullopt : columns.find(field->second);
        }
    };
    return range_change_detail::classify(delta, mirrored, std::move(proxy), effective, options,
        [&](const std::string& path, auto visit) {
            const auto columns = retained.numericRecord(path);
            if (!columns) visit(static_cast<const ColumnsLookup*>(nullptr));
            else {
                const ColumnsLookup lookup{*columns, fields, transform_tokens};
                visit(&lookup);
            }
        });
}
} // namespace ovr::provider::stage
