// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/source/snapshot_records.h"
#include "provider/source/transform_input.h"

namespace ovr::provider::stage {
bool is_transform_column(const std::string&);
bool is_transform_authority_column(const std::string&);

struct CompleteSnapshotDiff {
    bool any_effective = false;
    bool xform_only = true;
};

namespace snapshot_diff_detail {
// Both path and attribute traversals preserve lexical ordering. Payloads remain
// borrowed until an effective change is copied into the small named delta.
template<class Rows, class Visit>
void mergePaths(const Rows& before, const Rows& after, Visit&& visit) {
    auto old = before.begin(), now = after.begin();
    while (old != before.end() || now != after.end()) {
        if (now == after.end() || (old != before.end() && old->first < now->first)) {
            visit(old->first, &old->second, nullptr);
            ++old;
        } else if (old == before.end() || now->first < old->first) {
            visit(now->first, nullptr, &now->second);
            ++now;
        } else {
            visit(now->first, &old->second, &now->second);
            ++old; ++now;
        }
    }
}
inline bool authorityChanged(const ovr::source::SnapshotRecordColumns& before,
                             const ovr::source::SnapshotRecordColumns& after, bool proxy) {
    const auto old = ovr::source::selectTransforms([&](const char* name) { return before.find(name); });
    const auto now = ovr::source::selectTransforms([&](const char* name) { return after.find(name); });
    const auto old_world = ovr::source::worldAuthority(old.first, old.second, proxy);
    const auto new_world = ovr::source::worldAuthority(now.first, now.second, proxy);
    const auto a = old_world ? old_world : old.first;
    const auto b = new_world ? new_world : now.first;
    return bool(old_world) != bool(new_world) || bool(a) != bool(b) ||
           (a && b && !ovr::source::equalColumnValue(*a, *b));
}

template<class NativeProxyPredicate>
class Classifier {
public:
    Classifier(const std::set<std::string>& mirrored, ovstage_ordinal_t ordinal,
               NativeProxyPredicate predicate, ovr::source::PulledScene& delta,
               std::map<std::string, std::vector<std::string>>& changes)
        : mirrored_(mirrored), ordinal_(ordinal), predicate_(std::move(predicate)), delta_(delta), changes_(changes) {}
    void prim(const std::string& path, const ovr::source::SnapshotRecordColumns* previous,
              const ovr::source::SnapshotRecordColumns* current) {
        const ovr::source::PulledColumns empty;
        const ovr::source::SnapshotRecordColumns empty_view(empty);
        const auto& old = previous ? *previous : empty_view;
        const auto& now = current ? *current : empty_view;
        const bool new_prim = !previous || !mirrored_.count(path);
        const bool authority = previous && current && authorityChanged(old, now, predicate_(path));
        std::vector<std::string> deleted;
        const auto change = [&](auto column) {
            delta_[path][column.first] = ovr::source::retainColumn(column.second);
            changes_[path].push_back(column.first);
            result.any_effective = true;
            if (new_prim || column.second.deleted || !is_transform_column(column.first)) result.xform_only = false;
        };
        const auto remove = [&](auto column) {
            ovr::source::PulledColumn tombstone;
            tombstone.dtype = column.second.dtype;
            tombstone.semantic = column.second.semantic;
            tombstone.is_array = column.second.is_array;
            tombstone.ordinal = ordinal_;
            tombstone.deleted = tombstone.recorded = true;
            delta_[path][column.first] = std::move(tombstone);
            deleted.push_back(column.first);
            result.any_effective = true;
            result.xform_only = false;
        };
        auto a = old.begin(), b = now.begin();
        while (a != old.end() || b != now.end()) {
            if (!(b != now.end()) || (a != old.end() && (*a).first < (*b).first)) {
                remove(*a); ++a;
            } else if (!(a != old.end()) || (*b).first < (*a).first) {
                change(*b); ++b;
            } else {
                if (!ovr::source::equalColumnValue((*a).second, (*b).second) ||
                    (authority && is_transform_authority_column((*b).first))) change(*b);
                ++a; ++b;
            }
        }
        if (!deleted.empty()) {
            auto& names = changes_[path];
            names.insert(names.end(), deleted.begin(), deleted.end());
        }
    }
    CompleteSnapshotDiff result;
private:
    const std::set<std::string>& mirrored_;
    ovstage_ordinal_t ordinal_;
    NativeProxyPredicate predicate_;
    ovr::source::PulledScene& delta_;
    std::map<std::string, std::vector<std::string>>& changes_;
};
} // namespace snapshot_diff_detail

template<class NativeProxyPredicate>
CompleteSnapshotDiff diff_complete_snapshot(
        const ovr::source::PulledScene& before, const ovr::source::PulledScene& after,
        const std::set<std::string>& mirrored, ovstage_ordinal_t ordinal,
        NativeProxyPredicate predicate, ovr::source::PulledScene* delta,
        std::map<std::string, std::vector<std::string>>* changes) {
    snapshot_diff_detail::Classifier classifier(mirrored, ordinal, std::move(predicate), *delta, *changes);
    snapshot_diff_detail::mergePaths(before, after, [&](const std::string& path,
            const ovr::source::PulledColumns* old, const ovr::source::PulledColumns* now) {
        std::optional<ovr::source::SnapshotRecordColumns> a, b;
        if (old) a.emplace(*old);
        if (now) b.emplace(*now);
        classifier.prim(path, a ? &*a : nullptr, b ? &*b : nullptr);
    });
    return classifier.result;
}

// The caller replaces retained ownership even for provenance-only changes.
// Scope mismatch needs a full re-anchor, never inferred deletions of unread data.
template<class NativeProxyPredicate>
CompleteSnapshotDiff diff_complete_snapshot(
        const ovr::source::SceneReadContext& before, const ovr::source::SceneReadContext& after,
        const std::set<std::string>& mirrored, ovstage_ordinal_t ordinal,
        NativeProxyPredicate predicate, ovr::source::PulledScene* delta,
        std::map<std::string, std::vector<std::string>>* changes) {
    const auto old = before.numericSnapshot();
    const auto now = after.numericSnapshot();
    if (!old || !now || !before.sourceStage() || before.sourceStage() != after.sourceStage() ||
        !before.hasCompleteSnapshot() || !after.hasCompleteSnapshot() ||
        before.readOrdinal() > ordinal || after.readOrdinal() != ordinal || !old->sameScope(*now) ||
        !old->matches(before.sourceStage(), before.readOrdinal()) || !now->matches(after.sourceStage(), ordinal))
        throw std::invalid_argument("Complete matching numeric snapshots required for replacement diff");
    ovr::source::SnapshotRecordReader old_records(before), new_records(after);
    snapshot_diff_detail::Classifier classifier(mirrored, ordinal, std::move(predicate), *delta, *changes);
    snapshot_diff_detail::mergePaths(old->orderedPrims(), now->orderedPrims(), [&](const std::string& path,
            const ovx_primpath_t* a, const ovx_primpath_t* b) {
        std::optional<ovr::source::SnapshotRecordColumns> old_view, new_view;
        if (a) old_view.emplace(old_records.numericView(*a));
        if (b) new_view.emplace(new_records.numericView(*b));
        classifier.prim(path, old_view ? &*old_view : nullptr, new_view ? &*new_view : nullptr);
    });
    return classifier.result;
}
} // namespace ovr::provider::stage
