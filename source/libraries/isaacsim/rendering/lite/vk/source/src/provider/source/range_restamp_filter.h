// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Numeric no-op restamp filter for ordinary range reads against a retained
// complete numeric snapshot.
//
// Producers restamp transform authority columns with unchanged values (on
// factory OVStage rewrites ~6k omni:fabric:worldMatrix rows every step while
// only the camera moves). Decoding each into the named delta costs path
// resolution, ordered-map insertion, by-name classification and a by-name
// fold, only for classification to drop it. This filter withholds such rows
// by source identity and returns them as ordinal-only restamps, which the
// caller folds into the retained snapshot alongside the (now small) delta.
//
// A withheld row is dropped only when classification provably ignores it:
//  - not deleted; dtype, semantic, array-ness and bytes equal the retained
//    value; the prim's transforms were not skipped by the retained read;
//  - no other row of the prim was decoded and no cell repeats in the window;
//  - the newer ordinals do not change the selected local/world authority,
//    whichever way a native-proxy flag would decide a local/world tie.
// Everything else is restored into the delta exactly as decode would have
// produced it, including ordinal precedence and ambiguous-cell reporting.
// The retained snapshot must stay immutable from construction until finish().
#pragma once
#include "attribute_reader.h"
#include "numeric_snapshot_read.h"
#include "path_name_reader.h"
#include "transform_input.h"
#include <algorithm>
#include <array>
#include <cstring>
#include <optional>
#include <unordered_set>
#include <vector>

namespace ovr::source {
class RetainedRestampFilter final : public RangeRestampFilter {
public:
    using Restamp = NumericSnapshotRead::Restamp;

    RetainedRestampFilter(const NumericSnapshotRead& retained, ovstage_instance_t* owner) : retained_(retained) {
        auto* dictionary = ovstage_get_path_dictionary(owner);
        std::array<ovx_string_t, std::size(kTransformNames)> texts{};
        for (size_t i = 0; i < texts.size(); ++i)
            texts[i] = {kTransformNames[i], std::strlen(kTransformNames[i])};
        tokens_.fill(OVX_INVALID_TOKEN);
        if (!dictionary || path_dictionary_create_tokens_from_strings(dictionary, texts.data(), texts.size(),
                tokens_.data()).status != OVX_API_SUCCESS)
            tokens_.fill(OVX_INVALID_TOKEN);
    }

    void reset() override { candidates_.clear(); decoded_.clear(); restamps_.clear(); }

    bool candidate(ovx_primpath_t prim, const ReadColumn& group,
                   const uint8_t* bytes, size_t count, bool deleted) override {
        if (deleted || prim == OVX_INVALID_PRIMPATH || group.attribute == OVX_INVALID_TOKEN) return false;
        const auto slot = std::find(tokens_.begin(), tokens_.end(), group.attribute) - tokens_.begin();
        if (slot >= static_cast<ptrdiff_t>(tokens_.size()) || retained_.transformsSkipped(prim)) return false;
        const auto previous = retained_.value(prim, group.attribute);
        const DLDataType dtype = group.data.tensors ? group.data.tensors[0].dtype : DLDataType{};
        if (!previous || previous->deleted || previous->is_array != group.is_array ||
            previous->semantic != group.semantic || previous->dtype.code != dtype.code ||
            previous->dtype.bits != dtype.bits || previous->dtype.lanes != dtype.lanes)
            return false;
        const auto stored = previous->bytes();
        if (stored.size() != count || (count && std::memcmp(stored.data(), bytes, count) != 0)) return false;
        candidates_.push_back({prim, static_cast<uint8_t>(slot), group.ordinal});
        return true;
    }

    void decoded(ovx_primpath_t prim) override { decoded_.insert(prim); }

    bool finish(path_dictionary_instance_t* dictionary, PulledScene* out,
                std::set<std::pair<std::string, std::string>>* ambiguous_cells) override {
        restamps_.clear();
        if (candidates_.empty()) return true;
        std::stable_sort(candidates_.begin(), candidates_.end(),
            [](const Candidate& a, const Candidate& b) { return a.prim < b.prim; });
        PathNameReader names(dictionary);
        for (size_t begin = 0; begin < candidates_.size();) {
            size_t end = begin + 1;
            while (end < candidates_.size() && candidates_[end].prim == candidates_[begin].prim) ++end;
            const std::span<const Candidate> rows(candidates_.data() + begin, end - begin);
            if (noop(rows)) {
                for (const auto& row : rows) restamps_.push_back({row.prim, tokens_[row.slot], row.ordinal});
            } else if (!restore(rows, names, out, ambiguous_cells)) {
                return false;
            }
            begin = end;
        }
        return true;
    }

    // Valid after a successful finish() of the accepted read.
    const std::vector<Restamp>& restamps() const { return restamps_; }

private:
    struct Candidate {
        ovx_primpath_t prim;
        uint8_t slot;
        ovstage_ordinal_t ordinal;
    };

    bool noop(std::span<const Candidate> rows) const {
        const auto prim = rows.front().prim;
        if (decoded_.contains(prim)) return false;
        std::array<std::optional<ovstage_ordinal_t>, std::size(kTransformNames)> restamped{};
        for (const auto& row : rows) {
            if (restamped[row.slot]) return false; // repeated cell: keep decode precedence/ambiguity
            restamped[row.slot] = row.ordinal;
        }
        using Value = std::optional<ColumnValueView>;
        // One pass over the retained record, first match per token as in
        // RecordView::find (recorded metadata before general columns).
        const auto record = retained_.recordView(prim);
        if (!record) return false;
        std::array<Value, std::size(kTransformNames)> base{};
        record->findAll(tokens_, base);
        const auto lookup = [&](bool after) {
            return [&, after](const char* name) -> Value {
                for (size_t i = 0; i < std::size(kTransformNames); ++i) {
                    if (name != kTransformNames[i]) continue;
                    auto value = base[i];
                    if (after && value && restamped[i]) value->ordinal = *restamped[i];
                    return value;
                }
                return std::nullopt;
            };
        };
        const auto old = selectTransforms(lookup(false));
        const auto now = selectTransforms(lookup(true));
        // The native-proxy flag only decides local/world ordinal ties and is
        // the same before and after. Without the path, require the no-op
        // under both values (classification evaluates exactly one of them).
        const auto unchanged = [&](bool proxy) {
            const auto old_world = worldAuthority(old.first, old.second, proxy);
            const auto new_world = worldAuthority(now.first, now.second, proxy);
            const auto a = old_world ? old_world : old.first;
            const auto b = new_world ? new_world : now.first;
            return bool(old_world) == bool(new_world) && bool(a) == bool(b) &&
                (!a || equalColumnValue(*a, *b));
        };
        return unchanged(false) && unchanged(true);
    }

    // Rebuild withheld rows exactly as decode_read_group records them. Their
    // bytes and metadata equal the retained value (checked in candidate()).
    bool restore(std::span<const Candidate> rows, PathNameReader& names, PulledScene* out,
                 std::set<std::pair<std::string, std::string>>* ambiguous_cells) const {
        const std::string path = names.resolve(rows.front().prim);
        if (path.empty()) return false;
        auto& columns = (*out)[path];
        for (const auto& row : rows) {
            const auto value = retained_.value(row.prim, tokens_[row.slot]);
            if (!value) return false;
            const std::string name = kTransformNames[row.slot];
            auto& column = columns[name];
            if (column.recorded && column.ordinal > row.ordinal) continue;
            if (ambiguous_cells && column.recorded && column.ordinal == row.ordinal)
                ambiguous_cells->emplace(path, name);
            column.recorded = true;
            column.ordinal = row.ordinal;
            column.deleted = false;
            column.dtype = value->dtype;
            column.semantic = value->semantic;
            column.is_array = value->is_array;
            const auto bytes = value->bytes();
            if (bytes.empty()) column.bytes.clear();
            else column.bytes.assign(bytes.data(), bytes.data() + bytes.size());
        }
        return true;
    }

    const NumericSnapshotRead& retained_;
    std::array<ovx_token_t, std::size(kTransformNames)> tokens_{};
    std::vector<Candidate> candidates_;
    std::unordered_set<ovx_primpath_t> decoded_;
    std::vector<Restamp> restamps_;
};
} // namespace ovr::source
