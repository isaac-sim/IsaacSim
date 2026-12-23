// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "attribute_reader.h"
#include "read_content_payloads.h"
#include "read_group_payloads.h"
#include "stage_api.h"
#include "provider/mesh_conversion.h"
#include <array>
#include <optional>

namespace ovr::source {
// A selected geometry recipe, not a material/instance interpretation policy.
// The caller chooses the normal/UV attribute names after resolving bindings and
// fallback rules. Each queried prim supplies its own fields; this reader does
// not silently substitute prototype values or infer material UV selection.
struct MeshInputNames {
    std::array<std::string, 6> fields{
        "points", "faceVertexCounts", "faceVertexIndices", "normals", "primvars:st", "primvars:st:indices"};
};

// Typed source data, ready for ordinary conversion after acquisition commits.
// Owns bytes directly, with no PulledColumn metadata or per-prim attribute map.
// Fixed field positions are points/counts/indices/normals/UVs/UV indices.
// Inputs remain immutable while a conversion job borrows input(). Shared SDK
// arrays become shared immutable allocations; no SDK group survives the read.
class MeshInputRecord {
    friend class MeshInputRead;
    std::array<BytePayload, 6> fields_;
    uint8_t present_{};
public:
    bool hasPoints() const { return !fields_[0].empty(); }
    ovr::provider::MeshConversionInput input(bool preserve_corners = false) const & {
        const auto floats = [&](size_t index) {
            const auto& bytes = fields_[index];
            return std::span<const float>{reinterpret_cast<const float*>(bytes.data()), bytes.size()/sizeof(float)};
        };
        const auto integers = [&](size_t index) {
            const auto& bytes = fields_[index];
            return std::span<const int>{reinterpret_cast<const int*>(bytes.data()), bytes.size()/sizeof(int)};
        };
        return {floats(0), floats(3), floats(4), integers(1), integers(2), integers(5), preserve_corners};
    }
    ovr::provider::MeshConversionInput input(bool = false) const && = delete;
};

// Transactional latest-value acquisition for a preselected mesh query/recipe.
// The caller owns the query, stage and stable source read scope. This is a typed
// destination for the ordinary public row decoder, not a second transport.
class MeshInputRead final : private ReadRowSink {
public:
    using Records = std::unordered_map<ovx_primpath_t, MeshInputRecord>;
    static std::optional<MeshInputRead> acquire(PullQuery& query, ovstage_ordinal_t ordinal,
                                               const MeshInputNames& names = {}) {
        if (!query.owner || query.query == OVSTAGE_INVALID_QUERY_HANDLE) return std::nullopt;
        MeshInputRead result;
        auto* dictionary = ovstage_get_path_dictionary(query.owner);
        if (!dictionary) return std::nullopt;
        std::set<std::string> attributes;
        for (size_t i = 0; i < names.fields.size(); ++i) {
            const auto& name = names.fields[i];
            if (name.empty() || !attributes.insert(name).second) return std::nullopt;
            const ovx_string_t text{name.data(), name.size()};
            if (path_dictionary_create_tokens_from_strings(dictionary, &text, 1, &result.tokens_[i]).status != OVX_API_SUCCESS ||
                result.tokens_[i] == OVX_INVALID_TOKEN) return std::nullopt;
        }
        PulledScene unused;
        if (!pull_scene(query.owner, ordinal, &unused, nullptr, &attributes, true, &query,
                        &result, false, nullptr, false)) return std::nullopt;
        // Only a successful completed read establishes optional-field absence.
        // Values already own their payloads; dedup scratch is not retained.
        result.content_.reset();
        return result;
    }
    const Records& records() const & { return records_; }
    const Records& records() const && = delete;
    size_t copiedBytes() const { return copied_bytes_; }
private:
    MeshInputRead() = default;
    bool needs_path_names() const override { return false; }
    void begin_group() override { group_.emplace(); }
    void end_group() noexcept override { group_.reset(); }
    bool record(const ReadPathEntry& source, const ReadColumn& group,
                const uint8_t* bytes, size_t count, bool deleted) override {
        const auto selected = std::find(tokens_.begin(), tokens_.end(), group.attribute);
        if (selected == tokens_.end() || source.source_id == OVX_INVALID_PRIMPATH || deleted ||
            !group.is_array || !group.data.tensors || (count && !bytes)) return false;
        const size_t field = size_t(selected - tokens_.begin());
        const bool integer = field == 1 || field == 2 || field == 5;
        const uint16_t width = integer ? 1 : field == 4 ? 2 : 3;
        const auto type = group.data.tensors[0].dtype;
        if (type.code != (integer ? kDLInt : kDLFloat) || type.bits != 32 ||
            (type.lanes != 1 && type.lanes != width) || count % (width * sizeof(float))) return false;
        auto& target = records_[source.source_id];
        auto& output = target.fields_[field];
        const uint8_t bit = uint8_t(1u << field);
        // Repeated identical current values are harmless; conflicting rows do
        // not authorize group-order/ordinal guesses or partially updated meshes.
        if (target.present_ & bit)
            return output.size() == count && (!count || std::memcmp(output.data(), bytes, count) == 0);
        const auto copy = [&] {
            if (count) output.assign(bytes, bytes + count);
            copied_bytes_ += count;
            return true;
        };
        if (count >= 256) {
            const auto content = [&] { return content_->assign(output, bytes, count, copy); };
            bool reused = false;
            if (!group_->assign(output, bytes, count, content, reused)) return false;
        } else copy();
        target.present_ |= bit;
        return true;
    }
    std::array<ovx_token_t, 6> tokens_{};
    Records records_;
    std::optional<ReadGroupPayloads> group_;
    std::optional<ReadContentPayloads<>> content_{std::in_place};
    size_t copied_bytes_{};
};
} // namespace ovr::source
