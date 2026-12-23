// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "attribute_reader.h"
#include "stage_api.h"
#include "scene_attributes.h"
#include "read_content_payloads.h"
#include "read_group_payloads.h"
#include "column_value_view.h"
#include "scene_metadata_fields.h"
#include <array>
#include <optional>
#include <cstring>
#include <span>

namespace ovr::source {
class WorldReadLayout;
// Scratch for one latest-value read. The caller publishes only after pull_scene
// succeeds. IDs belong to the live source dictionary; payloads are owned and no
// read-group memory escapes record(). This does not establish absence coverage.
class NumericSnapshotRead final : public ReadRowSink {
    friend class SnapshotColumnBindings;
    friend struct TransformUpdates;
    using Columns = std::vector<std::pair<ovx_token_t, PulledColumn>>;
    struct Record {
        std::array<SceneMetadataValue, sceneMetadataFields.size()> metadata;
        Columns columns;
    };
    using FieldTokens = std::array<ovx_token_t, sceneMetadataFields.size()>;
    using Values = std::unordered_map<ovx_primpath_t, Record>;
    FieldTokens metadata_tokens_{};
    ovx_token_t last_field_attribute_ = OVX_INVALID_TOKEN;
    size_t last_field_slot_ = sceneMetadataFields.size();
public:
    NumericSnapshotRead(ovstage_instance_t* owner, ovstage_ordinal_t ordinal);
    // Transactional global latest-value acquisition. Coverage is published only
    // after public read cleanup succeeds, including attributes with no rows.
    static std::optional<NumericSnapshotRead> acquireAttributes(ovstage_instance_t* owner,
            ovstage_ordinal_t ordinal, const std::set<std::string>& attributes) {
        return acquire(owner, ordinal, attributes, false);
    }
    // Discover every registered column, including material namespaces. Native
    // transform aliases additionally require explicit requests on this runtime.
    static std::optional<NumericSnapshotRead> acquireAll(ovstage_instance_t* owner,
            ovstage_ordinal_t ordinal) {
        return acquire(owner, ordinal,
            {transformStateAttributes.begin(), transformStateAttributes.end()}, true);
    }
    // Complete renderer input domain, matching the named production filter.
    // Excluded fields are unread, not authoritative absent values.
    static std::optional<NumericSnapshotRead> acquireRasterScene(ovstage_instance_t* owner,
            ovstage_ordinal_t ordinal, bool defer_transforms = true,
            std::set<std::string>* acquired_attributes = nullptr,
            std::span<const char* const> excluded_paths = {}) {
        return acquire(owner, ordinal,
            {transformStateAttributes.begin(), transformStateAttributes.end()}, true, true, defer_transforms,
            acquired_attributes, excluded_paths);
    }
    using OrderedPrims = std::vector<std::pair<std::string, ovx_primpath_t>>;
    // One immutable name index per complete acquisition, built on first use.
    // Copies share it; world-value publication cannot change its membership.
    const OrderedPrims& orderedPrims() const;
    const std::string* primName(ovx_primpath_t id) const;
    ovx_primpath_t primId(std::string_view path) const;
    bool complete() const { return complete_; } // Within this snapshot's attribute domain.
    bool attributeInScope(std::string_view name) const { return !raster_scope_ || rasterSceneAttribute(name); }
    bool sameScope(const NumericSnapshotRead& other) const { return raster_scope_ == other.raster_scope_ && skipped_transforms_ == other.skipped_transforms_ && excluded_prims_ == other.excluded_prims_; }
    bool transformsSkipped(ovx_primpath_t prim) const { return skipped_transforms_.contains(prim); }
    void collected_prim_ids(std::vector<ovx_primpath_t>& ids) const override {
        ids.reserve(ids.size() + values_.size());
        for (const auto& [id, columns] : values_) ids.push_back(id);
    }
    bool contains_prim(ovx_primpath_t prim) const override { return values_.contains(prim); }
    bool canonical_transforms(ovx_primpath_t prim) const override {
        const auto* local = find(prim, canonical_local_);
        const auto* world = find(prim, canonical_world_);
        return local && world && canonicalTransformColumn(*local) && canonicalTransformColumn(*world);
    }
    void skipped_transforms(ovx_primpath_t prim) override { skipped_transforms_.insert(prim); }
    void clear_skipped_transforms() override { skipped_transforms_.clear(); }
    bool matches(ovstage_instance_t* owner, ovstage_ordinal_t ordinal) const {
        return owner_ == owner && ordinal_ == ordinal;
    }
    bool coversAttribute(ovx_token_t attribute) const {
        if (attribute == OVX_INVALID_TOKEN) return false;
        if (!skipped_transforms_.empty()) {
            std::string name;
            if (!dict_token_string(ovstage_get_path_dictionary(owner_), attribute, &name) || authoredXformAttribute(name))
                return false;
        }
        if (coverage_.contains(attribute)) return true;
        if (!complete_) return false;
        if (!raster_scope_) return true;
        std::string name;
        return dict_token_string(ovstage_get_path_dictionary(owner_), attribute, &name) && attributeInScope(name);
    }
    bool needs_path_names() const override { return false; }
    void begin_group() override { group_payloads_.emplace(); }
    void end_group() noexcept override { group_payloads_.reset(); }
    bool record(const ReadPathEntry& source, const ReadColumn& group,
                const uint8_t* bytes, size_t count, bool deleted) override;
    // Borrowed source-record interface. Consumers see values and identities,
    // never the owner's generic attribute table. Neither traversal nor lookup
    // copies payloads, resolves names or allocates a scene-sized index. Views
    // must not outlive this owner or span any source publication/mutation.
    class RecordView {
        friend class NumericSnapshotRead;
        const Record* record_;
        const FieldTokens* fields_;
        RecordView(const Record& record, const FieldTokens& fields) : record_(&record), fields_(&fields) {}
    public:
        size_t size() const {
            return record_->columns.size() + std::count_if(record_->metadata.begin(), record_->metadata.end(),
                [](const auto& value) { return value.recorded; });
        }
        const void* identity() const { return record_; }
        std::optional<ColumnValueView> find(ovx_token_t attribute) const {
            if (attribute == OVX_INVALID_TOKEN) return std::nullopt;
            for (size_t i = 0; i < fields_->size(); ++i)
                if ((*fields_)[i] == attribute && record_->metadata[i].recorded) return record_->metadata[i].view();
            for (const auto& [token, column] : record_->columns)
                if (token == attribute) return ColumnValueView(column);
            return std::nullopt;
        }
        // find() for several attributes in one token-only pass; views are
        // built only for matches. Same precedence as find().
        template<size_t N>
        void findAll(const std::array<ovx_token_t, N>& attributes,
                     std::array<std::optional<ColumnValueView>, N>& out) const {
            for (size_t i = 0; i < fields_->size(); ++i) {
                if (!record_->metadata[i].recorded) continue;
                for (size_t k = 0; k < N; ++k)
                    if (!out[k] && attributes[k] != OVX_INVALID_TOKEN && (*fields_)[i] == attributes[k])
                        out[k] = record_->metadata[i].view();
            }
            for (const auto& [token, column] : record_->columns)
                for (size_t k = 0; k < N; ++k)
                    if (!out[k] && attributes[k] != OVX_INVALID_TOKEN && token == attributes[k])
                        out[k] = ColumnValueView(column);
        }
        struct Entry { ovx_token_t first; ColumnValueView second; };
        class Iterator {
            const Record* record_;
            const FieldTokens* fields_;
            size_t index_;
            void skipAbsent() {
                while (index_ < fields_->size() && !record_->metadata[index_].recorded) ++index_;
            }
        public:
            Iterator(const Record& record, const FieldTokens& fields, size_t index)
                : record_(&record), fields_(&fields), index_(index) { skipAbsent(); }
            Entry operator*() const {
                if (index_ < fields_->size()) return {(*fields_)[index_], record_->metadata[index_].view()};
                const auto& entry = record_->columns[index_ - fields_->size()];
                return {entry.first, ColumnValueView(entry.second)};
            }
            Iterator& operator++() { ++index_; skipAbsent(); return *this; }
            bool operator!=(const Iterator& other) const { return index_ != other.index_; }
        };
        Iterator begin() const { return {*record_, *fields_, 0}; }
        Iterator end() const { return {*record_, *fields_, fields_->size() + record_->columns.size()}; }
    };
    class RecordsView {
        friend class NumericSnapshotRead;
        const Values* records_;
        const FieldTokens* fields_;
        RecordsView(const Values& records, const FieldTokens& fields) : records_(&records), fields_(&fields) {}
    public:
        struct Entry { ovx_primpath_t first; RecordView second; };
        class Iterator {
            Values::const_iterator current_;
            const FieldTokens* fields_;
        public:
            Iterator(Values::const_iterator current, const FieldTokens& fields) : current_(current), fields_(&fields) {}
            Entry operator*() const { return {current_->first, RecordView(current_->second, *fields_)}; }
            Iterator& operator++() { ++current_; return *this; }
            bool operator!=(const Iterator& other) const { return current_ != other.current_; }
        };
        Iterator begin() const { return {records_->begin(), *fields_}; }
        Iterator end() const { return {records_->end(), *fields_}; }
    };
    size_t primCount() const { return values_.size(); }
    RecordsView records() const & { return RecordsView(values_, metadata_tokens_); }
    RecordsView records() const && = delete;
    std::optional<RecordView> recordView(ovx_primpath_t prim) const & {
        const auto found = values_.find(prim);
        return found == values_.end() ? std::nullopt : std::optional(RecordView(found->second, metadata_tokens_));
    }
    std::optional<RecordView> recordView(ovx_primpath_t) const && = delete;
    const std::unordered_set<ovx_token_t>& coveredAttributes() const { return coverage_; }
    // Covered attribute names, decoded once at acquisition. Every
    // SceneReadContext over this snapshot shares the table instead of
    // decoding each token through the path dictionary per context.
    using AttributeNames = std::unordered_map<std::string, ovx_token_t>;
    const std::shared_ptr<const AttributeNames>& attributeNames() const { return attribute_names_; }
    // Stable storage bindings for general columns (including transform inputs).
    // Read-only consumers must use value(): compact metadata has no PulledColumn.
    const PulledColumn* find(ovx_primpath_t prim, ovx_token_t attribute) const {
        const auto row = values_.find(prim);
        if (row == values_.end()) return nullptr;
        for (size_t i = 0; i < metadata_tokens_.size(); ++i)
            if (metadata_tokens_[i] == attribute && row->second.metadata[i].recorded)
                throw std::logic_error("Compact scene metadata requires a value view");
        const auto& columns = row->second.columns;
        const auto column = std::find_if(columns.begin(), columns.end(),
            [&](const auto& entry) { return entry.first == attribute; });
        return column == columns.end() ? nullptr : &column->second;
    }
    std::optional<ColumnValueView> value(ovx_primpath_t prim, ovx_token_t attribute) const {
        const auto row = recordView(prim);
        return row ? row->find(attribute) : std::nullopt;
    }
    class ValueUpdateScratch {
        friend class NumericSnapshotRead;
        struct Cell {
            PulledColumn* target{};
            SceneMetadataValue* metadata{};
            const PulledColumn* current{};
            uint8_t* destination{};
            PulledBytes replacement;
            bool replace_storage{};
        };
        std::vector<Cell> cells;
    };
    // Fold an already completed/repaired named delta, not a change-discovery
    // API. The provider must first establish preserved history and absence of
    // population/structural invalidation through its normal update boundary.
    // Only existing columns with unchanged layout qualify. A refusal requires
    // full reacquisition; it changes neither values nor the snapshot ordinal.
    // Do not use prior borrowed contexts after publication; construct them anew.
    // Ordinal-only provenance for unchanged values withheld from a range delta
    // (range_restamp_filter.h). Applied after foldExistingValues advanced this
    // snapshot to `ordinal`; validates every cell before changing any.
    struct Restamp {
        ovx_primpath_t prim;
        ovx_token_t attribute;
        ovstage_ordinal_t ordinal;
    };
    bool applyRestamps(ovstage_instance_t* owner, ovstage_ordinal_t ordinal, std::span<const Restamp> restamps);
    bool foldExistingValues(ovstage_instance_t* owner, ovstage_ordinal_t before,
            ovstage_ordinal_t after, const PulledScene& changes, ValueUpdateScratch& scratch);
    // Publish a completed current-world read at this snapshot's ordinal.
    // This is not an ordinal delta or a membership update: the caller must
    // finish/release the public read and establish selected-row completeness.
    // Caller-serialized; borrowed value views must not span publication.
    // Validate and prepare every destination before changing any value. Fixed
    // matrix storage is reused; publication allocates no replacement payloads.
    class WorldRefreshScratch {
        friend class NumericSnapshotRead;
        std::vector<PulledColumn*> targets;
        std::vector<uint8_t*> destinations;
    };
    bool refreshWorlds(ovstage_instance_t* owner, ovstage_ordinal_t ordinal,
                       const WorldReadLayout& layout, std::span<const PulledColumn> current,
                       WorldRefreshScratch& scratch);

    // Publish completed latest reads of prototypeTransformAttributes for the
    // explicitly selected, existing prims. Missing fields mean current absence;
    // no other attributes or prim membership may change. Same/zero-ordinal rows
    // are allowed. The caller must finish the read and validate composition
    // before publication. Refusal leaves values and ordinal unchanged.
    // bindings_changed reports column/payload address invalidation; unchanged
    // membership and private equal-size payloads preserve their addresses.
    // Prior borrowed contexts must not span publication. This is not a delta.
    bool refreshPrototypeInputs(ovstage_instance_t* owner, ovstage_ordinal_t ordinal,
            std::span<const std::string> paths, const PulledScene& current,
            bool& bindings_changed);

private:
    // Broad reads can omit a connection-valued input when another prim uses
    // the same name for a numeric value. Follow missing input targets by ID,
    // retaining point reads directly in this owner rather than a named mirror.
    bool completeInputs(std::set<std::string>& attributes) {
        using Target = std::pair<ovx_primpath_t, ovx_token_t>;
        std::vector<Target> pending;
        const auto append = [&](const auto& column) {
            if (column.deleted || column.semantic != OVSTAGE_SEMANTIC_CONNECTION_PATH_ID ||
                column.dtype.code != kDLUInt || column.dtype.bits != 64 ||
                column.dtype.lanes != 2 || columnBytes(column).size() % 16 != 0) return;
            for (size_t offset = 0; offset < columnBytes(column).size(); offset += 16) {
                uint64_t path, token;
                std::memcpy(&path, columnBytes(column).data() + offset, sizeof(path));
                std::memcpy(&token, columnBytes(column).data() + offset + 8, sizeof(token));
                pending.emplace_back(path, token);
            }
        };
        for (const auto& [prim, columns] : records())
            for (const auto& [attribute, column] : columns) append(column);
        auto* dictionary = ovstage_get_path_dictionary(owner_);
        std::set<Target> visited;
        for (size_t index = 0; index < pending.size(); ++index) {
            const auto [prim, attribute] = pending[index];
            if (value(prim, attribute) || !visited.insert(pending[index]).second) continue;
            std::string name;
            if (!dict_token_string(dictionary, attribute, &name) || name.rfind("inputs:", 0) != 0) continue;
            ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
            if (path_dictionary_create_path_list_from_paths(dictionary, &prim, 1, &list).status != OVX_API_SUCCESS)
                return false;
            PullQuery query;
            query.owner = owner_;
            bool ok = ovstage_query_from_path_list(owner_, list, &query.query) == OVSTAGE_OK &&
                query.query != OVSTAGE_INVALID_QUERY_HANDLE;
            if (ok) {
                query.prim_count = 1;
                std::set<std::string> names{name};
                PulledScene unused;
                ok = pull_scene(owner_, ordinal_, &unused, nullptr, &names, true, &query,
                                this, false, nullptr, false);
            }
            if (query.query != OVSTAGE_INVALID_QUERY_HANDLE &&
                !clear_pull_query(&query, "numeric material input query release")) ok = false;
            if (path_dictionary_release_path_list_reference(dictionary, list).status != OVX_API_SUCCESS) ok = false;
            if (!ok) return false;
            attributes.insert(name);
            if (const auto* column = find(prim, attribute)) append(*column);
        }
        return true;
    }
    static std::optional<NumericSnapshotRead> acquire(ovstage_instance_t* owner,
            ovstage_ordinal_t ordinal, std::set<std::string> attributes, bool discover, bool raster = false,
            bool defer_transforms = false, std::set<std::string>* acquired_attributes = nullptr,
            std::span<const char* const> excluded_paths = {}) {
        if (!owner) return std::nullopt;
        NumericSnapshotRead result(owner, ordinal);
        auto* dictionary = ovstage_get_path_dictionary(owner);
        if (!dictionary) return std::nullopt;
        if (defer_transforms) {
            const ovx_string_t names[] = {{"omni:fabric:localMatrix", sizeof("omni:fabric:localMatrix") - 1}, {"omni:fabric:worldMatrix", sizeof("omni:fabric:worldMatrix") - 1}};
            ovx_token_t tokens[2]{};
            if (path_dictionary_create_tokens_from_strings(dictionary, names, 2, tokens).status != OVX_API_SUCCESS)
                return std::nullopt;
            result.canonical_local_ = tokens[0];
            result.canonical_world_ = tokens[1];
        }
        for (const auto& name : attributes) if (name.empty()) return std::nullopt;
        PulledScene unused;
        if (!pull_scene(owner, ordinal, &unused, nullptr, &attributes, !discover, nullptr,
                        &result, true, raster ? rasterSceneAttribute : nullptr, false, defer_transforms)) return std::nullopt;
        if (discover && !result.completeInputs(attributes)) return std::nullopt;
        std::unordered_set<ovx_token_t> requested;
        auto names = std::make_shared<AttributeNames>();
        for (const auto& name : attributes) {
            const ovx_string_t text{name.data(), name.size()};
            ovx_token_t token = OVX_INVALID_TOKEN;
            if (path_dictionary_create_tokens_from_strings(dictionary,
                    &text, 1, &token).status != OVX_API_SUCCESS || token == OVX_INVALID_TOKEN)
                return std::nullopt;
            requested.insert(token);
            names->emplace(name, token);
        }
        result.attribute_names_ = std::move(names);
        // Columns retain immutable owners; discard temporary deduplication
        // tables before publishing the snapshot.
        result.reportRetention();
        result.group_payloads_.reset();
        result.content_payloads_.reset();
        result.coverage_ = std::move(requested);
        result.complete_ = discover;
        result.raster_scope_ = raster;
        // Exclusion belongs to acquisition scope, before any borrowed name or
        // column views escape. Scope equality prevents comparing unlike domains.
        for (const char* path : excluded_paths) {
            if (!path || !*path) return std::nullopt;
            const ovx_string_t text{path, std::strlen(path)};
            ovx_primpath_t id = OVX_INVALID_PRIMPATH;
            if (dictionary->vtable->create_paths_from_strings(dictionary->context, &text, 1, &id).status != OVX_API_SUCCESS ||
                id == OVX_INVALID_PRIMPATH) return std::nullopt;
            result.excluded_prims_.insert(id);
            result.values_.erase(id);
            result.skipped_transforms_.erase(id);
        }
        if (discover) result.prim_names_ = makePrimNames();
        if (acquired_attributes) acquired_attributes->swap(attributes);
        return result;
    }
    // Optional acquisition diagnostics, never consulted for source semantics.
    // Sample delivery order with a pseudorandom sequence rather than selecting
    // every Nth row, which can alias regular groups/instance layouts.
    struct RetentionProfile {
        bool enabled = false;
        uint32_t random = 0x793d12a5u;
        size_t rows{}, samples{}, new_columns{}, growths{}, moved_columns{};
        size_t copied_rows{}, copied_bytes{}, group_reused_rows{}, group_reused_bytes{};
        double lookup_ms{}, payload_ms{};
    } profile_;
    void reportRetention() const;
    struct PrimNames;
    static std::shared_ptr<PrimNames> makePrimNames();
    std::shared_ptr<PrimNames> prim_names_;
    ovx_token_t canonical_local_ = OVX_INVALID_TOKEN, canonical_world_ = OVX_INVALID_TOKEN;
    std::unordered_set<ovx_primpath_t> skipped_transforms_;
    std::unordered_set<ovx_primpath_t> excluded_prims_;
    bool complete_ = false;
    bool raster_scope_ = false;
    ovstage_instance_t* owner_;
    std::unordered_set<ovx_token_t> coverage_;
    std::shared_ptr<const AttributeNames> attribute_names_;
    ovstage_ordinal_t ordinal_;
    Values values_;
    std::optional<ReadContentPayloads<>> content_payloads_{std::in_place};
    std::optional<ReadGroupPayloads> group_payloads_;
};
} // namespace ovr::source
