// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Incremental transform interpretation over owned public-read snapshots.
// Bindings borrow snapshot columns/names while membership is stable. The owner
// must retire them before inserting/erasing columns or replacing the snapshot.
#pragma once
#include "scene_attributes.h"
#include "attribute_reader.h"
#include "numeric_snapshot_read.h"
#include "stage_api.h"
#include "column_layouts.h"
#include "provider/scene/transform_transaction.h"
#include <algorithm>
#include <array>
#include <functional>
#include <stdexcept>
#include <tuple>

namespace ovr::source {
struct TransformUpdates final : ReadRowSink {
    using Id = uint32_t;
    static constexpr Id missing = std::numeric_limits<Id>::max();
    static constexpr size_t maxChangedBytes = 128;
    struct Key {
        ovx_primpath_t path;
        ovx_token_t attribute;
        bool operator==(const Key& other) const { return path == other.path && attribute == other.attribute; }
    };
    struct Hash {
        size_t operator()(const Key& key) const {
            const size_t a = std::hash<ovx_primpath_t>{}(key.path), b = std::hash<ovx_token_t>{}(key.attribute);
            return a ^ (b + 0x9e3779b97f4a7c15ull + (a << 6) + (a >> 2));
        }
    };
    struct Cell {
        PulledColumn* prior{};
        const std::string* name{};
        Id node{}, pending{missing};
        int role{-1};
        ColumnPolicy policy;
    };
    struct Node {
        const std::string* path{};
        // Matrix and reset roles used to determine local/world authority.
        std::array<Id, 7> columns{missing, missing, missing, missing, missing, missing, missing};
        bool canonicalMatrix{}, touched{}, authorityChanged{}, transformChanged{};
    };
    struct Pending {
        Id cell{};
        ovstage_ordinal_t ordinal{};
        DLDataType dtype{};
        ovstage_attribute_semantic_t semantic{};
        size_t size{};
        bool deleted{}, array{}, same{};
        std::array<uint8_t, maxChangedBytes> bytes{};
    };
    struct Value {
        const uint8_t* data{};
        size_t size{};
        ovstage_ordinal_t ordinal{};
        DLDataType dtype{};
        ovstage_attribute_semantic_t semantic{};
        bool array{}, deleted{}, present{};
    };
    ovstage_instance_t* owner{};
    path_dictionary_instance_t* dictionary{};
    uint64_t generation{};
    std::unordered_map<Key, Id, Hash> bindings;
    std::vector<Cell> cells;
    std::vector<Node> nodes;
    std::vector<Pending> pending;
    std::vector<Id> touched, effective;
    std::vector<ovr::scene::TransformEdit> edits;
    // Public latest reads may emit several recorded ordinals for one cell.
    bool complete{}, admitted{};
    NumericSnapshotRead* numeric_snapshot{};
    ovstage_ordinal_t numeric_ordinal{};


    static int role(const std::string& name) {
        for (size_t i = 0; i < transformStateAttributes.size(); ++i)
            if (name == transformStateAttributes[i]) return int(i);
        return -1;
    }
    TransformUpdates(ovstage_instance_t* stage, PulledScene& snapshot,
                     const ovr::scene::TransformState& transforms,
                     const SceneLayouts& layouts,
                     const std::function<bool(const std::string&)>& canonicalMatrix) {
        owner = stage; dictionary = ovstage_get_path_dictionary(owner);
        generation = transforms.generation();
        if (!dictionary || snapshot.size() != transforms.size())
            throw std::runtime_error("Transform source binding owner/layout mismatch");
        nodes.resize(transforms.size());
        std::unordered_map<std::string, ovx_token_t> attributes;
        for (auto& [path, columns] : snapshot) {
            const Id node = transforms.id(path);
            if (node >= nodes.size()) throw std::runtime_error("Transform source node missing");
            auto& target = nodes[node]; target.path = &path;
            target.canonicalMatrix = canonicalMatrix(path);
            ovx_primpath_t native{};
            const auto name = to_ovx(path);
            if (dictionary->vtable->create_paths_from_strings(dictionary->context, &name, 1, &native).status != OVX_API_SUCCESS || !native.raw_id)
                throw std::runtime_error("Transform source path binding failed");

            const auto layout = layouts.find(path);
            if (layout == layouts.end()) throw std::runtime_error("Transform source layout missing");
            for (auto& [attribute, column] : columns) {
                const int kind = role(attribute);
                if (kind < 0) continue;
                const auto policy = layout->second.find(attribute);
                if (policy == layout->second.end()) throw std::runtime_error("Transform column layout missing");
                auto found = attributes.find(attribute);
                if (found == attributes.end()) {
                    ovx_token_t token{};
                    const auto attr = to_ovx(attribute);
                    if (path_dictionary_create_tokens_from_strings(dictionary, &attr, 1, &token).status != OVX_API_SUCCESS || !token.raw_id)
                        throw std::runtime_error("Transform attribute binding failed");
                    found = attributes.emplace(attribute, token).first;
                }
                if (cells.size() >= missing) throw std::runtime_error("Transform source has too many columns");
                const Id id = static_cast<Id>(cells.size());
                cells.push_back(Cell{&column, &attribute, node, missing, kind, policy->second});
                if (!bindings.emplace(Key{native, found->second}, id).second)
                    throw std::runtime_error("Duplicate transform source binding");
                target.columns[kind] = id;
            }
        }
        pending.reserve(std::min(cells.size(), size_t(8192)));
        touched.reserve(nodes.size()); effective.reserve(pending.capacity()); edits.reserve(nodes.size());
    }
    // Names live in one immutable table; paths borrow the snapshot's shared
    // ordered index. No names or payloads are copied for individual instances.
    TransformUpdates(ovstage_instance_t* stage, NumericSnapshotRead& snapshot,
                     const ovr::scene::TransformState& transforms,
                     const SceneLayouts& layouts,
                     const std::function<bool(const std::string&)>& canonicalMatrix) {
        owner = stage; dictionary = ovstage_get_path_dictionary(owner);
        generation = transforms.generation();
        if (!dictionary || snapshot.owner_ != stage || !snapshot.complete() ||
            snapshot.primCount() != transforms.size())
            throw std::runtime_error("Numeric transform source binding owner/layout mismatch");
        numeric_snapshot = &snapshot;
        numeric_ordinal = snapshot.ordinal_;
        static const auto names = [] {
            std::array<std::string, 7> result;
            for (size_t i = 0; i < result.size(); ++i) result[i] = transformStateAttributes[i];
            return result;
        }();
        std::array<ovx_string_t, 7> texts;
        std::array<ovx_token_t, 7> tokens;
        for (size_t i = 0; i < names.size(); ++i) texts[i] = to_ovx(names[i]);
        if (path_dictionary_create_tokens_from_strings(dictionary, texts.data(), texts.size(), tokens.data()).status != OVX_API_SUCCESS)
            throw std::runtime_error("Numeric transform attribute binding failed");
        for (auto token : tokens) if (token == OVX_INVALID_TOKEN || !snapshot.coversAttribute(token))
            throw std::runtime_error("Numeric transform source is missing attribute coverage");
        nodes.resize(transforms.size());
        for (const auto& [path, native] : snapshot.orderedPrims()) {
            const Id node = transforms.id(path);
            if (node >= nodes.size()) throw std::runtime_error("Numeric transform source node missing");
            auto& target = nodes[node]; target.path = &path;
            target.canonicalMatrix = canonicalMatrix(path);
            const auto layout = layouts.find(path);
            if (layout == layouts.end()) throw std::runtime_error("Numeric transform source layout missing");
            for (size_t kind = 0; kind < names.size(); ++kind) {
                // The mutable owner is explicit and membership cannot change
                // while these bindings are alive, as for named retention.
                auto& columns = snapshot.values_.at(native).columns;
                const auto found = std::find_if(columns.begin(), columns.end(),
                    [&](const auto& entry) { return entry.first == tokens[kind]; });
                if (found == columns.end()) continue;
                auto* column = &found->second;
                const auto policy = layout->second.find(names[kind]);
                if (policy == layout->second.end()) throw std::runtime_error("Numeric transform column layout missing");
                if (cells.size() >= missing) throw std::runtime_error("Transform source has too many columns");
                const Id id = static_cast<Id>(cells.size());
                cells.push_back(Cell{column, &names[kind], node, missing, int(kind), policy->second});
                if (!bindings.emplace(Key{native, tokens[kind]}, id).second)
                    throw std::runtime_error("Duplicate numeric transform source binding");
                target.columns[kind] = id;
            }
        }
        pending.reserve(std::min(cells.size(), size_t(8192)));
        touched.reserve(nodes.size()); effective.reserve(pending.capacity()); edits.reserve(nodes.size());
    }
    bool matches(ovstage_instance_t* stage, uint64_t currentGeneration) const {
        return owner == stage && dictionary == ovstage_get_path_dictionary(stage) &&
            generation == currentGeneration;
    }
    void begin() {
        for (const auto& row : pending) cells[row.cell].pending = missing;
        for (Id id : touched) {
            auto& n = nodes[id]; n.touched = n.authorityChanged = n.transformChanged = false;
        }
        pending.clear(); touched.clear(); effective.clear(); edits.clear();
        complete = admitted = true;
    }
    static Value oldValue(const PulledColumn& column) {
        return {column.bytes.data(), column.bytes.size(), column.ordinal, column.dtype,
                column.semantic, column.is_array, column.deleted, true};
    }
    static bool equal(const Value& a, const Value& b) {
        return a.present == b.present && a.deleted == b.deleted && a.array == b.array &&
            a.semantic == b.semantic && a.dtype.code == b.dtype.code && a.dtype.bits == b.dtype.bits &&
            a.dtype.lanes == b.dtype.lanes && a.size == b.size &&
            (!a.size || std::memcmp(a.data, b.data, a.size) == 0);
    }
    Value value(Id cell, bool after) const {
        if (cell == missing) return {};
        const auto& c = cells[cell];
        if (!after || c.pending == missing) return oldValue(*c.prior);
        const auto& p = pending[c.pending];
        return {p.same ? c.prior->bytes.data() : p.bytes.data(), p.size, p.ordinal,
                p.dtype, p.semantic, p.array, p.deleted, true};
    }
    bool record(const ReadPathEntry& entry, const ReadColumn& group,
                const uint8_t* data, size_t size, bool deleted) override {
        if (!complete) return false;
        Id binding = missing;

        if (binding == missing) {
            const auto found = bindings.find(Key{entry.source_id, group.attribute});
            if (found != bindings.end()) binding = found->second;
        }
        if (binding == missing) {
            complete = false; return false;
        }
        auto& cell = cells[binding];
        if (cell.pending != missing) {
            if (pending[cell.pending].ordinal == group.ordinal) {
                complete = false; return false;
            }
            if (pending[cell.pending].ordinal > group.ordinal) return true;
        }
        const DLDataType dtype = deleted ? DLDataType{} : group.data.tensors[0].dtype;
        const Value incoming{data, size, group.ordinal, dtype, group.semantic, group.is_array, deleted, true};
        const bool same = equal(oldValue(*cell.prior), incoming);
        // Unchanged assets are compared while leased and retain their existing
        // owned payload. Only bounded changed values enter the pending batch.
        if (!same && size > maxChangedBytes) { complete = false; return false; }
        Pending row;
        row.cell = binding; row.ordinal = group.ordinal; row.dtype = dtype;
        row.semantic = group.semantic; row.size = size; row.deleted = deleted;
        row.array = group.is_array; row.same = same;
        if (!same && size) std::memcpy(row.bytes.data(), data, size);
        if (cell.pending == missing) {
            cell.pending = static_cast<Id>(pending.size()); pending.push_back(row);
        } else pending[cell.pending] = row;
        auto& node = nodes[cell.node];
        if (!node.touched) { node.touched = true; touched.push_back(cell.node); }
        return true;
    }
    std::pair<Value, bool> selected(Id node, bool after) const {
        Value local, world;
        for (int i = 0; i < 5; ++i) {
            const auto next = value(nodes[node].columns[i], after);
            auto& best = i < 3 ? local : world;
            if (next.present && !next.deleted && (!best.present || next.ordinal >= best.ordinal)) best = next;
        }
        const bool worldWins = world.present && (!local.present || world.ordinal > local.ordinal);
        return {worldWins ? world : local, worldWins};
    }
    bool decode(Id node, ovr::scene::TransformEdit& edit) const {
        edit.id = node;
        bool found = false;
        for (int i = 5; i < 7; ++i) {
            const auto flag = value(nodes[node].columns[i], true);
            if (!flag.present) continue;
            if (flag.deleted || flag.array || flag.semantic != OVSTAGE_SEMANTIC_NONE ||
                (flag.dtype.code != kDLBool && flag.dtype.code != kDLUInt) ||
                flag.dtype.bits != 8 || flag.dtype.lanes != 1 || flag.size != 1 || flag.data[0] > 1)
                return false;
            const bool reset = flag.data[0] != 0;
            if (found && edit.reset != reset) return false;
            edit.reset = reset; found = true;
        }
        const auto [matrix, world] = selected(node, true);
        edit.authority = world ? ovr::scene::Authority::World : matrix.present ?
            ovr::scene::Authority::Local : ovr::scene::Authority::Identity;
        if (!matrix.present) return true;
        if (matrix.deleted || matrix.array || matrix.semantic != OVSTAGE_SEMANTIC_MATRIX ||
            matrix.dtype.code != kDLFloat || matrix.dtype.bits != 64 || matrix.dtype.lanes != 16 ||
            matrix.size != sizeof(edit.value)) return false;
        std::memcpy(edit.value.data(), matrix.data, sizeof(edit.value));
        return ovr::scene::finiteMatrix(edit.value);
    }
    void finish() {
        if (!complete) { admitted = false; return; }
        for (Id id : touched) {
            const auto before = selected(id, false), after = selected(id, true);
            nodes[id].authorityChanged = before.second != after.second || !equal(before.first, after.first);
        }
        for (Id i = 0; i < pending.size(); ++i) {
            const auto& row = pending[i]; const auto& cell = cells[row.cell]; auto& node = nodes[cell.node];
            const bool matrix = cell.role >= 0 && cell.role < 5;
            if (row.same && !(matrix && node.authorityChanged)) continue;
            effective.push_back(row.cell);
            if (cell.role >= 0) node.transformChanged = true;
            const ColumnLayout layout{row.dtype.code, row.dtype.bits, row.dtype.lanes,
                                              row.semantic, row.array, row.size};
            if (row.deleted || cell.policy.layout != layout ||
                cell.policy.kind == EditKind::Unsupported || (matrix && !node.canonicalMatrix))
                admitted = false;
        }
        for (Id id : touched) if (nodes[id].transformChanged) {
            ovr::scene::TransformEdit edit;
            if (!decode(id, edit)) admitted = false;
            else edits.push_back(edit);
        }
    }
    // Numeric publication requires the caller's completed window endpoint.
    // The caller still owns history/population validation and must invalidate
    // retained-scene usability before a potentially allocating publication.
    void apply(ovstage_ordinal_t after = 0) {
        if (!complete || !admitted) throw std::logic_error("Cannot apply refused transform changes");
        if (numeric_snapshot) {
            if (!numeric_snapshot->matches(owner, numeric_ordinal) || after <= numeric_ordinal)
                throw std::logic_error("Numeric transform publication requires a new complete window");
            for (const auto& row : pending) {
                const auto& prior = *cells[row.cell].prior;
                const bool retained = row.same && prior.recorded && row.ordinal == prior.ordinal;
                if ((!retained && row.ordinal <= numeric_ordinal) || row.ordinal > after)
                    throw std::logic_error("Numeric transform row outside completed window");
            }
        }
        // Coverage and every row's admission are established before this call.
        // The caller invalidates its retained-snapshot flag before publication.
        // No source map node is inserted or removed on this supported path.
        for (const auto& row : pending) {
            auto& target = *cells[row.cell].prior;
            if (!row.same) target.bytes.assign(row.bytes.data(), row.bytes.data() + row.size);
            target.ordinal = row.ordinal; target.dtype = row.dtype;
            target.semantic = row.semantic; target.is_array = row.array;
            target.deleted = row.deleted; target.recorded = true;
        }
        if (numeric_snapshot) numeric_snapshot->ordinal_ = numeric_ordinal = after;
    }
};
} // namespace
