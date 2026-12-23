// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "numeric_snapshot_read.h"
#include "world_read.h"
#include "snapshot_column_bindings.h"
#include "path_name_reader.h"
#include "core/wall_profile.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <atomic>

namespace ovr::source {
NumericSnapshotRead::NumericSnapshotRead(ovstage_instance_t* owner, ovstage_ordinal_t ordinal)
    : owner_(owner), ordinal_(ordinal) {
    if (owner_) {
        auto* dictionary = ovstage_get_path_dictionary(owner_);
        if (!dictionary || !dictionary->vtable || !dictionary->vtable->create_tokens_from_strings)
            throw std::runtime_error("Missing scene metadata dictionary");
        std::array<ovx_string_t, sceneMetadataFields.size()> names;
        for (size_t i = 0; i < names.size(); ++i)
            names[i] = {sceneMetadataFields[i], std::strlen(sceneMetadataFields[i])};
        const auto result = dictionary->vtable->create_tokens_from_strings(dictionary->context,
            names.data(), names.size(), metadata_tokens_.data());
        if (result.error.ptr && dictionary->vtable->release_error)
            dictionary->vtable->release_error(dictionary->context, result.error);
        if (result.status != OVX_API_SUCCESS ||
            std::find(metadata_tokens_.begin(), metadata_tokens_.end(), OVX_INVALID_TOKEN) != metadata_tokens_.end())
            throw std::runtime_error("Invalid scene metadata field bindings");
    }
    const char* setting = std::getenv("OVR_PROFILE_SOURCE_GROUPS");
    profile_.enabled = setting && std::strcmp(setting, "1") == 0;
}

bool NumericSnapshotRead::record(const ReadPathEntry& source, const ReadColumn& group,
        const uint8_t* bytes, size_t count, bool deleted) {
    if (!owner_ || !content_payloads_ || source.source_id == OVX_INVALID_PRIMPATH || group.attribute == OVX_INVALID_TOKEN ||
        group.ordinal > ordinal_ || (count && !bytes)) return false;
    using Clock = std::chrono::steady_clock;
    bool sampled = false;
    if (profile_.enabled) {
        ++profile_.rows;
        profile_.random = profile_.random * 1664525u + 1013904223u;
        sampled = (profile_.random >> 22) == 0; // Approximately one in 1024 deliveries.
    }
    const auto started = sampled ? Clock::now() : Clock::time_point{};
    auto& row = values_[source.source_id];
    auto& columns = row.columns;
    if (last_field_attribute_ != group.attribute) {
        last_field_attribute_ = group.attribute;
        last_field_slot_ = std::find(metadata_tokens_.begin(), metadata_tokens_.end(), group.attribute) - metadata_tokens_.begin();
    }
    auto* metadata = last_field_slot_ < metadata_tokens_.size() ? &row.metadata[last_field_slot_] : nullptr;
    auto found = columns.end();
    if (!metadata || !metadata->recorded)
        found = std::find_if(columns.begin(), columns.end(), [&](const auto& entry) { return entry.first == group.attribute; });
    const auto previous = metadata && metadata->recorded ? std::optional(metadata->view())
        : found != columns.end() ? std::optional(ColumnValueView(found->second)) : std::nullopt;
    const auto located = sampled ? Clock::now() : Clock::time_point{};
    if (sampled) {
        ++profile_.samples;
        profile_.lookup_ms += std::chrono::duration<double, std::milli>(located - started).count();
    }
    if (previous && previous->recorded && previous->ordinal > group.ordinal) return true;
    if (profile_.enabled && !previous) ++profile_.new_columns;
    const ColumnValueMetadata layout{deleted || !group.data.tensors ? DLDataType{} : group.data.tensors[0].dtype,
        group.semantic, group.is_array, group.ordinal, deleted, true};
    bool accepted = true;
    if (metadata && (deleted || count <= metadata->bytes.size())) {
        metadata->assign(deleted ? std::span<const uint8_t>{} : std::span<const uint8_t>{bytes, count}, layout);
        if (found != columns.end()) columns.erase(found);
        if (profile_.enabled && count && !deleted) { ++profile_.copied_rows; profile_.copied_bytes += count; }
    } else {
        if (found == columns.end()) {
            if (profile_.enabled && columns.size() == columns.capacity()) {
                ++profile_.growths; profile_.moved_columns += columns.size();
            }
            columns.emplace_back(group.attribute, PulledColumn{});
            found = std::prev(columns.end());
        }
        auto& column = found->second;
        column.recorded = true; column.ordinal = group.ordinal; column.deleted = deleted;
        column.dtype = layout.dtype; column.semantic = group.semantic; column.is_array = group.is_array;
        const auto copy = [&] {
            if (count && !deleted) {
                column.bytes.assign(bytes, bytes + count);
                if (profile_.enabled) { ++profile_.copied_rows; profile_.copied_bytes += count; }
            } else column.bytes.clear();
            return true;
        };
        if (!deleted && group.is_array && count >= 256) {
            const auto retain = [&] { return content_payloads_->assign(column.bytes, bytes, count, copy); };
            bool reused = false;
            if (group_payloads_) accepted = group_payloads_->assign(column.bytes, bytes, count, retain, reused);
            else accepted = retain();
            if (profile_.enabled && reused) { ++profile_.group_reused_rows; profile_.group_reused_bytes += count; }
        } else copy();
        if (metadata) metadata->recorded = false;
    }
    if (sampled)
        profile_.payload_ms += std::chrono::duration<double, std::milli>(Clock::now() - located).count();
    return accepted;
}

void NumericSnapshotRead::reportRetention() const {
    if (!profile_.enabled) return;
    size_t columns = 0, capacity = 0;
    size_t compact = 0;
    for (const auto& [id, row] : values_) {
        columns += row.columns.size(); capacity += row.columns.capacity();
        compact += std::count_if(row.metadata.begin(), row.metadata.end(), [](const auto& value) { return value.recorded; });
    }
    std::fprintf(stderr, "OVR compact-metadata rows=%zu fixed_bytes=%zu logical_columns=%zu general_columns=%zu general_capacity=%zu\n",
        compact, values_.size() * sizeof(Record::metadata), columns + compact, columns, capacity);
    std::fprintf(stderr, "OVR numeric-retention prims=%zu rows=%zu columns=%zu capacity=%zu column_bytes=%zu "
        "new_columns=%zu growths=%zu moved_columns=%zu copied_rows=%zu copied_bytes=%zu "
        "group_reused_rows=%zu group_reused_bytes=%zu content_reused_rows=%zu content_reused_bytes=%zu "
        "samples=%zu sampled_lookup_ms=%.6f sampled_payload_ms=%.6f\n",
        values_.size(), profile_.rows, columns, capacity, sizeof(Columns::value_type),
        profile_.new_columns, profile_.growths, profile_.moved_columns,
        profile_.copied_rows, profile_.copied_bytes, profile_.group_reused_rows, profile_.group_reused_bytes,
        content_payloads_ ? content_payloads_->reusedRows : 0, content_payloads_ ? content_payloads_->reusedBytes : 0,
        profile_.samples, profile_.lookup_ms, profile_.payload_ms);
}

bool SnapshotColumnBindings::bind(const NumericSnapshotRead& scene, std::string_view attribute) {
    if (owner_ == &scene && attribute_ == attribute) return false;
    invalidate();
    if (!scene.complete()) throw std::invalid_argument("Complete numeric snapshot required for column bindings");
    const auto& names = scene.orderedPrims();
    std::vector<std::string> paths;
    std::vector<const PulledColumn*> columns;
    const ovx_string_t text{attribute.data(), attribute.size()};
    ovx_token_t token = OVX_INVALID_TOKEN;
    auto* dictionary = ovstage_get_path_dictionary(scene.owner_);
    if (!scene.attributeInScope(attribute) || !dictionary ||
        path_dictionary_create_tokens_from_strings(dictionary, &text, 1, &token).status != OVX_API_SUCCESS ||
        token == OVX_INVALID_TOKEN || !scene.coversAttribute(token))
        throw std::runtime_error("Unacquired snapshot binding attribute");
    if (token != OVX_INVALID_TOKEN) for (const auto& [path, id] : names) {
        if (const auto* column = scene.find(id, token)) {
            paths.push_back(path);
            columns.push_back(column);
        }
    }
    std::string name(attribute);
    paths_ = std::move(paths);
    columns_ = std::move(columns);
    attribute_ = std::move(name);
    owner_ = &scene;
    return true;
}

struct NumericSnapshotRead::PrimNames {
    std::once_flag initialized;
    std::atomic<bool> ready{false};
    OrderedPrims ordered;
    std::unordered_map<ovx_primpath_t, size_t> rows;
    std::unordered_map<std::string_view, ovx_primpath_t> ids;
};
std::shared_ptr<NumericSnapshotRead::PrimNames> NumericSnapshotRead::makePrimNames() {
    return std::make_shared<PrimNames>();
}
const NumericSnapshotRead::OrderedPrims& NumericSnapshotRead::orderedPrims() const {
    if (!complete_ || !prim_names_) throw std::logic_error("Complete numeric acquisition required for name index");
    std::call_once(prim_names_->initialized, [&] {
        ovr::detail::WallProfile wall("numeric-name-index", ordinal_);
        PathNameReader names(ovstage_get_path_dictionary(owner_));
        OrderedPrims ordered;
        ordered.reserve(values_.size());
        for (const auto& [id, columns] : values_) {
            auto path = names.resolve(id);
            if (path.empty()) throw std::runtime_error("Unresolvable numeric snapshot prim identity");
            ordered.emplace_back(std::move(path), id);
        }
        wall.mark("decode");
        std::sort(ordered.begin(), ordered.end());
        wall.mark("sort");
        std::unordered_map<ovx_primpath_t, size_t> rows;
        rows.reserve(ordered.size());
        for (size_t i = 0; i < ordered.size(); ++i) {
            if (i && ordered[i-1].first == ordered[i].first)
                throw std::runtime_error("Duplicate numeric snapshot prim name");
            rows.emplace(ordered[i].second, i);
        }
        wall.mark("id-to-row");
        std::unordered_map<std::string_view, ovx_primpath_t> ids;
        ids.reserve(ordered.size());
        for (const auto& [path, id] : ordered) ids.emplace(path, id);
        wall.mark("name-to-id");
        // Moving the vector transfers its allocation, preserving string-view
        // keys. Build all maps before publication so call_once can retry safely.
        prim_names_->ordered = std::move(ordered);
        prim_names_->rows = std::move(rows);
        prim_names_->ids = std::move(ids);
        prim_names_->ready.store(true, std::memory_order_release);
    });
    return prim_names_->ordered;
}
const std::string* NumericSnapshotRead::primName(ovx_primpath_t id) const {
    const auto& ordered = orderedPrims();
    const auto found = prim_names_->rows.find(id);
    return found == prim_names_->rows.end() ? nullptr : &ordered[found->second].first;
}

ovx_primpath_t NumericSnapshotRead::primId(std::string_view path) const {
    if (!complete_ || !prim_names_)
        throw std::logic_error("Complete numeric acquisition required for prim lookup");
    if (prim_names_->ready.load(std::memory_order_acquire)) {
        const auto found = prim_names_->ids.find(path);
        return found == prim_names_->ids.end() ? OVX_INVALID_PRIMPATH : found->second;
    }
    // A selected product/attribute read needs one identity, not a decoded,
    // sorted name index for the entire scene. Dictionary interning does not
    // create a stage prim; retained membership alone establishes presence.
    // Namespace-wide consumers can still request orderedPrims explicitly.
    if (path.empty() || path.front() != '/' || path.find('\0') != std::string_view::npos ||
        path.find("//") != std::string_view::npos || (path.size() > 1 && path.back() == '/'))
        return OVX_INVALID_PRIMPATH;
    auto* dictionary = ovstage_get_path_dictionary(owner_);
    if (!dictionary || !dictionary->vtable || !dictionary->vtable->create_paths_from_strings)
        throw std::runtime_error("Missing numeric prim lookup dictionary");
    const ovx_string_t text{path.data(), path.size()};
    ovx_primpath_t id = OVX_INVALID_PRIMPATH;
    const auto result = dictionary->vtable->create_paths_from_strings(dictionary->context, &text, 1, &id);
    if (result.error.ptr && dictionary->vtable->release_error)
        dictionary->vtable->release_error(dictionary->context, result.error);
    if (result.status != OVX_API_SUCCESS || id == OVX_INVALID_PRIMPATH)
        throw std::runtime_error("Numeric prim identity lookup failed");
    return contains_prim(id) ? id : OVX_INVALID_PRIMPATH;
}

bool NumericSnapshotRead::applyRestamps(ovstage_instance_t* owner, ovstage_ordinal_t ordinal,
        std::span<const Restamp> restamps) {
    if (!complete_ || !matches(owner, ordinal)) return false;
    std::vector<ovstage_ordinal_t*> targets;
    targets.reserve(restamps.size());
    for (const auto& restamp : restamps) {
        if (restamp.ordinal > ordinal) return false;
        const auto row = values_.find(restamp.prim);
        if (row == values_.end()) return false;
        auto& record = row->second;
        const auto field = std::find(metadata_tokens_.begin(), metadata_tokens_.end(), restamp.attribute) - metadata_tokens_.begin();
        if (field < metadata_tokens_.size() && record.metadata[field].recorded) {
            targets.push_back(&record.metadata[field].ordinal);
            continue;
        }
        const auto column = std::find_if(record.columns.begin(), record.columns.end(),
            [&](const auto& entry) { return entry.first == restamp.attribute; });
        if (column == record.columns.end() || !column->second.recorded) return false;
        targets.push_back(&column->second.ordinal);
    }
    for (size_t i = 0; i < targets.size(); ++i)
        *targets[i] = std::max(*targets[i], restamps[i].ordinal);
    return true;
}

bool NumericSnapshotRead::foldExistingValues(ovstage_instance_t* owner, ovstage_ordinal_t before,
        ovstage_ordinal_t after, const PulledScene& changes, ValueUpdateScratch& scratch) {
    if (!complete_ || !matches(owner, before) || after <= before) return false;
    auto& cells = scratch.cells;
    cells.clear();
    // A preserved empty window can advance provenance without scanning names,
    // columns or payloads. It is not proof that topology remained unchanged.
    if (changes.empty()) { ordinal_ = after; return true; }
    const auto& names = orderedPrims();
    auto* dictionary = ovstage_get_path_dictionary(owner);
    if (!dictionary) return false;
    std::unordered_map<std::string_view, ovx_token_t> tokens;
    for (const auto& [path, columns] : changes) {
        const auto prim = std::lower_bound(names.begin(), names.end(), path,
            [](const auto& entry, const std::string& name) { return entry.first < name; });
        if (prim == names.end() || prim->first != path || columns.empty()) return false;
        auto& retained = values_.at(prim->second);
        for (const auto& [name, current] : columns) {
            if (!current.recorded || current.deleted || current.ordinal <= before || current.ordinal > after ||
                !attributeInScope(name) || (authoredXformAttribute(name) && transformsSkipped(prim->second))) return false;
            auto token = tokens.find(name);
            if (token == tokens.end()) {
                const ovx_string_t text{name.data(), name.size()};
                ovx_token_t id = OVX_INVALID_TOKEN;
                if (path_dictionary_create_tokens_from_strings(dictionary, &text, 1, &id).status != OVX_API_SUCCESS ||
                    id == OVX_INVALID_TOKEN) return false;
                token = tokens.emplace(name, id).first;
            }
            // One lookup in the retained record: value() would hash the prim
            // again and scan its columns a second time (~45% of this fold on
            // factory-scale transform windows).
            SceneMetadataValue* metadata = nullptr;
            PulledColumn* target = nullptr;
            const auto field = std::find(metadata_tokens_.begin(), metadata_tokens_.end(), token->second) - metadata_tokens_.begin();
            if (field < metadata_tokens_.size() && retained.metadata[field].recorded) {
                metadata = &retained.metadata[field];
            } else {
                const auto column = std::find_if(retained.columns.begin(), retained.columns.end(),
                    [&](const auto& entry) { return entry.first == token->second; });
                if (column == retained.columns.end()) return false;
                target = &column->second;
            }
            const auto previous = metadata ? metadata->view() : ColumnValueView(*target);
            if (previous.deleted || previous.is_array != current.is_array || previous.semantic != current.semantic ||
                previous.dtype.code != current.dtype.code || previous.dtype.bits != current.dtype.bits ||
                previous.dtype.lanes != current.dtype.lanes || previous.bytes().size() != current.bytes.size()) return false;
            cells.emplace_back();
            auto& cell = cells.back();
            cell.current = &current;
            cell.metadata = metadata;
            cell.target = target;
            if (metadata) cell.destination = metadata->bytes.data();
        }
    }
    // Prepare allocations before any logical publication. Shared arrays copy
    // the new value (or share its immutable owner), never detach/copy old bytes
    // merely to overwrite them. Existing private storage keeps its capacity.
    for (auto& cell : cells) {
        if (cell.metadata) continue;
        if (cell.target->bytes.sharedOwner()) {
            cell.replacement = cell.current->bytes;
            cell.replace_storage = true;
        } else cell.destination = cell.target->bytes.writeData();
    }
    for (auto& cell : cells) {
        if (cell.replace_storage) cell.target->bytes = std::move(cell.replacement);
        else if (!cell.current->bytes.empty())
            std::memmove(cell.destination, cell.current->bytes.data(), cell.current->bytes.size());
        if (cell.metadata) {
            cell.metadata->ordinal = cell.current->ordinal;
            cell.metadata->recorded = cell.current->recorded;
        } else {
            cell.target->ordinal = cell.current->ordinal;
            cell.target->recorded = cell.current->recorded;
        }
    }
    ordinal_ = after;
    return true;
}

bool NumericSnapshotRead::refreshPrototypeInputs(ovstage_instance_t* owner, ovstage_ordinal_t ordinal,
        std::span<const std::string> paths, const PulledScene& current, bool& bindings_changed) {
    bindings_changed = false;
    if (!complete_ || !matches(owner, ordinal)) return false;
    if (paths.empty()) return current.empty();
    auto* dictionary = ovstage_get_path_dictionary(owner);
    std::array<ovx_token_t, prototypeTransformAttributes.size()> tokens{};
    std::array<ovx_string_t, prototypeTransformAttributes.size()> texts{};
    for (size_t i = 0; i < texts.size(); ++i)
        texts[i] = {prototypeTransformAttributes[i], std::strlen(prototypeTransformAttributes[i])};
    if (!dictionary || path_dictionary_create_tokens_from_strings(dictionary, texts.data(), texts.size(),
            tokens.data()).status != OVX_API_SUCCESS) return false;
    for (const auto token : tokens)
        if (token == OVX_INVALID_TOKEN || !coverage_.contains(token)) return false;
    struct Edit {
        size_t index;
        ovx_token_t token;
        bool remove;
        PulledColumn value;
        uint8_t* destination{};
    };
    struct Row {
        Columns* target;
        std::vector<Edit> edits;
        Columns replacement;
        bool membership{};
    };
    std::vector<Row> rows;
    rows.reserve(paths.size());
    std::set<std::string_view> selected;
    const auto& names = orderedPrims();
    for (const auto& path : paths) {
        if (!selected.insert(path).second) return false;
        const auto prim = std::lower_bound(names.begin(), names.end(), path,
            [](const auto& entry, const auto& name) { return entry.first < name; });
        if (prim == names.end() || prim->first != path) return false;
        auto& retained = values_.at(prim->second).columns;
        const auto fresh = current.find(path);
        const PulledColumns* columns = fresh == current.end() ? nullptr : &fresh->second;
        // Deferred authored operators cannot repair a lost canonical authority.
        // Require a full acquisition before interpreting such a transition.
        if (transformsSkipped(prim->second)) {
            for (const auto i : {size_t(0), size_t(2)}) {
                if (!columns) return false;
                const auto found = columns->find(prototypeTransformAttributes[i]);
                if (found == columns->end() || !canonicalTransformColumn(found->second)) return false;
            }
        }
        Row row{&retained, {}, {}, false};
        for (size_t i = 0; i < tokens.size(); ++i) {
            const auto old = std::find_if(retained.begin(), retained.end(),
                [&](const auto& entry) { return entry.first == tokens[i]; });
            const PulledColumn* value = nullptr;
            if (columns) {
                const auto found = columns->find(prototypeTransformAttributes[i]);
                if (found != columns->end()) value = &found->second;
            }
            if (value && (!value->recorded || value->ordinal > ordinal)) return false;
            const bool remove = !value || value->deleted;
            if (remove && old == retained.end()) continue;
            if (!remove && old != retained.end() && old->second.ordinal == value->ordinal &&
                old->second.recorded == value->recorded && equalColumnValue(old->second, *value)) continue;
            row.membership |= remove || old == retained.end();
            row.edits.push_back({size_t(old - retained.begin()), tokens[i], remove,
                                 remove ? PulledColumn{} : *value});
        }
        if (!row.edits.empty()) {
            if (row.membership) row.replacement.reserve(retained.size() + tokens.size());
            rows.push_back(std::move(row));
        }
    }
    // Reject accidental extra prims/fields instead of silently dropping data.
    for (const auto& [path, columns] : current) {
        if (!selected.contains(path)) return false;
        for (const auto& [name, value] : columns)
            if (std::find_if(prototypeTransformAttributes.begin(), prototypeTransformAttributes.end(),
                    [&](const char* field) { return name == field; }) == prototypeTransformAttributes.end()) return false;
    }
    bool invalidate = false;
    for (auto& row : rows) {
        invalidate |= row.membership;
        if (row.membership) continue;
        for (auto& edit : row.edits) {
            auto& old = row.target->at(edit.index).second;
            if (!old.bytes.sharedOwner() && old.bytes.size() == edit.value.bytes.size())
                edit.destination = old.bytes.writeData();
            else invalidate = true;
        }
    }
    static_assert(std::is_nothrow_move_constructible_v<Columns::value_type>);
    static_assert(std::is_nothrow_move_assignable_v<PulledColumn>);
    // Everything below is allocation-free. Unrelated mesh/material payloads
    // move with their ownership; they are never copied to refresh transforms.
    for (auto& row : rows) {
        if (row.membership) {
            for (size_t i = 0; i < row.target->size(); ++i) {
                const auto edit = std::find_if(row.edits.begin(), row.edits.end(),
                    [&](const Edit& edit) { return edit.index == i; });
                if (edit == row.edits.end()) row.replacement.push_back(std::move((*row.target)[i]));
                else if (!edit->remove) row.replacement.emplace_back(edit->token, std::move(edit->value));
            }
            for (auto& edit : row.edits)
                if (edit.index == row.target->size() && !edit.remove)
                    row.replacement.emplace_back(edit.token, std::move(edit.value));
            row.target->swap(row.replacement);
        } else for (auto& edit : row.edits) {
            auto& old = row.target->at(edit.index).second;
            if (edit.destination) {
                if (!edit.value.bytes.empty())
                    std::memmove(edit.destination, edit.value.bytes.data(), edit.value.bytes.size());
                edit.value.bytes = std::move(old.bytes);
            }
            old = std::move(edit.value);
        }
    }
    bindings_changed = invalidate;
    return true;
}

bool NumericSnapshotRead::refreshWorlds(ovstage_instance_t* owner, ovstage_ordinal_t ordinal,
        const WorldReadLayout& layout, std::span<const PulledColumn> current,
        WorldRefreshScratch& scratch) {
    if (!complete_ || !matches(owner, ordinal) || layout.size() != current.size()) return false;
    auto* dictionary = ovstage_get_path_dictionary(owner);
    const ovx_string_t name{"omni:fabric:worldMatrix", sizeof("omni:fabric:worldMatrix") - 1};
    ovx_token_t attribute = OVX_INVALID_TOKEN;
    if (!dictionary || path_dictionary_create_tokens_from_strings(dictionary, &name, 1, &attribute).status !=
            OVX_API_SUCCESS || attribute == OVX_INVALID_TOKEN) return false;
    auto& targets = scratch.targets;
    auto& destinations = scratch.destinations;
    targets.clear();
    destinations.clear();
    targets.reserve(layout.size());
    for (size_t i = 0; i < layout.size(); ++i) {
        if (!current[i].recorded || current[i].ordinal > ordinal ||
            !canonicalTransformColumn(current[i])) return false;
        const auto row = values_.find(layout.id(i));
        if (row == values_.end()) return false;
        const auto column = std::find_if(row->second.columns.begin(), row->second.columns.end(),
            [&](const auto& entry) { return entry.first == attribute; });
        if (column == row->second.columns.end() || !canonicalTransformColumn(column->second)) return false;
        const auto& retained = column->second;
        const bool unchanged = retained.ordinal == current[i].ordinal &&
            retained.recorded == current[i].recorded && equalColumnValue(retained, current[i]);
        targets.push_back(unchanged ? nullptr : &column->second);
    }
    // Scratch values must be independent of retained columns. Copy-on-write
    // detachment can allocate, but does not alter any logical value on failure.
    destinations.reserve(targets.size());
    for (auto* target : targets) destinations.push_back(target ? target->bytes.writeData() : nullptr);
    for (size_t i = 0; i < targets.size(); ++i) {
        if (!targets[i]) continue;
        std::memmove(destinations[i], current[i].bytes.data(), 16 * sizeof(double));
        targets[i]->ordinal = current[i].ordinal;
        targets[i]->recorded = current[i].recorded;
    }
    return true;
}
} // namespace ovr::source
