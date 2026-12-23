// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovstage/ovstage.h>
#include "attribute_reader.h"
#include "numeric_snapshot_read.h"
#include "path_name_reader.h"
#include "acquisition_coverage.h"
#include "read_group_view.h"
#include "scene_attribute_view.h"
#include "provider/scene/transform_state.h"
#include "provider/scene/visibility_state.h"
#include <ovx/path_dictionary/path_dictionary.h>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>
#include <new>
#include <stdexcept>
#ifdef OVGL_HAS_CUDA
#include <cuda_runtime.h>
#endif

namespace ovr::source {
class NativeInstances;
namespace scene_read_detail {
struct QueryOwner {
    ovstage_instance_t* stage;
    ovstage_query_handle_t handle;
    ~QueryOwner() { if (handle != OVSTAGE_INVALID_QUERY_HANDLE) ovr::source::release_query(stage, handle); }
};
struct ReadOwner {
    ovstage_instance_t* stage;
    ovstage_read_handle_t& handle;
    ~ReadOwner() { if (handle != OVSTAGE_INVALID_READ_HANDLE) release_read(stage, handle); }
};
// Declared after the handles an operation uses, it completes before they are released.
struct OperationOwner {
    ovstage_instance_t* stage;
    ovstage_enqueue_result_t operation;
    ~OperationOwner() { complete_operation(stage, operation); }
};
struct GroupOwner {
    ovstage_instance_t* stage;
    ovstage_read_group_t& group;
    ~GroupOwner() { release_read_group(stage, &group); }
};
inline ovx_string_t to_ovx(const std::string& value) { return {value.data(), value.size()}; }
inline ovx_token_t intern_attr(ovstage_instance_t* stage, const std::string& name) {
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary) return OVX_INVALID_TOKEN;
    const ovx_string_t value = to_ovx(name);
    ovx_token_t token = OVX_INVALID_TOKEN;
    if (path_dictionary_create_tokens_from_strings(
            dictionary, &value, 1, &token).status != OVX_API_SUCCESS) {
        return OVX_INVALID_TOKEN;
    }
    return token;
}

inline ovstage_query_handle_t query_path(
    ovstage_instance_t* stage, const std::string& path) {
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary) return OVSTAGE_INVALID_QUERY_HANDLE;
    const ovx_string_t value = to_ovx(path);
    ovx_primpath_list_t paths = OVX_INVALID_PRIMPATH_LIST;
    if (path_dictionary_create_path_list_from_strings(
            dictionary, &value, 1, &paths).status != OVX_API_SUCCESS ||
        paths == OVX_INVALID_PRIMPATH_LIST) {
        if (paths != OVX_INVALID_PRIMPATH_LIST)
            path_dictionary_release_path_list_reference(dictionary, paths);
        return OVSTAGE_INVALID_QUERY_HANDLE;
    }
    ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
    const bool valid =
        ovstage_query_from_path_list(stage, paths, &query) == OVSTAGE_OK &&
        query != OVSTAGE_INVALID_QUERY_HANDLE;
    path_dictionary_release_path_list_reference(dictionary, paths);
    if (!valid && query != OVSTAGE_INVALID_QUERY_HANDLE)
        ovr::source::release_query(stage, query);
    return valid ? query : OVSTAGE_INVALID_QUERY_HANDLE;
}

} // namespace scene_read_detail

// The ordinal a retained numeric snapshot describes when it lags a read.
struct CertifiedSnapshotLag {
    ovstage_ordinal_t retained{};
};

// Borrows the public stage for this synchronous read scope. read() results own
// their bytes; readView() may borrow validated complete-snapshot bytes. No live
// group tensor or dictionary-owned string escapes either call. Keeping
// stage and ordinal together prevents future snapshot and refresh consumers
// from accidentally reading through different authorities.
class SceneReadContext {
public:
    using SnapshotColumns = PulledScene::mapped_type;
    SceneReadContext(ovstage_instance_t* source, ovstage_ordinal_t at)
        : stage(source), ordinal(at) {}
    // Live acquisition still needs the collection's explicit native-instance
    // census. It must outlive the context and remain stable during the read.
    SceneReadContext(ovstage_instance_t* source, ovstage_ordinal_t at,
                     const NativeInstances& complete_instances)
        : instances(&complete_instances), stage(source), ordinal(at) {}
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, NativeInstances&&) = delete;
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, const NativeInstances&&) = delete;
    // The caller retains a COMPLETE latest-value snapshot for this source and
    // ordinal. Absence is authoritative: never fall through to live reads.
    // Payload IDs remain in source's dictionary; this does not re-intern them.
    SceneReadContext(ovstage_instance_t* source, ovstage_ordinal_t at,
                     const PulledScene& complete_snapshot,
                     const ovr::scene::TransformState* resolved_worlds = nullptr,
                     const NativeInstances* complete_instances = nullptr)
        : snapshot(&complete_snapshot), worlds(resolved_worlds),
          instances(complete_instances), stage(source), ordinal(at) {}
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, PulledScene&&) = delete;
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, const PulledScene&&) = delete;
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, PulledScene&&, const ovr::scene::TransformState*) = delete;
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, const PulledScene&&, const ovr::scene::TransformState*) = delete;
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, PulledScene&&, const ovr::scene::TransformState*, const NativeInstances*) = delete;
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, const PulledScene&&, const ovr::scene::TransformState*, const NativeInstances*) = delete;

    // Numeric storage remains owned and immutable throughout the read scope.
    // Only the small attribute-name table is decoded; prim names are not built.
    SceneReadContext(ovstage_instance_t* source, ovstage_ordinal_t at,
                     const NumericSnapshotRead& acquired,
                     const ovr::scene::TransformState* resolved_worlds = nullptr,
                     const NativeInstances* complete_instances = nullptr)
        : numeric_snapshot(&acquired), worlds(resolved_worlds), instances(complete_instances),
          stage(source), ordinal(at) {
        if (!acquired.matches(source, at))
            throw std::invalid_argument("Numeric snapshot source or ordinal mismatch");
        if (acquired.attributeNames()) {
            numeric_attributes = acquired.attributeNames();
            return;
        }
        auto names = std::make_shared<NumericAttributes>();
        for (const auto token : acquired.coveredAttributes()) {
            std::string name;
            if (!dict_token_string(ovstage_get_path_dictionary(source), token, &name) || name.empty())
                throw std::invalid_argument("Invalid numeric snapshot attribute token");
            names->emplace(std::move(name), token);
        }
        numeric_attributes = std::move(names);
    }
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, NumericSnapshotRead&&,
        const ovr::scene::TransformState* = nullptr, const NativeInstances* = nullptr) = delete;
    // A journal step reads a retained snapshot that may lag the read ordinal:
    // the journal proofs since `retained` certify that only journal transforms
    // changed, and those come from `resolved_worlds` (or the caller's graph).
    // Live reads still use `at`.
    SceneReadContext(ovstage_instance_t* source, ovstage_ordinal_t at,
                     const NumericSnapshotRead& acquired, CertifiedSnapshotLag lag,
                     const ovr::scene::TransformState* resolved_worlds = nullptr,
                     const NativeInstances* complete_instances = nullptr)
        : SceneReadContext(source, lag.retained, acquired, resolved_worlds, complete_instances) {
        if (lag.retained > at)
            throw std::invalid_argument("Certified snapshot lag is ahead of the read ordinal");
        ordinal = at;
    }
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, NumericSnapshotRead&&, CertifiedSnapshotLag,
        const ovr::scene::TransformState* = nullptr, const NativeInstances* = nullptr) = delete;
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, const NumericSnapshotRead&&, CertifiedSnapshotLag,
        const ovr::scene::TransformState* = nullptr, const NativeInstances* = nullptr) = delete;
    SceneReadContext(ovstage_instance_t*, ovstage_ordinal_t, const NumericSnapshotRead&&,
        const ovr::scene::TransformState* = nullptr, const NativeInstances* = nullptr) = delete;
    const NumericSnapshotRead* numericSnapshot() const { return numeric_snapshot; }
    const PulledScene* namedSnapshot() const { return snapshot; }
    bool hasSnapshot() const { return snapshot || numeric_snapshot; }
    bool hasCompleteSnapshot() const { return (snapshot && !coverage) || (numeric_snapshot && numeric_snapshot->complete()); }
    // Visit complete physical membership in lexical path order. Numeric names
    // are shared across consumers; callback views borrow snapshot-owned storage.
    template<class Visit>
    bool visitSnapshotPrimsWhile(Visit&& visit) const {
        if (!hasCompleteSnapshot()) throw std::invalid_argument("Complete snapshot required for prim visitation");
        if (numeric_snapshot) {
            for (const auto& [path, id] : numeric_snapshot->orderedPrims())
                if (!visit(path, id, static_cast<const PulledColumns*>(nullptr))) return false;
        } else {
            for (const auto& [path, columns] : *snapshot)
                if (!visit(path, OVX_INVALID_PRIMPATH, &columns)) return false;
        }
        return true;
    }
    template<class Visit>
    void visitSnapshotPrims(Visit&& visit) const {
        (void)visitSnapshotPrimsWhile([&](const auto& path, auto id, auto* columns) {
            visit(path, id, columns);
            return true;
        });
    }
    // Complete physical membership for topology rebuilds. Numeric IDs remain
    // aligned with namespace-sorted names; no logical instance expansion here.
    // Named callers may supply identities already acquired with their rows.
    void snapshotPrimPaths(std::vector<std::string>& paths, std::vector<ovx_primpath_t>& ids) const {
        if (!hasCompleteSnapshot()) throw std::invalid_argument("Complete snapshot required for topology membership");
        paths.clear();
        ids.clear();
        if (numeric_snapshot) {
            const auto& ordered = numeric_snapshot->orderedPrims();
            paths.reserve(ordered.size());
            ids.reserve(ordered.size());
            for (const auto& [name, id] : ordered) {
                paths.push_back(name);
                ids.push_back(id);
            }
        } else {
            paths.reserve(snapshot->size());
            for (const auto& [path, columns] : *snapshot) paths.push_back(path);
            if (source_identities) {
                ids.reserve(paths.size());
                for (const auto& path : paths) {
                    const auto found = source_identities->paths.find(path);
                    if (found == source_identities->paths.end()) { ids.clear(); break; }
                    ids.push_back(found->second);
                }
            }
        }
    }
    bool hasCompletePrim(const std::string& path) const {
        return (snapshot && (!coverage || coverage->coversCompletePrim(path))) ||
            (numeric_snapshot && numeric_snapshot->complete() && !numeric_snapshot->transformsSkipped(numericPath(path)));
    }
    // Consumer helpers often return authored defaults on an ordinary miss.
    // Require acquisition before entering those helpers so a partial snapshot
    // cannot convert unread data into a plausible default or prototype fallback.
    void requireAcquired(const std::string& path, const std::string& name) const {
        if (numeric_snapshot) {
            if (!numeric_snapshot->attributeInScope(name) ||
                (authoredXformAttribute(name) && numeric_snapshot->transformsSkipped(numericPath(path))))
                throw std::runtime_error("snapshot attribute is outside the acquired domain: " + path + "." + name);
            if (numeric_snapshot->complete()) return;
            if (resolvedWorld(path) && (name == "omni:fabric:worldMatrix" || name == "worldMatrix")) return;
            if (!numeric_attributes->contains(name))
                throw std::runtime_error("snapshot attribute has not been acquired: " + path + "." + name);
            return;
        }
        if (!coverage) return;
        if ((name == "omni:fabric:worldMatrix" || name == "worldMatrix") && resolvedWorld(path)) return;
        if (!coverage->covers(path, name))
            throw std::runtime_error("snapshot attribute has not been acquired: " + path + "." + name);
    }
    // Give this context its own immutable coverage copy. A retained snapshot
    // still owns all bytes; unknown cells fail instead of silently falling back
    // to defaults or issuing potentially thousands of live point reads.
    SceneReadContext withAcquisitionCoverage(AcquisitionCoverage acquired) const {
        if (!snapshot || !acquired.matches(stage, ordinal))
            throw std::invalid_argument("Acquisition coverage has a different source or ordinal");
        auto result = *this;
        result.coverage = std::make_shared<const AcquisitionCoverage>(std::move(acquired));
        return result;
    }
    // Borrow identities from this collection only; the table must outlive all
    // copies of the context. Logical placements must never alias prototype IDs.
    SceneReadContext withSourceIdentities(const SourcePathIds& identities) const {
        if (identities.owner != stage)
            throw std::invalid_argument("Source identities have a different owner");
        auto result = *this;
        result.source_identities = &identities;
        return result;
    }
    SceneReadContext withSourceIdentities(SourcePathIds&&) const = delete;
    SceneReadContext withSourceIdentities(const SourcePathIds&&) const = delete;
    // Conservative capability screen for an optional collection subsystem.
    // Only a complete snapshot can prove global absence. Any recorded column,
    // including malformed/future/deleted data, keeps ordinary read validation
    // in charge. Call once per collection, not once per prim.
    bool mayHaveAttribute(const std::string& name) const {
        if (numeric_snapshot) {
            if (!numeric_snapshot->attributeInScope(name) || authoredXformAttribute(name)) return true;
            const auto token = numeric_attributes->find(name);
            if (token == numeric_attributes->end()) return !numeric_snapshot->complete();
            for (const auto& [id, columns] : numeric_snapshot->records())
                if (columns.find(token->second)) return true;
            return false;
        }
        if (!snapshot || (coverage && !coverage->coversAllPrims(name))) return true;
        for (const auto& [path, columns] : *snapshot)
            if (columns.find(name) != columns.end()) return true;
        return false;
    }
    // Immutable, collection-local binding from this ordinal's native census.
    // Reads still check logical opinions first; this only reuses namespace and
    // column lookup, never an attribute value or a decision to use fallback.
    SceneReadContext bindInstancePath(std::string logical, std::string backing) const {
        auto result = *this;
        if (!hasSnapshot()) return result;
        if (numeric_snapshot) {
            result.bound_numeric_logical = numericPath(logical);
            result.bound_numeric_backing = logical == backing ? result.bound_numeric_logical : numericPath(backing);
            if (!numeric_snapshot->complete() &&
                (result.bound_numeric_logical == OVX_INVALID_PRIMPATH ||
                 result.bound_numeric_backing == OVX_INVALID_PRIMPATH))
                throw std::runtime_error("Could not bind numeric instance paths");
        }
        const auto* logicalColumns = snapshotColumns(logical);
        const auto* backingColumns = snapshotColumns(backing);
        result.bound_path = std::move(logical);
        result.bound_backing = std::move(backing);
        result.bound_columns = logicalColumns;
        result.bound_backing_columns = backingColumns;
        result.has_bound_path = true;
        return result;
    }
    const std::string* boundInstanceBacking(const std::string& path) const {
        return has_bound_path && path == bound_path ? &bound_backing : nullptr;
    }
    // Optional complete census acquired for this same source/step. Its owner
    // remains alive and immutable throughout synchronous scene construction.
    const NativeInstances* nativeInstances() const { return instances; }
    // Explicit build-scoped acceleration for consumers which revisit many
    // attributes of the same prim. Ordinary frame/read contexts stay cheap.
    // Keys and columns borrow the complete snapshot, which must remain stable
    // throughout this context's use. Copies share only the immutable index;
    // owning and scoped reads retain their storage and ordinal-validation rules.
    SceneReadContext indexedSnapshot() const {
        auto result = *this;
        if (numeric_snapshot && !numeric_types) {
            auto types = std::make_shared<NumericTypes>();
            const auto token = numeric_attributes->find("usd-prim-type");
            types->complete = numeric_snapshot->complete() || token != numeric_attributes->end();
            if (token != numeric_attributes->end()) {
                for (const auto& [id, columns] : numeric_snapshot->records()) {
                    const auto value = columns.find(token->second);
                    if (!value || value->deleted) continue;
                    if (value->is_array || value->dtype.code != kDLUInt || value->dtype.bits != 64 ||
                        value->dtype.lanes != 1 || value->bytes().size() != sizeof(ovx_token_t)) {
                        types->complete = false;
                        types->prims.clear();
                        break;
                    }
                    ovx_token_t type{};
                    std::memcpy(&type, value->bytes().data(), sizeof(type));
                    types->prims[type].push_back(id);
                }
            }
            result.numeric_types = std::move(types);
        }

        if (snapshot && !snapshot_index) {
            auto index = std::make_shared<SnapshotIndex>();
            index->reserve(snapshot->size());
            auto types = std::make_shared<SnapshotTypes>();
            types->complete = !coverage || coverage->coversAllPrims("usd-prim-type");
            for (const auto& [path, columns] : *snapshot) {
                index->emplace(std::string_view(path), &columns);
                if (!types->complete) continue;
                const auto found = columns.find("usd-prim-type");
                if (found == columns.end() || found->second.deleted) continue;
                const auto& value = found->second;
                if (value.is_array || value.dtype.code != kDLUInt || value.dtype.bits != 64 ||
                    value.dtype.lanes != 1 || value.bytes.size() != sizeof(ovx_token_t)) {
                    types->complete = false;
                    types->paths.clear();
                    continue;
                }
                ovx_token_t token{};
                std::memcpy(&token, value.bytes.data(), sizeof(token));
                types->paths[token].push_back(&path);
            }
            result.snapshot_index = std::move(index);
            result.snapshot_types = std::move(types);
        }
        return result;
    }
    // Uses the same build-scoped index as attribute lookup. False means the
    // caller must use public query membership; partial coverage cannot prove
    // absence. Paths borrow no runtime query buffers and retain namespace order.
    bool snapshotSchemaPaths(const std::string& schema, std::vector<std::string>& paths) const {
        if (numeric_types && numeric_types->complete) {
            const auto token = scene_read_detail::intern_attr(stage, schema);
            if (token == OVX_INVALID_TOKEN) return false;
            paths.clear();
            PathNameReader names(ovstage_get_path_dictionary(stage));
            if (const auto found = numeric_types->prims.find(token); found != numeric_types->prims.end()) {
                paths.reserve(found->second.size());
                for (const auto id : found->second) {
                    if (numeric_snapshot->complete()) {
                        const auto* path = numeric_snapshot->primName(id);
                        if (!path) { paths.clear(); return false; }
                        paths.push_back(*path);
                    } else {
                        auto path = names.resolve(id);
                        if (path.empty()) { paths.clear(); return false; }
                        paths.push_back(std::move(path));
                    }
                }
                std::sort(paths.begin(), paths.end());
            }
            return true;
        }

        if (!snapshot_types || !snapshot_types->complete ||
            (coverage && !coverage->coversAllPrims("usd-prim-type"))) return false;
        const auto token = scene_read_detail::intern_attr(stage, schema);
        if (token == OVX_INVALID_TOKEN) return false;
        paths.clear();
        const auto found = snapshot_types->paths.find(token);
        if (found != snapshot_types->paths.end()) {
            paths.reserve(found->second.size());
            for (const auto* path : found->second) paths.push_back(*path);
        }
        return true;
    }
    // Borrowed for this synchronous context only. The caller must not mutate
    // the owning snapshot while using this pointer.
    const SnapshotColumns* snapshotColumns(const std::string& path) const {
        if (!snapshot) return nullptr;
        if (has_bound_path) {
            if (path == bound_path) return bound_columns;
            if (path == bound_backing) return bound_backing_columns;
        }
        if (snapshot_index) {
            const auto prim = snapshot_index->find(path);
            return prim == snapshot_index->end() ? nullptr : prim->second;
        }
        const auto prim = snapshot->find(path);
        return prim == snapshot->end() ? nullptr : &prim->second;
    }
    size_t snapshotPrimCount() const {
        if (numeric_snapshot) return numeric_snapshot->primCount();
        if (snapshot) return snapshot->size();
        throw std::logic_error("Snapshot required for prim count");
    }
    std::optional<NumericSnapshotRead::RecordView> numericRecord(const std::string& path) const {
        if (!numeric_snapshot) return std::nullopt;
        const auto id = has_bound_path && path == bound_path ? bound_numeric_logical :
            has_bound_path && path == bound_backing ? bound_numeric_backing : numericPath(path);
        if (id == OVX_INVALID_PRIMPATH) {
            if (numeric_snapshot->complete()) return std::nullopt;
            throw std::runtime_error("Invalid numeric snapshot path: " + path);
        }
        return numeric_snapshot->recordView(id);
    }
    // Opaque row identity for collection-local memoization. Valid only while
    // the snapshot is immutable; never carry it across source publication.
    const void* snapshotRecordIdentity(const std::string& path) const {
        if (numeric_snapshot) {
            const auto record = numericRecord(path);
            return record ? record->identity() : nullptr;
        }
        return snapshotColumns(path);
    }
    bool containsSnapshotPrim(const std::string& path) const {
        return numeric_snapshot ? numericRecord(path).has_value() : snapshotColumns(path) != nullptr;
    }
    // Stable general-column storage for retained bindings. Compact metadata
    // has no PulledColumn; read-only introspection must use snapshotValue().
    const PulledColumn* snapshotColumn(const std::string& path, const std::string& name) const {
        if (numeric_snapshot) {
            const auto key = numericColumnKey(path, name);
            return key ? numeric_snapshot->find(key->first, key->second) : nullptr;
        }
        const auto* columns = snapshotColumns(path);
        if (!columns) return nullptr;
        const auto found = columns->find(name);
        return found == columns->end() ? nullptr : &found->second;
    }
    // Prefer this for read-only consumers. Storage may be a generic column or a
    // typed record; both expose the same borrowed bytes and captured metadata.
    std::optional<ColumnValueView> snapshotValue(const std::string& path, const std::string& name) const {
        if (numeric_snapshot) {
            const auto key = numericColumnKey(path, name);
            return key ? numeric_snapshot->value(key->first, key->second) : std::nullopt;
        }
        if (const auto* column = snapshotColumn(path, name)) return ColumnValueView(*column);
        return std::nullopt;
    }
    std::vector<std::string> snapshotAttributeNames(const std::string& path) const {
        std::vector<std::string> names;
        if (numeric_snapshot) {
            const auto id = numericPath(path);
            if (id == OVX_INVALID_PRIMPATH) {
                if (numeric_snapshot->complete()) return names;
                throw std::runtime_error("Invalid numeric snapshot path: " + path);
            }
            const auto row = numeric_snapshot->recordView(id);
            if (!row) return names;
            for (const auto& [token, column] : *row) {
                std::string name;
                if (!dict_token_string(ovstage_get_path_dictionary(stage), token, &name))
                    throw std::runtime_error("Invalid numeric attribute name");
                names.push_back(std::move(name));
            }
            std::sort(names.begin(), names.end());
        } else if (const auto* columns = snapshotColumns(path)) {
            for (const auto& [name, column] : *columns) names.push_back(name);
        }
        return names;
    }
    SceneReadStatus readPreparedSnapshot(
        const std::string& path, const std::string& name,
        const SnapshotColumns* columns, SceneAttribute& output,
        std::string& error,
        size_t maximum_bytes = std::numeric_limits<size_t>::max()) const {
        if (!hasSnapshot() || (worlds &&
            (name == "omni:fabric:worldMatrix" || name == "worldMatrix")))
            return read(path, name, output, error, maximum_bytes);
        output = SceneAttribute{};
        error.clear();
        if (!stage) {
            error = "null scene source";
            return SceneReadStatus::Invalid;
        }
        return readSnapshotColumns(path, name, columns, output, error,
                                   maximum_bytes);
    }
    ovstage_instance_t* sourceStage() const { return stage; }
    ovstage_ordinal_t readOrdinal() const { return ordinal; }
    // Ingestion already resolves namespace purpose/visibility independently of
    // transform ancestry. Borrow that same complete numeric-source result for
    // collection; the caller owns both states for this sealed read scope.
    SceneReadContext withResolvedVisibility(const ovr::scene::VisibilityState& resolved) const {
        if (!numeric_snapshot || !numeric_snapshot->complete() || !worlds ||
            resolved.generation() != worlds->generation() || resolved.size() != worlds->size())
            throw std::invalid_argument("Resolved visibility does not match source transforms");
        auto result = *this;
        result.visibility = &resolved;
        return result;
    }
    SceneReadContext withResolvedVisibility(ovr::scene::VisibilityState&&) const = delete;
    SceneReadContext withResolvedVisibility(const ovr::scene::VisibilityState&&) const = delete;
    std::optional<bool> resolvedVisibility(const std::string& path) const {
        if (!visibility) return std::nullopt;
        if (visibility->generation() != worlds->generation() || visibility->size() != worlds->size())
            throw std::logic_error("Resolved visibility changed during source read");
        const auto node = worlds->id(path);
        if (node == ovr::scene::TransformState::noParent) return std::nullopt;
        return visibility->visible(node);
    }
    // Full hierarchy transactions resolve all locals. An absolute-world
    // transaction exposes only the explicitly supplied prototype locals;
    // unrelated cached locals are never an authority for this read scope.
    const ovr::scene::Transform* resolvedLocal(const std::string& path) const {
        return worlds ? worlds->local(path) : nullptr;
    }
    // Same authority as read()'s world-matrix override, borrowed only for this
    // synchronous context. Missing nodes still require the ordinary reader;
    // this accessor makes no claim about source change-history completeness.
    const ovr::scene::Transform* resolvedWorld(const std::string& path) const {
        return stage && worlds ? worlds->world(path) : nullptr;
    }
    // The view borrows the complete snapshot only after the same validation as
    // read(). The caller must retain that snapshot unchanged during decoding.
    // All other reads own their bytes in owned_fallback, which must outlive the
    // view. SceneAttributeRead packages that fallback with a scoped view.
    SceneReadStatus readView(
        const std::string& path, const std::string& name,
        SceneAttributeView& output, SceneAttribute& owned_fallback,
        std::string& error,
        size_t maximum_bytes = std::numeric_limits<size_t>::max()) const {
        output = SceneAttributeView{};
        owned_fallback = SceneAttribute{};
        error.clear();
        if (!stage) {
            error = "null scene source";
            return SceneReadStatus::Invalid;
        }
        if (hasSnapshot() && !(worlds &&
            (name == "omni:fabric:worldMatrix" || name == "worldMatrix")))
            return readSnapshotColumnsView(path, name, snapshotColumns(path),
                                           output, error, maximum_bytes);
        const auto status = read(path, name, owned_fallback, error, maximum_bytes);
        if (status == SceneReadStatus::Valid) output = attributeView(owned_fallback);
        return status;
    }

    // Explicit retained ownership: frozen snapshot values share immutable
    // bytes; private snapshot values still copy. The source is never modified
    // or lazily frozen by a read. Live reads and resolved worlds keep read()'s
    // owned fallback, and ordinary read()/readPreparedSnapshot() remain deep
    // copies regardless of the snapshot's storage mode.
    SceneReadStatus readRetained(
        const std::string& path, const std::string& name,
        SceneAttribute& output, std::string& error,
        size_t maximum_bytes = std::numeric_limits<size_t>::max()) const {
        if (!hasSnapshot() || (worlds &&
            (name == "omni:fabric:worldMatrix" || name == "worldMatrix")))
            return read(path, name, output, error, maximum_bytes);
        output = SceneAttribute{};
        error.clear();
        if (!stage) {
            error = "null scene source";
            return SceneReadStatus::Invalid;
        }
        SceneAttributeView view;
        std::optional<ColumnValueView> column;
        const auto status = readSnapshotColumnsView(path, name, snapshotColumns(path),
                                                    view, error, maximum_bytes, &column);
        if (status != SceneReadStatus::Valid) return status;
        try { output.bytes = column->retainBytes(); }
        catch (const std::bad_alloc&) {
            error = "allocating " + path + "." + name + " failed";
            return SceneReadStatus::Invalid;
        }
        output.dtype = view.dtype;
        output.semantic = view.semantic;
        output.is_array = view.is_array;
        output.element_count = view.element_count;
        return SceneReadStatus::Valid;
    }
    SceneReadStatus read(
        const std::string& path,
        const std::string& name,
        SceneAttribute& output,
        std::string& error,
        size_t maximum_bytes = std::numeric_limits<size_t>::max()) const {
        output = SceneAttribute{};
        error.clear();
        if (!stage) {
            error = "null scene source";
            return SceneReadStatus::Invalid;
        }
        if (worlds && (name == "omni:fabric:worldMatrix" || name == "worldMatrix")) {
            if (const auto* world = worlds->world(path)) {
                if (sizeof(*world) > maximum_bytes) {
                    error = path + "." + name + " exceeds attribute byte limit";
                    return SceneReadStatus::Invalid;
                }
                output.bytes.resize(sizeof(*world));
                std::memcpy(output.bytes.writeData(), world->data(), sizeof(*world));
                output.dtype = {kDLFloat, 64, 16};
                output.semantic = OVSTAGE_SEMANTIC_MATRIX;
                output.element_count = 1;
                return SceneReadStatus::Valid;
            }
        }
        if (hasSnapshot()) return readSnapshot(path, name, output, error, maximum_bytes);
        const ovx_token_t token = scene_read_detail::intern_attr(stage, name);
        if (token == OVX_INVALID_TOKEN) {
            error = "could not intern " + name;
            return SceneReadStatus::Invalid;
        }
        const ovstage_query_handle_t query = scene_read_detail::query_path(stage, path);
        if (query == OVSTAGE_INVALID_QUERY_HANDLE) {
            error = "could not query " + path;
            return SceneReadStatus::Invalid;
        }

        scene_read_detail::QueryOwner owned_query{stage, query};
        ovstage_read_handle_t read = OVSTAGE_INVALID_READ_HANDLE;
        scene_read_detail::ReadOwner owned_read{stage, read};
        const ovstage_ordinal_range_t range{ 0, ordinal, false };
        const auto begin = ovstage_read_attributes(
            stage, query, &token, 1, range, &read);
        const scene_read_detail::OperationOwner owned_begin{stage, begin};
        if (begin.status != OVSTAGE_OK || read == OVSTAGE_INVALID_READ_HANDLE) {
            if (begin.status == OVSTAGE_ERROR_NOT_FOUND || begin.status == OVSTAGE_ERROR_PRIM_NOT_FOUND)
                return SceneReadStatus::Missing;
            error = "could not begin read " + path + "." + name;
            return SceneReadStatus::Invalid;
        }

        SceneReadStatus result = SceneReadStatus::Missing;
        for (;;) {
            ovstage_read_group_t native_group{};
            const ovstage_api_status_t next = fetch_read_group(
                stage, read, OVSTAGE_TIMEOUT_INFINITE, &native_group);
            if (next == OVSTAGE_ERROR_END_OF_ITERATION) break;
            if (next != OVSTAGE_OK) {
                error = "could not read " + path + "." + name;
                result = SceneReadStatus::Invalid;
                break;
            }
            scene_read_detail::GroupOwner owned_group{stage, native_group};
            const ReadGroupView view(read_column(native_group, 0));
            if (native_group.column_count != 1 || !view.valid()) {
                error = "invalid component layout for " + path + "." + name;
                result = SceneReadStatus::Invalid;
                break;
            }
            const auto& group = view.get();
            if (result == SceneReadStatus::Missing && !group.is_delete) {
                if (group.data.tensor_count != 1 || !group.data.tensors ||
                    group.prims.count == 0) {
                    error = "invalid read group for " + path + "." + name;
                    result = SceneReadStatus::Invalid;
                } else {
                    const DLTensor& value = group.data.tensors[0];
                    const size_t element_bytes =
                        (static_cast<size_t>(value.dtype.bits) * value.dtype.lanes + 7) / 8;
                    bool valid = element_bytes != 0 && value.ndim == 1 &&
                                 value.shape && value.shape[0] >= 0;
                    size_t total_bytes = 0;
                    if (valid && static_cast<uint64_t>(value.shape[0]) <=
                                     std::numeric_limits<size_t>::max() / element_bytes) {
                        total_bytes = static_cast<size_t>(value.shape[0]) * element_bytes;
                    } else {
                        valid = false;
                    }

                    constexpr size_t first = 0;
                    const size_t last = total_bytes;
                    valid = valid && last >= first && last <= total_bytes &&
                            first % element_bytes == 0 && last % element_bytes == 0 &&
                            ordinal <= group.meta.attribute_write_floor_ordinal &&
                            (last == first || value.data);
                    if (!valid) {
                        error = "invalid value storage for " + path + "." + name;
                        result = SceneReadStatus::Invalid;
                    } else if (last - first > maximum_bytes) {
                        /* The CPU expansion cap is also an ingestion cap. Reject
                         * from tensor metadata before allocating SceneAttribute
                         * storage or copying a potentially hostile payload. */
                        error = path + "." + name + " exceeds attribute byte limit";
                        result = SceneReadStatus::Invalid;
                    } else {
                        try {
                            output.bytes.resize(last - first);
                        } catch (const std::bad_alloc&) {
                            error = "allocating " + path + "." + name + " failed";
                            result = SceneReadStatus::Invalid;
                        }
                        if (result != SceneReadStatus::Invalid && last != first) {
                            const uint8_t* source =
                                static_cast<const uint8_t*>(value.data) + value.byte_offset + first;
                            if (value.device.device_type == kDLCPU) {
                                std::memcpy(output.bytes.writeData(), source, last - first);
                            } else if (value.device.device_type == kDLCUDA) {
    #ifdef OVGL_HAS_CUDA
                                const cudaError_t copy = cudaMemcpy(
                                    output.bytes.writeData(), source, last - first,
                                    cudaMemcpyDeviceToHost);
                                if (copy != cudaSuccess) {
                                    error = "copying " + path + "." + name + " from CUDA failed";
                                    result = SceneReadStatus::Invalid;
                                }
    #else
                                error = "CUDA-resident " + path + "." + name +
                                          " is unsupported by this OVGL build";
                                result = SceneReadStatus::Invalid;
    #endif
                            } else {
                                error = "unsupported tensor device for " + path + "." + name;
                                result = SceneReadStatus::Invalid;
                            }
                        }
                        if (result != SceneReadStatus::Invalid) {
                            output.dtype = value.dtype;
                            output.semantic = group.semantic;
                            output.element_count = (last - first) / element_bytes;
                            output.is_array = group.is_array;
                            result = SceneReadStatus::Valid;
                        }
                    }
                }
            }
            if (result == SceneReadStatus::Invalid) break;
        }
        if (result != SceneReadStatus::Valid) output = SceneAttribute{};
        return result;
    }


private:
    struct SnapshotTypes {
        bool complete = false;
        std::unordered_map<ovx_token_t, std::vector<const std::string*>> paths;
    };
    using SnapshotIndex = std::unordered_map<std::string_view, const SnapshotColumns*>;
    SceneReadStatus readSnapshot(const std::string& path, const std::string& name,
                                SceneAttribute& output, std::string& error,
                                size_t maximum_bytes) const {
        return readSnapshotColumns(path, name, snapshotColumns(path), output,
                                   error, maximum_bytes);
    }
    SceneReadStatus readSnapshotColumns(
        const std::string& path, const std::string& name,
        const SnapshotColumns* columns, SceneAttribute& output,
        std::string& error, size_t maximum_bytes) const {
        SceneAttributeView view;
        const auto status = readSnapshotColumnsView(path, name, columns, view,
                                                   error, maximum_bytes);
        if (status != SceneReadStatus::Valid) return status;
        try {
            if (!view.bytes.empty())
                output.bytes.assign(view.bytes.begin(), view.bytes.end());
        } catch (const std::bad_alloc&) {
            error = "allocating " + path + "." + name + " failed";
            return SceneReadStatus::Invalid;
        }
        output.dtype = view.dtype;
        output.semantic = view.semantic;
        output.is_array = view.is_array;
        output.element_count = view.element_count;
        return SceneReadStatus::Valid;
    }
    SceneReadStatus readSnapshotColumnsView(
        const std::string& path, const std::string& name,
        const SnapshotColumns* columns, SceneAttributeView& output,
        std::string& error, size_t maximum_bytes,
        std::optional<ColumnValueView>* retained_column = nullptr) const;
    std::optional<std::pair<ovx_primpath_t, ovx_token_t>> numericColumnKey(
        const std::string& path, const std::string& name) const {
        requireAcquired(path, name);
        const auto token = numeric_attributes->find(name);
        if (token == numeric_attributes->end()) return std::nullopt;
        const auto id = has_bound_path && path == bound_path ? bound_numeric_logical :
            has_bound_path && path == bound_backing ? bound_numeric_backing : numericPath(path);
        if (id == OVX_INVALID_PRIMPATH) {
            if (numeric_snapshot->complete()) return std::nullopt;
            throw std::runtime_error("Invalid numeric snapshot path: " + path);
        }
        return std::pair{id, token->second};
    }
    ovx_primpath_t numericPath(const std::string& path) const {
        // Complete retained membership proves absence, including logical paths
        // with opinions only on their backing prim. Selected lookups do not
        // require decoding the full namespace; a ready name index is reused.
        if (numeric_snapshot && numeric_snapshot->complete())
            return numeric_snapshot->primId(path);
        if (source_identities) {
            const auto found = source_identities->paths.find(path);
            if (found != source_identities->paths.end()) return found->second;
        }
        auto* dictionary = ovstage_get_path_dictionary(stage);
        const ovx_string_t text{path.data(), path.size()};
        ovx_primpath_t id = OVX_INVALID_PRIMPATH;
        if (!dictionary || path_dictionary_create_paths_from_strings(dictionary, &text, 1, &id).status != OVX_API_SUCCESS)
            return OVX_INVALID_PRIMPATH;
        return id;
    }
    struct NumericTypes {
        bool complete = false;
        std::unordered_map<ovx_token_t, std::vector<ovx_primpath_t>> prims;
    };
    std::shared_ptr<const NumericTypes> numeric_types;
    using NumericAttributes = std::unordered_map<std::string, ovx_token_t>;
    const NumericSnapshotRead* numeric_snapshot{};
    const SourcePathIds* source_identities{};
    std::shared_ptr<const NumericAttributes> numeric_attributes;
    ovx_primpath_t bound_numeric_logical = OVX_INVALID_PRIMPATH, bound_numeric_backing = OVX_INVALID_PRIMPATH;
    const PulledScene* snapshot{};
    std::shared_ptr<const AcquisitionCoverage> coverage;
    std::shared_ptr<const SnapshotIndex> snapshot_index;
    std::shared_ptr<const SnapshotTypes> snapshot_types;
    std::string bound_path, bound_backing;
    const SnapshotColumns* bound_columns{};
    const SnapshotColumns* bound_backing_columns{};
    bool has_bound_path = false;
    const ovr::scene::TransformState* worlds{};
    const ovr::scene::VisibilityState* visibility{};
    const NativeInstances* instances{};
    ovstage_instance_t* stage;
    ovstage_ordinal_t ordinal;
};

inline SceneReadStatus SceneAttributeRead::read(
    const SceneReadContext& context, const std::string& path,
    const std::string& name, std::string& error, size_t maximum_bytes) & {
    return context.readView(path, name, *this, owned_fallback_, error, maximum_bytes);
}
} // namespace ovr::source
