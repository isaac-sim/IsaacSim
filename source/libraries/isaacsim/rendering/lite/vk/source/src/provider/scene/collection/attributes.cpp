#include "context.h"
#include <cstdint>
#include <unordered_map>
#include <mutex>
#include "attribute_value.h"
#include "provider/source/read_group_view.h"

namespace ovr::provider::collection {

const ovr::source::NativeInstances& native_instances_for(const ovr::source::SceneReadContext& context) {
    const auto* instances = context.nativeInstances();
    return instances ? *instances : g_native_instances;
}

bool AttributeValue::read(const ovr::source::SceneReadContext& context,
                          const std::string& path, const std::string& attribute,
                          DLDataType* type, ovstage_attribute_semantic_t* semantic) {
    context.requireAcquired(path, attribute);
    bytes_ = {};
    if (type) *type = {};
    if (semantic) *semantic = OVSTAGE_SEMANTIC_NONE;
    if (!context.hasSnapshot()) {
        if (!read_attr_host(context, path, attribute, owned_, semantic, type)) return false;
        bytes_ = owned_;
        return true;
    }
    auto status = snapshot_.read(context, path, attribute, g_err);
    if (status == ovr::source::SceneReadStatus::Missing &&
        !ovr::source::NativeInstances::is_world_matrix(attribute)) {
        const auto* bound = context.boundInstanceBacking(path);
        const auto fallback = bound ? std::string{} : native_instances_for(context).backing_path(path);
        const auto& backing = bound ? *bound : fallback;
        if (backing != path) {
            context.requireAcquired(backing, attribute);
            status = snapshot_.read(context, backing, attribute, g_err);
        }
    }
    if (status != ovr::source::SceneReadStatus::Valid) return false;
    bytes_ = snapshot_.bytes;
    if (type) *type = snapshot_.dtype;
    if (semantic) *semantic = snapshot_.semantic;
    return true;
}

bool refresh_native_instances(ovstage_instance_t* stage){
    if (g_native_instances.refresh(stage)) return true;
    g_err = "public native-instancing census failed";
    return false;
}

namespace {
// Prototype relationship rows read on behalf of instance proxies (read_attr_host).
// Millions of proxies share a few thousand prototype paths (DSX); without this
// each one issued its own point read. Keyed by source stage and ordinal.
struct ProxyRelationship {
    bool found{};
    std::vector<uint8_t> bytes;
    ovstage_attribute_semantic_t semantic{OVSTAGE_SEMANTIC_NONE};
    DLDataType type{};
};
std::mutex g_proxy_relationships_mutex;
std::unordered_map<std::string, ProxyRelationship> g_proxy_relationships;
}
void batch_clear(){
    g_batch.clear(); g_prim_index.clear();
    std::lock_guard lock(g_proxy_relationships_mutex);
    g_proxy_relationships.clear();
}

ovx_string_t to_ovx(const std::string& s){
    ovx_string_t out{};
    out.ptr = s.c_str();
    out.length = s.size();
    return out;
}

ovx_token_t intern_attr(ovstage_instance_t* stage, const std::string& name){
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(stage);
    if (!dict) return OVX_INVALID_TOKEN;
    ovx_string_t s = to_ovx(name);
    ovx_token_t tok = OVX_INVALID_TOKEN;
    if (path_dictionary_create_tokens_from_strings(dict, &s, 1, &tok).status != OVX_API_SUCCESS)
        return OVX_INVALID_TOKEN;
    return tok;
}

bool read_attr_host_direct(const ovr::source::SceneReadContext& read_context,
                    const std::string& prim_path, const std::string& attr_name,
                    std::vector<uint8_t>& out,
                    ovstage_attribute_semantic_t* semantic_out,
                    bool& hard_error, bool* cached_resolution, DLDataType* type_out){
    read_context.requireAcquired(prim_path, attr_name);
    hard_error = false;
    if (cached_resolution) *cached_resolution = false;
    out.clear();
    if (semantic_out) *semantic_out = OVSTAGE_SEMANTIC_NONE;
    if (!read_context.hasSnapshot() && !g_batch.empty()) {
        auto col = g_batch.find(attr_name);
        if (col != g_batch.end()) {
            auto s = g_prim_index.find(prim_path);
            if (s != g_prim_index.end() && s->second < col->second.rows.size() &&
                s->second < col->second.covered.size() && col->second.covered[s->second]) {
                if (s->second >= col->second.present.size()) return false;
                // Coverage is published only after ordinary prototype fallback
                // completes. Its absent result is final for this build too.
                if (cached_resolution) *cached_resolution = true;
                if (!col->second.present[s->second]) return false;
                out = col->second.rows[s->second];
                if(type_out) *type_out=col->second.types.at(s->second);
                if (semantic_out && s->second < col->second.semantics.size())
                    *semantic_out = (ovstage_attribute_semantic_t)
                        col->second.semantics[s->second];
                ++g_attr_read_hits;
                return true;
            }
        }
    }

    ovr::source::SceneAttribute value;
    const auto status = read_context.read(
        prim_path, attr_name, value, g_err);
    hard_error = status == ovr::source::SceneReadStatus::Invalid;
    if (status != ovr::source::SceneReadStatus::Valid) return false;
    out = std::move(value.bytes).takeBytes();
    if (semantic_out) *semantic_out = value.semantic;
    if (type_out) *type_out = value.dtype;
    ++g_attr_read_hits;
    return true;
}

bool read_attr_host(const ovr::source::SceneReadContext& read_context,
                    const std::string& prim_path, const std::string& attr_name,
                    std::vector<uint8_t>& out,
                    ovstage_attribute_semantic_t* semantic_out, DLDataType* type_out){
    bool hard_error = false, cached_resolution = false;
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    const auto backing_of = [&]() -> std::string {
        const auto* bound = read_context.boundInstanceBacking(prim_path);
        return bound ? *bound : native_instances_for(read_context).backing_path(prim_path);
    };
    if (read_attr_host_direct(read_context, prim_path, attr_name, out,
                              &semantic, hard_error, &cached_resolution, type_out)) {
        if (semantic_out) *semantic_out = semantic;
        // Population writes an instance proxy's relationships as empty rows
        // (core/geometry/native_instancing: every /World/ChairN/Seat has an
        // empty material:binding while /__Prototype_N/Seat holds the target).
        // A proxy has no opinions of its own, so an empty relationship there
        // means "read the prototype", never "unbound".
        if (!out.empty() || semantic != OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID) return true;
        const auto backing = backing_of();
        if (backing == prim_path) return true;
        std::string key = std::to_string(reinterpret_cast<uintptr_t>(read_context.sourceStage())) + '@' +
            std::to_string(uint64_t(read_context.readOrdinal())) + '|' + backing + '|' + attr_name;
        ProxyRelationship cached;
        bool hit = false;
        {
            std::lock_guard lock(g_proxy_relationships_mutex);
            if (const auto found = g_proxy_relationships.find(key); found != g_proxy_relationships.end()) {
                cached = found->second;
                hit = true;
            }
        }
        if (!hit) {
            cached.found = read_attr_host_direct(read_context, backing, attr_name, cached.bytes,
                                                 &cached.semantic, hard_error, nullptr, &cached.type) &&
                           !cached.bytes.empty();
            std::lock_guard lock(g_proxy_relationships_mutex);
            if (g_proxy_relationships.size() > 4000000) g_proxy_relationships.clear();
            g_proxy_relationships.emplace(std::move(key), cached);
        }
        if (cached.found) {
            out = std::move(cached.bytes);
            if (semantic_out) *semantic_out = cached.semantic;
            if (type_out) *type_out = cached.type;
        }
        return true;
    }
    if (hard_error || cached_resolution ||
        ovr::source::NativeInstances::is_world_matrix(attr_name)) return false;
    const auto backing = backing_of();
    return backing != prim_path && read_attr_host_direct(read_context, backing, attr_name, out, semantic_out, hard_error, nullptr, type_out);
}

bool batch_tensor_extent(const DLTensor& tensor, size_t& element_count,
                         size_t& element_bytes, size_t& total_bytes){
    element_count = 0;
    element_bytes = 0;
    total_bytes = 0;

    const size_t bits = (size_t)tensor.dtype.bits * (size_t)tensor.dtype.lanes;
    if (bits == 0 || bits > std::numeric_limits<size_t>::max() - 7) return false;
    element_bytes = (bits + 7) / 8;
    if (tensor.ndim < 0 || (tensor.ndim > 0 && !tensor.shape)) return false;

    size_t count = 1;
    size_t contiguous_stride = 1;
    for (int32_t dim = tensor.ndim; dim-- > 0;) {
        if (tensor.shape[dim] < 0) return false;
        const size_t width = (size_t)tensor.shape[dim];
        if (tensor.strides && width > 1 && tensor.strides[dim] != (int64_t)contiguous_stride)
            return false;
        if (width != 0 && count > std::numeric_limits<size_t>::max() / width) return false;
        count *= width;
        if (width != 0 && contiguous_stride > std::numeric_limits<size_t>::max() / width)
            return false;
        contiguous_stride *= width;
    }
    if (count != 0 && element_bytes > std::numeric_limits<size_t>::max() / count)
        return false;
    const size_t bytes = count * element_bytes;
    if (bytes != 0 && !tensor.data) return false;
    if (tensor.byte_offset > std::numeric_limits<size_t>::max() - bytes) return false;

    element_count = count;
    total_bytes = bytes;
    return true;
}

bool batch_tensor_host_accessible(const DLTensor& tensor){
    switch (tensor.device.device_type) {
        case kDLCPU:
        case kDLCUDAHost:
        case kDLROCMHost:
        case kDLCUDAManaged:
            return true;
        default:
            return false;
    }
}

bool batch_mask_test(ovstage_mask_t mask, uint32_t index){
    return !mask || ((mask[index / 64] >> (index % 64)) & uint64_t{1}) != 0;
}

SceneXformPathList* xform_path_list_for(const Scene* scene){
    std::lock_guard<std::mutex> lock(g_xform_path_cache_mutex);
    auto& slot = (*g_xform_path_cache)[scene];
    if (!slot) slot.reset(new SceneXformPathList());
    return slot.get();
}

SceneXformPathList* partial_xform_path_list_for(const Scene* scene){
    std::lock_guard<std::mutex> lock(g_xform_path_cache_mutex);
    auto& slot = (*g_partial_xform_path_cache)[scene];
    if (!slot) slot.reset(new SceneXformPathList());
    return slot.get();
}

void drop_xform_path_list(const Scene* scene){
    std::lock_guard<std::mutex> lock(g_xform_path_cache_mutex);
    g_xform_path_cache->erase(scene);
    g_partial_xform_path_cache->erase(scene);
}

bool read_attr_batched(const ovr::source::SceneReadContext& read_context,
                       const std::vector<std::string>& paths, const std::string& attr,
                       std::vector<std::vector<uint8_t>>& out,
                       std::vector<uint8_t>* semantics_out,
                       std::vector<uint8_t>* present_out,
                       BatchPathList* reusable_paths, std::vector<DLDataType>* types_out,
                       const std::vector<const ovr::source::SceneReadContext::SnapshotColumns*>*
                           prepared_snapshot_columns){
    auto* stage = read_context.sourceStage();
    const auto ordinal = read_context.readOrdinal();
    out.assign(paths.size(), {});
    if(types_out) types_out->assign(paths.size(),{});
    if (present_out) present_out->assign(paths.size(), 0);
    if (semantics_out)
        semantics_out->assign(paths.size(), (uint8_t)OVSTAGE_SEMANTIC_NONE);
    if (paths.empty()) return true;
    if (read_context.hasSnapshot()) {
        if (prepared_snapshot_columns && prepared_snapshot_columns->size() != paths.size()) {
            g_err = "invalid prepared snapshot path count";
            return false;
        }
        // Snapshot absence is final. Native prototype fallback still happens
        // in batch_prefetch_attributes, using this same source context.
        for (size_t i = 0; i < paths.size(); ++i) {
            read_context.requireAcquired(paths[i], attr);
            ovr::source::SceneAttribute value;
            const auto status = prepared_snapshot_columns
                ? read_context.readPreparedSnapshot(paths[i], attr,
                    (*prepared_snapshot_columns)[i], value, g_err)
                : read_context.read(paths[i], attr, value, g_err);
            if (status == ovr::source::SceneReadStatus::Invalid) {
                out.assign(paths.size(), {});
                if (types_out) types_out->assign(paths.size(), {});
                if (present_out) present_out->assign(paths.size(), 0);
                if (semantics_out) semantics_out->assign(paths.size(), OVSTAGE_SEMANTIC_NONE);
                return false;
            }
            if (status == ovr::source::SceneReadStatus::Missing) continue;
            out[i] = std::move(value.bytes).takeBytes();
            if (types_out) (*types_out)[i] = value.dtype;
            if (present_out) (*present_out)[i] = 1;
            if (semantics_out) (*semantics_out)[i] = uint8_t(value.semantic);
        }
        return true;
    }
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(stage);
    if (!dict) { g_err = "no path dictionary"; return false; }

    ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
    ScopedPathListReference local_paths{dict, list};
    if (reusable_paths) {
        if (!reusable_paths->prepare(stage, dict, paths, attr)) return false;
        list = reusable_paths->handle;
    } else {
        // A one-shot read needs no saved equality key. The caller owns its
        // strings throughout the read; dictionary creation interns these views.
        std::vector<ovx_string_t> strings;
        strings.reserve(paths.size());
        for (const auto& path : paths)
            strings.push_back(ovx_string_t{path.c_str(), path.size()});
        const auto result = path_dictionary_create_path_list_from_strings(
            dict, strings.data(), strings.size(), &list);
        local_paths.handle = list;
        if (result.status != OVX_API_SUCCESS || list == OVX_INVALID_PRIMPATH_LIST) {
            g_err = "create_path_list(" + attr + ")";
            return false;
        }
    }

    ovstage_query_handle_t qh = OVSTAGE_INVALID_QUERY_HANDLE;
    ScopedQueryHandle query_ref{ stage, qh };
    const auto query_status = ovstage_query_from_path_list(stage, list, &qh);
    query_ref.handle = qh;
    const bool okq = query_status == OVSTAGE_OK &&
                     qh != OVSTAGE_INVALID_QUERY_HANDLE;
    if (!okq) {
        g_err = "query_from_path_list(" + attr + ")";
        return false;
    }

    ovx_token_t tok = intern_attr(stage, attr);
    if (tok == OVX_INVALID_TOKEN) return false;
    ovstage_read_handle_t rh = OVSTAGE_INVALID_READ_HANDLE;
    ScopedReadHandle read_ref{ stage, rh };
    ovstage_ordinal_range_t range{ 0, ordinal, false };
    const auto read_status = ovstage_read_attributes(stage, qh, &tok, 1, range, &rh);
    const ScopedOperation read_operation{ stage, read_status };

    read_ref.handle = rh;
    if (read_status.status != OVSTAGE_OK ||
        rh == OVSTAGE_INVALID_READ_HANDLE) {
        g_err = "read_attributes(batch " + attr + ")";
        return false;
    }

    /* path -> row index, for groups that came back on a list OTHER than the one
     * we handed in (the engine is allowed to answer with a different set, in
     * which case only the strings identify a row).
     *
     * Built LAZILY, because with W9 the engine retains our list and the
     * identity fast path below hits on every group of a whole scene build, so
     * on the hot path this map is never built and no prim path is ever hashed.
     * On the fast path the group's prim row IS the output row. Other callers,
     * including material-subset mesh refresh, can request the same path more
     * than once. A different group list must scatter the value to every such
     * output slot; dictionary identity alone does not identify those slots. */
    std::unordered_map<std::string, std::vector<size_t>> want;
    bool want_built = false;
    const auto build_want = [&] {
        if (want_built) return;
        want_built = true;
        want.reserve(paths.size());
        for (size_t i = 0; i < paths.size(); i++) want[paths[i]].push_back(i);
    };

    bool invalid_batch = false;
    std::vector<uint8_t> assigned(paths.size(), 0);
    /* The original query list remains referenced for the whole read, making exact handle
     * identity a valid fast-path test. A different returned list can have the same cardinality
     * in a different order, so resolve every distinct non-query handle once per read. */
    std::unordered_map<ovx_primpath_list_t, std::vector<std::string>> resolved;
    const char* numeric_setting = std::getenv("OVR_NUMERIC_BATCH_PATHS");
    const bool numeric_enabled = reusable_paths &&
        (!numeric_setting || std::strcmp(numeric_setting, "0") != 0);
    for (;;) {
        ovstage_read_group_t native_group{};
        auto fr = ovr::source::fetch_read_group(stage, rh, OVSTAGE_TIMEOUT_INFINITE, &native_group);

        if (fr == OVSTAGE_ERROR_END_OF_ITERATION) break;
        if (fr != OVSTAGE_OK) {
            invalid_batch = true;
            g_err = "fetch_read_next(batch " + attr + ")";
            break;
        }
        const auto release_group = [stage](ovstage_read_group_t* group) {
            ovr::source::release_read_group(stage, group);
        };
        std::unique_ptr<ovstage_read_group_t, decltype(release_group)> owned_group(&native_group, release_group);
        const ovr::source::ReadGroupView view(ovr::source::read_column(native_group, 0));
        if (native_group.column_count != 1 || !view.valid()) {
            invalid_batch = true;
            g_err = "invalid component layout(batch " + attr + ")";
            continue;
        }
        const auto& g = view.get();
        const std::vector<std::string>* gpp = nullptr;
        const bool own_list = g.prims.list == list;
        std::vector<const std::vector<size_t>*> numeric_rows;
        const bool numeric_group = !own_list && numeric_enabled &&
            reusable_paths->path_rows.prepare(dict, list, paths,
                ovr::source::resolve_path_list) &&
            reusable_paths->path_rows.match(dict, g.prims.list, numeric_rows);
        if (!numeric_group && g.prims.list != OVX_INVALID_PRIMPATH_LIST) {
            gpp = ovgl::detail::resolve_batch_group_paths(
                g.prims.list, list, paths, resolved,
                [dict](ovx_primpath_list_t group_list) {
                    return ovr::source::resolve_path_list(dict, group_list);
                });
        }

        if (!own_list && !numeric_group) build_want();

        if (!numeric_group && (!gpp || gpp->empty())) {
            invalid_batch = true;
            g_err = "unresolvable list(batch " + attr + ")";
            owned_group.reset();
            continue;
        }
        const size_t group_path_count = numeric_group ? numeric_rows.size() : gpp->size();
        if (!g.is_delete) {
            const uint32_t logical_count = g.prims.count;
            const bool has_index_map = g.data.index_map != nullptr;
            const bool has_mask = g.data.mask != nullptr;
            bool group_valid = logical_count > 0 && g.data.tensor_count > 0 && g.data.tensors;
            if (has_index_map && has_mask) group_valid = false;
            if ((has_index_map || has_mask) && g.data.count != logical_count) group_valid = false;
            if (!has_index_map && !has_mask && g.data.count != 0 &&
                g.data.count != logical_count)
                group_valid = false;
            if (g.data.cuda_sync.stream || g.data.cuda_sync.wait_event) group_valid = false;

            // Public array groups contain one tensor per row; fixed groups
            // contain one stacked tensor. Do not infer alternate transports.
            const size_t data_rows = g.data.count ? (size_t)g.data.count
                                                  : (size_t)logical_count;
            const bool is_per_row =
                group_valid && g.is_array && g.data.tensor_count == data_rows;

            size_t value_elements = 0, value_element_bytes = 0, value_total = 0;
            size_t value_rows = 0, value_row_bytes = 0;
            const uint8_t* values = nullptr;
            if (group_valid && !g.is_array) {
                /* The leading extent counts transported PHYSICAL rows, not
                 * logical prim selections. Sparse/gather groups can expose a
                 * larger storage bucket; duplicates can select one row twice.
                 * Keep trailing component dimensions and
                 * reject missing row shape or multiple tensors. */
                const DLTensor& tv = g.data.tensors[0];
                group_valid = g.data.tensor_count == 1 && batch_tensor_host_accessible(tv) &&
                              batch_tensor_extent(tv, value_elements, value_element_bytes,
                                                  value_total) && tv.ndim > 0;
                if (group_valid) {
                    value_rows = static_cast<size_t>(tv.shape[0]);
                    value_row_bytes = value_rows ? value_total / value_rows : 0;
                    values = tv.data
                        ? (const uint8_t*)tv.data + (size_t)tv.byte_offset : nullptr;
                }
            } else if (group_valid && !is_per_row) {
                /* is_array without a per-row tensor set —
                 * malformed under every known producer. */
                group_valid = false;
            }

            for (uint32_t logical = 0; group_valid && logical < logical_count; ++logical) {
                const uint64_t prim_row = g.prims.index_map
                    ? (uint64_t)g.prims.index_map[logical]
                    : (uint64_t)g.prims.offset + logical;
                if (prim_row >= group_path_count) { group_valid = false; break; }
                if (!batch_mask_test(g.data.mask, logical)) continue;

                const uint32_t data_slot = g.data.index_map
                    ? g.data.index_map[logical] : logical;
                /* Fast path: the group came back on OUR list, so gp == paths and
                 * the group's prim row is already the output row — no string
                 * hash, no map. */
                size_t out_row;
                const std::vector<size_t>* duplicate_rows = nullptr;
                if (own_list) {
                    out_row = (size_t)prim_row;
                } else if (numeric_group) {
                    duplicate_rows = numeric_rows[(size_t)prim_row];
                    out_row = duplicate_rows->front();
                } else {
                    const auto wanted = want.find((*gpp)[(size_t)prim_row]);
                    if (wanted == want.end()) continue;
                    duplicate_rows = &wanted->second;
                    out_row = duplicate_rows->front();
                }
                if (duplicate_rows) {
                    if (std::all_of(duplicate_rows->begin(), duplicate_rows->end(),
                                    [&](size_t target) { return assigned[target] != 0; }))
                        continue;
                } else if (assigned[out_row]) {
                    continue;
                }

                const uint8_t* row_begin = nullptr;
                size_t row_bytes = 0;
                if (g.is_array) {
                    if (data_slot >= g.data.tensor_count) { group_valid = false; break; }
                    const DLTensor& row_tensor = g.data.tensors[data_slot];
                    size_t row_elements = 0, row_element_bytes = 0;
                    group_valid = batch_tensor_host_accessible(row_tensor) &&
                                  batch_tensor_extent(row_tensor, row_elements,
                                                      row_element_bytes, row_bytes);
                    if (!group_valid) break;
                    row_begin = row_tensor.data
                        ? (const uint8_t*)row_tensor.data + (size_t)row_tensor.byte_offset
                        : nullptr;
                } else {
                    if (data_slot >= value_rows) { group_valid = false; break; }
                    row_begin = values
                        ? values + (size_t)data_slot * value_row_bytes : nullptr;
                    row_bytes = value_row_bytes;
                }

                const auto assign_row = [&](size_t target) {
                    if (assigned[target]) return;
                    if (row_bytes != 0) {
                        out[target].assign(row_begin, row_begin + row_bytes);

                    }
                    if (semantics_out)
                        (*semantics_out)[target] = (uint8_t)g.semantic;
                    if(types_out) (*types_out)[target]=g.data.tensors[0].dtype;
                    assigned[target] = 1;
                };
                if (duplicate_rows) {
                    for (size_t target : *duplicate_rows) assign_row(target);
                } else {
                    assign_row(out_row);
                }
            }

            if (!group_valid) {
                invalid_batch = true;
                g_err = "unsupported or malformed batch group(" + attr + ")";
            }
        }

        owned_group.reset();

    }

    if (invalid_batch) {
        out.assign(paths.size(), {});
        if (semantics_out)
            semantics_out->assign(paths.size(), (uint8_t)OVSTAGE_SEMANTIC_NONE);
        return false;
    }
    if (present_out) *present_out = std::move(assigned);
    return true;
}

void batch_prefetch_attributes(const ovr::source::SceneReadContext& read_context,
                               const std::vector<std::string>& paths,
                               const char* const* attrs, size_t attr_count){
    // A complete retained snapshot already answers exact point reads, including
    // absent columns. Building the wide row cache copies every requested value
    // and allocates coverage for columns that most consumers never touch.
    // Keep batch prefetch for live-source contexts, where point reads would
    // otherwise construct a runtime query for each attribute.
    if (read_context.hasSnapshot()) return;

    std::vector<std::string> unique_paths;
    unique_paths.reserve(paths.size());
    std::vector<size_t> unique_slots;
    unique_slots.reserve(paths.size());
    std::unordered_set<std::string> seen;
    seen.reserve(paths.size());
    for (const std::string& path : paths) {
        if (path.empty() || !seen.insert(path).second) continue;
        unique_paths.push_back(path);
        const auto entry = g_prim_index.try_emplace(path, g_prim_index.size()).first;
        unique_slots.push_back(entry->second);
    }
    if (unique_paths.empty()) return;

    for (auto& entry : g_batch) {
        entry.second.rows.resize(g_prim_index.size());
        entry.second.types.resize(g_prim_index.size());
        entry.second.covered.resize(g_prim_index.size(), 0);
        entry.second.present.resize(g_prim_index.size(), 0);
        entry.second.semantics.resize(g_prim_index.size(),
                                      (uint8_t)OVSTAGE_SEMANTIC_NONE);
    }

    BatchPathList query_path_list, backing_path_list;
    std::unordered_set<std::string> seen_attrs;
    seen_attrs.reserve(attr_count);
    for (size_t a = 0; a < attr_count; ++a) {
        if (!attrs[a] || !seen_attrs.insert(attrs[a]).second) continue;
        BatchColumn& dst = g_batch[attrs[a]];
        dst.rows.resize(g_prim_index.size());
        dst.types.resize(g_prim_index.size());
        dst.covered.resize(g_prim_index.size(), 0);
        dst.present.resize(g_prim_index.size(), 0);
        dst.semantics.resize(g_prim_index.size(), (uint8_t)OVSTAGE_SEMANTIC_NONE);

        std::vector<std::string> query_paths;
        std::vector<size_t> query_slots;
        query_paths.reserve(unique_paths.size());
        query_slots.reserve(unique_paths.size());
        for (size_t path_index = 0; path_index < unique_paths.size(); ++path_index) {
            const std::string& path = unique_paths[path_index];
            const size_t slot = unique_slots[path_index];
            if (dst.covered[slot]) continue;
            query_paths.push_back(path);
            query_slots.push_back(slot);
        }
        if (query_paths.empty()) continue;

        std::vector<std::vector<uint8_t>> rows;
        std::vector<uint8_t> semantics;
        std::vector<uint8_t> present;
        std::vector<DLDataType> types;
        if (!read_attr_batched(read_context, query_paths, attrs[a], rows,
                               &semantics, &present, &query_path_list, &types))
            continue;
        // Preserve any logical instance override. Only absent ordinary values
        // fall back to shared prototype rows; virtual world matrices are native.
        if (!ovr::source::NativeInstances::is_world_matrix(attrs[a])) {
            std::vector<std::string> backing_paths;
            std::vector<std::pair<size_t, size_t>> backing_slots;
            std::unordered_map<std::string, size_t> backing_indices;
            for (size_t row = 0; row < query_paths.size(); ++row) {
                const std::string backing = native_instances_for(read_context).backing_path(query_paths[row]);
                if (!present[row] && backing != query_paths[row]) {
                    auto entry = backing_indices.emplace(backing, backing_paths.size());
                    if (entry.second) backing_paths.push_back(backing);
                    backing_slots.emplace_back(row, entry.first->second);
                }
            }
            if (!backing_paths.empty()) {
                std::vector<std::vector<uint8_t>> backing_rows;
                std::vector<uint8_t> backing_semantics;
                std::vector<uint8_t> backing_present;
                std::vector<DLDataType> backing_types;
                if (!read_attr_batched(read_context, backing_paths, attrs[a],
                                       backing_rows, &backing_semantics,
                                       &backing_present, &backing_path_list, &backing_types)) continue;
                for (const auto& slot : backing_slots) {
                    rows[slot.first] = backing_rows[slot.second];
                    semantics[slot.first] = backing_semantics[slot.second];
                    present[slot.first] = backing_present[slot.second];
                    types[slot.first] = backing_types[slot.second];
                }
            }
        }
        for (size_t row = 0; row < query_slots.size(); ++row) {
            const size_t slot = query_slots[row];
            dst.rows[slot] = std::move(rows[row]);
            dst.covered[slot] = 1;
            dst.present[slot] = present[row];
            dst.semantics[slot] = semantics[row];
            dst.types[slot] = types[row];
        }
    }
}

bool read_scalar_any(const ovr::source::SceneReadContext& read_context,
                     const std::string& prim, const char* const* names, size_t count,
                     float* out){
    for (size_t i = 0; i < count; ++i) {
        const float v = read_scalar(read_context, prim, names[i],
                                    std::numeric_limits<float>::quiet_NaN());
        if (std::isfinite(v)) { *out = v; return true; }
    }
    return false;
}

void read_world_matrix(const ovr::source::SceneReadContext& read_context,
                       const std::string& path, double out16[16]){
    if (const auto* world = read_context.resolvedWorld(path)) {
        std::memcpy(out16, world->data(), sizeof(*world));
        return;
    }
    static const double I[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    AttributeValue b;
    if ((b.read(read_context, path, "omni:fabric:worldMatrix") ||
         b.read(read_context, path, "worldMatrix")) &&
        b.size() >= 16 * sizeof(double))
        std::memcpy(out16, b.data(), 16 * sizeof(double));
    else
        std::memcpy(out16, I, sizeof(I));
}

void read_inherited_world_matrix(const ovr::source::SceneReadContext& read_context,
                                 const std::string& path,
                                 double out16[16]){
    static const double I[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    AttributeValue bytes;
    std::string candidate = path;
    while (!candidate.empty() && candidate != "/") {
        if (const auto* world = read_context.resolvedWorld(candidate)) {
            std::memcpy(out16, world->data(), sizeof(*world));
            return;
        }
        if ((bytes.read(read_context, candidate, "omni:fabric:worldMatrix") ||
             bytes.read(read_context, candidate, "worldMatrix")) &&
            bytes.size() >= 16 * sizeof(double)) {
            std::memcpy(out16, bytes.data(), 16 * sizeof(double));
            return;
        }
        const size_t slash = candidate.rfind('/');
        candidate = (slash == std::string::npos || slash == 0)
                        ? "/" : candidate.substr(0, slash);
    }
    std::memcpy(out16, I, sizeof(I));
}

std::string decode_asset_resolved(ovstage_instance_t* stage,
                                  const std::vector<uint8_t>& b,
                                  ovstage_attribute_semantic_t semantic){
    if (b.empty()) return "";
    if (semantic == OVSTAGE_SEMANTIC_ASSET_PATH_ID) {
        if (b.size() != 2 * sizeof(uint64_t)) return "";
        uint64_t ids[2] = {0, 0};
        std::memcpy(ids, b.data(), sizeof(ids));
        const std::string resolved = resolve_token_id(stage, ids[1]);
        return !resolved.empty() ? resolved : resolve_token_id(stage, ids[0]);
    }
    const auto first_nul = std::find(b.begin(), b.end(), uint8_t{0});
    const std::string authored(b.begin(), first_nul);
    if (first_nul != b.end()) {
        const auto resolved_begin = std::next(first_nul);
        const auto second_nul = std::find(resolved_begin, b.end(), uint8_t{0});
        const std::string resolved(resolved_begin, second_nul);
        if (!resolved.empty()) return resolved;
    }
    return authored;
}

std::string resolve_token_id(ovstage_instance_t* stage, uint64_t v){
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(stage);
    if (!dict || v == 0) return "";
    ovx_string_t sv{};
    const ovx_token_t token{v};
    if (path_dictionary_get_strings_from_tokens(dict, &token, 1, &sv).status ==
            OVX_API_SUCCESS && sv.length)
        return std::string(sv.ptr, sv.length);
    return "";
}

std::string resolve_u64_id(ovstage_instance_t* stage, uint64_t v,
                                  uint64_t tok_pair){
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(stage);
    if (!dict || v == 0) return "";
    /* path id first (relationship/connection); fall back to token id. */
    const ovx_primpath_t path{v};
    const ovx_token_t pair{tok_pair};
    size_t cap = 64;
    while (cap <= (1u << 12)) {
        std::vector<ovx_token_t> buf(cap);
        ovx_token_t* per_path = nullptr;
        size_t per_path_n = 0, processed = 0;
        if (path_dictionary_get_tokens_from_paths(dict, &path, 1, buf.data(), cap,
                                                  &per_path, &per_path_n,
                                                  &processed).status ==
                OVX_API_SUCCESS &&
            processed >= 1) {
            std::string out;
            for (size_t i = 0; i < per_path_n; ++i) {
                ovx_string_t sv{};
                if (path_dictionary_get_strings_from_tokens(
                        dict, &per_path[i], 1, &sv).status != OVX_API_SUCCESS)
                    return "";
                out += '/';
                out.append(sv.ptr ? sv.ptr : "", sv.length);
            }
            if (tok_pair) {
                ovx_string_t tv{};
                if (path_dictionary_get_strings_from_tokens(
                        dict, &pair, 1, &tv).status == OVX_API_SUCCESS &&
                    tv.length)
                    out += "." + std::string(tv.ptr, tv.length);
            }
            return out;
        }
        if (processed == 0 && per_path_n == 0 && cap < (1u << 12)) { cap *= 2; continue; }
        break;
    }
    ovx_string_t sv{};
    const ovx_token_t token{v};
    if (path_dictionary_get_strings_from_tokens(dict, &token, 1, &sv).status ==
            OVX_API_SUCCESS && sv.length)
        return std::string(sv.ptr, sv.length);
    return "";
}

std::string try_decode_id_row(ovstage_instance_t* stage,
                                     const std::vector<uint8_t>& b){
    if (b.size() >= 16 && b.size() % 16 == 0) {
        uint64_t pathid = 0, tok = 0;
        std::memcpy(&pathid, b.data(), 8);
        std::memcpy(&tok, b.data() + 8, 8);
        const std::string s = resolve_u64_id(stage, pathid, tok);
        if (!s.empty()) return s;
    }
    if (b.size() >= 8 && b.size() % 8 == 0) {
        uint64_t v = 0;
        std::memcpy(&v, b.data(), 8);
        return resolve_u64_id(stage, v, 0);
    }
    return "";
}

std::string decode_str_attr_unmapped(ovstage_instance_t* stage,
                                     const std::string& prim, const std::string& attr,
                                     const std::vector<uint8_t>& b,
                                     ovstage_attribute_semantic_t semantic){
    if (b.empty()) return "";
    /* Semantic-driven decode: the store's column tag picks the handle space,
     * so a token/path id collision can never select the wrong dictionary. */
    if (semantic == OVSTAGE_SEMANTIC_TOKEN_ID) {
        if (b.size() < 8) return "";
        uint64_t v = 0;
        std::memcpy(&v, b.data(), 8);
        /* Token ids are interned eagerly at population; an unresolvable id is
         * a dead handle — treat as unauthored. NEVER fall back to the path
         * space: that is exactly the axis/orientation collision hazard. */
        return resolve_token_id(stage, v);
    }
    if (semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID ||
        semantic == OVSTAGE_SEMANTIC_CONNECTION_PATH_ID) {
        /* Path-first (bit-identical to the pre-semantic decode for these). */
        return try_decode_id_row(stage, b);
    }
    {
        /* Untagged (NONE) columns from foreign producers: fall back to the
         * dictionary-led decode. Token ids and path ids are separate handle
         * spaces in the same dictionary, both small counters — the ATTRIBUTE
         * must decide which space an 8-byte row belongs to. Known TOKEN-kind
         * attributes resolve as tokens; everything else (relationship/
         * connection targets) resolves path-first with a token fallback. */
        static const std::unordered_set<std::string> kTokenKindAttrs = {
            "usd-prim-type", "purpose", "visibility", "info:id", "inputs:sourceColorSpace",
            "info:mdl:sourceAsset:subIdentifier",
            "axis", "orientation"};
        if (kTokenKindAttrs.count(attr) && b.size() == 8) {
            uint64_t v = 0;
            std::memcpy(&v, b.data(), 8);
            const std::string tok = resolve_token_id(stage, v);
            if (!tok.empty()) return tok;
        }
        const std::string id = try_decode_id_row(stage, b);
        if (!id.empty()) return id;
    }
    if (std::getenv("OVGL_DEBUG_MAT"))
        /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
        std::fprintf(stderr, "[ovgl-mat] %s.%s -> %zu bytes, first='%c'(0x%02x)\n",
                     prim.c_str(), attr.c_str(), b.size(), (b[0] >= 32 ? (char)b[0] : '?'), b[0]);
    std::string s((const char*)b.data(), b.size());
    size_t nul = s.find('\0'); if (nul != std::string::npos) s.resize(nul);
    return s;
}

std::string read_str_attr_unmapped(const ovr::source::SceneReadContext& read_context,
                          const std::string& prim, const std::string& attr){
    std::vector<uint8_t> b;
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    if (!read_attr_host(read_context, prim, attr, b, &semantic)) return "";
    // The complete numeric owner already decoded physical prim names. Reuse
    // that identity for single-target relationships before instance remapping.
    // Connections, multi-target rows, and targets outside the snapshot retain
    // the ordinary semantic decoder and its existing fallback behavior.
    if (semantic == OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID && b.size() == sizeof(ovx_primpath_t)) {
        const auto* snapshot = read_context.numericSnapshot();
        if (snapshot && snapshot->complete()) {
            ovx_primpath_t target;
            std::memcpy(&target, b.data(), sizeof(target));
            if (const auto* name = snapshot->primName(target)) return *name;
        }
    }
    return decode_str_attr_unmapped(read_context.sourceStage(), prim, attr, b, semantic);
}

std::string read_str_attr(const ovr::source::SceneReadContext& read_context,
                          const std::string& prim, const std::string& attr){
    return native_instances_for(read_context).remap_target(
        prim, read_str_attr_unmapped(read_context, prim, attr));
}

bool included_purpose(const ovr::source::SceneReadContext& read_context,
                      const std::string& prim){
    std::string path = prim;
    for (;;) {
        const std::string purpose = read_str_attr(read_context, path, "purpose");
        if (purpose == "default" || purpose == "render")
            return true;
        if (purpose == "guide" || purpose == "proxy")
            return false;
        /* ovpopulation omits the unauthored schema fallback, so missing means
         * keep walking. An authored default is present above and terminates
         * inheritance, matching UsdGeomImageable::ComputePurpose(). */
        size_t slash = path.rfind('/');
        if (slash == std::string::npos || slash == 0)
            break;
        path.resize(slash);
    }
    /* Match the ovrtx/usdview default render-product policy:
     * includedPurposes = ["default", "render"]. Missing purpose inherits/defaults to
     * "default"; guide/proxy collision or proxy geometry is excluded. */
    return true;
}

bool included_visibility(const ovr::source::SceneReadContext& read_context,
                         const std::string& prim){
    std::string path = prim;
    for (;;) {
        /* USD visibility is inherited and has no descendant override for an
         * invisible ancestor. Missing/"inherited" therefore keeps walking. */
        if (read_str_attr(read_context, path, "visibility") == "invisible")
            return false;
        const size_t slash = path.rfind('/');
        if (slash == std::string::npos || slash == 0)
            break;
        path.resize(slash);
    }
    return true;
}

bool collect_schema(const ovr::source::SceneReadContext& read_context, const char* schema,
                    std::vector<std::pair<std::string,std::string>>& out,
                    std::unordered_set<std::string>& seen){
    std::vector<std::string> retained_paths;
    if (read_context.snapshotSchemaPaths(schema, retained_paths)) {
        for (auto& path : native_instances_for(read_context).expand(retained_paths))
            if (seen.insert(path).second) out.emplace_back(std::move(path), schema);
        return true;
    }
    auto* stage = read_context.sourceStage();
    const auto ord = read_context.readOrdinal();
    // Do not route this through to_ovx(const std::string&): converting the
    // const char* would create a temporary std::string and leave schema_val.ptr
    // dangling before ovstage_query consumes the predicate.
    ovx_string_t schema_val{};
    schema_val.ptr = schema;
    schema_val.length = std::strlen(schema);
    ovstage_predicate_t pred{};
    pred.attribute.string.ptr = "usd-prim-type";
    pred.attribute.string.length = std::strlen("usd-prim-type");
    pred.op = OVSTAGE_FILTER_OP_IN;
    pred.values = &schema_val;
    pred.value_count = 1;
    ovstage_filter_t filter{};
    filter.predicates = &pred;
    filter.count = 1;
    ovstage_query_handle_t qh = OVSTAGE_INVALID_QUERY_HANDLE;
    const auto qe = ovr::source::complete_operation(stage, ovstage_query(stage, &filter, nullptr, 0, &qh));
    if (qe != OVSTAGE_OK || qh == OVSTAGE_INVALID_QUERY_HANDLE) {
        if (qh != OVSTAGE_INVALID_QUERY_HANDLE) ovr::source::release_query(stage, qh);
        g_err = std::string("query(") + schema + ")"; return false;
    }
    ovstage_query_result_t qr{};
    auto fr = ovstage_fetch_query_result(stage, qh, OVSTAGE_TIMEOUT_INFINITE, &qr);
    if (fr != OVSTAGE_OK) { ovr::source::release_query(stage, qh); g_err = "fetch_query_result"; return false; }
    if (qr.total_prim_count == 0) {
        ovstage_release_query_result(stage, &qr);
        ovr::source::release_query(stage, qh);
        return true;
    }
    // Path discovery needs membership, not geometry/shader payloads. A provider
    // with a readable usd-path can satisfy it without materializing every
    // discovered value column. Require exact coverage of this same query;
    // providers with query-only or partial metadata retain the portable route.
    auto matched = ovr::source::resolve_metadata_paths(
        stage, qh, ord);
    size_t portable_count = 0;
    if (matched.resolve_ok && matched.paths.size() < qr.total_prim_count) {
        matched = ovr::source::resolve_query_paths(
            stage, qh, qr.attributes, qr.attribute_count, ord);
        portable_count = matched.paths.size();
    }
    if (!matched.resolve_ok || matched.paths.size() != qr.total_prim_count) {
        const size_t matched_count = qr.total_prim_count;
        ovstage_release_query_result(stage, &qr);
        ovr::source::release_query(stage, qh);
        g_err = std::string("incomplete query path enumeration(") + schema
            + ": resolved=" + std::to_string(matched.paths.size())
            + " portable=" + std::to_string(portable_count)
            + " matched=" + std::to_string(matched_count) + ")";
        return false;
    }
    /* Query-path enumeration deliberately preserves first-seen read-group
     * order, which is useful to data-plane callers but is not a stable draw
     * order: bucket topology changes when the same sealed scene is reached
     * through a cold replay versus a warm delta window.  A renderer must not
     * turn that storage history into different depth-tie pixels.  Preserve
     * the existing schema priority while making prims within each schema
     * follow USD namespace order. */
    matched.paths = native_instances_for(read_context).expand(matched.paths);
    for (auto& p : matched.paths)
        if (seen.insert(p).second) out.emplace_back(p, schema);
    ovstage_release_query_result(stage, &qr);
    ovr::source::release_query(stage, qh);
    return true;
}

} // namespace ovr::provider::collection
