// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Public query/read implementation. Group memory is copied before release.
#include "attribute_reader.h"
#include "path_id_block.h"
#include "path_name_reader.h"
#include "read_group_view.h"
#include "read_group_rows.h"
#include "read_group_payloads.h"
#include "read_content_payloads.h"
#include "snapshot_builder.h"
#include "scene_attributes.h"
#include "stage_api.h"
#include "preserved_history.h"
#include "public_stage_paths.h"
#include "core/wall_profile.h"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <cstdlib>
#include <unordered_map>

namespace ovr::source {
/* Resolve a group's prim paths BY INDEX, on demand.
 *
 * A read group carries the whole query's prim list -- 4,045 prims on the
 * 1,000-crate scene -- but its selection mask picks out only the rows that
 * actually hold values, and decode_read_group touches group_paths[] only for
 * those. Resolving the list eagerly therefore resolved 4,045 paths to use one:
 * MEASURED 8,094,045 path resolutions for 3,000 cells across 2,001 groups,
 * which at ~7 ns a lookup is the 56.8 ms that dominated the frame.
 *
 * Dense groups fetch bounded blocks of handles for both named reads and
 * numeric sinks. Sparse/indexed named groups retain single-ID reads; names
 * resolve lazily. Each ID block belongs to the current leased list. Named
 * entries come from the per-pull
 * ReadPathCache, so a path shared by several groups is still resolved once and
 * keeps the destination/retained pointers the decoder caches on it. */
class LazyReadGroupPaths {
public:
    LazyReadGroupPaths(path_dictionary_instance_t* dictionary, ovx_primpath_list_t list,
                       ReadPathCache* cache, PathNameReader& names, bool resolve_names, size_t rows)
        : dictionary_(dictionary), list_(list), cache_(cache), names_(names), resolve_names_(resolve_names) {
        if (!dictionary_ || !dictionary_->vtable || !cache_ ||
            list_ == OVX_INVALID_PRIMPATH_LIST)
            return;
        if (dictionary_->vtable->get_num_paths_from_path_list(
                dictionary_->context, list_, &count_).status != OVX_API_SUCCESS)
            count_ = 0;
        // Small/sparse groups keep single-ID reads: do not expand one selected
        // row into hundreds of public dictionary lookups on foreign layouts.
        path_ids_.reset(count_, rows >= 256 && rows >= count_ / 2);
    }
    bool empty() const { return count_ == 0; }
    size_t size() const { return count_; }
    //! Source identity only; no name resolution or cache entry.
    bool id(size_t index, ovx_primpath_t* out) const {
        if (index >= count_) return false;
        return path_ids_.get(index, out,
            [&](size_t begin, size_t count, ovx_primpath_t* ids) {
                size_t got = 0;
                return dictionary_->vtable->get_paths_from_path_list(
                    dictionary_->context, list_, begin, count, ids, &got).status == OVX_API_SUCCESS &&
                    got == count;
            });
    }
    //! Null when the index cannot be resolved; the decoder treats that as a
    //! malformed group rather than silently dropping the row.
    ReadPathEntry* operator[](size_t index) const {
        if (index >= count_) return nullptr;
        ovx_primpath_t handle{};
        if (!path_ids_.get(index, &handle,
                [&](size_t begin, size_t count, ovx_primpath_t* out) {
                    size_t got = 0;
                    return dictionary_->vtable->get_paths_from_path_list(
                        dictionary_->context, list_, begin, count, out, &got).status == OVX_API_SUCCESS &&
                        got == count;
                })) return nullptr;
        if (!resolve_names_) {
            numeric_entry_.source_id = handle;
            numeric_entry_.source_index = index;
            return &numeric_entry_;
        }
        auto found = cache_->find(handle);
        if (found == cache_->end()) {
            std::string path = names_.resolve(handle);
            if (path.empty()) return nullptr;
            found = cache_->emplace(handle, ReadPathEntry{ std::move(path) }).first;

        }
        found->second.source_id = handle;
        found->second.source_index = index;
        return &found->second;
    }

private:
    path_dictionary_instance_t* dictionary_ = nullptr;
    ovx_primpath_list_t list_{};
    ReadPathCache* cache_ = nullptr;
    PathNameReader& names_;
    size_t count_ = 0;
    bool resolve_names_ = true;
    mutable ReadPathEntry numeric_entry_;
    PathIdBlock path_ids_{0};
};

// Diagnostic row timings include clock overhead and are not throughput results.
// Separate public path resolution from owned snapshot insertion/copying so that
// the outer group decode timer does not misattribute consumer work to OVStage.
struct ReadDecodeCost {
    using Clock = std::chrono::steady_clock;
    double paths_ms = 0;
    double storage_ms = 0;
    size_t rows = 0;
    size_t bytes = 0;
    size_t shared_rows = 0;
    size_t shared_bytes = 0;
    static double elapsed(Clock::time_point start) {
        return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    }
};

// Attribute insertion can relocate a prim's contiguous column records. Keep
// stable prim owners and names until the complete read is ready to follow links.
using PendingConnections = std::vector<std::pair<PulledColumns*, std::string>>;

// Decode public OVStage row transports, retaining the highest ordinal per cell.
// Arrays use one tensor per row; fixed values use one stacked tensor.
// Other transport layouts are rejected.
template <class GroupPaths>
bool decode_read_group(ovstage_instance_t* src, const ReadColumn& g,
                       const std::string& attr_name,
                       const GroupPaths& group_paths,
                       PulledScene* scene,
                       ReadRowSink* sink = nullptr,
                       std::set<std::pair<std::string,std::string>>* ambiguous_cells = nullptr,
                       PendingConnections* connection_columns = nullptr,
                       ReadDecodeCost* cost = nullptr,
                       SnapshotBuilder* builder = nullptr,
                       const std::shared_ptr<ovr::ImmutableByteAllocator>& storage = {},
                       ReadContentPayloads<>* content_payloads = nullptr,
                       ReadPayload payload = ReadPayload::Values,
                       RangeRestampFilter* restamps = nullptr) {
    const uint32_t logical_count = g.prims.count;
    if (logical_count == 0) return true;
    struct SinkGroupScope {
        ReadRowSink* sink;
        explicit SinkGroupScope(ReadRowSink* value) : sink(value) { if (sink) sink->begin_group(); }
        ~SinkGroupScope() { if (sink) sink->end_group(); }
    } sink_group(sink);
    ReadGroupPayloads payloads;
    // Groups list prims in source order, which mostly follows path order.
    // Insert after the previous prim: a correct hint costs two comparisons
    // instead of a full descent over long shared path prefixes (the map
    // insertion was ~46% of incremental range decode on factory).
    PulledScene::iterator insert_hint = scene ? scene->end() : PulledScene::iterator{};

    // Copy accepted rows before releasing the native group.
    auto record = [&](uint32_t logical, const uint8_t* row, size_t nbytes, bool deleted) -> bool {
        const uint64_t prim_row = g.prims.index_map
                                      ? static_cast<uint64_t>(g.prims.index_map[logical])
                                      : static_cast<uint64_t>(g.prims.offset) + logical;
        if (prim_row >= group_paths.size()) {
            set_be_err("pull: group prim row out of range for " + attr_name);
            return false;
        }
        if (restamps && !sink) {
            if constexpr (requires { group_paths.id(size_t{}, static_cast<ovx_primpath_t*>(nullptr)); }) {
                ovx_primpath_t id = OVX_INVALID_PRIMPATH;
                if (!group_paths.id(static_cast<size_t>(prim_row), &id)) {
                    set_be_err("pull: unresolvable group prim identity for " + attr_name);
                    return false;
                }
                if (restamps->candidate(id, g, row, nbytes, deleted)) return true;
            }
        }
        const auto paths_started = cost ? ReadDecodeCost::Clock::now() : ReadDecodeCost::Clock::time_point{};
        ReadPathEntry* entry = group_paths[static_cast<size_t>(prim_row)];
        if (cost) cost->paths_ms += ReadDecodeCost::elapsed(paths_started);
        if (!entry) {
            set_be_err("pull: unresolvable group prim path for " + attr_name);
            return false;
        }
        ReadPathEntry& prim = *entry;
        if (restamps && !sink) restamps->decoded(prim.source_id);
        if (sink) {
            const auto storage_started = cost ? ReadDecodeCost::Clock::now() : ReadDecodeCost::Clock::time_point{};
            const bool accepted = sink->record(prim, g, row, nbytes, deleted);
            if (cost) {
                // Sink storage belongs to the consumer too. Count accepted
                // deliveries, not unique retained cells or physical bytes;
                // sharing and ordinal precedence may avoid an actual copy.
                cost->storage_ms += ReadDecodeCost::elapsed(storage_started);
                if (accepted) { ++cost->rows; cost->bytes += nbytes; }
            }
            if (!accepted) set_be_err("pull: transform row refused; current-source rebuild required");
            return accepted;
        }
        const auto storage_started = cost ? ReadDecodeCost::Clock::now() : ReadDecodeCost::Clock::time_point{};
        if (!prim.destination) {
            const auto inserted = scene->try_emplace(insert_hint, prim.path);
            prim.destination = &inserted->second;
            insert_hint = std::next(inserted);
        }
        PulledColumn staged;
        PulledColumn& col = builder ? staged : (*prim.destination)[attr_name];
        // Point reads may surface one group per ordinal; keep the newest.
        if (col.recorded && col.ordinal > g.ordinal) return true;
        // Delete-and-recreate at one ordinal can expose both an old column's
        // tombstone and its replacement. Group order is not their precedence.
        if (ambiguous_cells && col.recorded && col.ordinal==g.ordinal)
            ambiguous_cells->emplace(prim.path,attr_name);
        col.recorded = true;
        col.ordinal = g.ordinal;
        col.deleted = deleted;
        col.dtype = deleted ? DLDataType{} : g.data.tensors ? g.data.tensors[0].dtype : DLDataType{};
        col.semantic = g.semantic;
        col.is_array = g.is_array;
        const size_t logical_bytes = nbytes;
        // Only connection IDs are needed to complete membership discovery.
        // Keep row metadata and ordinal precedence without copying payloads.
        if (payload == ReadPayload::Membership &&
            col.semantic != OVSTAGE_SEMANTIC_CONNECTION_PATH_ID) nbytes = 0;
        // Only raw pose properties currently feed direct GPU table copies.
        // Keep unrelated long-lived geometry out of the bounded upload pool.
        // This is an allocation choice, never a source-validity certificate.
        const bool pose_storage = !deleted && col.is_array && nbytes >= 256 &&
            col.dtype.code == kDLFloat &&
            (((attr_name == "positions" || attr_name == "scales") &&
              col.dtype.bits == 32 && col.dtype.lanes == 3) ||
             ((attr_name == "orientations" || attr_name == "orientationsf") &&
              (col.dtype.bits == 16 || col.dtype.bits == 32) && col.dtype.lanes == 4));
        const auto copy_owned = [&] {
            auto owned = storage && pose_storage ? storage->copy({row, nbytes}) : ovr::ImmutableBytes{};
            if (owned) {
                if (owned.size() != nbytes) {
                    set_be_err("pull: owned storage has wrong size for " + attr_name);
                    return false;
                }
                col.bytes.assign(std::move(owned));
            } else if (nbytes) col.bytes.assign(row, row + nbytes);
            else col.bytes.clear();
            return true;
        };
        const auto copy_payload = [&] {
            // Full-read geometry/material arrays may repeat in independent
            // groups. Keep pose allocations on their normal upload-storage path
            // and never hash changing arrays in incremental range reads.
            if (content_payloads && !deleted && col.is_array && !pose_storage && nbytes >= 256)
                return content_payloads->assign(col.bytes, row, nbytes, copy_owned);
            return copy_owned();
        };
        // Preserve public buffer sharing within this leased group, without
        // hashing geometry contents or borrowing any bytes past group release.
        // Small/scalar writes keep their reusable private-vector allocation.
        if (!deleted && col.is_array && nbytes >= 256 && logical_count > 1) {
            bool reused = false;
            if (!payloads.assign(col.bytes, row, nbytes, copy_payload, reused)) return false;
            if (cost && reused) { ++cost->shared_rows; cost->shared_bytes += nbytes; }
        } else if (!copy_payload()) return false;
        // Large array values outlive this group in both the delta and retained
        // snapshot. Share their immutable allocation; small values keep the
        // inline/private storage behavior. This policy is attribute-agnostic.
        if (col.is_array && nbytes >= 256) col.bytes.freeze();
        if (connection_columns && !deleted &&
            col.semantic == OVSTAGE_SEMANTIC_CONNECTION_PATH_ID &&
            col.dtype.code == kDLUInt && col.dtype.bits == 64 &&
            col.dtype.lanes == 2 && col.bytes.size() % 16 == 0)
            connection_columns->emplace_back(prim.destination, attr_name);
        if (builder) {
            if (prim.snapshot_prim == std::numeric_limits<size_t>::max())
                prim.snapshot_prim = builder->bind(*prim.destination);
            builder->append(prim.snapshot_prim, attr_name, std::move(staged));
        }
        if (cost) {
            cost->storage_ms += ReadDecodeCost::elapsed(storage_started);
            ++cost->rows;
            cost->bytes += logical_bytes;
        }
        return true;
    };

    (void)src;
    return visit_read_group_rows(g, record, [&](std::string_view message) {
        set_be_err("pull: " + std::string(message) + " for " + attr_name);
        return false;
    });
}
// OVStage queries use current structural membership and recorded keys are
// latest-only, not immutable history. Synthesized native-proxy world matrices
// additionally need a current-value read; they need not appear in this window.
// Current broad reads in this runtime can omit a connection-typed input when
// another prim authors a numeric value under the same attribute name. Complete
// only missing input targets, using public point queries. Existing targets need
// no reads; pure shader outputs remain the material interpreter's responsibility.
bool complete_input_targets(ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
                            path_dictionary_instance_t* dictionary, PulledScene* scene,
                            PendingConnections connections, ReadPayload payload) {
    const auto append=[&](PulledColumns& columns, const std::string& name, const PulledColumn& column) {
        if (!column.deleted && column.semantic==OVSTAGE_SEMANTIC_CONNECTION_PATH_ID &&
            column.dtype.code==kDLUInt && column.dtype.bits==64 && column.dtype.lanes==2 &&
            column.bytes.size()%16==0)
            connections.emplace_back(&columns, name);
    };
    std::set<std::pair<ovx_primpath_t,ovx_token_t>> visited;
    for (size_t index=0;index<connections.size();++index) {
        const auto found_source = connections[index].first->find(connections[index].second);
        if (found_source == connections[index].first->end()) continue;
        const PulledColumn& source = found_source->second;
        // A later group may have replaced this column with a non-connection.
        if (source.deleted || source.semantic != OVSTAGE_SEMANTIC_CONNECTION_PATH_ID ||
            source.dtype.code != kDLUInt || source.dtype.bits != 64 ||
            source.dtype.lanes != 2 || source.bytes.size() % 16 != 0) continue;
        // A missing target may belong to this same prim. Own this row while
        // completing targets so those insertions cannot invalidate its storage.
        const auto bytes=source.bytes;
        for (size_t offset=0;offset<bytes.size();offset+=16) {
            const ovx_primpath_t path_id{load_u64_at(bytes.data()+offset)};
            const ovx_token_t token{load_u64_at(bytes.data()+offset+8)};
            std::string path,attribute;
            if (!dict_path_string(dictionary,path_id,&path) ||
                !dict_token_string(dictionary,token,&attribute)) continue;
            if (attribute.rfind("inputs:",0)!=0) continue;
            const auto prim=scene->find(path);
            if (prim!=scene->end() && prim->second.count(attribute)) continue;
            if (!visited.emplace(path_id,token).second) continue;
            ovx_primpath_list_t list=OVX_INVALID_PRIMPATH_LIST;
            if (path_dictionary_create_path_list_from_paths(dictionary,&path_id,1,&list).status!=OVX_API_SUCCESS)
                return false;
            PullQuery query;
            bool ok=ovstage_query_from_path_list(stage,list,&query.query)==OVSTAGE_OK &&
                query.query!=OVSTAGE_INVALID_QUERY_HANDLE;
            PulledScene point;
            if (ok) {
                query.owner=stage;query.prim_count=1;
                std::set<std::string> names{attribute};
                ok=pull_scene(stage,ordinal,&point,nullptr,&names,true,&query,nullptr,false,nullptr,false,false,nullptr,{},payload);
            }
            if (query.query!=OVSTAGE_INVALID_QUERY_HANDLE &&
                !clear_pull_query(&query,"material input query release")) ok=false;
            if (path_dictionary_release_path_list_reference(dictionary,list).status!=OVX_API_SUCCESS)
                ok=false;
            if (!ok) return false;
            const auto found=point.find(path);
            if (found==point.end()) continue;
            const auto value=found->second.find(attribute);
            if (value==found->second.end()) continue;
            auto& columns=(*scene)[path];
            auto& stored=columns[attribute];
            stored=std::move(value->second);
            append(columns,attribute,stored);
        }
    }
    return true;
}

bool pull_scene(ovstage_instance_t* ext, ovstage_ordinal_t ordinal, PulledScene* out,
                const ovstage_ordinal_t* start_ordinal,
                std::set<std::string>* attribute_universe,
                bool cached_attributes_only,
                PullQuery* query_cache,
                ReadRowSink* sink, bool include_reserved,
                bool (*accept_attribute)(std::string_view), bool complete_material_inputs,
                bool defer_authored_xforms, SourcePathIds* source_path_ids,
                std::shared_ptr<ovr::ImmutableByteAllocator> storage, ReadPayload payload,
                DeferredTransformRead* deferred, const KnownReadPaths* known_paths,
                RangeRestampFilter* restamps) {
    ovr::detail::WallProfile wall(start_ordinal ? "source-range" : "source-latest", ordinal);
    if (restamps && (!start_ordinal || sink)) restamps = nullptr; // ordinary range reads only
    if (restamps) restamps->reset();
    ReadContentPayloads<> content_payloads;
    out->clear();
    if (source_path_ids) *source_path_ids = {};
    if (deferred) *deferred = {};
    ReadPathCache path_cache;
    if (known_paths) {
        if (known_paths->owner != ext || known_paths->ids.size() != known_paths->names.size() ||
            start_ordinal || sink) {
            set_be_err("pull: known paths require a matching latest-value read");
            return false;
        }
        path_cache.reserve(known_paths->ids.size());
        for (size_t i = 0; i < known_paths->ids.size(); ++i) {
            const auto id = known_paths->ids[i];
            const auto& name = known_paths->names[i];
            if (id == OVX_INVALID_PRIMPATH || name.empty()) {
                set_be_err("pull: invalid known path identity");
                return false;
            }
            const auto [entry, added] = path_cache.try_emplace(id, ReadPathEntry{name});
            if (!added && entry->second.path != name) {
                set_be_err("pull: conflicting known path names");
                return false;
            }
        }
    }
    DeferredTransformRead deferred_result;
    if (deferred) {
        *deferred = {};
        if (!defer_authored_xforms) {
            set_be_err("pull: deferred read evidence requires transform deferral");
            return false;
        }
    }
    if (payload == ReadPayload::Membership && (start_ordinal || sink || defer_authored_xforms)) {
        set_be_err("pull: membership requires a latest named read without transform deferral");
        return false;
    }
    if (defer_authored_xforms && (start_ordinal || query_cache || !attribute_universe)) {
        set_be_err("pull: deferred authored transforms require a full snapshot");
        return false;
    }
    path_dictionary_instance_t* ext_dict = ovstage_get_path_dictionary(ext);
    if (!ext_dict) {
        set_be_err("pull: attached stage has no path dictionary");
        return false;
    }

    // Match-all query (empty filter), discovering every stored attribute.
    // A cache pinned to the current structure generation (see PullQuery) can
    // supply the handle instead: the match set is identical, so re-running the
    // query would only re-derive it at O(total prims) on a frame whose whole
    // point is to read a handful of changed rows.
    std::vector<ovx_token_t> attrs;
    size_t total_prims = 0;
    ovstage_query_handle_t qh = OVSTAGE_INVALID_QUERY_HANDLE;
    bool owns_query = true;
    if (query_cache && query_cache->owner == ext &&
        query_cache->query != OVSTAGE_INVALID_QUERY_HANDLE) {
        qh = query_cache->query;
        owns_query = false;
        // prim_count is pinned by the same generation as the handle, so the
        // result fetch -- the other O(total prims) half -- is skipped too.
        // Reuse is only ever selected on the cached-attributes delta path,
        // where the discovered attribute list is dropped for the universe
        // below regardless.
        total_prims = query_cache->prim_count;
    } else {
        ovstage_filter_t filter{};
        filter.predicates = nullptr;
        filter.count = 0;
        ovstage_enqueue_result_t qe = ovstage_query(ext, &filter, nullptr, 0, &qh);
        if (qe.status != OVSTAGE_OK || qh == OVSTAGE_INVALID_QUERY_HANDLE) {
            (void)complete_operation(ext, qe);
            set_be_err("pull: match-all query enqueue failed on the attached stage");
            return false;
        }
        ovstage_query_result_t qres{};
        const ovstage_api_status_t fq = ovstage_fetch_query_result(ext, qh, OVSTAGE_TIMEOUT_INFINITE, &qres);
        if (!inst_complete(ext, qe, "pull query")) {
            (void)ovr::source::release_query(ext, qh);
            return false;
        }
        if (fq != OVSTAGE_OK) {
            set_be_err("pull: fetch_query_result failed on the attached stage");
            (void)ovr::source::release_query(ext, qh);
            return false;
        }
        attrs.assign(qres.attributes, qres.attributes + qres.attribute_count);
        total_prims = qres.total_prim_count;
        (void)ovstage_release_query_result(ext, &qres);
        if (query_cache) {
            // Hand ownership to the cache; the caller releases it when the
            // structure generation moves.
            query_cache->owner = ext;
            query_cache->query = qh;
            query_cache->prim_count = total_prims;
            owns_query = false;
        }
    }

    bool requested_attributes_valid = true;
    // Official RuntimeStage discovery can report the registered attribute
    // universe (hundreds of names), not just columns present on this stage.
    // After the first full pull, range reads therefore use only attributes
    // that actually emitted a group. Structural-generation changes force a
    // new full pull before this mode is selected, so newly-added columns are
    // discovered there. Retaining prior live names also lets a range read see
    // the tombstone that deletes the final row of an attribute.
    const bool bind_attributes = query_cache && attribute_universe &&
        cached_attributes_only && !attribute_universe->empty() && !accept_attribute;
    if (bind_attributes) {
        requested_attributes_valid = query_cache->attributes.bind(
            ext_dict, *attribute_universe, include_reserved);
    } else if (attribute_universe) {
        if (cached_attributes_only && !attribute_universe->empty())
            attrs.clear();
        for (const std::string& name : *attribute_universe) {
            ovx_string_t value{name.c_str(), name.size()};
            ovx_token_t token = OVX_INVALID_TOKEN;
            const auto created = path_dictionary_create_tokens_from_strings(ext_dict, &value, 1, &token);
            if (created.status != OVX_API_SUCCESS || token == OVX_INVALID_TOKEN) {
                requested_attributes_valid = false;
            } else if (std::find(attrs.begin(), attrs.end(), token) == attrs.end())
                attrs.push_back(token);
        }
    }

    /* Official discovery hides the reserved metadata columns (query-read
     * port, F-QR-2) but they remain explicitly readable — and the mirror
     * NEEDS them: usd-prim-type drives typed-prim handling (RenderProduct/
     * Camera derivation) and usd-schemas the applied-API decisions. Request
     * them by name on top of the discovered set. */
    if (!bind_attributes && include_reserved) for (const char* reserved : {"usd-prim-type", "usd-schemas"}) {
        ovx_string_t rn{reserved, std::strlen(reserved)};
        ovx_token_t rt = OVX_INVALID_TOKEN;
        const auto created = path_dictionary_create_tokens_from_strings(ext_dict, &rn, 1, &rt);
        if (created.status != OVX_API_SUCCESS || rt == OVX_INVALID_TOKEN) {
            requested_attributes_valid = false;
        } else if (std::find(attrs.begin(), attrs.end(), rt) == attrs.end())
            attrs.push_back(rt);
    }

    std::set<std::string> deferred_xforms;
    if (accept_attribute || defer_authored_xforms) {
        attrs.erase(std::remove_if(attrs.begin(), attrs.end(), [&](ovx_token_t token) {
            std::string name;
            if (!dict_token_string(ext_dict, token, &name)) {
                requested_attributes_valid = false;
                return false;
            }
            if (accept_attribute && !accept_attribute(name)) return true;
            if (defer_authored_xforms && authoredXformAttribute(name)) {
                deferred_xforms.insert(std::move(name));
                return true;
            }
            return false;
        }), attrs.end());
    }

    if (!requested_attributes_valid) {
        if (owns_query)
            (void)inst_complete(ext, ovstage_release_query(ext, qh), "strict attribute query release");
        set_be_err("pull: attribute token creation failed");
        return false;
    }

    // Borrow the retained request vector. Discovery/filtering reads keep their
    // ordinary per-read vector and cannot reuse a previous attribute set.
    const auto& requested = bind_attributes ? query_cache->attributes.tokens() : attrs;

    bool ok = true;
    // Prim owners stay stable across later inserts and the authored-xform
    // fallback merge. Retain connection names instead of movable column
    // addresses, avoiding another full scan after ingestion.
    PendingConnections connection_columns;
    const char* group_setting = std::getenv("OVR_PROFILE_SOURCE_GROUPS");
    const bool profile_groups = group_setting && std::strcmp(group_setting, "1") == 0;
    using GroupClock = std::chrono::steady_clock;
    struct GroupCost {
        double decode_ms{}, release_ms{};
        size_t groups{}, new_paths{};
        // Observed arrival order, not a completeness guarantee. Optional or
        // replaced values still require the enclosing read to establish coverage.
        size_t first_group{}, last_group{}, runs{};
        double first_ms{}, last_ms{};
        ReadDecodeCost rows;
    };
    std::unordered_map<std::string, GroupCost> group_costs;
    double fetch_ms = 0;
    double decode_ms = 0;
    double release_ms = 0;
    size_t group_count = 0;
    PathNameReader path_names(ext_dict);
    const auto elapsed_ms = [](auto first, auto last) {
        return std::chrono::duration<double, std::milli>(last - first).count();
    };
    wall.mark("setup");
    if (wall.enabled())
        std::fprintf(stderr, "OVRREAD id=%llu range=%u prims=%zu attributes=%zu sink=%u\n",
            static_cast<unsigned long long>(ordinal), unsigned(start_ordinal != nullptr),
            total_prims, requested.size(), unsigned(sink != nullptr));
    if (total_prims > 0 && !requested.empty()) {
        ovstage_ordinal_range_t range{};
        range.has_start_ordinal = start_ordinal != nullptr;
        range.start_ordinal = start_ordinal ? *start_ordinal : 0;
        range.end_ordinal = ordinal;
        std::set<std::pair<std::string,std::string>> ambiguous_cells;
        // The dictionary and owned path/name caches belong to the whole pull.
        std::unordered_map<ovx_token_t, std::string> attribute_names;
        SnapshotBuilder snapshot_builder;
        auto* builder = !start_ordinal && !sink ? &snapshot_builder : nullptr;
        {

            ovstage_read_handle_t rh = OVSTAGE_INVALID_READ_HANDLE;

            ovstage_enqueue_result_t re =
                ovstage_read_attributes(ext, qh, requested.data(), requested.size(), range, &rh);
            wall.mark("enqueue");

            if (re.status != OVSTAGE_OK || rh == OVSTAGE_INVALID_READ_HANDLE) {
                (void)complete_operation(ext, re);
                set_be_err("pull: read_attributes enqueue failed on the attached stage");
                ok = false;
            } else {
                const auto drain_started = profile_groups ? GroupClock::now() : GroupClock::time_point{};
                ovx_token_t previous_attribute = OVX_INVALID_TOKEN;
                for (;;) {
                    ovstage_read_group_t native_group{};

                    const auto fetch_started = profile_groups ? GroupClock::now() : GroupClock::time_point{};
                    const ovstage_api_status_t fr =
                        fetch_read_group(ext, rh, OVSTAGE_TIMEOUT_INFINITE, &native_group);
                    if (profile_groups) fetch_ms += elapsed_ms(fetch_started, GroupClock::now());

                    if (fr == OVSTAGE_ERROR_END_OF_ITERATION) break;
                    if (fr != OVSTAGE_OK) {
                        set_be_err("pull: fetch_read_next failed on the attached stage");
                        ok = false;
                        break;
                    }
                    if (profile_groups) ++group_count;

                    const std::string* attr_name = nullptr;
                    // Each column is one attribute over the group's shared prims.
                    for (size_t column = 0; ok && column < native_group.column_count; ++column) {
                        const ReadColumn g = read_column(native_group, column);
                        attr_name = nullptr;
                        const bool resolve_names = !sink || sink->needs_path_names();
                        // Foreign masked/indexed layouts can touch just one row or
                        // visit rows in arbitrary order. Do not amplify those named
                        // lookups into blocks; numeric sinks keep their existing policy.
                        const size_t dense_rows = resolve_names &&
                            (g.prims.index_map || g.data.index_map || g.data.mask)
                            ? 0 : g.prims.count;
                        const LazyReadGroupPaths group_paths(
                            ext_dict, g.prims.list, &path_cache, path_names, resolve_names, dense_rows);
                        if (!group_paths.empty()) {
                            auto found = attribute_names.find(g.attribute);
                            if (found == attribute_names.end()) {
                                std::string name;
                                if (dict_token_string(ext_dict, g.attribute, &name))
                                    found = attribute_names.emplace(g.attribute, std::move(name)).first;
                            }
                            if (found != attribute_names.end()) attr_name = &found->second;
                        }
                        if (group_paths.empty() || !attr_name) {
                            set_be_err("pull: unresolvable group list or attribute token");
                            ok = false;
                        } else {

                            const auto decode_started = profile_groups ? GroupClock::now() : GroupClock::time_point{};
                            const size_t prior_paths = profile_groups ? path_cache.size() : 0;
                            auto* cost = profile_groups ? &group_costs[*attr_name] : nullptr;
                            if (cost) {
                                const double arrival_ms = elapsed_ms(drain_started, decode_started);
                                if (!cost->groups) {
                                    cost->first_group = group_count;
                                    cost->first_ms = arrival_ms;
                                }
                                cost->last_group = group_count;
                                cost->last_ms = arrival_ms;
                                if (previous_attribute != g.attribute) ++cost->runs;
                                previous_attribute = g.attribute;
                            }
                            const ReadGroupView view(g);
                            if (!view.valid()) set_be_err("pull: invalid component tensor layout for " + *attr_name);
                            const bool decoded = view.valid() && decode_read_group(ext, view.get(), *attr_name, group_paths,
                                                                   out, sink,
                                                                   start_ordinal && !sink ? &ambiguous_cells : nullptr,
                                                                   complete_material_inputs && !start_ordinal && !sink
                                                                       ? &connection_columns : nullptr,
                                                                   cost ? &cost->rows : nullptr, builder, storage,
                                                                   !start_ordinal && !sink ? &content_payloads : nullptr, payload,
                                                                   restamps);
                            if (profile_groups) {
                                const double ms = elapsed_ms(decode_started, GroupClock::now());
                                cost->decode_ms += ms;
                                cost->new_paths += path_cache.size() - prior_paths;
                                ++cost->groups;
                                decode_ms += ms;
                            }

                            if (!decoded) ok = false;
                            else if (attribute_universe) attribute_universe->insert(*attr_name);
                        }
                    }

                    const auto release_started = profile_groups ? GroupClock::now() : GroupClock::time_point{};
                    const auto released = release_read_group(ext, &native_group);
                    if (profile_groups) {
                        const double ms = elapsed_ms(release_started, GroupClock::now());
                        release_ms += ms;
                        group_costs[attr_name ? *attr_name : "<unresolved>"].release_ms += ms;
                    }
                    if (released != OVSTAGE_OK) {
                        set_be_err("pull: group release failed");
                        ok = false;
                    }

                    if (!ok) break;
                }
                wall.mark("drain");
                if (profile_groups) {
                    ReadDecodeCost total;
                    size_t new_paths = 0;
                    for (const auto& [name, cost] : group_costs) {
                        total.paths_ms += cost.rows.paths_ms;
                        total.storage_ms += cost.rows.storage_ms;
                        total.rows += cost.rows.rows;
                        total.bytes += cost.rows.bytes;
                        total.shared_rows += cost.rows.shared_rows;
                        total.shared_bytes += cost.rows.shared_bytes;
                        new_paths += cost.new_paths;
                    }
                    std::vector<std::pair<std::string, GroupCost>> ranked(group_costs.begin(), group_costs.end());
                    std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
                        return a.second.first_group < b.second.first_group;
                    });
                    for (const auto& [name, cost] : ranked) {
                        if (!cost.groups) continue;
                        std::fprintf(stderr,
                            "OVRREADARRIVAL id=%llu range=%u attr=%s first_group=%zu last_group=%zu runs=%zu first_ms=%.3f last_ms=%.3f\n",
                            static_cast<unsigned long long>(ordinal), unsigned(start_ordinal != nullptr), name.c_str(),
                            cost.first_group, cost.last_group, cost.runs, cost.first_ms, cost.last_ms);
                    }
                    std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
                        return a.second.decode_ms > b.second.decode_ms;
                    });
                    std::fprintf(stderr,
                        "OVRREADCOST id=%llu range=%u requested=%zu emitted=%zu groups=%zu fetch_ms=%.3f decode_ms=%.3f release_ms=%.3f paths_ms=%.3f storage_ms=%.3f rows=%zu bytes=%zu new_paths=%zu shared_rows=%zu shared_bytes=%zu\n",
                        static_cast<unsigned long long>(ordinal), unsigned(start_ordinal != nullptr),
                        requested.size(), ranked.size(), group_count, fetch_ms, decode_ms, release_ms,
                        total.paths_ms, total.storage_ms, total.rows, total.bytes, new_paths,
                        total.shared_rows, total.shared_bytes);
                    if (content_payloads.size()) std::fprintf(stderr,
                        "OVR read-content-sharing entries=%zu reused-rows=%zu reused-bytes=%zu\n",
                        content_payloads.size(), content_payloads.reusedRows, content_payloads.reusedBytes);
                    for (size_t i = 0; i < ranked.size(); ++i)
                        std::fprintf(stderr, "OVRREADCOST attr=%s groups=%zu decode_ms=%.3f release_ms=%.3f paths_ms=%.3f storage_ms=%.3f rows=%zu bytes=%zu new_paths=%zu\n",
                            ranked[i].first.c_str(), ranked[i].second.groups,
                            ranked[i].second.decode_ms, ranked[i].second.release_ms,
                            ranked[i].second.rows.paths_ms, ranked[i].second.rows.storage_ms,
                            ranked[i].second.rows.rows, ranked[i].second.rows.bytes, ranked[i].second.new_paths);
                    std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
                        return a.second.release_ms > b.second.release_ms;
                    });
                    for (size_t i = 0; i < std::min<size_t>(ranked.size(), 12); ++i)
                        std::fprintf(stderr, "OVRREADRELEASE attr=%s groups=%zu release_ms=%.3f\n",
                            ranked[i].first.c_str(), ranked[i].second.groups,
                            ranked[i].second.release_ms);
                }
                if (!inst_complete(ext, re, "pull read")) ok = false;
                if (!inst_complete(ext, ovstage_release_read(ext, rh), "pull read release")) ok = false;
                if (ok && restamps && !restamps->finish(ext_dict, out, &ambiguous_cells)) {
                    set_be_err("pull: restamp filter refused the range");
                    ok = false;
                }
                if (restamps) wall.mark("restamps");
                if (ok && builder) {
                    builder->finish();
                    wall.mark("assemble");
                }

                if (ok && !ambiguous_cells.empty()) {
                    // Re-read only ambiguous attribute names at the current
                    // endpoint. The temporary snapshot owns its values and
                    // replaces only the ambiguous cells; unchanged cells and
                    // ordinary movement add no queries or allocations here.
                    std::set<std::string> names;
                    for (const auto& cell:ambiguous_cells) names.insert(cell.second);
                    PulledScene current;
                    if (!pull_scene(ext,ordinal,&current,nullptr,&names,true,
                                    nullptr,nullptr,false,nullptr,true,false,nullptr,storage)) ok=false;
                    if (ok) for (const auto& cell:ambiguous_cells) {
                        auto& destination=out->at(cell.first).at(cell.second);
                        const auto prim=current.find(cell.first);
                        if (prim!=current.end()) {
                            const auto value=prim->second.find(cell.second);
                            if (value!=prim->second.end()) {
                                destination=std::move(value->second);
                                continue;
                            }
                        }
                        // No current value means the delete was final.
                        destination.bytes.clear();
                        destination.dtype={};
                        destination.deleted=true;
                    }
                }

            }

        }
    }

    if (ok && defer_authored_xforms && !deferred_xforms.empty()) {
        // The official runtime can publish resolved local/world matrices for
        // most authored xform stacks. Avoid asking it to materialize thousands
        // of redundant xformOp groups. A prim without two valid canonical
        // matrices still needs its original operators for mirror composition.
        std::vector<ovx_primpath_t> fallback_paths;
        fallback_paths.reserve(path_cache.size());
        // The main read already resolved each path's dictionary ID. Retain
        // those IDs rather than converting thousands of strings back into
        // path IDs while constructing the small fallback query.
        std::vector<ovx_primpath_t> numeric_prims;
        if (sink) {
            sink->collected_prim_ids(numeric_prims);
            for (const auto path_id : numeric_prims) {
                if (sink->canonical_transforms(path_id)) {
                    sink->skipped_transforms(path_id);
                    if (deferred) {
                        std::string path;
                        if (!dict_path_string(ext_dict, path_id, &path)) { ok = false; break; }
                        deferred_result.skipped_prims.insert(std::move(path));
                    }
                } else fallback_paths.push_back(path_id);
            }
        }
        for (const auto& [path_id, entry] : path_cache) {
            if (!entry.destination) continue;
            const auto& columns = *entry.destination;
            const auto local = columns.find("omni:fabric:localMatrix");
            const auto world = columns.find("omni:fabric:worldMatrix");
            if (local == columns.end() || world == columns.end() ||
                !canonicalTransformColumn(local->second) || !canonicalTransformColumn(world->second))
                fallback_paths.push_back(path_id);
            else if (deferred) deferred_result.skipped_prims.insert(entry.path);
        }
        // An untyped prim containing only deferred operators emits no row in
        // the first read. Recover those members without reading geometry. A
        // provider lacking complete path metadata requires a whole-query
        // operator read; omission is not evidence that a prim has no operators.
        bool whole_query_fallback = false;
        if ((sink ? numeric_prims.size() : path_cache.size()) < total_prims) {
            const auto membership = resolve_metadata_paths(ext, qh, ordinal);
            if (!membership.resolve_ok) {
                set_be_err("pull: deferred transform membership read failed");
                ok = false;
            } else if (membership.paths.size() != total_prims) {
                whole_query_fallback = true;
            } else {
                std::vector<ovx_string_t> missing;
                for (const auto& path : membership.paths)
                    if (sink || !out->count(path)) missing.push_back({path.data(), path.size()});
                const size_t offset = fallback_paths.size();
                fallback_paths.resize(offset + missing.size());
                if (!missing.empty() && path_dictionary_create_paths_from_strings(
                        ext_dict, missing.data(), missing.size(), fallback_paths.data() + offset).status !=
                        OVX_API_SUCCESS) {
                    set_be_err("pull: deferred transform member IDs failed");
                    ok = false;
                }
                if (ok && sink) {
                    auto first = fallback_paths.begin() + offset;
                    fallback_paths.erase(std::remove_if(first, fallback_paths.end(),
                        [&](auto id) { return sink->contains_prim(id); }), fallback_paths.end());
                }
            }
        }
        if (ok && whole_query_fallback) {
            deferred_result.skipped_prims.clear();
            if (sink) sink->clear_skipped_transforms();
            PullQuery entire;
            entire.owner = ext; entire.query = qh; entire.prim_count = total_prims;
            PulledScene fallback;
            ok = pull_scene(ext, ordinal, &fallback, nullptr, &deferred_xforms,
                            true, &entire, sink, false, nullptr, false);
            if (ok) {
                out->merge(fallback);
                for (auto& [path, columns] : fallback) out->at(path).merge(columns);
            }
        }
        wall.mark("xform-scan");
        if (profile_groups)
            std::fprintf(stderr,
                "OVRREADXFORM deferred=%zu fallback-paths=%zu\n",
                deferred_xforms.size(), fallback_paths.size());
        if (ok && !whole_query_fallback && !fallback_paths.empty()) {
            ovx_primpath_list_t path_list = OVX_INVALID_PRIMPATH_LIST;
            if (path_dictionary_create_path_list_from_paths(
                    ext_dict, fallback_paths.data(), fallback_paths.size(),
                    &path_list).status != OVX_API_SUCCESS) {
                set_be_err("pull: deferred xform path list creation failed");
                ok = false;
            } else {
                wall.mark("xform-path-list");
                PullQuery query;
                query.owner = ext;
                query.prim_count = fallback_paths.size();
                ok = ovstage_query_from_path_list(ext, path_list, &query.query) == OVSTAGE_OK &&
                    query.query != OVSTAGE_INVALID_QUERY_HANDLE;
                if (!ok) set_be_err("pull: deferred xform query creation failed");
                wall.mark("xform-query");
                if (ok) {
                    PulledScene fallback;
                    ok = pull_scene(ext, ordinal, &fallback, nullptr, &deferred_xforms,
                                    true, &query, sink, false, nullptr, false);
                    wall.mark("xform-read");
                    if (ok) for (auto& [path, columns] : fallback) {
                        auto& destination = (*out)[path];
                        destination.merge(columns);
                    }
                }
                if (query.query != OVSTAGE_INVALID_QUERY_HANDLE &&
                    !clear_pull_query(&query, "deferred xform query release")) ok = false;
                if (path_dictionary_release_path_list_reference(ext_dict, path_list).status !=
                    OVX_API_SUCCESS) ok = false;
                wall.mark("xform-release");
            }
        }
        // Keep the original complete attribute universe for range reads. An
        // authored edit can still change a canonical prim or a fallback prim.
        attribute_universe->insert(deferred_xforms.begin(), deferred_xforms.end());
    }

    if (owns_query &&
        !inst_complete(ext, ovstage_release_query(ext, qh), "pull query release")) ok = false;

    if (profile_groups && ok && !start_ordinal && !sink) {
        size_t scale_prims = 0;
        size_t scale_with_canonical_matrices = 0;
        size_t xform_op_prims = 0;
        size_t xform_op_with_canonical_matrices = 0;
        std::vector<std::string> scale_without_canonical_matrices;
        for (const auto& [path, columns] : *out) {
            bool has_xform_op = false;
            for (const auto& [name, column] : columns) {
                if (!column.deleted &&
                    (name == "xformOpOrder" || name.rfind("xformOp:", 0) == 0)) {
                    has_xform_op = true;
                    break;
                }
            }
            const auto scale = columns.find("xformOp:scale");
            const bool has_scale = scale != columns.end() && !scale->second.deleted;
            if (!has_xform_op && !has_scale) continue;
            const auto local = columns.find("omni:fabric:localMatrix");
            const auto world = columns.find("omni:fabric:worldMatrix");
            const bool canonical = local != columns.end() && !local->second.deleted &&
                world != columns.end() && !world->second.deleted;
            xform_op_prims += has_xform_op;
            xform_op_with_canonical_matrices += has_xform_op && canonical;
            scale_prims += has_scale;
            scale_with_canonical_matrices += has_scale && canonical;
            if (has_scale && !canonical && scale_without_canonical_matrices.size() < 32)
                scale_without_canonical_matrices.push_back(path);
        }
        std::fprintf(stderr,
            "OVRREADXFORM id=%llu xform-op-prims=%zu canonical=%zu scale-prims=%zu canonical-scale=%zu\n",
            static_cast<unsigned long long>(ordinal), xform_op_prims,
            xform_op_with_canonical_matrices, scale_prims,
            scale_with_canonical_matrices);
        for (const auto& path : scale_without_canonical_matrices)
            std::fprintf(stderr, "OVRREADXFORM exception=%s\n", path.c_str());
    }

    if (ok && !start_ordinal && !sink && complete_material_inputs &&
        !complete_input_targets(ext,ordinal,ext_dict,out,std::move(connection_columns),payload)) {
        set_be_err("pull: material input completion failed");
        ok=false;
    }

    if (ok && deferred) *deferred = std::move(deferred_result);

    if (ok && source_path_ids) {
        source_path_ids->paths.reserve(path_cache.size());
        for (auto& [id, entry] : path_cache) {
            if (!id.raw_id || entry.path.empty()) continue;
            auto [found, inserted] = source_path_ids->paths.emplace(std::move(entry.path), id);
            if (!inserted && found->second != id) {
                // Ambiguous identities cannot accelerate a later named read.
                *source_path_ids = {};
                return ok;
            }
        }
        source_path_ids->owner = ext;
    }

    return ok;
}

// Release a pinned match-all handle. Call whenever the structure generation it
// was pinned to stops being current, or the stage it belongs to goes away.
bool clear_pull_query(PullQuery* cache, const char* operation) {
    if (!cache) return false;
    bool ok = true;
    if (cache->owner && cache->query != OVSTAGE_INVALID_QUERY_HANDLE)
        ok = inst_complete(cache->owner,
                           ovstage_release_query(cache->owner, cache->query),
                           operation);
    cache->owner = nullptr;
    cache->query = OVSTAGE_INVALID_QUERY_HANDLE;
    cache->prim_count = 0;
    cache->attributes.clear();
    return ok;
}

// Read a committed ordinal range through OVStage's documented query/read API.
// The cached attribute set comes from the preceding full pull, avoiding a read
// of every registered token while staying entirely on the public ABI.
bool pull_range(ovstage_instance_t* ext, ovstage_ordinal_t window_start,
                ovstage_ordinal_t end_ordinal, PulledScene* out,
                std::set<std::string>* attribute_universe,
                bool discover_attributes,
                PullQuery* query_cache,
                std::shared_ptr<ovr::ImmutableByteAllocator> storage,
                RangeRestampFilter* restamps) {
    if (!out) { set_be_err("Null range output"); return false; }
    // These columns are written directly through the public OVStage API and
    // can therefore first appear on an already-known prim without a USD
    // population re-anchor.  In particular, viewport navigation writes
    // omni:xform onto the existing Kit camera.  If they are absent from the
    // preceding full pull, a cache-only range read would silently classify
    // that committed camera ordinal as unchanged.
    if (attribute_universe) {
        for (const char* direct : {
                 "omni:xform", "omni:resetXformStack",
                 "focalLength", "horizontalAperture", "verticalAperture",
                 "horizontalApertureOffset", "verticalApertureOffset",
                 "clippingRange",
                 // Fallback appearance can be authored after attachment too.
                 "primvars:displayColor", "primvars:displayOpacity",
                 "primvars:displayOpacity:indices", "primvars:displayOpacity:interpolation"})
            attribute_universe->insert(direct);
    }
    // The pinned handle is only safe on the cached-attributes path: an
    // attribute-DISCOVERING read wants the query result this reuse skips.
    const bool okay = readPreservedHistory(ext, window_start, end_ordinal, [&] {
        return pull_scene(ext, end_ordinal, out, &window_start,
                          attribute_universe,
                          /*cached_attributes_only=*/!discover_attributes,
                          discover_attributes ? nullptr : query_cache,
                          nullptr, true, nullptr, true, false, nullptr, storage,
                          ReadPayload::Values, nullptr, nullptr, restamps);
    });
    if (!okay) { out->clear(); if (restamps) restamps->reset(); } // Never expose an incomplete interval as a delta.
    return okay;
}

// Read ONLY what a physics publisher declared it wrote: a query built directly
// from the announced path ids, and a single attribute.
//
// The exclusive producer declares the complete window. All values below are
// read through the public query/read API and copied before releasing groups.
//
// The ids are already in this stage's dictionary, so no path strings are
// resolved: create_path_list_from_paths takes them as-is. Against the match-all
// query this replaces, MEASURED, the scene read touches 125,242 cells over 6,000
// groups to find ~4,500 changed.
bool pull_declared_set(ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
                       const ovr::source::TransformWindow& declared,
                       PulledScene* out,
                       ReadRowSink* sink) {
    out->clear();
    // An empty declaration is a real answer -- the publisher wrote nothing --
    // and an empty delta is exactly how the callers spell "nothing moved".
    if (declared.paths.empty()) return true;
    auto* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary) return false;
    std::vector<ovx_primpath_t> paths;
    paths.reserve(declared.paths.size());
    for (const uint64_t path : declared.paths) paths.push_back(ovx_primpath_t{path});
    ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
    if (path_dictionary_create_path_list_from_paths(
            dictionary, paths.data(), paths.size(), &list).status != OVX_API_SUCCESS)
        return false;
    PullQuery query;
    bool ok = ovstage_query_from_path_list(stage, list, &query.query) == OVSTAGE_OK &&
              query.query != OVSTAGE_INVALID_QUERY_HANDLE;
    if (ok) {
        query.owner = stage;
        query.prim_count = declared.paths.size();
        std::set<std::string> attributes{"omni:xform"};
        // LATEST read (no start ordinal): the declaration already bounds WHICH
        // prims to look at, so a range is unnecessary and would forfeit the
        // provider's persistent read binding for this query.
        ok = pull_scene(stage, ordinal, out, nullptr, &attributes, true, &query,
                        sink, false);
    }
    if (query.query != OVSTAGE_INVALID_QUERY_HANDLE &&
        !clear_pull_query(&query, "declared changed-set query release")) ok = false;
    if (path_dictionary_release_path_list_reference(dictionary, list).status != OVX_API_SUCCESS)
        ok = false;
    if (!ok) out->clear();
    return ok;
}

bool pull_changed_cells(ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
        const std::map<std::string, std::set<std::string>>& cells, PulledScene* out) {
    ovr::detail::WallProfile wall("changed-cell-read", ordinal);
    out->clear();
    if (cells.empty()) return true;
    auto* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary) return false;
    std::vector<ovx_string_t> paths;
    std::set<std::string> attributes;
    for (const auto& [path, names] : cells) {
        paths.push_back(to_ovx_view(path.c_str()));
        attributes.insert(names.begin(), names.end());
    }
    ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
    if (path_dictionary_create_path_list_from_strings(dictionary, paths.data(), paths.size(), &list).status != OVX_API_SUCCESS)
        return false;
    PullQuery query;
    bool ok = ovstage_query_from_path_list(stage, list, &query.query) == OVSTAGE_OK &&
        query.query != OVSTAGE_INVALID_QUERY_HANDLE;
    if (ok) {
        query.owner = stage; query.prim_count = paths.size();
        ok = pull_scene(stage, ordinal, out, nullptr, &attributes, true, &query, nullptr, false);
    }
    if (query.query != OVSTAGE_INVALID_QUERY_HANDLE && !clear_pull_query(&query, "native changed cells query release")) ok = false;
    if (path_dictionary_release_path_list_reference(dictionary, list).status != OVX_API_SUCCESS) ok = false;
    if (ok) {
        // Latest reads form a path/attribute cross product. Keep only delivered
        // cells, and require every requested cell before trusting the delta.
        for (auto prim = out->begin(); prim != out->end();) {
            const auto wanted = cells.find(prim->first);
            if (wanted == cells.end()) { prim = out->erase(prim); continue; }
            for (auto col = prim->second.begin(); col != prim->second.end();) {
                if (!wanted->second.count(col->first)) col = prim->second.erase(col);
                else { col->second.ordinal = ordinal; ++col; }
            }
            ++prim;
        }
        for (const auto& [path, names] : cells) {
            const auto prim = out->find(path);
            for (const auto& name : names)
                if (prim == out->end() || !prim->second.count(name)) ok = false;
        }
    }
    if (!ok) out->clear();
    return ok;
}

bool clear_structure_probe(StructureProbe* probe,
                           const char* operation) {
    if (!probe) return false;
    bool ok = true;
    if (probe->owner &&
        probe->query != OVSTAGE_INVALID_QUERY_HANDLE) {
        ok = inst_complete(
            probe->owner,
            ovstage_release_query(probe->owner, probe->query),
            operation);
    }
    probe->owner = nullptr;
    probe->query = OVSTAGE_INVALID_QUERY_HANDLE;
    probe->path_token = OVX_INVALID_TOKEN;
    return ok;
}

// Structural invalidation on the official surface. `usd-path` is a
// synthesized fixed-width built-in whose read-group layout_generation carries
// the attribute's topology generation. The query must match the whole stage:
// a point query for the RenderProduct has a stable one-row layout when an
// unrelated prim is created, so it cannot invalidate the cached attribute
// universe. That defect let a newly created Mesh contribute metadata but not
// its previously unseen points/topology columns, leaving the Stage panel and
// viewport permanently out of sync. The persistent match-all query reads only
// the synthesized fixed-width path column, not scene payloads.
bool current_structure_generation(ovstage_instance_t* stage,
                                  ovstage_ordinal_t ordinal,
                                  StructureProbe* probe,
                                  uint64_t* out_generation) {
    if (!stage || !probe || !out_generation ||
        ordinal == 0)
        return false;
    *out_generation = 0;
    if (probe->owner != stage) {
        const bool cleared = clear_structure_probe(
            probe, "structure probe query release");
        if (!cleared) return false;
        probe->owner = stage;
    }

    path_dictionary_instance_t* dictionary =
        ovstage_get_path_dictionary(stage);
    if (!dictionary) return false;
    if (probe->path_token == OVX_INVALID_TOKEN) {
        const ovx_string_t name = to_ovx_view("usd-path");
        const bool made = path_dictionary_create_tokens_from_strings(
                              dictionary, &name, 1, &probe->path_token).status ==
                              OVX_API_SUCCESS &&
                          probe->path_token != OVX_INVALID_TOKEN;
        if (!made) return false;
    }
    if (probe->query == OVSTAGE_INVALID_QUERY_HANDLE) {
        const ovstage_filter_t match_all{};
        const ovstage_enqueue_result_t query =
            ovstage_query(stage, &match_all, nullptr, 0, &probe->query);
        // Complete the operation whatever handle it returned.
        const bool completed = inst_complete(stage, query, "structure probe query");
        const bool query_ok = completed && probe->query != OVSTAGE_INVALID_QUERY_HANDLE;
        if (!query_ok) {
            if (probe->query != OVSTAGE_INVALID_QUERY_HANDLE)
                (void)clear_structure_probe(
                    probe, "failed structure probe query release");
            return false;
        }
    }

    ovstage_read_handle_t read = OVSTAGE_INVALID_READ_HANDLE;
    const ovstage_ordinal_range_t range{0, ordinal, false};
    const ovstage_enqueue_result_t enqueued =
        ovstage_read_attributes(
            stage, probe->query, &probe->path_token, 1, range, &read);
    if (enqueued.status != OVSTAGE_OK ||
        read == OVSTAGE_INVALID_READ_HANDLE) {
        (void)complete_operation(stage, enqueued);
        return false;
    }

    bool ok = true;
    bool found = false;
    for (;;) {
        ovstage_read_group_t native_group{};
        const ovstage_api_status_t status =
            fetch_read_group(
                stage, read, OVSTAGE_TIMEOUT_INFINITE, &native_group);
        if (status == OVSTAGE_ERROR_END_OF_ITERATION)
            break;
        if (status != OVSTAGE_OK) {
            ok = false;
            break;
        }
        for (size_t column = 0; column < native_group.column_count; ++column) {
            const ReadColumn group = read_column(native_group, column);
            if (!group.is_delete &&
                group.attribute == probe->path_token &&
                group.prims.count > 0) {
                *out_generation = std::max(
                    *out_generation, group.meta.layout_generation);
                found = true;
            }
        }
        if (release_read_group(stage, &native_group) != OVSTAGE_OK)
            ok = false;
        if (!ok) break;
    }
    if (!inst_complete(stage, enqueued, "structure probe read"))
        ok = false;
    if (!inst_complete(
            stage, ovstage_release_read(stage, read),
            "structure probe read release"))
        ok = false;
    return ok && found;
}

} // namespace ovr::source
