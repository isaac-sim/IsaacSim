// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Owned snapshots and queries over the public OVStage API. No renderer state.
#pragma once
#include "read_column.h"
#include <ovstage/ovstage.h>
#include <map>
#include <set>
#include <string>
#include <string_view>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <limits>
#include <span>
#include "transform_window.h"
#include "read_attribute_binding.h"
#include "attribute_snapshot.h"
#include <ovr/host_byte_storage.h>

namespace ovr::source {
// Optional identities from this read, valid only for its still-live stage.
// Reuse public IDs for later reads instead of reinterning the same path strings.
struct SourcePathIds {
    ovstage_instance_t* owner = nullptr;
    std::unordered_map<std::string, ovx_primpath_t> paths;
};
bool pull_changed_cells(ovstage_instance_t*, ovstage_ordinal_t,
    const std::map<std::string, std::set<std::string>>&, PulledScene*);

// Paths are resolved once per pull. Destination map nodes remain stable while
// the decoder inserts columns; no pointer survives the completed pull.
struct ReadPathEntry {
    std::string path;
    ovx_primpath_t source_id{};
    PulledScene::mapped_type* destination = nullptr;
    // Index in this group's path list, not an assumed query/scene row.
    size_t source_index = std::numeric_limits<size_t>::max();
    // Complete-read assembly handle, scoped to the same per-pull cache.
    size_t snapshot_prim = std::numeric_limits<size_t>::max();
};
struct ReadRowSink {
    virtual ~ReadRowSink() = default;
    // Numeric consumers may avoid resolving/copying path names. The entry is
    // borrowed for record() only; source_id still comes from the group's list.
    virtual bool needs_path_names() const { return true; }
    // Bounds any borrowed-address reuse to one decoded native group, including
    // early failure. Implementations must drop borrowed keys at end_group().
    // Optional selective transform acquisition. Default sinks read all operators.
    virtual void collected_prim_ids(std::vector<ovx_primpath_t>&) const {}
    virtual bool contains_prim(ovx_primpath_t) const { return false; }
    virtual bool canonical_transforms(ovx_primpath_t) const { return false; }
    virtual void skipped_transforms(ovx_primpath_t) {}
    virtual void clear_skipped_transforms() {}
    virtual void begin_group() {}
    virtual void end_group() noexcept {}

    virtual bool record(const ReadPathEntry&, const ReadColumn&,
                        const uint8_t*, size_t, bool) = 0;
};
using ReadPathCache = std::unordered_map<ovx_primpath_t, ReadPathEntry>;

// Optional numeric pre-filter for ordinary range reads. candidate() sees each
// row by source identity before any path name or delta node exists; a true
// result withholds the row from the decoded scene. finish() runs after the
// drain (before ambiguous-cell re-reads) and must restore into `out`, with
// decode precedence, every withheld row it cannot prove to be a no-op.
struct RangeRestampFilter {
    virtual ~RangeRestampFilter() = default;
    virtual void reset() = 0;
    virtual bool candidate(ovx_primpath_t prim, const ReadColumn& group,
                           const uint8_t* bytes, size_t count, bool deleted) = 0;
    virtual void decoded(ovx_primpath_t prim) = 0;
    virtual bool finish(path_dictionary_instance_t* dictionary, PulledScene* out,
                        std::set<std::pair<std::string, std::string>>* ambiguous_cells) = 0;
};

struct StructureProbe {
    ovstage_instance_t* owner = nullptr;
    ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
    ovx_token_t path_token = OVX_INVALID_TOKEN;
};

/* A match-all query handle pinned to one structure generation.
 *
 * The per-frame delta pull needs its query handle only as the prim SET handed
 * to the ordinal range read -- the range read is what makes the pull
 * incremental. Building that set from scratch every frame is not incremental
 * at all: it is O(total prims), so on the 26k-prim warehouse the fixed
 * query+fetch cost dominated the delta it was there to fetch (measured: pull
 * 2 ms on unchanged frames vs 23.7 ms on every frame a transform moved, which
 * under physics is EVERY frame).
 *
 * The match set only changes when prims are added or removed, which is exactly
 * what the structure generation tracks -- and the delta path already runs only
 * while that generation is unchanged. So the handle can be created once per
 * generation and reused, the same way StructureProbe above already reuses one.
 * prim_count is cached with it so the reuse path can skip the result fetch
 * entirely; it is pinned by the same generation. */
struct PullQuery {
    ovstage_instance_t* owner = nullptr;
    ovstage_query_handle_t query = OVSTAGE_INVALID_QUERY_HANDLE;
    size_t prim_count = 0;
    // Reset with the query on detach/re-anchor. Tokens are dictionary-lifetime
    // identities; attribute layout and payloads are still read every time.
    ReadAttributeBinding attributes;
};

// Membership reads retain connection IDs for input completion, but omit other
// payloads. Their result is bookkeeping only, never a renderable snapshot.
enum class ReadPayload { Values, Membership };
// Published only after a successful read and cleanup. These prims supplied
// canonical local/world matrices, so their authored operators were not read.
struct DeferredTransformRead {
    std::unordered_set<std::string> skipped_prims;
};


// Borrowed identities already resolved for this synchronous latest-value read.
// These seed only path names, never destinations, values or absence evidence.
struct KnownReadPaths {
    ovstage_instance_t* owner = nullptr;
    std::span<const ovx_primpath_t> ids;
    std::span<const std::string> names;
};

bool pull_scene(ovstage_instance_t* ext, ovstage_ordinal_t ordinal, PulledScene* out,
                const ovstage_ordinal_t* start_ordinal = nullptr,
                std::set<std::string>* attribute_universe = nullptr,
                bool cached_attributes_only = false,
                PullQuery* query_cache = nullptr,
                ReadRowSink* sink = nullptr, bool include_reserved = true,
                bool (*accept_attribute)(std::string_view) = nullptr,
                bool complete_material_inputs = true,
                bool defer_authored_xforms = false,
                SourcePathIds* source_path_ids = nullptr,
                std::shared_ptr<ovr::ImmutableByteAllocator> storage = {},
                ReadPayload payload = ReadPayload::Values,
                DeferredTransformRead* deferred = nullptr,
                const KnownReadPaths* known_paths = nullptr,
                RangeRestampFilter* restamps = nullptr);
bool clear_pull_query(PullQuery* cache, const char* operation);
// Renderer-relevant latest values for a small named set, with query-local
// discovery, without material graph completion. No query survives this call.
bool pull_paths(ovstage_instance_t*, ovstage_ordinal_t,
                const std::vector<std::string>&, PulledScene*);
bool pull_range(ovstage_instance_t* ext, ovstage_ordinal_t window_start,
                ovstage_ordinal_t end_ordinal, PulledScene* out,
                std::set<std::string>* attribute_universe,
                bool discover_attributes = false,
                PullQuery* query_cache = nullptr,
                std::shared_ptr<ovr::ImmutableByteAllocator> storage = {},
                RangeRestampFilter* restamps = nullptr);
bool pull_declared_set(ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
                       const ovr::source::TransformWindow& declared,
                       PulledScene* out,
                       ReadRowSink* sink = nullptr);
bool clear_structure_probe(StructureProbe* probe,
                           const char* operation);
bool current_structure_generation(ovstage_instance_t* stage,
                                  ovstage_ordinal_t ordinal,
                                  StructureProbe* probe,
                                  uint64_t* out_generation);
} // namespace ovr::source
