// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
// Private API handle and result ownership, shared by API implementation modules.
#include "types.h"
#include <ovstage/ovstage.h>
#include "provider/backend_interface.h"
#include "provider/frame_storage.h"
#include "sensor_cadence.h"
#include <array>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <tuple>
#include <vector>

struct BackendFrameLease {
    void* owner = nullptr;

    explicit BackendFrameLease(void* value = nullptr) noexcept : owner(value) {}
    ~BackendFrameLease() { be_release_frame(owner); }
    BackendFrameLease(const BackendFrameLease&) = delete;
    BackendFrameLease& operator=(const BackendFrameLease&) = delete;

    void* release() noexcept {
        void* value = owner;
        owner = nullptr;
        return value;
    }
};

struct RenderedFrame {
    void* backend_owner = nullptr;
    const uint8_t* backend_pixels = nullptr;
    size_t backend_size = 0;
    std::array<int64_t, 3> shape{};
    // Payload dtype: (H,W,4) uint8 for color vars, (H,W,1) float32 for the
    // depth var (the official DistanceTo*SD single-tensor shape). The bytes
    // in `backend_pixels` are byte-faithful either way.
    DLDataType dtype = ovr::provider::api::dtype_u8();

    ~RenderedFrame() { be_release_frame(backend_owner); }
    RenderedFrame() = default;
    RenderedFrame(const RenderedFrame&) = delete;
    RenderedFrame& operator=(const RenderedFrame&) = delete;

    const uint8_t* data() const noexcept { return backend_pixels; }
};

// One resolved pick hit (CONTRACT-BACKLOG picking round): the prim-path id is
// interned into the renderer's path dictionary at collect time so the mapped
// PICK_HIT tensor rows resolve through ovrtx_get_path_dictionary.
struct PickHit {
    uint64_t geometry_id = 0;
    uint64_t path_id = 0;
    double world_pos[3] = {0, 0, 0};
};

// One render var of one produced frame. `is_pick` selects the PICK_HIT
// multi-tensor shape (real hits from the GPU visibility query; empty when the rect
// covered no pickable geometry) instead of a color image.
struct StepVar {
    std::string render_var_path;
    std::string source_name;
    std::string source_type;
    bool is_pick = false;
    uint32_t tracked_count = 0;                  // pick rows with valid tracked positions
    std::vector<PickHit> pick_hits;              // pick vars only
    std::shared_ptr<const RenderedFrame> frame;  // color vars only
    ovrtx_render_var_output_handle_t handle{};
};

// One produced sensor frame. Each frame owns an independent set of output
// handles and its exact sensor timestamp.
struct FrameResult {
    double start_time = 0.0;
    double end_time = 0.0;
    bool converged = true;
    std::vector<StepVar> vars;
    std::vector<ovrtx_render_product_render_var_output_t> var_outs;
};

// One render product's share of a step result. A single public step may
// produce zero or many frames for it; zero-frame products are omitted.
struct ProductResult {
    std::string product_path;
    std::vector<FrameResult> frames;
    std::vector<ovrtx_render_product_frame_output_t> frame_outs;
};

struct StepResult {
    double start_time = 0.0;
    double end_time = 0.0;
    // One entry per product in the (deduplicated) step set, in set order.
    std::vector<ProductResult> product_results;
    std::vector<ovrtx_render_product_output_t> products;

    void finalize() {
        products.clear();
        products.reserve(product_results.size());
        for (ProductResult& p : product_results) {
            p.frame_outs.clear();
            p.frame_outs.reserve(p.frames.size());
            for (FrameResult& frame : p.frames) {
                frame.var_outs.clear();
                frame.var_outs.reserve(frame.vars.size());
                // Every listed var was produced; vars the provider cannot
                // produce are omitted rather than reported as failures.
                for (const StepVar& v : frame.vars)
                    frame.var_outs.push_back(
                        ovrtx_render_product_render_var_output_t{
                            ovr::provider::api::ovx_of(v.render_var_path), ovr::provider::api::ovx_of(v.source_name),
                            ovr::provider::api::ovx_of(v.source_type), v.handle, OVRTX_EVENT_COMPLETED, {}});
                ovrtx_render_product_frame_output_t frame_out{};
                frame_out.frame_start_time = frame.start_time;
                frame_out.frame_end_time = frame.end_time;
                frame_out.output_render_vars = frame.var_outs.empty()
                    ? nullptr : frame.var_outs.data();
                frame_out.render_var_count = frame.var_outs.size();
                // Raster samples complete in one pass; asynchronous material
                // preparation still needs future presentation ticks to publish.
                frame_out.accumulation_status.progression = 1;
                frame_out.accumulation_status.converged = frame.converged;
                p.frame_outs.push_back(frame_out);
            }
            ovrtx_render_product_output_t out{};
            out.render_product_path = ovr::provider::api::ovx_of(p.product_path);
            out.output_frames_produced = static_cast<float>(p.frame_outs.size());
            out.output_frames = p.frame_outs.empty() ? nullptr : p.frame_outs.data();
            out.output_frame_count = p.frame_outs.size();
            products.push_back(out);
        }
        // NOTE: `products` points into `product_results`; neither vector may
        // grow after finalize (they never do — a StepResult is immutable once
        // stored).
    }
};

// One mapped tensor or param slot; owns its labels, shape, and (for params /
// empty pick columns) its payload. Pointers into these stay valid until unmap.
struct MappedSlot {
    std::string name;
    std::string doc;
    std::shared_ptr<const RenderedFrame> frame;  // pins pixel storage when set
    std::vector<uint8_t> owned;                  // param payloads / empty data
    std::vector<int64_t> shape;
    DLTensor dl{};
    ovx_string_t name_ovx{};
    ovx_string_t doc_ovx{};

    void finalize_labels() {
        name_ovx = ovr::provider::api::ovx_of(name);
        doc_ovx = ovr::provider::api::ovx_of(doc);
    }
};

struct MappedOutput {
    std::string var_name;
    std::string type;
    std::string doc;
    std::vector<MappedSlot> tensors;
    std::vector<MappedSlot> params;
    std::vector<ovrtx_render_var_tensor_t> tensor_slots;
    std::vector<ovrtx_render_var_param_t> param_slots;

    void finalize() {
        tensor_slots.clear();
        tensor_slots.reserve(tensors.size());
        for (MappedSlot& s : tensors) {
            s.finalize_labels();
            ovrtx_render_var_tensor_t slot;
            slot.dl = &s.dl;
            slot.name = &s.name_ovx;
            slot.doc = &s.doc_ovx;
            tensor_slots.push_back(slot);
        }
        param_slots.clear();
        param_slots.reserve(params.size());
        for (MappedSlot& s : params) {
            s.finalize_labels();
            ovrtx_render_var_param_t slot;
            slot.dl = s.dl;
            slot.name = s.name_ovx;
            slot.doc = s.doc_ovx;
            param_slots.push_back(slot);
        }
    }
};

struct ReadResult {
    std::vector<std::vector<uint8_t>> bytes;
    std::vector<std::string> strings;
    std::vector<int64_t> shapes;
    std::vector<ovrtx_output_buffer_t> buffers;
    DLDataType dtype = ovr::provider::api::dtype_u8();
    size_t prim_count = 0;
    bool is_array = false;
    bool used_destination = false;
};

// Pending NDC pick query (last one per product wins; consumed by the next
// step that renders the product).
struct PendingPick {
    float left = 0, top = 0, right = 0, bottom = 0;
    uint32_t flags = 0;
};

// Native (write-time) type of one detached-lane attribute. The legacy data
// plane is untyped (write_bytes stamps every column kDLUInt/8/1), so the
// official no-hint read contract ("if zero-initialized the system returns the
// native type", ovrtx.h read-binding doc) is served from this API-side
// registry recorded at write time. Population-ingested columns ARE typed in
// the bucket store; the seam accessor be_attr_type covers those when the
// registry misses.
struct NativeAttrType {
    DLDataType dtype{};
    bool is_array = false;
    ovrtx_attribute_semantic_t semantic = OVRTX_SEMANTIC_NONE;
};

// A persistent attribute binding (CONTRACT-BACKLOG bindings round): the deep
// copy of the caller's binding description, resolved by handle in
// write/read/map. Officially "optimize repeated writes"; here the value is
// contract fidelity — the resolved description behaves exactly like an
// explicit one.
struct StoredBinding {
    std::vector<std::string> paths;
    std::string attr;  // ovrtx-facing name
    ovrtx_attribute_type_t type{};
    ovrtx_binding_prim_mode_t prim_mode = OVRTX_BINDING_PRIM_MODE_EXISTING_ONLY;
    ovrtx_binding_flag_t flags = OVRTX_BINDING_FLAG_NONE;
};

// A live CPU attribute mapping (ovrtx_map_attribute): a renderer-owned buffer
// of shape [prim_count], prefilled with the committed values, committed back
// through the ordinary write path at unmap.
struct AttrMapping {
    StoredBinding desc;
    std::vector<uint8_t> buffer;
    int64_t shape1 = 0;
    DLTensor dl{};
};

// A fetched stage-query result (ovrtx_query_prims): groups of prims sharing
// one attribute schema, with prim-list handles + name tokens interned in the
// renderer's path dictionary. Storage stays valid until release.
struct QueryResultStore {
    struct Group {
        std::vector<std::string> paths;
        ovx_primpath_list_t prim_list{};  // released on release
        std::vector<ovrtx_attribute_desc_t> attrs;
    };
    std::vector<Group> groups;
    std::vector<ovrtx_query_prim_group_t> group_structs;
    size_t total_prims = 0;
};

struct ovrtx_renderer_t {
    be_ctx* be = nullptr;
    uint64_t op_counter = 1;
    uint64_t next_step_handle = 1;
    uint64_t next_output_handle = 1;
    uint64_t next_map_handle = 1;
    uint64_t next_read_handle = 1;
    // Retain low-order delta error so equivalent split and large steps reach
    // the same public boundary. Sensor presentation times themselves are
    // direct-indexed in sensor_cadence.h.
    ovrtx_ovgl_cadence::CompensatedClock simulation_clock;
    // Attach lane. Runtime Core replaces its bootstrap stage with the live
    // UsdContext stage, so detach followed by attach is a required lifecycle.
    // `attached` mirrors be_has_external_stage.
    bool attached = false;
    ovstage_instance_t* attached_stage = nullptr;
    uint64_t next_binding_handle = 1;
    uint64_t next_attr_map_handle = 1;
    uint64_t next_query_handle = 1;
    std::map<ovrtx_step_result_handle_t, std::unique_ptr<StepResult>> steps;
    // output handle -> (step handle, product index, frame index, var index)
    std::map<ovrtx_render_var_output_handle_t, std::tuple<ovrtx_step_result_handle_t, size_t, size_t, size_t>>
        output_to_step;
    std::map<ovrtx_render_var_output_map_handle_t, std::unique_ptr<MappedOutput>> mapped_outputs;
    std::map<ovrtx_read_handle_t, std::unique_ptr<ReadResult>> reads;
    std::map<ovrtx_attribute_binding_handle_t, StoredBinding> bindings;
    std::map<ovrtx_map_handle_t, std::unique_ptr<AttrMapping>> attr_maps;
    std::map<ovrtx_query_handle_t, std::unique_ptr<QueryResultStore>> queries;
    std::map<std::string, PendingPick> pending_picks;
    // (prim path, backend attr name) -> native write-time type (finding 44).
    // Cleared by ovrtx_reset_stage and by the ingestion family's stage
    // replacement (a fresh open resets the stage to the ingested content).
    std::map<std::pair<std::string, std::string>, NativeAttrType> native_types;
    // Extra E1: async op error surface. Failures of the synchronously-run
    // deprecated ops queue here (op id -> message) until the next
    // ovrtx_wait_op on any thread drains them into that thread's transient
    // storage (the header contract: "errors observed since the last wait
    // call"; strings valid until the next wait on the same thread).
    std::map<ovrtx_op_id_t, std::string> pending_op_errors;
    // SYNC_MODE short-circuit: async-op failures error at the call instead.
    bool sync_mode = false;

    void record_native_type(const std::string& path, const std::string& attr,
                            DLDataType dtype, bool is_array,
                            ovrtx_attribute_semantic_t semantic) {
        NativeAttrType t;
        t.dtype = dtype;
        t.is_array = is_array;
        t.semantic = semantic;
        native_types[std::make_pair(path, attr)] = t;
    }
    // Renderer-only selection/pickable state mirrored into backend GPU
    // outlines and visibility queries; it does not mutate the attached stage.
    std::map<std::string, uint8_t> selection_groups_by_path;
    std::map<std::string, bool> pickable_by_path;
    std::map<uint8_t, ovrtx_selection_group_style_t> selection_group_styles;
    // query_op_status returns pointers owned by the caller, but its documented
    // lifecycle still requires an exact query/release pairing. Track the
    // caller-owned status object so a fabricated object, a cross-renderer
    // release, or a double release cannot consume a valid operation status.
    std::map<const ovrtx_op_status_t*, ovrtx_op_id_t> active_op_statuses;

    ovrtx_op_id_t next_op() { return {op_counter++}; }
};

