// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

// The optional OVStage/Fabric interoperability extension is outside the
// versioned OVStage data-plane SDK. Keep its v1 C ABI available when building
// against a 0.2 SDK, whose headers predate this extension. A runtime without
// the extension is detected by query_extension and uses public OVStage reads.
#include <ovstage/ovstage_api/ovstage_api.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OVSTAGE_NATIVE_FABRIC_ACCESS_NAME "nvidia.ovstage.fabric.read"
#define OVSTAGE_NATIVE_FABRIC_ACCESS_VERSION 1u

typedef struct ovstage_native_fabric_view_v1_t {
    uint32_t struct_size;
    uint32_t version;
    uint64_t stage_reader_writer_id;
    uint64_t fabric_id;
    const void* stage_reader_writer;
    uint32_t stage_reader_writer_major;
    uint32_t stage_reader_writer_minor;
    const void* path;
    uint32_t path_major;
    uint32_t path_minor;
    const void* token;
    uint32_t token_major;
    uint32_t token_minor;
    const void* change_tracker_config;
    uint32_t change_tracker_config_major;
    uint32_t change_tracker_config_minor;
    const void* prim_bucket_list;
    uint32_t prim_bucket_list_major;
    uint32_t prim_bucket_list_minor;
    const void* fabric;
    uint32_t fabric_major;
    uint32_t fabric_minor;
} ovstage_native_fabric_view_v1_t;

typedef ovstage_api_status_t (*ovstage_native_fabric_visit_fn)(
    void* user, const ovstage_native_fabric_view_v1_t* view);

typedef struct ovstage_native_fabric_access_v1_t {
    uint32_t struct_size;
    uint32_t version;
    ovstage_api_status_t (*visit_latest)(ovstage_instance_t*, ovstage_ordinal_t,
        ovstage_native_fabric_visit_fn, void*);
    ovstage_api_status_t (*detach_listener)(ovstage_instance_t*, uint64_t, uint64_t);
    ovstage_api_status_t (*register_source_change_listener)(ovstage_instance_t*,
        ovstage_ordinal_t, uint64_t, uint64_t);
} ovstage_native_fabric_access_v1_t;

#ifdef __cplusplus
}
#endif
