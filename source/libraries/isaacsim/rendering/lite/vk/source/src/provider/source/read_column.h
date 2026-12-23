// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
// OVStage 0.4 builds since 0.4.0.1794351289 return read groups whose columns
// share one prim layout, release groups in batches, and enqueue query and read
// releases as operations. Ingestion consumes one attribute column at a time; a
// ReadColumn presents one with its group's prims, the shape a group had before.
#include <ovstage/ovstage.h>
#include <cstddef>

namespace ovr::source {
struct ReadColumn : ovstage_read_column_t {
    ovstage_prim_group_t prims{};
};

// Borrows the group's storage: valid until the group is released.
inline ReadColumn read_column(const ovstage_read_group_t& group, size_t index) {
    ReadColumn column{};
    static_cast<ovstage_read_column_t&>(column) = group.columns[index];
    column.prims = group.prims;
    return column;
}

// Fetches one group; on success release it once with release_read_group. A
// delivery without exactly one group holding columns is malformed: the
// delivered descriptor, if any, is released and the fetch fails.
inline ovstage_api_status_t fetch_read_group(ovstage_instance_t* stage, ovstage_read_handle_t read,
                                             ovstage_timeout_ns_t timeout, ovstage_read_group_t* group) {
    size_t count = 0;
    const auto status = ovstage_fetch_read_next(stage, read, timeout, group, 1, &count);
    if (status != OVSTAGE_OK) return status;
    if (count == 1 && group->columns && group->column_count) return OVSTAGE_OK;
    if (count) (void)ovstage_release_groups(stage, group, 1);
    return OVSTAGE_ERROR_INVALID_ARGUMENT;
}

inline ovstage_api_status_t release_read_group(ovstage_instance_t* stage, const ovstage_read_group_t* group) {
    return ovstage_release_groups(stage, group, 1);
}

// Whether a finished wait reports the waited operation's own failure: the
// wait's status, or its id in error_op_ids. error_op_ids may also list other
// operations' failures (every failure observed on this thread since its
// previous wait); those belong to the callers of those operations. Read it
// before the next wait on this thread, which replaces the list.
inline bool waited_operation_failed(ovstage_api_status_t waited, const ovstage_op_wait_result_t& result,
                                    ovstage_op_id_t operation) {
    if (waited == OVSTAGE_ERROR_OP_FAILED) return true;
    for (size_t i = 0; i < result.error_op_id_count; ++i)
        if (result.error_op_ids[i].raw_id == operation.raw_id) return true;
    return false;
}

// Waits for an accepted operation and frees it. A rejected enqueue has no
// operation and returns its status. The operation's own failure, reported by
// the wait's status or listed in error_op_ids, fails it; another operation's
// failure in the same list does not. The op is freed only once it is known to
// have completed (OK or OP_FAILED); otherwise it stays tracked.
inline ovstage_api_status_t complete_operation(ovstage_instance_t* stage, ovstage_enqueue_result_t operation) {
    if (operation.status != OVSTAGE_OK) return operation.status;
    if (operation.op_index == OVSTAGE_INVALID_OP_ID) return OVSTAGE_ERROR_INVALID_ARGUMENT;
    ovstage_op_wait_result_t result{};
    const auto waited = ovstage_wait_op(stage, operation.op_index, OVSTAGE_TIMEOUT_INFINITE, &result);
    if (waited != OVSTAGE_OK && waited != OVSTAGE_ERROR_OP_FAILED) return waited;
    const bool failed = waited_operation_failed(waited, result, operation.op_index);
    const auto freed = ovstage_release_op(stage, operation.op_index);
    if (failed) return OVSTAGE_ERROR_OP_FAILED;
    return freed;
}

inline ovstage_api_status_t release_query(ovstage_instance_t* stage, ovstage_query_handle_t query) {
    return complete_operation(stage, ovstage_release_query(stage, query));
}

inline ovstage_api_status_t release_read(ovstage_instance_t* stage, ovstage_read_handle_t read) {
    return complete_operation(stage, ovstage_release_read(stage, read));
}
} // namespace ovr::source
