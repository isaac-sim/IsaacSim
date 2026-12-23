// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "stage_api.h"
#include <string>

namespace ovr::source {
// Successful range reads below this inclusive frontier can silently omit old
// changes. A returned empty range is only useful after checking preservation.
inline bool preservedHistoryFrontier(ovstage_instance_t* stage,
                                     ovstage_ordinal_t& frontier) {
    if (!stage || !stage->data_plane.vtable ||
        !stage->data_plane.vtable->get_oldest_preserved_ordinal || !stage->data_plane.vtable->fetch_ordinal ||
        !stage->data_plane.vtable->release_ordinal_query || !stage->data_plane.vtable->wait_op ||
        !stage->data_plane.vtable->release_op) {
        set_be_err("Range history frontier unavailable");
        return false;
    }
    ovstage_ordinal_query_handle_t handle = OVSTAGE_INVALID_ORDINAL_QUERY_HANDLE;
    const auto operation = ovstage_get_oldest_preserved_ordinal(stage, &handle);
    bool okay = inst_complete(stage, operation, "Range history frontier query");
    if (okay && handle == OVSTAGE_INVALID_ORDINAL_QUERY_HANDLE) {
        set_be_err("Range history frontier returned an invalid handle");
        okay = false;
    }
    if (okay && ovstage_fetch_ordinal(stage, handle, OVSTAGE_TIMEOUT_INFINITE,
                                     &frontier) != OVSTAGE_OK) {
        set_be_err("Range history frontier fetch failed");
        okay = false;
    }
    const auto error = g_be_err;
    if (handle != OVSTAGE_INVALID_ORDINAL_QUERY_HANDLE &&
        !inst_complete(stage, ovstage_release_ordinal_query(stage, handle),
                       "Range history frontier release")) return false;
    if (!okay) set_be_err(error);
    return okay;
}

template<class Read>
bool readPreservedHistory(ovstage_instance_t* stage, ovstage_ordinal_t start,
                          ovstage_ordinal_t end, Read&& read) {
    if (start > end) {
        set_be_err("Invalid range history interval");
        return false;
    }
    ovstage_ordinal_t before = 0, after = 0;
    if (!preservedHistoryFrontier(stage, before)) return false;
    if (start < before) {
        set_be_err("Range history precedes preserved frontier start=" + std::to_string(start) +
                   " end=" + std::to_string(end) + " frontier=" + std::to_string(before));
        return false;
    }
    if (!read()) return false;
    // Other producers may advance history while groups are being copied. The
    // second observation must still cover the complete interval; otherwise the
    // caller discards this result and re-anchors with a complete snapshot.
    if (!preservedHistoryFrontier(stage, after)) return false;
    if (start < after || after < before) {
        set_be_err("Range history preservation changed during read");
        return false;
    }
    return true;
}
} // namespace ovr::source
