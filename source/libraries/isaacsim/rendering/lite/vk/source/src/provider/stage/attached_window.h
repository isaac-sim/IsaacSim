// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <optional>

namespace ovr::provider::stage {
// The change window of an attached step from its retained snapshot at
// `retained` to `end`. Ordinals are signed and every value is valid, so a
// declared input start is optional rather than zero for "none".
struct AttachedWindow {
    bool advanced = false;              // end > retained
    ovstage_ordinal_t retained_next{};  // retained + 1 when advanced, else end
    // The host certified retained_next as holding only its own outputs
    // (ovrtx.raster.input_window.v1, or OVR_HOST_OWNS_NEXT_ORDINAL=1).
    bool host_window = false;
    ovstage_ordinal_t first{};          // First ordinal the journal proof covers.
};

// Successors are formed only below `end` (<= INT64_MAX), so none overflows.
inline AttachedWindow attached_window(bool cache_valid, ovstage_ordinal_t retained, ovstage_ordinal_t end,
                                      std::optional<ovstage_ordinal_t> declared_start, bool host_owns_next) {
    AttachedWindow window;
    window.advanced = end > retained;
    window.retained_next = window.advanced ? retained + 1 : end;
    window.host_window = cache_valid && window.advanced && window.retained_next < end &&
        (declared_start ? *declared_start == window.retained_next + 1 : host_owns_next);
    window.first = window.host_window ? window.retained_next + 1 : window.retained_next;
    return window;
}
} // namespace ovr::provider::stage
