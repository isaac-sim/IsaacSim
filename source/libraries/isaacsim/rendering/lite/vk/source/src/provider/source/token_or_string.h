// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <string_view>

namespace ovr::source {
// A name passed either as an interned token or as a string (OVRTX shares the
// same <ovx/string_types.h>). A non-null string takes precedence over the
// token; token 0 is the empty string and OVX_INVALID_TOKEN is UINT64_MAX.
// Decode received names with namesString(); build string names with
// stringName().
using TokenOrString = ovx_token_or_string_t;
inline bool namesString(const TokenOrString& name) { return name.string.ptr != nullptr; }

inline TokenOrString stringName(std::string_view text) {
    TokenOrString name{};
    name.token = OVX_INVALID_TOKEN; // Ignored: the string is never null.
    name.string = {text.data() ? text.data() : "", text.size()};
    return name;
}
} // namespace ovr::source
