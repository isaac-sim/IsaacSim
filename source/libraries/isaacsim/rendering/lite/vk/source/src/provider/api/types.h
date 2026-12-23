// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovrtx/ovrtx_types.h>
#include <string>

namespace ovr::provider::api {
inline ovx_string_t ovx_of(const std::string& value) {
    return {value.c_str(), value.size()};
}
inline DLDataType dtype_u8() { return {kDLUInt, 8, 1}; }
} // namespace ovr::provider::api
