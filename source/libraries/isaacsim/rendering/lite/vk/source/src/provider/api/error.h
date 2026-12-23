// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovrtx/ovrtx_types.h>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace ovr::provider::api {
// C ABI errors and wait reports have per-thread lifetimes, shared by all API modules.
extern thread_local std::string g_err;
extern thread_local std::vector<ovrtx_op_id_t> g_last_wait_error_ids;
extern thread_local std::map<ovrtx_op_id_t, std::string> g_last_wait_errors;
void set_err(const char*) noexcept;
void set_err(const std::string&) noexcept;
void clear_err() noexcept;
// Records that a C++ exception reached the C entry point `operation`.
// Exception handlers call this rather than touch g_err: on WebAssembly, clang
// compiles a direct access to a dynamically initialized thread_local inside a
// catch handler to a trap, which would turn every reported failure into a
// fatal one.
void set_exception_err(const char* operation) noexcept;

template <typename Result, typename Function>
Result guard_c_api(const char* operation, Result failure, Function&& function) noexcept {
    try {
        return function();
    } catch (...) {
        // No C++ exception may cross the C ABI, including allocation failures.
        set_exception_err(operation);
        return failure;
    }
}
} // namespace ovr::provider::api
