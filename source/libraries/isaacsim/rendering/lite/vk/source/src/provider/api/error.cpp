// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "error.h"

namespace ovr::provider::api {
thread_local std::string g_err;
thread_local std::vector<ovrtx_op_id_t> g_last_wait_error_ids;
thread_local std::map<ovrtx_op_id_t, std::string> g_last_wait_errors;

// The handlers below use a reference taken before their try blocks: on
// WebAssembly, clang compiles a direct access to a dynamically initialized
// thread_local inside a catch handler to a trap.
void set_err(const char* value) noexcept {
    std::string& error = g_err;
    try {
        error.assign(value ? value : "");
    } catch (...) {
        error.clear();
    }
}
void set_err(const std::string& value) noexcept {
    std::string& error = g_err;
    try {
        error = value;
    } catch (...) {
        error.clear();
    }
}
void set_exception_err(const char* operation) noexcept {
    std::string& error = g_err;
    try {
        error.assign(operation);
        error.append(": internal allocation or C++ exception");
    } catch (...) {
        error.clear();
    }
}
void clear_err() noexcept { g_err.clear(); }
} // namespace ovr::provider::api
