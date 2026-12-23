// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <ovx/dlpack/dlpack.h>
#include <cstddef>
#include <cstdint>

// Optional OVRTX extension used by the Python consumer. The table contains
// function pointers supplied by its owning interpreter, so the provider does
// not link libpython or depend on Python headers at build time.
#define OVRTX_EXTENSION_PYTHON_DLPACK_V1 "ovrtx.python.dlpack.v1"
#define OVRTX_PYTHON_DLPACK_ABI_V1 1u

extern "C" {

enum ovrtx_python_dlpack_status_t : uint32_t {
    OVRTX_PYTHON_DLPACK_SUCCESS = 0,
    OVRTX_PYTHON_DLPACK_INVALID_ARGUMENT = 1,
    OVRTX_PYTHON_DLPACK_OUT_OF_MEMORY = 2,
    OVRTX_PYTHON_DLPACK_BRIDGE_CLOSED = 3,
    OVRTX_PYTHON_DLPACK_INCOMPATIBLE_RUNTIME = 4,
};

using ovrtx_python_capsule_destructor_t = void (*)(void*);

struct ovrtx_python_dlpack_api_v1_t {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t python_hexversion;
    int (*py_gil_state_ensure)(void);
    void (*py_gil_state_release)(int);
    void (*py_inc_ref)(void*);
    void (*py_dec_ref)(void*);
    void* (*py_capsule_new)(void*, const char*, ovrtx_python_capsule_destructor_t);
    int (*py_capsule_is_valid)(void*, const char*);
    void* (*py_capsule_get_pointer)(void*, const char*);
    int (*py_capsule_set_name)(void*, const char*);
    void (*py_err_fetch)(void**, void**, void**);
    void (*py_err_restore)(void*, void*, void*);
    void (*py_err_clear)(void);
    void* (*py_err_occurred)(void);
    void (*py_err_set_string)(void*, const char*);
    void* (*py_err_no_memory)(void);
    void* py_exc_runtime_error;
    void* py_exc_value_error;
};

struct ovrtx_python_dlpack_create_v1_t {
    uint32_t struct_size;
    DLPackVersion max_version;
    uint64_t dlpack_flags;
    const DLTensor* tensor;
    void* owner;
};

struct ovrtx_extension_python_dlpack_v1_t {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t (*create_bridge)(const ovrtx_python_dlpack_api_v1_t*, void**);
    void (*close_bridge)(void*);
    void* (*create_capsule)(void*, const ovrtx_python_dlpack_create_v1_t*);
};

}  // extern "C"

const ovrtx_extension_python_dlpack_v1_t* getPythonDLPackExtensionV1() noexcept;
