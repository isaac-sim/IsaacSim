// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "python_dlpack.h"

#include <atomic>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <new>
#include <utility>

namespace {

constexpr char kTensor[] = "dltensor";
constexpr char kVersionedTensor[] = "dltensor_versioned";
constexpr char kUsedTensor[] = "used_dltensor";
constexpr char kUsedVersionedTensor[] = "used_dltensor_versioned";

struct Bridge {
    ovrtx_python_dlpack_api_v1_t python{};
    std::atomic<uint32_t> references{1};
    std::mutex mutex;
    std::condition_variable idle;
    uint32_t calls = 0;
    bool open = true;

    void retain() noexcept { references.fetch_add(1, std::memory_order_relaxed); }
    void release() noexcept {
        if (references.fetch_sub(1, std::memory_order_acq_rel) == 1) delete this;
    }
};

struct Managed {
    Bridge* bridge;
    void* owner = nullptr;
    bool versioned;
    DLManagedTensor legacy{};
    DLManagedTensorVersioned current{};

    Managed(Bridge* bridge, bool versioned) : bridge(bridge), versioned(versioned) {
        bridge->retain();
    }
    ~Managed() {
        DLTensor& tensor = versioned ? current.dl_tensor : legacy.dl_tensor;
        delete[] tensor.shape;
        delete[] tensor.strides;
        bridge->release();
    }
    DLTensor& tensor() { return versioned ? current.dl_tensor : legacy.dl_tensor; }
    void* pointer() { return versioned ? static_cast<void*>(&current) : static_cast<void*>(&legacy); }
};

struct CapsuleFunctions {
    std::once_flag initialized;
    int (*is_valid)(void*, const char*) = nullptr;
    void* (*get_pointer)(void*, const char*) = nullptr;
} g_capsules;

class ActiveCall {
public:
    explicit ActiveCall(Bridge* bridge) : bridge_(bridge) {
        if (!bridge_) return;
        std::lock_guard lock(bridge_->mutex);
        if (!bridge_->open) return;
        ++bridge_->calls;
        bridge_->retain();
        entered_ = true;
    }
    ~ActiveCall() {
        if (!entered_) return;
        {
            std::lock_guard lock(bridge_->mutex);
            --bridge_->calls;
        }
        bridge_->idle.notify_all();
        bridge_->release();
    }
    explicit operator bool() const { return entered_; }
    ActiveCall(const ActiveCall&) = delete;
    ActiveCall& operator=(const ActiveCall&) = delete;
private:
    Bridge* bridge_;
    bool entered_ = false;
};

class PreserveError {
public:
    explicit PreserveError(const ovrtx_python_dlpack_api_v1_t& python) : python_(python) {
        python_.py_err_fetch(&type_, &value_, &traceback_);
    }
    ~PreserveError() {
        python_.py_err_clear();
        python_.py_err_restore(type_, value_, traceback_);
    }
private:
    const ovrtx_python_dlpack_api_v1_t& python_;
    void* type_ = nullptr;
    void* value_ = nullptr;
    void* traceback_ = nullptr;
};

bool valid_api(const ovrtx_python_dlpack_api_v1_t* api) {
    if (!api || api->struct_size < sizeof(*api) || api->abi_version != OVRTX_PYTHON_DLPACK_ABI_V1)
        return false;
    const auto major = (api->python_hexversion >> 24) & 0xff;
    const auto minor = (api->python_hexversion >> 16) & 0xff;
    return major == 3 && minor >= 10 && api->py_gil_state_ensure && api->py_gil_state_release &&
        api->py_inc_ref && api->py_dec_ref && api->py_capsule_new && api->py_capsule_is_valid &&
        api->py_capsule_get_pointer && api->py_capsule_set_name && api->py_err_fetch &&
        api->py_err_restore && api->py_err_clear && api->py_err_occurred &&
        api->py_err_set_string && api->py_err_no_memory && api->py_exc_runtime_error &&
        api->py_exc_value_error;
}

void python_error(Bridge* bridge, uint32_t status, const char* message) {
    const auto& api = bridge->python;
    if (api.py_err_occurred()) return;
    if (status == OVRTX_PYTHON_DLPACK_OUT_OF_MEMORY) {
        api.py_err_no_memory();
        return;
    }
    api.py_err_set_string(status == OVRTX_PYTHON_DLPACK_INVALID_ARGUMENT ?
        api.py_exc_value_error : api.py_exc_runtime_error, message);
}

bool multiply_stride(int64_t stride, uint16_t lanes, int64_t& result) {
    if (stride > 0 && stride > std::numeric_limits<int64_t>::max() / lanes) return false;
    if (stride < 0 && stride < std::numeric_limits<int64_t>::min() / lanes) return false;
    result = stride * lanes;
    return true;
}

void release_managed(Managed* managed) {
    if (!managed) return;
    Bridge* bridge = managed->bridge;
    ActiveCall call(bridge);
    if (!call) { delete managed; return; }
    const auto& api = bridge->python;
    const int gil = api.py_gil_state_ensure();
    {
        PreserveError saved(api);
        if (void* owner = std::exchange(managed->owner, nullptr)) api.py_dec_ref(owner);
        delete managed;
    }
    api.py_gil_state_release(gil);
}

void release_legacy(DLManagedTensor* tensor) {
    if (tensor) release_managed(static_cast<Managed*>(std::exchange(tensor->manager_ctx, nullptr)));
}

void release_versioned(DLManagedTensorVersioned* tensor) {
    if (tensor) release_managed(static_cast<Managed*>(std::exchange(tensor->manager_ctx, nullptr)));
}

void capsule_destructor(void* capsule) {
    if (!capsule) return;
    Managed* managed = nullptr;
    const char* used_name = nullptr;
    if (g_capsules.is_valid(capsule, kTensor)) {
        auto* tensor = static_cast<DLManagedTensor*>(g_capsules.get_pointer(capsule, kTensor));
        if (tensor) managed = static_cast<Managed*>(std::exchange(tensor->manager_ctx, nullptr));
        used_name = kUsedTensor;
    } else if (g_capsules.is_valid(capsule, kVersionedTensor)) {
        auto* tensor = static_cast<DLManagedTensorVersioned*>(g_capsules.get_pointer(capsule, kVersionedTensor));
        if (tensor) managed = static_cast<Managed*>(std::exchange(tensor->manager_ctx, nullptr));
        used_name = kUsedVersionedTensor;
    }
    if (!managed) return;  // A consumer took ownership of the managed tensor.
    Bridge* bridge = managed->bridge;
    ActiveCall call(bridge);
    if (!call) { delete managed; return; }
    const auto& api = bridge->python;
    PreserveError saved(api);  // CPython calls capsule destructors with the GIL held.
    if (api.py_capsule_set_name(capsule, used_name) != 0) api.py_err_clear();
    if (void* owner = std::exchange(managed->owner, nullptr)) api.py_dec_ref(owner);
    delete managed;
}

uint32_t create_bridge(const ovrtx_python_dlpack_api_v1_t* api, void** output) {
    if (output) *output = nullptr;
    if (!output || !valid_api(api)) return OVRTX_PYTHON_DLPACK_INVALID_ARGUMENT;
    std::call_once(g_capsules.initialized, [&] {
        g_capsules.is_valid = api->py_capsule_is_valid;
        g_capsules.get_pointer = api->py_capsule_get_pointer;
    });
    if (g_capsules.is_valid != api->py_capsule_is_valid ||
        g_capsules.get_pointer != api->py_capsule_get_pointer)
        return OVRTX_PYTHON_DLPACK_INCOMPATIBLE_RUNTIME;
    Bridge* bridge = nullptr;
    try { bridge = new Bridge; } catch (...) { return OVRTX_PYTHON_DLPACK_OUT_OF_MEMORY; }
    bridge->python = *api;
    *output = bridge;
    return OVRTX_PYTHON_DLPACK_SUCCESS;
}

void close_bridge(void* handle) {
    auto* bridge = static_cast<Bridge*>(handle);
    if (!bridge) return;
    {
        std::unique_lock lock(bridge->mutex);
        if (!bridge->open) return;
        bridge->open = false;
        bridge->idle.wait(lock, [&] { return bridge->calls == 0; });
    }
    bridge->release();
}

uint32_t create_managed(Bridge* bridge, const ovrtx_python_dlpack_create_v1_t* request,
                        Managed*& output) {
    output = nullptr;
    if (!request || request->struct_size < sizeof(*request) || !request->tensor || !request->owner)
        return OVRTX_PYTHON_DLPACK_INVALID_ARGUMENT;
    const DLTensor& input = *request->tensor;
    if (input.ndim < 0 || !input.dtype.lanes || (input.ndim && !input.shape) ||
        (input.dtype.lanes > 1 && input.ndim == std::numeric_limits<int32_t>::max()))
        return OVRTX_PYTHON_DLPACK_INVALID_ARGUMENT;
    const bool expand = input.dtype.lanes > 1;
    const bool versioned = request->max_version.major >= DLPACK_MAJOR_VERSION;
    const auto dimensions = static_cast<size_t>(input.ndim) + (expand ? 1u : 0u);
    if (dimensions > std::numeric_limits<size_t>::max() / sizeof(int64_t))
        return OVRTX_PYTHON_DLPACK_INVALID_ARGUMENT;
    auto* managed = new (std::nothrow) Managed(bridge, versioned);
    if (!managed) return OVRTX_PYTHON_DLPACK_OUT_OF_MEMORY;
    DLTensor& tensor = managed->tensor();
    tensor = input;
    tensor.ndim = static_cast<int32_t>(dimensions);
    tensor.shape = nullptr;
    tensor.strides = nullptr;
    if (dimensions) {
        tensor.shape = new (std::nothrow) int64_t[dimensions];
        tensor.strides = new (std::nothrow) int64_t[dimensions];
        if (!tensor.shape || !tensor.strides) { delete managed; return OVRTX_PYTHON_DLPACK_OUT_OF_MEMORY; }
    }
    bool valid = true;
    for (int32_t i = 0; i < input.ndim; ++i) {
        if (input.shape[i] < 0) { valid = false; break; }
        tensor.shape[i] = input.shape[i];
    }
    if (expand) tensor.shape[input.ndim] = input.dtype.lanes;
    if (valid && dimensions && input.strides) {
        for (int32_t i = 0; i < input.ndim; ++i) {
            if (expand) valid = multiply_stride(input.strides[i], input.dtype.lanes, tensor.strides[i]);
            else tensor.strides[i] = input.strides[i];
            if (!valid) break;
        }
        if (expand) tensor.strides[input.ndim] = 1;
    } else if (valid && dimensions) {
        int64_t stride = 1;
        for (size_t i = dimensions; i-- > 0;) {
            tensor.strides[i] = stride;
            if (tensor.shape[i] && stride > std::numeric_limits<int64_t>::max() / tensor.shape[i]) {
                valid = false;
                break;
            }
            stride *= tensor.shape[i];
        }
    }
    if (!valid) { delete managed; return OVRTX_PYTHON_DLPACK_INVALID_ARGUMENT; }
    if (expand) tensor.dtype.lanes = 1;
    if (versioned) {
        managed->current.version = {DLPACK_MAJOR_VERSION, DLPACK_MINOR_VERSION};
        managed->current.flags = request->dlpack_flags;
        managed->current.manager_ctx = managed;
        managed->current.deleter = release_versioned;
    } else {
        managed->legacy.manager_ctx = managed;
        managed->legacy.deleter = release_legacy;
    }
    bridge->python.py_inc_ref(request->owner);
    managed->owner = request->owner;
    output = managed;
    return OVRTX_PYTHON_DLPACK_SUCCESS;
}

void* create_capsule(void* handle, const ovrtx_python_dlpack_create_v1_t* request) {
    auto* bridge = static_cast<Bridge*>(handle);
    if (!bridge) return nullptr;
    ActiveCall call(bridge);
    if (!call) {
        python_error(bridge, OVRTX_PYTHON_DLPACK_BRIDGE_CLOSED, "DLPack bridge is closed");
        return nullptr;
    }
    Managed* managed = nullptr;
    const uint32_t status = create_managed(bridge, request, managed);
    if (status != OVRTX_PYTHON_DLPACK_SUCCESS) {
        python_error(bridge, status, status == OVRTX_PYTHON_DLPACK_OUT_OF_MEMORY ?
            "Cannot allocate DLPack tensor" : "Invalid DLPack tensor request");
        return nullptr;
    }
    const char* name = managed->versioned ? kVersionedTensor : kTensor;
    void* capsule = bridge->python.py_capsule_new(managed->pointer(), name, capsule_destructor);
    if (capsule && bridge->python.py_err_occurred()) {
        PreserveError saved(bridge->python);
        bridge->python.py_dec_ref(capsule);
        return nullptr;
    }
    if (!capsule) {
        python_error(bridge, OVRTX_PYTHON_DLPACK_OUT_OF_MEMORY, "Cannot allocate DLPack capsule");
        PreserveError saved(bridge->python);
        if (void* owner = std::exchange(managed->owner, nullptr)) bridge->python.py_dec_ref(owner);
        delete managed;
    }
    return capsule;
}

}  // namespace

const ovrtx_extension_python_dlpack_v1_t* getPythonDLPackExtensionV1() noexcept {
    static const ovrtx_extension_python_dlpack_v1_t table{
        sizeof(ovrtx_extension_python_dlpack_v1_t), OVRTX_PYTHON_DLPACK_ABI_V1,
        create_bridge, close_bridge, create_capsule,
    };
    return &table;
}
