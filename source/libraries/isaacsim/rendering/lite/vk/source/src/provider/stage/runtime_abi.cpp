// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "runtime_abi.h"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#endif

// OVStage changed its ABI within 0.4.0 without changing any version: earlier
// 0.4.0 runtimes report the same version from get_version, from
// ovstage_get_build_info and from their CMake package, but their instances,
// read groups and data-plane vtables have other layouts. Calling through
// such a vtable corrupts memory, so the version check the OVStage headers
// recommend cannot protect this provider.
//
// This is a heuristic until OVStage publishes an ABI marker. The library
// that owns the vtable must export ovstage_instancing_resolve_paths, which
// the released runtime added, and must not export ovstage_clone, which it
// removed. A vtable outside any loaded library, or in a library without
// these exports (an executable, or an interposer that wraps a stage), is
// refused as well.
namespace ovr::provider::stage {
namespace {
constexpr const char* kAddedExport = "ovstage_instancing_resolve_paths";
constexpr const char* kRemovedExport = "ovstage_clone";

std::string loader_build() {
    const ovstage_build_info_t* info = ovstage_get_build_info();
    if (!info || !info->build_string.ptr) return "unknown";
    return std::string(info->build_string.ptr, info->build_string.length);
}

std::string refusal(const std::string& reason) {
    return "the ovstage instance does not come from the released OVStage 0.4 runtime (" + reason +
        "); this provider requires ovstage 0.4.0.1794520352 or a build with the same ABI "
        "(OVStage loader build " + loader_build() + ")";
}
} // namespace

std::string released_runtime_mismatch(const ovstage_instance_t* instance) {
    const void* vtable = instance ? static_cast<const void*>(instance->data_plane.vtable) : nullptr;
    if (!vtable) return refusal("it has no data-plane vtable");
#ifdef _WIN32
    HMODULE module{};
    if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                            reinterpret_cast<LPCWSTR>(vtable), &module))
        return refusal("its vtable is not in a loaded library");
    std::wstring wide(32768, L'\0');
    wide.resize(GetModuleFileNameW(module, wide.data(), static_cast<DWORD>(wide.size())));
    std::string library = "unknown library";
    if (const int bytes = WideCharToMultiByte(CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()), nullptr, 0,
                                              nullptr, nullptr);
        bytes > 0) {
        library.assign(static_cast<size_t>(bytes), '\0');
        WideCharToMultiByte(CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()), library.data(), bytes, nullptr,
                            nullptr);
    }
    // GetProcAddress searches only this module's own export table, though it
    // also accepts an export the module forwards to another DLL.
    const bool added = GetProcAddress(module, kAddedExport) != nullptr;
    const bool removed = GetProcAddress(module, kRemovedExport) != nullptr;
#else
    Dl_info owner{};
    if (!dladdr(vtable, &owner) || !owner.dli_fname || !owner.dli_fbase)
        return refusal("its vtable is not in a loaded library");
    const std::string library = owner.dli_fname;
    void* handle = dlopen(owner.dli_fname, RTLD_LAZY | RTLD_NOLOAD);
    // dlsym also searches the library's dependencies, and the main program's
    // handle searches every global library; count only the owner's exports.
    const auto exports = [&](const char* name) {
        void* symbol = handle ? dlsym(handle, name) : nullptr;
        Dl_info found{};
        return symbol && dladdr(symbol, &found) && found.dli_fbase == owner.dli_fbase;
    };
    const bool added = exports(kAddedExport);
    const bool removed = exports(kRemovedExport);
    if (handle) dlclose(handle);
#endif
    if (!added) return refusal(library + " does not export " + kAddedExport);
    if (removed) return refusal(library + " still exports " + kRemovedExport);
    return {};
}
} // namespace ovr::provider::stage
