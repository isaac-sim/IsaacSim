// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <ovrtx/ovrtx.h>
#include <ovx/config_tokens.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#include <unistd.h>
#endif

namespace ovrtx_ovgl {

inline std::filesystem::path executable_directory() {
#ifdef _WIN32
    std::vector<wchar_t> value(32768);
    const auto length = GetModuleFileNameW(nullptr, value.data(), static_cast<DWORD>(value.size()));
    if (!length || length == value.size()) throw std::runtime_error("Cannot resolve executable directory");
    return std::filesystem::path(std::wstring(value.data(), length)).parent_path();
#else
    return std::filesystem::read_symlink("/proc/self/exe").parent_path();
#endif
}

inline std::filesystem::path provider_directory() {
#ifdef _WIN32
    HMODULE module = nullptr;
    if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           reinterpret_cast<LPCWSTR>(&ovrtx_get_version), &module))
        throw std::runtime_error("Cannot resolve GL provider module");
    std::vector<wchar_t> value(32768);
    const auto length = GetModuleFileNameW(module, value.data(), static_cast<DWORD>(value.size()));
    if (!length || length == value.size()) throw std::runtime_error("Cannot resolve GL provider directory");
    return std::filesystem::path(std::wstring(value.data(), length)).parent_path();
#else
    Dl_info info{};
    if (!dladdr(reinterpret_cast<void*>(&ovrtx_get_version), &info) || !info.dli_fname)
        throw std::runtime_error("Cannot resolve GL provider directory");
    return std::filesystem::absolute(info.dli_fname).parent_path();
#endif
}

inline std::filesystem::path schema_root(const ovrtx_config_t* config) {
    std::string root;
    if (const char* override_root = std::getenv("OMNI_USD_PLUGINS_BASE_PATH")) root = override_root;
    if (root.empty() && config) {
        if (config->entry_count && !config->entries) throw std::runtime_error("Invalid schema-path configuration");
        for (size_t i = 0; i < config->entry_count; ++i) {
            const auto& entry = config->entries[i];
            if (entry.key_type == OVRTX_CONFIG_KEY_TYPE_STRING &&
                entry.key.string_key == OVRTX_CONFIG_BINARY_PACKAGE_ROOT_PATH) {
                const auto value = entry.value.string_value;
                if (value.length && !value.ptr) throw std::runtime_error("Invalid binary package root");
                root.assign(value.ptr ? value.ptr : "", value.length);
                if (root.find('\0') != std::string::npos) throw std::runtime_error("NUL in binary package root");
            }
        }
    }
    const std::string token = OVX_CONFIG_EXECUTABLE_DIR_TOKEN;
    for (size_t position = root.find(token); position != std::string::npos; position = root.find(token))
        root.replace(position, token.size(), executable_directory().string());
    return std::filesystem::absolute(root.empty() ? provider_directory() : std::filesystem::path(root)).lexically_normal();
}

class SchemaPaths {
public:
    std::filesystem::path root(const ovrtx_config_t* config) {
        (void)get(config);
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_root;
    }

    const std::vector<std::string>& get(const ovrtx_config_t* config) {
        const auto requested = schema_root(config);
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_pinned) {
            if (requested != m_root && !m_warned) {
                // logging: allow fprintf - public ABI provider cannot require internal logging services.
                std::fprintf(stderr, "[ovrtx-gl] Schema root is already pinned; retaining the first selected package.\n");
                m_warned = true;
            }
            return m_paths;
        }
        std::vector<std::string> paths;
        for (const char* name : {"omni_nurec_types", "omni_sensors", "omni_lens_distortion", "physical_lighting",
                                 "omni_dome_light", "omni_projectors", "usd_particle_field", "omni_playback",
                                 "omni_semantics", "rtx_settings"}) {
            auto path = requested / "usd_plugins" / name;
            if (std::string(name) == "rtx_settings") {
                if (const char* settings = std::getenv("OMNI_USD_RTX_SETTINGS_PATH"))
                    path = requested / "usd_plugins" / settings;
            }
            // Only publish actual directories from the selected runtime.
            if (std::filesystem::is_directory(path)) paths.push_back(path.string());
        }
        m_paths = std::move(paths);
        m_root = requested;
        m_pinned = true;
        return m_paths;
    }

private:
    std::mutex m_mutex;
    bool m_pinned = false;
    bool m_warned = false;
    std::filesystem::path m_root;
    std::vector<std::string> m_paths;
};

inline void append_environment_paths(const char* key, const std::vector<std::string>& paths) {
#ifdef _WIN32
    constexpr char separator = ';';
#else
    constexpr char separator = ':';
#endif
    const char* prior = std::getenv(key);
    std::string value = prior ? prior : "";
    for (const auto& path : paths) {
        const std::string delimited = separator + value + separator;
        if (delimited.find(separator + path + separator) != std::string::npos) continue;
        if (!value.empty()) value += separator;
        value += path;
    }
#ifdef _WIN32
    if (_putenv_s(key, value.c_str())) throw std::runtime_error("Cannot register USD schema paths");
#else
    if (setenv(key, value.c_str(), 1)) throw std::runtime_error("Cannot register USD schema paths");
#endif
}

} // namespace ovrtx_ovgl
