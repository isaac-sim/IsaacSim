// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace ovrtx_ovgl {

inline void set_environment(const char* key, const std::string& value, bool only_if_unset = false) {
    if (only_if_unset && std::getenv(key)) return;
#ifdef _WIN32
    if (_putenv_s(key, value.c_str())) throw std::runtime_error("Cannot prepare pre-USD environment");
#else
    if (setenv(key, value.c_str(), 1)) throw std::runtime_error("Cannot prepare pre-USD environment");
#endif
}

// Public registration's lightweight defaults mirror the RTX loader. No USD,
// Carb settings, MDL compiler, renderer, or plugin is loaded by this operation.
inline void prepare_pre_usd_environment(const std::filesystem::path& root) {
#ifdef NDEBUG
    set_environment("TF_ENV_SETTING_ALERTS_ENABLED", "0");
#endif
    set_environment("USDSHADE_OLD_MDL_SCHEMA_SUPPORT", "1");
    set_environment("HD_ENABLE_MULTITHREADED_NON_MATERIAL_SPRIM_SYNC", "1");
    set_environment("HD_ENABLE_SCENE_INDEX_EMULATION", "0");
    set_environment("OMNI_USD_RESOLVER_MDL_BUILTIN_BYPASS", "1");
    set_environment("USDIMAGINGGL_ENGINE_ENABLE_SCENE_INDEX", "0");
#ifdef _WIN32
    constexpr char separator = ';';
#else
    constexpr char separator = ':';
#endif
    // Another renderer library in the process may already have named its MaterialX standard library. Keep its value:
    // a second copy of the standard library would load duplicate definitions. Name only directories that exist,
    // testing the same normalized path that is published (a symlinked root resolves ".." differently).
    std::string materialx;
    for (const auto& candidate : {root / "../../library/materialx", root / "library/materialx"}) {
        const auto library = candidate.lexically_normal();
        std::error_code error;
        if (!std::filesystem::is_directory(library, error)) continue;
        if (!materialx.empty()) materialx += separator;
        materialx += library.string();
    }
    if (!materialx.empty()) set_environment("PXR_MTLX_STDLIB_SEARCH_PATHS", materialx, true);

    const auto mdl = root / "mdl";
    std::vector<std::filesystem::path> search_roots{mdl, root / "../../mdl"};
    // Keep in parity with rendering/include/common/MdlLibrarySearchPaths.h,
    // without making the public provider depend on an internal include tree.
    for (const auto& library : {root / "../../library", root / "library"})
        for (const char* relative : {"mdl/Base/", "mdl/Ue4/", "mdl/Aperture/", "mdl/VRay/",
                                     "mdl/Volume/", "mdl/mdl/", "mdl/omniverse_exts/", "materialx/mdl/"})
            search_roots.push_back((library / relative).lexically_normal());
    std::set<std::string> identifiers;
    for (const auto& search_root : search_roots) {
        std::error_code error;
        if (!std::filesystem::is_directory(search_root, error)) continue;
        const auto options = std::filesystem::directory_options::skip_permission_denied;
        std::filesystem::recursive_directory_iterator iterator(search_root, options, error), end;
        while (!error && iterator != end) {
            if (iterator->is_regular_file(error) && !error && iterator->path().extension() == ".mdl")
                identifiers.insert(iterator->path().lexically_relative(search_root).generic_string());
            error.clear();
            iterator.increment(error);
        }
    }
    // Missing package resources must not erase the resolver's compiled fallback. Another renderer library may
    // already have listed its builtins; add the identifiers it does not name, after its own. Windows limits an
    // environment value to 32,767 characters, so a merged list that would not fit leaves the existing one in place;
    // the provider's own list is assumed to fit.
    constexpr size_t max_environment_value = 32766;
    if (!identifiers.empty()) {
        std::string value;
        std::set<std::string> listed;
        if (const char* existing = std::getenv("OMNI_USD_RESOLVER_MDL_BUILTIN_PATHS"); existing && *existing) {
            value = existing;
            for (size_t start = 0; start <= value.size();) {
                const size_t end = std::min(value.find(',', start), value.size());
                listed.insert(value.substr(start, end - start));
                start = end + 1;
            }
        }
        for (const auto& identifier : identifiers) {
            if (listed.count(identifier)) continue;
            if (!value.empty() && value.back() != ',') value += ',';
            value += identifier;
        }
        if (listed.empty() || value.size() <= max_environment_value)
            set_environment("OMNI_USD_RESOLVER_MDL_BUILTIN_PATHS", value);
    }
    set_environment("MDL_SYSTEM_PATH", mdl.string(), true);
    set_environment("MDL_USER_PATH", mdl.string(), true);
}

} // namespace ovrtx_ovgl
