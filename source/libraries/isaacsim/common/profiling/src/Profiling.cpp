// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>

#include <cstdint>
#include <filesystem>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace profiling
{
namespace
{

using system::getModulePath;
using system::SearchPolicy;
using system::SharedLibrary;
using system::SymbolBinding;
using system::SymbolScope;

ProfilingApi loadProfilingApi() noexcept
{
#if OVPC_ENABLE_INSTRUMENTATION
    try
    {
#    if defined(_WIN32)
        const char* libraryName = "ovperf_collector.dll";
#    else
        const char* libraryName = "libovperf_collector.so.0";
#    endif
        // Reuse a preloaded collector, or resolve the installed native and wheel layouts explicitly.
        auto library = SharedLibrary::findLoaded(libraryName);
        if (!library.isLoaded())
        {
            const auto module = getModulePath(reinterpret_cast<const void*>(&getProfilingApi));
            if (!module.empty())
            {
                const auto directory = std::filesystem::absolute(module).parent_path();
                std::vector<std::filesystem::path> candidates{ directory / libraryName };
#    if defined(_WIN32)
                // Wheels copy this DLL into every binding package's bindings directory, at any package depth.
                if (directory.filename() == "bindings")
                {
                    for (auto ancestor = directory.parent_path(); ancestor.has_relative_path();
                         ancestor = ancestor.parent_path())
                    {
                        if (ancestor.filename() == "isaacsim")
                        {
                            candidates.push_back(ancestor.parent_path() / "ovperf_collector" / libraryName);
                            break;
                        }
                    }
                }
#    else
                if (directory.filename() == "lib" && directory.parent_path().filename() == "isaacsim")
                {
                    candidates.push_back((directory / "../../ovperf_collector" / libraryName).lexically_normal());
                }
#    endif
                library = SharedLibrary::openFirst(
                    candidates, { SymbolBinding::eImmediate, SymbolScope::eLocal, SearchPolicy::eLibraryDirectory });
            }
        }
        if (!library.isLoaded())
        {
            return {};
        }

        // Region structs and entry points are only compatible within one major/minor collector release.
        const auto getVersion = library.getFunction<decltype(&ovpc_get_version)>("ovpc_get_version");
        uint32_t versionMajor = 0;
        uint32_t versionMinor = 0;
        uint32_t versionPatch = 0;
        getVersion(&versionMajor, &versionMinor, &versionPatch);
        if (versionMajor != OVPC_VERSION_MAJOR || versionMinor != OVPC_VERSION_MINOR)
        {
            return {};
        }

        ProfilingApi api;
        api.registerCategory = library.getFunction<decltype(api.registerCategory)>("ovpc_category_register");
        api.getEnabledModes = library.getFunction<decltype(api.getEnabledModes)>("ovpc_region_enabled_modes");
        api.beginRegion = library.getFunction<decltype(api.beginRegion)>("ovpc_region_begin_into");
        api.endRegion = library.getFunction<decltype(api.endRegion)>("ovpc_region_end");
        // Active regions and static categories can outlive module teardown.
        library.keepLoaded();
        return api;
    }
    catch (...)
    {
        // Profiling is optional, including when an installed runtime is unusable or incompatible.
        return {};
    }
#else
    return {};
#endif
}

} // namespace

const ProfilingApi& getProfilingApi() noexcept
{
    // Availability is fixed on the first annotated operation. Load/configure the collector before running workloads.
    static const ProfilingApi s_kApi = loadProfilingApi();
    return s_kApi;
}

} // namespace profiling
} // namespace common
} // namespace isaacsim
