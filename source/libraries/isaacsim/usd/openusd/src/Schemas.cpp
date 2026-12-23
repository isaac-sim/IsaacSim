// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "details/SchemaRegistration.hpp"

#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <pxr/base/js/value.h>
#include <pxr/base/plug/plugin.h>
#include <pxr/base/plug/registry.h>
#include <pxr/pxr.h>

#include <cstddef>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>
#if defined(_WIN32)
#    include <vector>
#endif

namespace
{

namespace logging = isaacsim::common::logging;

std::filesystem::path getSharedLibraryDirectory()
{
    return isaacsim::common::system::getModulePath(reinterpret_cast<const void*>(&getSharedLibraryDirectory)).parent_path();
}

#if defined(_WIN32)
bool registerPluginRoot(const logging::Logger& logger, const std::filesystem::path& searchPath, const char* description)
{
    std::error_code errorCode;
    if (!std::filesystem::is_regular_file(searchPath / "plugInfo.json", errorCode))
    {
        return false;
    }

    const std::string pluginPath = searchPath.lexically_normal().string();
    ISAACSIM_REPORT(logger, "Registering {}: {}", description, pluginPath);
    PXR_NS::PlugRegistry::GetInstance().RegisterPlugins({ pluginPath });
    return true;
}
#endif

struct UsdSchemaRegistration
{
    UsdSchemaRegistration()
    {
        const logging::Logger logger("isaacsim.usd.openusd");
        const std::filesystem::path sharedLibraryDirectory = getSharedLibraryDirectory();

#if defined(_WIN32)
        // OpenUSD normally discovers these manifests through its package
        // layout. Native Windows tests and installed executables copy the DLLs
        // beside the executable, so register the staged core manifest before
        // anything asks Ar for its default resolver.
        const std::vector<std::filesystem::path> openUsdSearchPaths = {
            sharedLibraryDirectory / "usd",
            sharedLibraryDirectory / ".." / "lib" / "usd",
        };
        bool registeredOpenUsd = false;
        for (const std::filesystem::path& searchPath : openUsdSearchPaths)
        {
            if (registerPluginRoot(logger, searchPath, "OpenUSD plugins"))
            {
                registeredOpenUsd = true;
                break;
            }
        }
        if (!registeredOpenUsd)
        {
            ISAACSIM_LOG_WARNING(logger, "No OpenUSD plugin manifest found beside {}", sharedLibraryDirectory.string());
        }
#endif

        const std::filesystem::path searchPath = sharedLibraryDirectory / "third-party-schemas";
        size_t registeredSchemas = 0;
        std::error_code errorCode;
        for (const auto& entry : std::filesystem::recursive_directory_iterator(searchPath, errorCode))
        {
            if (!entry.is_directory())
            {
                continue;
            }
            if (!std::filesystem::exists(entry.path() / "plugInfo.json"))
            {
                continue;
            }
            const std::string schemaPath = entry.path().string();
            ISAACSIM_REPORT(logger, "Registering third-party schema: {}", schemaPath);
            PXR_NS::PlugRegistry::GetInstance().RegisterPlugins({ schemaPath });
            registeredSchemas++;
        }
        const auto sensorPlugin = PXR_NS::PlugRegistry::GetInstance().GetPluginWithName("isaacSensorSchema");
        if (!sensorPlugin)
        {
            throw std::runtime_error("Bundled physics sensor schema plugin is missing");
        }
        const auto metadata = sensorPlugin->GetMetadata();
        const auto version = metadata.find("IsaacPhysicsSensorSchemaVersion");
        if (version == metadata.end() || !version->second.IsInt() || version->second.GetInt64() != 1)
        {
            throw std::runtime_error(
                "Incompatible isaacSensorSchema plugin is already registered at " + sensorPlugin->GetResourcePath() +
                ". Remove legacy sensor schema plugins (including older isaacsim-robot-schema packages) and restart "
                "the process. Existing sensor USD assets do not need to be removed.");
        }
        if (!registeredSchemas)
        {
            ISAACSIM_LOG_WARNING(logger, "No third-party schemas found in {}", searchPath.string());
        }
    }
};

} // namespace

namespace isaacsim
{
namespace usd
{
namespace openusd
{
namespace details
{
void ensureSchemasRegistered()
{
    // A binding-enabled library may resolve USD from its host instead of DT_NEEDED edges.
    // Global construction can therefore precede USD's own type registration in a native host.
    static const UsdSchemaRegistration s_kRegistration;
}
} // namespace details
} // namespace openusd
} // namespace usd
} // namespace isaacsim
