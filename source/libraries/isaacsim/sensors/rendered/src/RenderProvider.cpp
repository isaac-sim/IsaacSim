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

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/sensors/interfaces/SensorProvider.hpp>
#include <isaacsim/sensors/interfaces/Strings.hpp>
#include <isaacsim/sensors/rendered/RenderProvider.hpp>
#include <ovrtx/ovrtx.h>
#include <ovsensors/ovsensors_provider_ovrtx.h>
#include <ovsensors/ovsensors_types.h>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>

namespace isaacsim
{
namespace sensors
{
namespace rendered
{
namespace
{

namespace interfaces = common::interfaces;

const common::logging::Logger g_kLogger("isaacsim.sensors.rendered");

/** The OVRTX major version that the ovsensors OVRTX provider requires of a renderer library. */
constexpr std::uint32_t g_kProviderOvrtxMajor = ISAACSIM_SENSORS_RENDERED_OVRTX_MAJOR;
/** The OVRTX minor version that the ovsensors OVRTX provider requires of a renderer library. */
constexpr std::uint32_t g_kProviderOvrtxMinor = ISAACSIM_SENSORS_RENDERED_OVRTX_MINOR;

// Whether a library that ovsensors refuses for its OVRTX version is released; see makeRenderProvider(). Unloading such
// a library has been checked on Linux only.
#if defined(__linux__)
constexpr bool g_kReleasesLibrariesOfAnotherVersion = true;
#else
constexpr bool g_kReleasesLibrariesOfAnotherVersion = false;
#endif

/** The OVRTX version that a renderer library implements. */
struct OvrtxVersion
{
    std::uint32_t major = 0;
    std::uint32_t minor = 0;
    std::uint32_t patch = 0;
};

/** Destroy the OVRTX provider and its renderer. */
void destroyRenderProvider(ovsensors_provider_t bundle)
{
    if (ovsensors_provider_ovrtx_destroy(&bundle) != OVSENSORS_API_SUCCESS)
    {
        // The OVRTX provider keeps its renderer resident; the bundle is consumed either way.
        ISAACSIM_LOG_ERROR(g_kLogger, "could not destroy the renderer of a rendered provider");
    }
}

/** What a renderer library reports before the provider is created over it. */
struct LibraryReport
{
    /** The OVRTX version the library implements, or no value if it does not export ovrtx_get_version. */
    std::optional<OvrtxVersion> version;
    /** The calling thread's last OVRTX error, read right after the version from a library of the required version. */
    std::string lastError;
};

/**
 * Read the calling thread's last OVRTX error from a renderer library.
 *
 * @return The error, or an empty string if there is none or the library does not export ovrtx_get_last_error.
 */
std::string getLastOvrtxError(const common::system::SharedLibrary& library)
{
    const auto getLastError =
        reinterpret_cast<decltype(&::ovrtx_get_last_error)>(library.getSymbol("ovrtx_get_last_error"));
    return getLastError != nullptr ? sensors::interfaces::toString(getLastError()) : std::string();
}

/**
 * Tell whether a library implements the OVRTX C ABI at another major or minor version than the provider requires, so
 * the provider refuses it at its ABI check, before it creates a renderer.
 *
 * @param[in] version The OVRTX version the library implements, or no value if it does not export ovrtx_get_version.
 */
bool implementsAnotherVersion(const std::optional<OvrtxVersion>& version) noexcept
{
    return version && (version->major != g_kProviderOvrtxMajor || version->minor != g_kProviderOvrtxMinor);
}

/**
 * Ask a renderer library which OVRTX version it implements and, if it is the version the provider requires, read its
 * last error afterwards. A library of another version is asked nothing else, as ovsensors asks it nothing else.
 *
 * @details Not every library clears the calling thread's last error when it reports its version (OVRTX 0.7 does not),
 * so the error read here can be an earlier call's, which a failed creation leaves unchanged.
 */
LibraryReport readLibrary(const common::system::SharedLibrary& library)
{
    LibraryReport report;
    const auto getVersion = reinterpret_cast<decltype(&::ovrtx_get_version)>(library.getSymbol("ovrtx_get_version"));
    if (getVersion == nullptr)
    {
        return report;
    }
    OvrtxVersion version;
    getVersion(&version.major, &version.minor, &version.patch);
    report.version = version;
    if (!implementsAnotherVersion(report.version))
    {
        report.lastError = getLastOvrtxError(library);
    }
    return report;
}

/**
 * Describe why ovsensors could not create the provider over a library, from what the library reports.
 *
 * @param[in] library The library.
 * @param[in] before What the library reported before the provider was created. An error that the creation leaves
 * unchanged is not reported as its cause: it can be an earlier call's.
 */
std::string describeFailedCreate(const common::system::SharedLibrary& library, const LibraryReport& before)
{
    if (!before.version)
    {
        return "the library does not export ovrtx_get_version, so it does not implement the OVRTX C ABI";
    }
    const OvrtxVersion& version = *before.version;
    const std::string implemented = "the library implements OVRTX " + std::to_string(version.major) + "." +
                                    std::to_string(version.minor) + "." + std::to_string(version.patch);
    if (implementsAnotherVersion(before.version))
    {
        return implemented + ", and the provider requires OVRTX " + std::to_string(g_kProviderOvrtxMajor) + "." +
               std::to_string(g_kProviderOvrtxMinor);
    }
    const std::string error = getLastOvrtxError(library);
    if (error.empty())
    {
        return implemented + " and reports no error, so it may lack an OVRTX entry point that the provider requires";
    }
    if (error == before.lastError)
    {
        return implemented +
               " and reports no new error, so it may lack an OVRTX entry point that the provider requires, or its "
               "renderer failed again as an earlier OVRTX call on this thread did: " +
               error;
    }
    return implemented + "; its renderer reports: " + error;
}

} // namespace

interfaces::Result<sensors::interfaces::SensorProviderHandle> makeRenderProvider(const std::string& library)
{
    if (!std::filesystem::path(library).is_absolute())
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                "rendered provider: the renderer library must be an absolute path: " + library });
    }
    if (library.find('\0') != std::string::npos)
    {
        // The loader would open the path up to the NUL character, while ovsensors refuses the whole path.
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument,
            "rendered provider: the renderer library path has a NUL character after " + std::string(library.c_str()) });
    }
    // The OVRTX provider unloads the library when it is destroyed, but a renderer registers handlers that run at
    // process exit, so its code must stay mapped: load the library once more and keep it loaded once a renderer may
    // have started, as renderer participants keep theirs.
    common::system::SharedLibrary pinned = common::system::SharedLibrary::open(library);
    if (!pinned.isLoaded())
    {
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                                          "rendered provider: could not load the renderer library " +
                                                              library + ": " + pinned.getError() });
    }
    // Read before the provider is created, so that an error the creation leaves unchanged is not reported as its cause.
    const LibraryReport before = readLibrary(pinned);
    sensors::interfaces::SensorProvider provider;
    const ovx_string_t path{ library.data(), library.size() };
    const ovsensors_api_status_t status = ovsensors_provider_ovrtx_create(path, nullptr, &provider.bundle);
    if (status != OVSENSORS_API_SUCCESS)
    {
        // On Linux, a library that implements the OVRTX C ABI at another major or minor version is released.
        // ovsensors refuses it at its ABI check, before it creates a renderer, and releases its own reference: only the
        // library's initializers and ovrtx_get_version have run. The exit handler that a renderer library is kept for
        // is the OVRTX runtime's (see ovrtx_shutdown() in ovrtx.h), and the runtime starts with a renderer or
        // ovrtx_initialize(). On Linux, loading the OVRTX 0.7, OpenGL and Vulkan libraries starts no thread, and an
        // OVRTX 0.6 library refused here is unmapped cleanly.
        //
        // Every other library stays loaded, as the renderer participant (ProviderBackend.cpp) keeps every library it
        // opens: a renderer that failed to start may have started the OVRTX runtime, a library that does not export
        // ovrtx_get_version may be no renderer at all, whose initializers may have started threads, and unloading has
        // not been checked on Windows.
        if (!(g_kReleasesLibrariesOfAnotherVersion && implementsAnotherVersion(before.version)))
        {
            pinned.keepLoaded();
        }
        std::string message = "rendered provider: ovsensors could not create the provider over " + library + " (" +
                              sensors::interfaces::statusName(status) + ")";
        if (status == OVSENSORS_API_INTERNAL)
        {
            // ovsensors reports a library it refuses and a renderer that fails to start alike, with no detail.
            message += ": " + describeFailedCreate(pinned, before);
        }
        return interfaces::Unexpected(interfaces::Status{ status == OVSENSORS_API_INVALID_ARGUMENT ?
                                                              interfaces::StatusCode::eInvalidArgument :
                                                              interfaces::StatusCode::eInternalError,
                                                          std::move(message) });
    }
    pinned.keepLoaded();
    provider.destroy = &destroyRenderProvider;
    provider.observesPhysicsBodies = true;
    // The renderer reads the stage; the participant publishes the frames through its WorldState.
    provider.writesStage = false;
    return sensors::interfaces::SensorProviderHandle(provider);
}

} // namespace rendered
} // namespace sensors
} // namespace isaacsim
