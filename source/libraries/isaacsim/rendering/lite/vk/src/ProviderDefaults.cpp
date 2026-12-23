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

// Isaac Sim's defaults for the renderer settings the provider reads from the environment, where they differ from the
// renderer's own. The provider sets them while it loads, before it creates a renderer or starts a thread, so they hold
// for every host that loads it. Each renderer reads a variable when it is created or on first use, never at load.
// Before glibc 2.41, setenv() is not safe against a concurrent getenv() on another thread; the renderer's own setenv()
// calls when a renderer first attaches to a stage share that limit.

#include <array>
#include <cstdlib>
#include <stdlib.h> // setenv() is POSIX, and _putenv_s() is Windows; neither is in <cstdlib>.

namespace
{

struct EnvironmentDefault
{
    const char* name;
    const char* value;
};

constexpr std::array<EnvironmentDefault, 6> g_kDefaults{ {
    // Environment lighting; scene-probe GI stays opt-in.
    { "OVR_INDIRECT_LIGHTING", "environment" },
    { "OVR_EDGE_AA", "0" },
    // Its few rays per pixel stay grainy until the camera and scene hold still long enough to accumulate.
    { "OVR_DIFFUSE_SKY_VISIBILITY", "0" },
    // Follow the UsdLux text: raw candela, or the solid-angle mean when normalize is authored.
    { "OVR_IES_NORMALIZE", "0" },
    // Keep the strict MDL bake audit.
    { "OVR_MDL_STATIC_STATE", "0" },
    { "OVR_MDL_URL_MIRROR", "0" },
} };

/** @brief Sets each default the environment leaves unset or empty; an empty value is treated as unset. */
bool setDefaults()
{
    for (const auto& setting : g_kDefaults)
    {
        const char* current = std::getenv(setting.name);
        if (current && *current)
        {
            continue;
        }
        // A failure leaves the renderer's own default, which still renders.
#if defined(_WIN32)
        static_cast<void>(_putenv_s(setting.name, setting.value));
#else
        static_cast<void>(setenv(setting.name, setting.value, 1));
#endif
    }
    return true;
}

[[maybe_unused]] const bool g_kDefaultsSet = setDefaults();

} // namespace
