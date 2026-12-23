// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// A test fixture for optional native binding. It has no instrumentation of its own. Compile definitions build
// incompatible variants: ISAACSIM_TEST_COLLECTOR_VERSION_SKEW reports another minor version and
// ISAACSIM_TEST_COLLECTOR_MISSING_SYMBOL omits ovpc_region_begin_into.
#include <ovperf_collector/ovperf_regions.h>

#include <cstdint>
#include <cstring>

namespace
{
constexpr ovpc_category_t g_kEnabledCategory = 7;
constexpr ovpc_category_t g_kDisabledCategory = 8;
constexpr ovpc_category_t g_kNvtxOnlyCategory = 9;

int g_completedRegions = 0;
uint32_t g_lastBeginModes = 0;
const char* g_lastBeginName = nullptr;
}

extern "C"
{
    OVPC_API void ovpc_get_version(uint32_t* major, uint32_t* minor, uint32_t* patch)
    {
        *major = OVPC_VERSION_MAJOR;
#if defined(ISAACSIM_TEST_COLLECTOR_VERSION_SKEW)
        *minor = OVPC_VERSION_MINOR + 1;
#else
        *minor = OVPC_VERSION_MINOR;
#endif
        *patch = 0;
    }

    OVPC_API ovpc_category_t ovpc_category_register(const char* name)
    {
        if (std::strcmp(name, "isaacsim.common.test") == 0)
        {
            return g_kEnabledCategory;
        }
        if (std::strcmp(name, "isaacsim.common.test.disabled") == 0)
        {
            return g_kDisabledCategory;
        }
        if (std::strcmp(name, "isaacsim.common.test.nvtx") == 0)
        {
            return g_kNvtxOnlyCategory;
        }
        return -1;
    }

    OVPC_API uint32_t ovpc_region_enabled_modes(ovpc_category_t category, uint32_t modes)
    {
        if (category == g_kEnabledCategory)
        {
            return modes;
        }
        // The NVTX-only category also reports an unrequested mode, which the bridge must mask off.
        return category == g_kNvtxOnlyCategory ? (modes & OVPC_INSTRUMENT_NVTX) | OVPC_INSTRUMENT_TIMING : 0;
    }

#if !defined(ISAACSIM_TEST_COLLECTOR_MISSING_SYMBOL)
    OVPC_API void ovpc_region_begin_into(
        ovpc_region_t* region, ovpc_category_t category, const char* name, uint32_t modes, uint32_t, uint32_t)
    {
        *region = {};
        g_lastBeginModes = modes;
        g_lastBeginName = name;
        region->active = (category == g_kEnabledCategory || category == g_kNvtxOnlyCategory) &&
                         (modes == OVPC_INSTRUMENT_NVTX || modes == (OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD)) &&
                         std::strcmp(name, "operation") == 0;
    }
#endif

    OVPC_API double ovpc_region_end(ovpc_region_t* region)
    {
        if (region->active)
        {
            ++g_completedRegions;
            region->active = 0;
        }
        return 0;
    }

    OVPC_API int getCompletedRegions()
    {
        return g_completedRegions;
    }

    OVPC_API const char* getLastBeginName()
    {
        return g_lastBeginName;
    }

    OVPC_API uint32_t getLastBeginModes()
    {
        return g_lastBeginModes;
    }
}
