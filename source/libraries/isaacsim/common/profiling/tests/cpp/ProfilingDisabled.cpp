// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Compile this translation unit as an OVPC_ENABLE_INSTRUMENTATION=0 build regardless of the build option. Only the
// macros depend on the switch, so the shared types stay identical across translation units.
#undef OVPC_ENABLE_INSTRUMENTATION
#define OVPC_ENABLE_INSTRUMENTATION 0

#include <doctest/doctest.h>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <cstdint>
#include <string>

namespace
{
int g_categoryNameReads = 0;
int g_regionArgumentReads = 0;

[[maybe_unused]] const char* readCategoryName()
{
    ++g_categoryNameReads;
    return "isaacsim.common.test";
}

[[maybe_unused]] uint32_t readModes()
{
    ++g_regionArgumentReads;
    return OVPC_INSTRUMENT_NVTX;
}

[[maybe_unused]] const char* readLabel()
{
    ++g_regionArgumentReads;
    return "operation";
}
}

TEST_CASE("Compiled-out profiling macros evaluate no arguments")
{
    ISAACSIM_PROFILE_CATEGORY(category, readCategoryName());
    ISAACSIM_PROFILE_REGION(category, readModes(), readLabel());
    ISAACSIM_PROFILE_REGION(category, readModes(), std::string{ readLabel(), 9 });
    CHECK(g_categoryNameReads == 0);
    CHECK(g_regionArgumentReads == 0);
}
