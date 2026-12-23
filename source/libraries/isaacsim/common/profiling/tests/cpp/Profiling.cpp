// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <utility>

using isaacsim::common::system::SharedLibrary;
using namespace isaacsim::common::profiling;
using namespace isaacsim::common::profiling::details;

namespace
{
#if defined(_WIN32)
constexpr const char* g_kCollectorName = "ovperf_collector.dll";
#else
constexpr const char* g_kCollectorName = "libovperf_collector.so.0";
#endif

// Overwrites its name on destruction, so a region that read it after destruction sees "xxxxxxxxx", not "operation".
struct ScribbledName
{
    std::string name;

    ~ScribbledName()
    {
        std::fill(name.begin(), name.end(), 'x');
    }

    const std::string& get() const
    {
        return name;
    }

    const char* getCString() const
    {
        return name.c_str();
    }
};
}

TEST_CASE("Optional profiling supports an absent or preloaded collector")
{
    // ISAACSIM_TEST_COLLECTOR preloads a fixture; ISAACSIM_TEST_EXPECT_COLLECTOR expects the bridge to find one;
    // ISAACSIM_TEST_EXPECT_COLLECTOR_REJECTED expects a loaded fixture to be rejected as incompatible.
    const char* collectorPath = std::getenv("ISAACSIM_TEST_COLLECTOR");
    const bool expectRejected = std::getenv("ISAACSIM_TEST_EXPECT_COLLECTOR_REJECTED") != nullptr;
    SharedLibrary collector;
    if (collectorPath)
    {
        collector = SharedLibrary::open(collectorPath);
        REQUIRE(collector.isLoaded());
    }
    if (!collectorPath && std::getenv("ISAACSIM_TEST_EXPECT_COLLECTOR"))
    {
        CHECK_FALSE(SharedLibrary::findLoaded(g_kCollectorName).isLoaded());
    }
    const auto& api = getProfilingApi();
    if (std::getenv("ISAACSIM_TEST_EXPECT_COLLECTOR_ABSENT") || expectRejected)
    {
        CHECK_FALSE(api.registerCategory);
        CHECK_FALSE(api.getEnabledModes);
        CHECK_FALSE(api.beginRegion);
        CHECK_FALSE(api.endRegion);
    }
    const bool expectCollector = !expectRejected && (collectorPath || std::getenv("ISAACSIM_TEST_EXPECT_COLLECTOR"));
    if (expectCollector)
    {
        REQUIRE(api.registerCategory);
    }

    const ProfilingCategory category("isaacsim.common.test");
    bool labelEvaluated = false;
    try
    {
        ISAACSIM_PROFILE_REGION(category, OVPC_INSTRUMENT_NVTX, (labelEvaluated = true, "operation"));
        throw std::runtime_error("workload error");
    }
    catch (const std::runtime_error&)
    {
    }
    bool combinedLabelEvaluated = false;
    {
        ISAACSIM_PROFILE_REGION(
            category, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, (combinedLabelEvaluated = true, "operation"));
    }
    // A loaded collector that filters the category off must not evaluate the label either.
    const ProfilingCategory disabledCategory("isaacsim.common.test.disabled");
    bool disabledLabelEvaluated = false;
    {
        ISAACSIM_PROFILE_REGION(disabledCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD,
                                (disabledLabelEvaluated = true, "operation"));
    }
    CHECK_FALSE(disabledLabelEvaluated);
    const ProfilingCategory nvtxCategory("isaacsim.common.test.nvtx");
    // The public macros accept std::string names and keep them alive until the collector has read them.
    bool macroLabelEvaluated = false;
    {
        ISAACSIM_PROFILE_CATEGORY(s_kMacroCategory, "isaacsim.common.test");
        ISAACSIM_PROFILE_REGION(
            s_kMacroCategory, OVPC_INSTRUMENT_NVTX, (macroLabelEvaluated = true, std::string("oper") + "ation"));
        ISAACSIM_PROFILE_REGION(s_kMacroCategory, OVPC_INSTRUMENT_NVTX, "operation");
    }
    if (!api.registerCategory)
    {
        CHECK_FALSE(labelEvaluated);
        CHECK_FALSE(combinedLabelEvaluated);
        CHECK_FALSE(macroLabelEvaluated);
    }
    if (expectCollector)
    {
        if (!collector.isLoaded())
        {
            collector = SharedLibrary::findLoaded(g_kCollectorName);
            REQUIRE(collector.isLoaded());
        }
        CHECK(labelEvaluated);
        CHECK(combinedLabelEvaluated);
        CHECK(macroLabelEvaluated);
        const auto getLastBeginModes = collector.getFunction<uint32_t (*)()>("getLastBeginModes");
        const auto getCompletedRegions = collector.getFunction<int (*)()>("getCompletedRegions");
        // Two regions on the shared category and two on the macro category; the disabled category adds none.
        CHECK(getCompletedRegions() == 4);
        // Only requested modes that the collector enables for the category reach the region.
        {
            ISAACSIM_PROFILE_REGION(nvtxCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "operation");
            CHECK(getLastBeginModes() == OVPC_INSTRUMENT_NVTX);
        }
        CHECK(getCompletedRegions() == 5);
        // Names reach the collector without copies, and temporaries in the name expression outlive its read.
        const auto getLastBeginName = collector.getFunction<const char* (*)()>("getLastBeginName");
        {
            ISAACSIM_PROFILE_CATEGORY(s_kNameCategory, "isaacsim.common.test");
            const std::string label = "operation";
            ISAACSIM_PROFILE_REGION(s_kNameCategory, OVPC_INSTRUMENT_NVTX, label);
            CHECK(getLastBeginName() == label.c_str());
            ISAACSIM_PROFILE_REGION(s_kNameCategory, OVPC_INSTRUMENT_NVTX, ScribbledName{ "operation" }.get());
            ISAACSIM_PROFILE_REGION(s_kNameCategory, OVPC_INSTRUMENT_NVTX, ScribbledName{ "operation" }.getCString());
            // Names with top-level commas and structured bindings are evaluated in the enclosing function too.
            ISAACSIM_PROFILE_REGION(s_kNameCategory, OVPC_INSTRUMENT_NVTX, std::string{ "operation", 9 });
            [[maybe_unused]] const auto [boundName, boundLength] = std::pair<const char*, int>{ "operation", 9 };
            ISAACSIM_PROFILE_REGION(s_kNameCategory, OVPC_INSTRUMENT_NVTX, (static_cast<void>(boundLength), boundName));
            // Names that depend on the enclosing function, such as __func__, are evaluated there.
            ISAACSIM_PROFILE_REGION(s_kNameCategory, OVPC_INSTRUMENT_NVTX, __func__);
            CHECK(std::string(getLastBeginName()) == __func__);
        }
        CHECK(getCompletedRegions() == 10);
    }
}
