// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

/**
 * @file
 * @brief Optional NVTX and duration-recording regions for native code.
 * @details ISAACSIM_PROFILE_CATEGORY() and ISAACSIM_PROFILE_REGION() annotate operations without linking
 * ovperf-collector. The isaacsim.common.profiling library loads a compatible collector at runtime, so every module
 * shares one collector, and regions do nothing when none is installed. Building against this header needs the
 * collector's C headers, which the SDK ships; set OVPC_ENABLE_INSTRUMENTATION to 0 to compile regions out. Use the
 * macros, not the types in the details namespace; getProfilingApi() reports whether a collector loaded.
 */

#include <isaacsim/common/profiling/CollectorVersion.h>
#include <isaacsim/common/profiling/Export.h>
#include <ovperf_collector/ovperf_regions.h>

#include <cstdint>
#include <string>

#ifndef DOXYGEN_SHOULD_SKIP_THIS
// Inline region code shares ovpc_region_t with the library, so the collector headers must match its build.
static_assert(OVPC_VERSION_MAJOR == ISAACSIM_COMMON_PROFILING_COLLECTOR_VERSION_MAJOR &&
                  OVPC_VERSION_MINOR == ISAACSIM_COMMON_PROFILING_COLLECTOR_VERSION_MINOR,
              "ovperf_collector headers differ from the major/minor version isaacsim.common.profiling was built with");
#endif

namespace isaacsim
{
namespace common
{
namespace profiling
{

/**
 * @brief Collector entry points resolved at runtime.
 * @details The SDK types keep the dynamically resolved ABI aligned with the build pin. A collector whose major/minor
 * version differs from the build headers is rejected, and every pointer stays null. Inline region code reads these
 * members, so removing, reordering or retyping them breaks compatibility with code built against an earlier SDK.
 */
struct ProfilingApi
{
    /** @brief `ovpc_category_register`, or null without a compatible collector. */
    decltype(&ovpc_category_register) registerCategory = nullptr;
    /** @brief `ovpc_region_enabled_modes`, or null without a compatible collector. */
    decltype(&ovpc_region_enabled_modes) getEnabledModes = nullptr;
    /** @brief `ovpc_region_begin_into`, or null without a compatible collector. */
    decltype(&ovpc_region_begin_into) beginRegion = nullptr;
    /** @brief `ovpc_region_end`, or null without a compatible collector. */
    decltype(&ovpc_region_end) endRegion = nullptr;
};

/**
 * @brief Return the process-wide collector API, loaded on first use.
 * @details Availability is fixed by the first call, so load or configure the collector before running annotated work.
 * @return The resolved entry points; every pointer is null when no compatible collector is available.
 */
ISAACSIM_COMMON_PROFILING_API const ProfilingApi& getProfilingApi() noexcept;

// The details types and helper macros implement the region macros; the API reference documents only the macros.
#ifndef DOXYGEN_SHOULD_SKIP_THIS
namespace details
{

/**
 * @brief A registered collector category; use ISAACSIM_PROFILE_CATEGORY().
 * @details Mirrors `ovpc::Category`, which links the collector at build time, but dispatches through
 * getProfilingApi() so the collector stays optional.
 */
class ProfilingCategory
{
public:
    /**
     * @brief Register a category with the collector, if one is available.
     * @param[in] name Category name.
     */
    explicit ProfilingCategory(const char* name) noexcept
    {
        const auto& api = getProfilingApi();
        if (api.registerCategory)
        {
            m_id = api.registerCategory(name);
        }
    }

    /**
     * @brief Return the collector's category id.
     * @return The id, or -1 without a collector.
     */
    ovpc_category_t getId() const noexcept
    {
        return m_id;
    }

private:
    ovpc_category_t m_id = -1;
};

/**
 * @brief Return the requested modes the collector enables for a category.
 * @param[in] category Registered category.
 * @param[in] modes Requested `OVPC_INSTRUMENT_*` modes.
 * @return The enabled subset of @p modes, or 0 without a collector.
 */
inline uint32_t getEnabledProfilingModes(const ProfilingCategory& category, uint32_t modes) noexcept
{
    const auto& api = getProfilingApi();
    return api.getEnabledModes ? api.getEnabledModes(category.getId(), modes) & modes : 0;
}

/**
 * @brief A borrowed region name.
 * @details The referenced storage must outlive the ProfilingRegion constructor, which holds for any expression in the
 * region declaration, including temporaries.
 */
class ProfilingName
{
public:
    /**
     * @brief Borrow a C string.
     * @param[in] name Region name.
     */
    explicit ProfilingName(const char* name) noexcept : m_name(name)
    {
    }

    /**
     * @brief Borrow a string's characters.
     * @param[in] name Region name.
     */
    explicit ProfilingName(const std::string& name) noexcept : m_name(name.c_str())
    {
    }

    /**
     * @brief Return the borrowed name.
     * @return The name.
     */
    const char* get() const noexcept
    {
        return m_name;
    }

private:
    const char* m_name;
};

#    if !OVPC_ENABLE_INSTRUMENTATION
/** @brief Declared only; named in the unevaluated argument check of a compiled-out ISAACSIM_PROFILE_REGION(). */
char checkProfilingArguments(uint32_t modes, ProfilingName name);
#    endif

/** @brief An open collector region that ends on destruction; use ISAACSIM_PROFILE_REGION(). */
class ProfilingRegion
{
public:
    /**
     * @brief Begin a region when any mode is enabled.
     * @param[in] category Registered category.
     * @param[in] enabledModes Modes from getEnabledProfilingModes(); 0 opens no region.
     * @param[in] name Region name, which the collector reads and does not retain.
     */
    ProfilingRegion(const ProfilingCategory& category, uint32_t enabledModes, ProfilingName name) noexcept
    {
        if (enabledModes)
        {
            getProfilingApi().beginRegion(&m_region, category.getId(), name.get(), enabledModes, 0, 0);
        }
    }

    /** @brief End the region if it is open. */
    ~ProfilingRegion()
    {
        if (m_region.active)
        {
            getProfilingApi().endRegion(&m_region);
        }
    }

    ProfilingRegion(const ProfilingRegion&) = delete;
    ProfilingRegion& operator=(const ProfilingRegion&) = delete;

private:
    ovpc_region_t m_region{};
};

} // namespace details
#endif // DOXYGEN_SHOULD_SKIP_THIS
} // namespace profiling
} // namespace common
} // namespace isaacsim

#ifndef DOXYGEN_SHOULD_SKIP_THIS
#    define ISAACSIM_PROFILE_JOIN_IMPL(a, b) a##b
#    define ISAACSIM_PROFILE_JOIN(a, b) ISAACSIM_PROFILE_JOIN_IMPL(a, b)
// Rejects a region without a name in both build modes, without evaluating it. The static_assert refers to the alias
// declared before it, so in an unbraced if/else or loop body, where only the alias would be conditional, the
// compiler reports the undeclared isaacsim_profile_region_requires_braced_scope_N.
#    define ISAACSIM_PROFILE_REQUIRE_NAME(check, ...)                                                                  \
        using check = char;                                                                                            \
        static_assert(sizeof(check) == 1 && sizeof(#__VA_ARGS__) > 1, "ISAACSIM_PROFILE_REGION requires a name")
#endif // DOXYGEN_SHOULD_SKIP_THIS

#if OVPC_ENABLE_INSTRUMENTATION || defined(DOXYGEN_BUILD)
/**
 * @brief Declare a function-local static category, registered on the first pass through the declaration.
 * @param variable Name of the category variable.
 * @param name Category name.
 */
#    define ISAACSIM_PROFILE_CATEGORY(variable, name)                                                                  \
        static const ::isaacsim::common::profiling::details::ProfilingCategory variable(name)
/**
 * @brief Open a region until the end of the enclosing scope; use it as a statement in a braced scope.
 * @details The name, after the modes, is evaluated in the enclosing function only when a requested mode is enabled,
 * and may be any `const char*` or `std::string` expression; temporaries in it stay alive until the collector has read
 * the name. The category and modes are evaluated once. A missing name or an unbraced if/else or loop body fails to
 * compile.
 * @param category Category declared with ISAACSIM_PROFILE_CATEGORY().
 * @param modes Requested `OVPC_INSTRUMENT_*` modes.
 * @param ... Region name, a `const char*` or `std::string` expression.
 */
#    define ISAACSIM_PROFILE_REGION(category, modes, ...)                                                              \
        ISAACSIM_PROFILE_REQUIRE_NAME(                                                                                 \
            ISAACSIM_PROFILE_JOIN(isaacsim_profile_region_requires_braced_scope_, __COUNTER__), __VA_ARGS__);          \
        ISAACSIM_PROFILE_REGION_IMPL(ISAACSIM_PROFILE_JOIN(isaacsim_region_, __COUNTER__), category, modes, __VA_ARGS__)
#    ifndef DOXYGEN_SHOULD_SKIP_THIS
#        define ISAACSIM_PROFILE_REGION_IMPL(region, category, modes, ...)                                             \
            const auto& ISAACSIM_PROFILE_JOIN(region, _category) = (category);                                         \
            const uint32_t ISAACSIM_PROFILE_JOIN(region, _modes) =                                                     \
                ::isaacsim::common::profiling::details::getEnabledProfilingModes(                                      \
                    ISAACSIM_PROFILE_JOIN(region, _category), (modes));                                                \
            const ::isaacsim::common::profiling::details::ProfilingRegion region(                                      \
                ISAACSIM_PROFILE_JOIN(region, _category), ISAACSIM_PROFILE_JOIN(region, _modes),                       \
                ISAACSIM_PROFILE_JOIN(region, _modes) ?                                                                \
                    ::isaacsim::common::profiling::details::ProfilingName(__VA_ARGS__) :                               \
                    ::isaacsim::common::profiling::details::ProfilingName(static_cast<const char*>(nullptr)))
#    endif // DOXYGEN_SHOULD_SKIP_THIS
#else
// Compiled out: neither the category nor the region arguments are evaluated. The modes and name appear only in an
// unevaluated sizeof, which checks their conversions like the enabled build and keeps locals that only feed them used.
// Unevaluated operands differ in two ways: under C++17 they cannot contain lambda expressions, and a lambda body may
// name an uncaptured local there. The category macro is removed, so the category is not referenced.
#    define ISAACSIM_PROFILE_CATEGORY(variable, name)
#    define ISAACSIM_PROFILE_REGION(category, modes, ...)                                                              \
        ISAACSIM_PROFILE_REQUIRE_NAME(                                                                                 \
            ISAACSIM_PROFILE_JOIN(isaacsim_profile_region_requires_braced_scope_, __COUNTER__), __VA_ARGS__);          \
        static_assert(sizeof(::isaacsim::common::profiling::details::checkProfilingArguments(                          \
                          (modes), ::isaacsim::common::profiling::details::ProfilingName(__VA_ARGS__))) == 1,          \
                      "")
#endif
