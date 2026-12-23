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

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Period.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <numeric>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace details
{
/**
 * @brief Attribute and prim names of the OV Sim progression protocol, which executions in different processes use to
 * agree on simulation progress.
 * @details Every progression attribute has the prefix `__sp:`. Every endpoint prim is `/__sp/<participant name>`, and
 * the root prim `/__sp` carries the control and configuration values. Data prims never lie at or under `/__sp`, and
 * application attributes never use the prefix `__sp:`. Times are in nanoseconds; ordinals follow the mapping
 * `Z + N * t + p` with Z the time-zero ordinal and N the role count.
 */
namespace progression
{

/**
 * @brief Validate an optional output grid for scheduling and progression attributes.
 * @param[in,out] rate Requested output frequency. On success a supplied rate is reduced to lowest terms.
 * @return The corresponding period, no value for unrestricted output, or eInvalidArgument when the period or
 * signed progression attributes cannot represent the rate.
 */
inline Result<std::optional<Period>> normalizeOutputRate(std::optional<RationalRate>& rate)
{
    if (!rate)
    {
        return std::optional<Period>{};
    }
    auto period = Period::create(*rate);
    if (!period)
    {
        return Unexpected(period.getError());
    }
    const auto divisor = std::gcd(rate->numerator, rate->denominator);
    const RationalRate reduced{ rate->numerator / divisor, rate->denominator / divisor };
    constexpr auto maxPart = static_cast<uint64_t>(std::numeric_limits<int64_t>::max());
    if (reduced.numerator > maxPart || reduced.denominator > maxPart)
    {
        return Unexpected(Status{ StatusCode::eInvalidArgument, "Output rate exceeds the progression range", {} });
    }
    rate = reduced;
    return std::optional{ period.getValue() };
}

/** @brief Prefix of every progression attribute name. */
constexpr std::string_view g_kAttributePrefix{ "__sp:" };
/** @brief Root prim of the progression subtree, which carries the control and run-wide values. */
constexpr std::string_view g_kRootPrimPath{ "/__sp" };
/** @brief Prefix of every endpoint prim path: the root path and one separator. */
constexpr std::string_view g_kEndpointPrimPathPrefix{ "/__sp/" };
/** @brief Reserved participant name of the outside-in endpoint, which admits input from outside the simulation. */
constexpr std::string_view g_kOutsideInEndpointName{ "__oip" };
/** @brief Endpoint prim of the outside-in endpoint. */
constexpr std::string_view g_kOutsideInEndpointPrimPath{ "/__sp/__oip" };
/** @brief Reserved participant name of the control participant; no endpoint prim has this name. */
constexpr std::string_view g_kControlEndpointName{ "__cp" };

/** @brief Activation time of the initialization activation. No ordinary activation is negative. */
constexpr int64_t g_kInitializationTimeNs{ -1 };
/** @brief Run-until value that sets no run-until time. */
constexpr int64_t g_kNoRunUntilNs{ std::numeric_limits<int64_t>::max() };
/** @brief Staged output watermark of a participant that declares an initialization activation. */
constexpr int64_t g_kDeclarerStagedOutputWatermarkNs{ std::numeric_limits<int64_t>::min() };
/** @brief Staged next-activation minimum of an endpoint that holds no output batch. */
constexpr int64_t g_kNoNextActivationMinNs{ std::numeric_limits<int64_t>::min() };
/** @brief Deadline of an endpoint without one of its own, such as the outside-in endpoint. */
constexpr int64_t g_kNoDeadlineNs{ std::numeric_limits<int64_t>::max() };

/** @brief Every progression attribute, in the order of g_kAttributeSchema. */
enum class Attribute : uint8_t
{
    // Written once by staging.
    ePosition,
    eReactive,
    eExternalInputs,
    eInputs,
    eInitOrdinal,
    eTimeZeroOrdinal,
    eRoleCount,
    // Written by each endpoint.
    eOutputWatermarkNs,
    eOutputWatermarkOrdinal,
    eOutputTimesNs,
    eInputWatermarkNs,
    eNextActivationMinNs,
    eError,
    // Written by the participant through its step write.
    eDeadlineNs,
    eLatencyMinNs,
    // Control values on the root prim.
    eRequestedState,
    eRequestedRunUntilNs,
    eRunUntilNs,
    eRunState,
    eFailure,
    // Configuration values on the root prim.
    eRetentionWindowNs,
    eRunAheadLimitNs,
    eHoldHorizonNs,
    eHoldRearmMarginNs,
    eStallBudgetNs,
    eStallCheckPeriodNs,
    eFirstStallBudgetNs,
    // Declared rate of a fixed-rate participant, staged on its endpoint prim.
    eRateNumerator,
    eRateDenominator,
    // Declared rational output rate of a participant, staged on its endpoint prim when one is set.
    eOutputRateNumerator,
    eOutputRateDenominator,
    // Dimensionless divisor of `__sp:latencyMinNs`, which always travels with it.
    eLatencyMinDivisor,
    // Whether a fixed-rate participant has trailing outputs, staged on its endpoint prim when true.
    eTrailingOutputs,
};

/** @brief Number of progression attributes. */
constexpr size_t g_kAttributeCount{ static_cast<size_t>(Attribute::eTrailingOutputs) + 1 };

/** @brief Value type of one progression attribute, as one value per prim. */
enum class ValueType : uint8_t
{
    eInt64,
    eInt64Array,
    eBool,
    eString,
    eStringArray,
    eToken,
};

/** @brief Prim that carries an attribute. */
enum class PrimKind : uint8_t
{
    /** @brief The root prim `/__sp`. */
    eRoot,
    /** @brief An endpoint prim `/__sp/<name>`. */
    eEndpoint,
};

/** @brief Most frequent writer of an attribute. */
enum class Writer : uint8_t
{
    /** @brief Staging writes it once, in the initial world. */
    eStaging,
    /** @brief Each endpoint writes it on its own prim, in its step write or on an endpoint event. */
    eEndpoint,
    /** @brief The control participant or a tool writes it on the root prim. */
    eControl,
};

/** @brief One row of the progression schema. */
struct AttributeSchema
{
    /** @brief The attribute. */
    Attribute attribute;
    /** @brief Exact wire name. */
    std::string_view name;
    /** @brief Value type. */
    ValueType valueType;
    /** @brief Prim that carries it. */
    PrimKind prim;
    /** @brief Its most frequent writer. */
    Writer writer;
};

/** @brief The progression schema, indexed by Attribute. */
constexpr std::array<AttributeSchema, g_kAttributeCount> g_kAttributeSchema{ {
    { Attribute::ePosition, "__sp:position", ValueType::eInt64, PrimKind::eEndpoint, Writer::eStaging },
    { Attribute::eReactive, "__sp:reactive", ValueType::eBool, PrimKind::eEndpoint, Writer::eStaging },
    { Attribute::eExternalInputs, "__sp:externalInputs", ValueType::eBool, PrimKind::eEndpoint, Writer::eStaging },
    { Attribute::eInputs, "__sp:inputs", ValueType::eStringArray, PrimKind::eEndpoint, Writer::eStaging },
    { Attribute::eInitOrdinal, "__sp:initOrdinal", ValueType::eInt64, PrimKind::eEndpoint, Writer::eStaging },
    { Attribute::eTimeZeroOrdinal, "__sp:timeZeroOrdinal", ValueType::eInt64, PrimKind::eRoot, Writer::eStaging },
    { Attribute::eRoleCount, "__sp:roleCount", ValueType::eInt64, PrimKind::eRoot, Writer::eStaging },
    { Attribute::eOutputWatermarkNs, "__sp:outputWatermarkNs", ValueType::eInt64, PrimKind::eEndpoint, Writer::eEndpoint },
    { Attribute::eOutputWatermarkOrdinal, "__sp:outputWatermarkOrdinal", ValueType::eInt64, PrimKind::eEndpoint,
      Writer::eEndpoint },
    { Attribute::eOutputTimesNs, "__sp:outputTimesNs", ValueType::eInt64Array, PrimKind::eEndpoint, Writer::eEndpoint },
    { Attribute::eInputWatermarkNs, "__sp:inputWatermarkNs", ValueType::eInt64, PrimKind::eEndpoint, Writer::eEndpoint },
    { Attribute::eNextActivationMinNs, "__sp:nextActivationMinNs", ValueType::eInt64, PrimKind::eEndpoint,
      Writer::eEndpoint },
    { Attribute::eError, "__sp:error", ValueType::eString, PrimKind::eEndpoint, Writer::eEndpoint },
    { Attribute::eDeadlineNs, "__sp:deadlineNs", ValueType::eInt64, PrimKind::eEndpoint, Writer::eEndpoint },
    { Attribute::eLatencyMinNs, "__sp:latencyMinNs", ValueType::eInt64, PrimKind::eEndpoint, Writer::eEndpoint },
    { Attribute::eRequestedState, "__sp:requestedState", ValueType::eToken, PrimKind::eRoot, Writer::eControl },
    { Attribute::eRequestedRunUntilNs, "__sp:requestedRunUntilNs", ValueType::eInt64, PrimKind::eRoot, Writer::eControl },
    { Attribute::eRunUntilNs, "__sp:runUntilNs", ValueType::eInt64, PrimKind::eRoot, Writer::eControl },
    { Attribute::eRunState, "__sp:runState", ValueType::eToken, PrimKind::eRoot, Writer::eControl },
    { Attribute::eFailure, "__sp:failure", ValueType::eString, PrimKind::eRoot, Writer::eControl },
    { Attribute::eRetentionWindowNs, "__sp:retentionWindowNs", ValueType::eInt64, PrimKind::eRoot, Writer::eStaging },
    { Attribute::eRunAheadLimitNs, "__sp:runAheadLimitNs", ValueType::eInt64, PrimKind::eRoot, Writer::eStaging },
    { Attribute::eHoldHorizonNs, "__sp:holdHorizonNs", ValueType::eInt64, PrimKind::eRoot, Writer::eStaging },
    { Attribute::eHoldRearmMarginNs, "__sp:holdRearmMarginNs", ValueType::eInt64, PrimKind::eRoot, Writer::eStaging },
    { Attribute::eStallBudgetNs, "__sp:stallBudgetNs", ValueType::eInt64, PrimKind::eRoot, Writer::eStaging },
    { Attribute::eStallCheckPeriodNs, "__sp:stallCheckPeriodNs", ValueType::eInt64, PrimKind::eRoot, Writer::eStaging },
    { Attribute::eFirstStallBudgetNs, "__sp:firstStallBudgetNs", ValueType::eInt64, PrimKind::eRoot, Writer::eStaging },
    { Attribute::eRateNumerator, "__sp:rateNumerator", ValueType::eInt64, PrimKind::eEndpoint, Writer::eStaging },
    { Attribute::eRateDenominator, "__sp:rateDenominator", ValueType::eInt64, PrimKind::eEndpoint, Writer::eStaging },
    { Attribute::eOutputRateNumerator, "__sp:outputRateNumerator", ValueType::eInt64, PrimKind::eEndpoint,
      Writer::eStaging },
    { Attribute::eOutputRateDenominator, "__sp:outputRateDenominator", ValueType::eInt64, PrimKind::eEndpoint,
      Writer::eStaging },
    { Attribute::eLatencyMinDivisor, "__sp:latencyMinDivisor", ValueType::eInt64, PrimKind::eEndpoint, Writer::eEndpoint },
    { Attribute::eTrailingOutputs, "__sp:trailingOutputs", ValueType::eBool, PrimKind::eEndpoint, Writer::eStaging },
} };

/**
 * @brief Get the schema row of an attribute.
 * @param[in] attribute The attribute.
 * @return Its row.
 */
constexpr const AttributeSchema& getAttributeSchema(Attribute attribute) noexcept
{
    return g_kAttributeSchema[static_cast<size_t>(attribute)];
}

/**
 * @brief Find the schema row of a wire name.
 * @param[in] name Attribute name.
 * @return Its row, or no value for a name that is not a progression attribute.
 */
constexpr std::optional<AttributeSchema> findAttributeSchema(std::string_view name) noexcept
{
    for (const auto& row : g_kAttributeSchema)
    {
        if (row.name == name)
        {
            return row;
        }
    }
    return std::nullopt;
}

/**
 * @brief Report whether an attribute name is reserved for the progression protocol.
 * @param[in] name Attribute name.
 * @return True if the name starts with `__sp:`.
 */
constexpr bool isReservedAttributeName(std::string_view name) noexcept
{
    return name.substr(0, g_kAttributePrefix.size()) == g_kAttributePrefix;
}

/** @brief Prefix of the attribute names reserved for simulation input that engines take as stored input. */
inline constexpr std::string_view g_kInputAttributePrefix = "isaacsim:input:";

/**
 * @brief Report whether an attribute name is reserved for simulation input, which no public write may create.
 * @details Unlike isReservedAttributeName(), it does not gate reads: such names stay readable.
 * @param[in] name Attribute name.
 * @return True if the name starts with `isaacsim:input:`.
 */
constexpr bool isReservedInputName(std::string_view name) noexcept
{
    return name.substr(0, g_kInputAttributePrefix.size()) == g_kInputAttributePrefix;
}

/** @brief The message of a write refused because isReservedInputName() holds for @p name. */
inline std::string reservedInputMessage(std::string_view name)
{
    return "Attribute '" + std::string(name) + "' is reserved for simulation input (" +
           std::string(g_kInputAttributePrefix) + ")";
}

/**
 * @brief Report whether a prim path is reserved for the progression protocol.
 * @param[in] path Absolute prim path.
 * @return True for `/__sp` and every prim below it.
 */
constexpr bool isReservedPrimPath(std::string_view path) noexcept
{
    return path == g_kRootPrimPath || path.substr(0, g_kEndpointPrimPathPrefix.size()) == g_kEndpointPrimPathPrefix;
}

/**
 * @brief Report whether a read selects a prim reserved for the progression protocol by path.
 * @param[in] paths Prims to read.
 * @return True for an explicit path list that names `/__sp` or a prim below it; false for filters.
 */
inline bool selectsReservedPrim(const Query& paths)
{
    const auto* list = QueryAccess::pathList(paths);
    return list &&
           std::any_of(list->begin(), list->end(), [](const std::string& path) { return isReservedPrimPath(path); });
}

/**
 * @brief Reject authoring the progression protocol's reserved prims or attribute names, or a name reserved for
 * simulation input, with the messages every writer gives.
 * @param[in] paths Prims written, cloned to or from, or removed.
 * @param[in] attribute Attribute written, or empty for a prim edit.
 * @return Success, or StatusCode::eInvalidArgument for a `/__sp` prim, a `__sp:` attribute or an `isaacsim:input:`
 * attribute.
 */
inline Result<void> rejectReserved(const std::vector<std::string>& paths, std::string_view attribute = {})
{
    if (isReservedInputName(attribute))
    {
        return Unexpected(Status{ StatusCode::eInvalidArgument, reservedInputMessage(attribute), {} });
    }
    if (isReservedAttributeName(attribute) ||
        std::any_of(paths.begin(), paths.end(), [](const std::string& path) { return isReservedPrimPath(path); }))
    {
        return Unexpected(
            Status{ StatusCode::eInvalidArgument, "'/__sp' and '__sp:' are reserved for simulation progression", {} });
    }
    return {};
}

/** @brief As rejectReserved(), for the path list of a selection; a selection that is not a path list is not checked. */
inline Result<void> rejectReserved(const Query& paths, std::string_view attribute)
{
    static const std::vector<std::string> s_kNoPaths;
    const auto* list = QueryAccess::pathList(paths);
    return rejectReserved(list ? *list : s_kNoPaths, attribute);
}

/**
 * @brief Get the participant name of an endpoint prim.
 * @param[in] path Absolute prim path.
 * @return The path below `/__sp/`, or no value for a path that is not an endpoint prim.
 */
constexpr std::optional<std::string_view> getEndpointName(std::string_view path) noexcept
{
    if (path.size() <= g_kEndpointPrimPathPrefix.size() ||
        path.substr(0, g_kEndpointPrimPathPrefix.size()) != g_kEndpointPrimPathPrefix)
    {
        return std::nullopt;
    }
    return path.substr(g_kEndpointPrimPathPrefix.size());
}

/**
 * @brief The time-to-ordinal mapping of one run: ordinal(t, p) = Z + N * t + p.
 * @details Z is `__sp:timeZeroOrdinal` and N is `__sp:roleCount`, both on `/__sp`. The initial world is Z - 1, and a
 * time step t ends at ordinal(t, N - 1). World State requests without participant identity address time by ordinal.
 */
struct TimeMapping
{
    /** @brief Ordinal Z of position zero at time zero. */
    int64_t timeZeroOrdinal{ 2 };
    /** @brief Number N of positions per nanosecond. */
    int64_t roleCount{ 1 };

    /**
     * @brief Report whether the mapping is usable: a positive role count, and a time-zero ordinal of at least 2.
     * @return True if valid.
     */
    constexpr bool isValid() const noexcept
    {
        return roleCount > 0 && timeZeroOrdinal >= 2 &&
               timeZeroOrdinal <= std::numeric_limits<int64_t>::max() - (roleCount - 1);
    }

    /**
     * @brief Map a time and a position to their ordinal.
     * @param[in] time Simulation time in nanoseconds.
     * @param[in] position Position within the time step.
     * @return Z + N * time + position, or no value for an invalid mapping, a negative time, a position outside
     * [0, N), or an ordinal that does not fit 64 bits.
     */
    constexpr std::optional<int64_t> getOrdinal(int64_t time, int64_t position) const noexcept
    {
        if (!isValid() || time < 0 || position < 0 || position >= roleCount)
        {
            return std::nullopt;
        }
        const auto available = static_cast<uint64_t>(std::numeric_limits<int64_t>::max() - timeZeroOrdinal) -
                               static_cast<uint64_t>(position);
        if (static_cast<uint64_t>(time) > available / static_cast<uint64_t>(roleCount))
        {
            return std::nullopt;
        }
        return timeZeroOrdinal + time * roleCount + position;
    }

    /**
     * @brief Get the ordinal at which a time step ends, once every position has completed it.
     * @param[in] time Simulation time in nanoseconds.
     * @return The ordinal, or no value as for getOrdinal().
     */
    constexpr std::optional<int64_t> getStepEnd(int64_t time) const noexcept
    {
        return getOrdinal(time, roleCount - 1);
    }

    /**
     * @brief Get the time whose step ends at an ordinal.
     * @param[in] ordinal Ordinal.
     * @return The time, or no value if no step ends there.
     */
    constexpr std::optional<int64_t> getTimeEndingAt(int64_t ordinal) const noexcept
    {
        if (!isValid() || ordinal < timeZeroOrdinal + (roleCount - 1) || (ordinal - timeZeroOrdinal + 1) % roleCount != 0)
        {
            return std::nullopt;
        }
        return (ordinal - timeZeroOrdinal + 1) / roleCount - 1;
    }

    /**
     * @brief Get the time whose step starts at an ordinal: its position zero.
     * @param[in] ordinal Ordinal.
     * @return The time, or no value if no step starts there.
     */
    constexpr std::optional<int64_t> getTimeStartingAt(int64_t ordinal) const noexcept
    {
        if (!isValid() || ordinal < timeZeroOrdinal || (ordinal - timeZeroOrdinal) % roleCount != 0)
        {
            return std::nullopt;
        }
        return (ordinal - timeZeroOrdinal) / roleCount;
    }

    /**
     * @brief Get the time step an ordinal belongs to.
     * @param[in] ordinal Ordinal.
     * @return The time of the step, or zero for an ordinal of the initial world or before it.
     */
    constexpr int64_t getTimeOf(int64_t ordinal) const noexcept
    {
        if (!isValid() || ordinal < timeZeroOrdinal)
        {
            return 0;
        }
        return (ordinal - timeZeroOrdinal) / roleCount;
    }

    /**
     * @brief Get the position within its time step that an ordinal has.
     * @param[in] ordinal Ordinal.
     * @return The position, or zero for an ordinal of the initial world or before it.
     */
    constexpr int64_t getPositionOf(int64_t ordinal) const noexcept
    {
        if (!isValid() || ordinal < timeZeroOrdinal)
        {
            return 0;
        }
        return (ordinal - timeZeroOrdinal) % roleCount;
    }

    /**
     * @brief Get the latest time whose step is complete once progress reaches an ordinal.
     * @param[in] floor Ordinal up to and including which progress is complete.
     * @return The time, or -1 if no step is complete, including for an invalid mapping.
     */
    constexpr int64_t getCompletedTime(int64_t floor) const noexcept
    {
        if (!isValid() || floor < timeZeroOrdinal + (roleCount - 1))
        {
            return -1;
        }
        return (floor - timeZeroOrdinal + 1) / roleCount - 1;
    }
};

/**
 * @brief Read the time-to-ordinal mapping of a run from its `/__sp` prim.
 * @param[in] data Data of the run.
 * @return The mapping; or the failure of the read, StatusCode::eOutOfRange while the run has no mapping yet, or
 * StatusCode::eDataLoss for values that are not one valid int64 each.
 */
inline Result<TimeMapping> readTimeMapping(const IData& data)
{
    // Each value is one int64 on the root prim.
    const auto readRoot = [&data](Attribute attribute) -> Result<int64_t>
    {
        const auto name = getAttributeSchema(attribute).name;
        auto values = data.read(Query(std::string(g_kRootPrimPath)), name);
        if (!values)
        {
            return Unexpected(std::move(values.getError()));
        }
        const auto* stored = std::get_if<array::Array>(&values.getValue().getStorage());
        if (!stored || stored->dtype() != array::Dtype::Int64() || stored->size() != 1)
        {
            return Unexpected(Status{ StatusCode::eDataLoss, "'" + std::string(name) + "' is not one int64", {} });
        }
        return stored->item<int64_t>();
    };
    auto timeZeroOrdinal = readRoot(Attribute::eTimeZeroOrdinal);
    if (!timeZeroOrdinal)
    {
        return Unexpected(std::move(timeZeroOrdinal.getError()));
    }
    auto roleCount = readRoot(Attribute::eRoleCount);
    if (!roleCount)
    {
        return Unexpected(std::move(roleCount.getError()));
    }
    const TimeMapping mapping{ timeZeroOrdinal.getValue(), roleCount.getValue() };
    if (!mapping.isValid())
    {
        return Unexpected(Status{ StatusCode::eDataLoss, "The run's time-to-ordinal mapping is invalid", {} });
    }
    return mapping;
}

/** @brief Lifecycle state of a run, as the control participant publishes it. */
enum class RunState : uint8_t
{
    eRunning,
    ePaused,
    eStopped,
    eFailed,
};

/**
 * @brief Get the token of a run state.
 * @param[in] state Run state.
 * @return Its token: `running`, `paused`, `stopped`, or `failed`.
 */
constexpr std::string_view getRunStateToken(RunState state) noexcept
{
    switch (state)
    {
    case RunState::eRunning:
        return "running";
    case RunState::ePaused:
        return "paused";
    case RunState::eStopped:
        return "stopped";
    case RunState::eFailed:
        return "failed";
    }
    return {};
}

/**
 * @brief Parse a run state token.
 * @param[in] token Token.
 * @return The run state, or no value for an unknown token.
 */
constexpr std::optional<RunState> parseRunStateToken(std::string_view token) noexcept
{
    for (const auto state : { RunState::eRunning, RunState::ePaused, RunState::eStopped, RunState::eFailed })
    {
        if (getRunStateToken(state) == token)
        {
            return state;
        }
    }
    return std::nullopt;
}

} // namespace progression
} // namespace details
} // namespace interfaces
} // namespace common
} // namespace isaacsim
