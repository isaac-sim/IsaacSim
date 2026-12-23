// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <isaacsim/viewports/authoring/Export.h>
#include <isaacsim/viewports/manager/Frame.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>
namespace isaacsim
{
namespace viewports
{
namespace authoring
{
/** @brief One deduplicated property selection and opaque revision tickets for its readers. */
struct InspectionDemand
{
    /** @brief Sorted, unique object identifiers to sample. */
    std::vector<std::string> paths;
    /** @brief Sorted, unique attribute names to sample. */
    std::vector<std::string> names;
    /** @brief Inspector identifiers with the revision of the selection they requested. */
    std::vector<std::pair<std::string, uint64_t>> readers;
};
/** @brief Immutable shared snapshot and whether a paused participant needs activation. */
struct InspectionResult
{
    /** @brief Latest snapshot; its @c state is @c "pending" before the first publication, or @c "idle" after a
     * release. */
    std::shared_ptr<const manager::Metadata> snapshot;
    /** @brief Whether a paused participant must be activated to sample the selection. */
    bool wake = false;
};
/** @brief Thread-safe bounded demand and snapshots. Sampling stays with the backend's participant. */
class ISAACSIM_VIEWPORTS_AUTHORING_API PropertyInspection
{
public:
    /**
     * @brief Create a registry with no demand.
     * @param[in] clock Monotonic clock in seconds that demand leases are measured with; defaults to
     *            std::chrono::steady_clock. It is read outside the registry's lock, and its exceptions propagate
     *            from the calls that read it.
     */
    explicit PropertyInspection(std::function<double()> clock = {});
    /** @brief Destroy the registry and its retained snapshots. */
    ~PropertyInspection();
    /**
     * @brief Renew demand for 2 seconds, or release it with no paths. Limit: 32 clients, 32 objects, 256 names.
     * @param[in] owner Inspector identifier of 1 to 1024 characters.
     * @param[in] paths Object identifiers of 1 to 1024 characters; empty releases the demand.
     * @param[in] names Attribute names of 1 to 256 characters.
     * @param[in] refresh Whether to request a new sample of an unchanged selection.
     * @return Latest snapshot and whether a paused participant must be activated to sample it.
     * @throws std::invalid_argument If a limit is exceeded, an identifier or name is empty or too long, or the clock
     *         returns a time that is not finite.
     */
    InspectionResult request(const std::string& owner,
                             std::vector<std::string> paths,
                             std::vector<std::string> names,
                             bool refresh = false);
    /**
     * @brief Not callable: @p refresh must be a bool.
     * @details Rejects a timestamp passed where the removed @c request(owner, paths, names, now) overload took one,
     * which would otherwise convert to @c refresh and request a new sample on every call.
     */
    template <typename Refresh, typename = std::enable_if_t<!std::is_same_v<Refresh, bool>>>
    InspectionResult request(const std::string& owner,
                             std::vector<std::string> paths,
                             std::vector<std::string> names,
                             Refresh refresh) = delete;
    /**
     * @brief Drop expired demand and deduplicate live selections for one batched participant activation.
     * @return One demand per distinct selection.
     * @throws std::invalid_argument If the clock returns a time that is not finite.
     */
    std::vector<InspectionDemand> collect();
    /**
     * @brief Publish to unchanged readers only. Stale in-flight selections never replace a new selection.
     * @param[in] demand Demand returned by @ref collect.
     * @param[in] snapshot Values sampled for the demand.
     */
    void publish(const InspectionDemand& demand, manager::Metadata snapshot);

private:
    class State;
    std::unique_ptr<State> m_state;
};
}
}
}
