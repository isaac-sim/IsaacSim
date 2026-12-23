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

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <optional>
#include <string_view>

namespace isaacsim
{
namespace common
{
namespace interfaces
{

/**
 * @brief Options of a simulation view write.
 */
struct WriteOptions
{
    /**
     * @brief Nonnegative latency added to the view's configured output latency, or no value for none.
     */
    std::optional<Duration> addedLatency;
};

/**
 * @class ISimulationView
 * @brief Activation and data access of one participant attached to a running simulation.
 * @details The simulation owns the participant's lifetime: stopping or destroying it ends participation, even
 * while a view is alive. Reads observe the inputs of the current activation, and the values they return remain
 * unchanged until the next step begins. Supported prim edits are staged alongside writes and published
 * when step() completes the activation, or when a host-driven participant returns from execute(). Reads do not observe
 * that activation's own edits. Unsupported operations and reads or writes at unsupported times fail with
 * StatusCode::eNotSupported. A view is a context, so client APIs operate on it directly.
 *
 * A view carries stage input and output only; it does not serve engine data, apart from the body fields
 * `rigid-body:transforms`, `articulation:root-transforms`, `rigid-body:masses`, `rigid-body:inv-masses` and
 * `rigid-body:densities`, which it reads from the stage and writes as local-transform or mass and density edits of
 * the stage, except `rigid-body:inv-masses`, which is read-only and fails with eNotSupported. A write of another
 * engine attribute, such as `articulation:dof-position-targets`, is stored as a stage value and not applied to the
 * engine, and engine metadata and state are not served, so a prim wrapper that needs them, such as `Articulation`,
 * fails on a view. Read or command the engine through the process's own context, such as a LocalContext or a
 * RemoteContext connected to the host, or through the client prims classes over it.
 */
class ISimulationView : public IContext, public IData, public IPrim
{
public:
    using IData::write;

    /**
     * @brief Publishes the output of the current activation, then waits for the next activation.
     * @details The first activation waits for the simulation to start and observes time zero. A view supplied to
     * IViewParticipant is advanced by its host and rejects step() with ePreconditionFailed.
     *
     * @return True on activation, false once the simulation has ended normally, or the failure.
     */
    virtual Result<bool> step() = 0;

    /**
     * @brief Publishes the output of the current activation, then waits for the activation after a duration.
     * @details A fixed-rate view activates after the duration, and later step() calls keep the configured rate
     * from that activation. A reactive view activates on its next input, or after the duration at the latest.
     *
     * @param[in] dt Positive simulation time to advance by, or to wait at most.
     *
     * @return True on activation, false once the simulation has ended normally, or the failure, with
     * StatusCode::eInvalidArgument for a nonpositive duration.
     */
    virtual Result<bool> step(Duration dt) = 0;

    /**
     * @brief Gets the time of the current activation.
     *
     * @return Time on the participant's timeline, which stays continuous across suspension and resumption.
     */
    virtual Timestamp getCurrentTime() const = 0;

    /**
     * @brief Get the publication time assigned to the current or most recent activation.
     * @details The default returns getCurrentTime(), for an implementation whose activations all publish.
     * @return Its local timestamp, or no value when the activation skips output.
     */
    virtual std::optional<Timestamp> getOutputTime() const
    {
        return getCurrentTime();
    }

    /**
     * @brief Writes the values of one attribute, one per path, with the given output latency.
     * @details Values are written at the activation time plus the configured and added latencies. Writing the same
     * prim and attribute twice for one time fails with StatusCode::eWriteConflict. A written value is not visible
     * to reads of the same activation.
     *
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values to write, one per path.
     * @param[in] options Write options.
     *
     * @return Success, eInvalidArgument for a value count mismatch or negative latency, or eNotSupported when
     * nonzero latency is not supported.
     *
     * @warning Pass the options as a named WriteOptions, since an empty braced list is ambiguous with the time.
     */
    virtual Result<void> write(const Query& paths,
                               std::string_view attribute,
                               Values values,
                               const WriteOptions& options) = 0;

    /**
     * @brief Forward explicit paths with typed latency options.
     *
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values to write, one per path.
     * @param[in] options Write options.
     *
     * @return The result of write(const Query&, std::string_view, Values, const WriteOptions&).
     */
    Result<void> write(const Paths& paths, std::string_view attribute, Values values, const WriteOptions& options)
    {
        return write(Query(paths), attribute, std::move(values), options);
    }

    /**
     * @brief Forward path initializer lists with typed latency options.
     *
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values to write, one per path.
     * @param[in] options Write options.
     *
     * @return The result of write(const Query&, std::string_view, Values, const WriteOptions&).
     */
    Result<void> write(std::initializer_list<std::string> paths,
                       std::string_view attribute,
                       Values values,
                       const WriteOptions& options)
    {
        return write(Query(paths), attribute, std::move(values), options);
    }
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
