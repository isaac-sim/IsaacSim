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

#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/simulation/Export.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace interfaces = ::isaacsim::common::interfaces;
/**
 * @brief The activation handle and data access of one attached application participant.
 * @details A view supplied to IViewParticipant is advanced by the host; callbacks use read(), write(), and
 * the supported prim edits clonePrim() and removePrim(), and must not call step(). The other prim edits
 * and queries always return eNotSupported. An application-managed view calls step() in a loop. Each call
 * completes the previous activation and then blocks until the participant's next activation, so the participant's work
 * for an activation is the code between two calls. Between two calls, read() observes the activation's input and
 * write() stages its output, which is published when the next step() completes the activation. The first activation is
 * at time zero, unless the participant was attached with an initialization activation: then the first step() returns
 * that one, at time -1, whose output is published before time zero, and the second step() the one at time zero. A view
 * is bound by Simulation::bindView(), or created by create() for a participant whose simulation runs in another
 * process, and is used by one worker at a time; concurrent step() calls are serialized. An application-managed view
 * keeps the execution state of its simulation, including a failure or normal stop, readable after the Simulation is
 * closed or destroyed, but does not keep the Simulation alive or extend execution.
 */
class ISAACSIM_SIMULATION_API SimulationView final : public interfaces::ISimulationView
{
public:
    using interfaces::IData::read;
    using interfaces::IPrim::applyApi;
    using interfaces::IPrim::createPrimAttribute;
    using interfaces::IPrim::definePrim;
    using interfaces::IPrim::getPrimAttributeConnections;
    using interfaces::IPrim::getVariantSelection;
    using interfaces::IPrim::getVariantSets;
    using interfaces::IPrim::hasApi;
    using interfaces::IPrim::isA;
    using interfaces::IPrim::removeApi;
    using interfaces::IPrim::removePrim;
    using interfaces::IPrim::removePrimAttribute;
    using interfaces::IPrim::setPrimAttributeConnections;
    using interfaces::IPrim::setVariantSelection;
    using interfaces::ISimulationView::write;

    /**
     * @brief Create a view over the execution endpoint of a participant whose simulation runs elsewhere, such as a
     * `isaacsim::context::remote::RemoteExecutionEndpoint` of a simulation in another process.
     * @details The simulation decides the participant's binding. The first step() opens the endpoint; a fixed-rate
     * binding then gives the view its cadence, as a rate in Simulation::bindView() does, and a reactive
     * binding activates when its producers publish. The view supports what the endpoint supports. An output the host
     * rejects at the step write, as a remote endpoint sends it, fails the next step(), which keeps the activation open
     * but discards all of its outputs, where an in-process view fails the write() and keeps the others.
     * @param[in] endpoint Endpoint of the participant. Must not be null.
     * @return The view, or StatusCode::eInvalidArgument for a null endpoint.
     */
    static interfaces::Result<std::shared_ptr<SimulationView>> create(
        std::shared_ptr<interfaces::details::IExecutionEndpoint> endpoint);

    /** @brief Release the view without extending simulation execution. */
    ~SimulationView() override;

    /**
     * @brief Complete the previous activation, then wait for the next one.
     * @details The first call declares the participant ready and waits for activation at time zero. Later calls
     * complete the previous activation, publishing its writes and triggering reactive consumers of this
     * participant if it wrote anything, and block until the next activation. Blocks while the simulation is
     * paused.
     *
     * A fixed-rate view activates at times derived exactly from its rate. A reactive view activates when one of
     * its selected producers has published.
     * @return True when the next activation has started, false after the simulation has stopped normally, or an
     * error. A failure of the simulation, such as a participant timeout, is returned as the error that failed
     * it. A host-driven view returns ePreconditionFailed. Once the simulation is terminal, its outcome (false or the
     * failure) is returned on every later call.
     */
    interfaces::Result<bool> step() override;

    /**
     * @brief Complete this activation and wait for an explicit interval on the participant's timeline.
     * @param[in] interval Positive interval in nanoseconds. Re-anchors a fixed-rate view's cadence.
     * A reactive view activates earlier if input arrives; it ignores the interval on its first activation.
     * @return True on activation, false on normal stop, or the failure. Invalid intervals leave the activation open.
     */
    interfaces::Result<bool> step(interfaces::Duration interval) override;

    /**
     * @brief Get the time of the current activation on this participant's timeline.
     * @details The timeline equals simulation time until the participant is first resumed after a suspension; it then
     * stays continuous while simulation time has advanced. The view's rate applies to its timeline.
     * @return The time in nanoseconds of the activation most recently started by step(), -1 for an initialization
     * activation, or zero before the first one.
     */
    interfaces::Timestamp getCurrentTime() const override;
    /** @copydoc interfaces::ISimulationView::getOutputTime */
    std::optional<interfaces::Timestamp> getOutputTime() const override;

    /**
     * @brief Get the timeline epoch of the current activation.
     * @return The number of times this participant's timeline moved forward on resumption, or for a reactive
     * participant, the timeline moves of the participants that trigger it, directly or through other reactive
     * participants, as of the activation most recently started by step().
     */
    uint64_t getEpoch() const;

    /**
     * @brief Read one attribute, one value per path, as seen by the current activation.
     * @details Without a time, values are those of the activation's input: every output published at earlier
     * pipeline coordinates, but not this activation's own writes. Values follow the path order. On OVStage, a read that
     * selects prims storing the attribute together with prims that show an unauthored schema fallback of another type
     * can return the fallback's bytes read as the stored type, or read that prim as if it had no value. Read such prims
     * separately.
     * @param[in] paths Prims to read.
     * @param[in] attribute Attribute name; "usd-children" lists direct child paths.
     * @param[in] time Earlier time on this participant's timeline to read the state after, or no value for the
     * activation's input.
     * @return The values; ePreconditionFailed outside an activation or after the simulation ends;
     * eInvalidArgument with the absence detail (details::isAbsent) for a missing prim or value; eInvalidArgument
     * for an invalid path; eOutOfRange if time is not earlier than the activation or its value is no longer retained.
     */
    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /**
     * @brief Read several numeric attributes together, as this activation's input or an earlier state.
     * @details See interfaces::IData::readAttributes. The table's time is on this participant's timeline.
     * @param[in] paths Prims to read.
     * @param[in] attributes Attribute names, each once.
     * @param[in] time Earlier time on this participant's timeline to read the state after, or no value for the
     * activation's input.
     * @return The table; the same failures as read().
     */
    interfaces::Result<interfaces::AttributeTable> readAttributes(
        const interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /**
     * @brief Stage one attribute as this activation's output, one value per path.
     * @details The values are copied and published at the activation's time when the next step() completes the
     * activation; writing is what triggers reactive consumers of this participant. Each column may be written
     * once per activation.
     * @param[in] paths Existing prims to write.
     * @param[in] attribute Attribute name; read-only attributes are rejected.
     * @param[in] values Values, one row per path: numbers, or strings for text attributes.
     * @param[in] time The activation's own time, or no value; other times return eNotSupported.
     * @return Success; ePreconditionFailed outside an activation, on an activation without an output time, or after
     * the simulation ends; eInvalidArgument for a row count mismatch (a single string, or the numbers of one value of a
     * stored non-array attribute, is repeated for every path) or a read-only attribute; eNotSupported for a missing
     * prim, which a write does not create, for a selection that is not an explicit path list, or for another output
     * time; or eWriteConflict for a repeated column.
     */
    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> time = std::nullopt) override;

    /** @copydoc interfaces::ISimulationView::write */
    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   const interfaces::WriteOptions& options) override;

    /** @copydoc interfaces::IPrim::clonePrim */
    interfaces::Result<void> clonePrim(std::string_view source, const std::vector<std::string>& targets) override;

    /** @copydoc interfaces::IPrim::removePrim */
    interfaces::Result<void> removePrim(const interfaces::Query& paths) override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<std::vector<interfaces::VariantSets>> getVariantSets(const interfaces::Query& paths) const override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<std::vector<interfaces::VariantSelection>> getVariantSelection(
        const interfaces::Query& paths) const override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @param[in] variants Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<void> setVariantSelection(const interfaces::Query& paths,
                                                 const interfaces::VariantSelection& variants) override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @param[in] schemaType Ignored.
     * @param[in] instanceName Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<std::vector<bool>> applyApi(const interfaces::Query& paths,
                                                   std::string_view schemaType,
                                                   std::optional<std::string_view> instanceName = std::nullopt) override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @param[in] schemaType Ignored.
     * @param[in] instanceName Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<std::vector<bool>> removeApi(const interfaces::Query& paths,
                                                    std::string_view schemaType,
                                                    std::optional<std::string_view> instanceName = std::nullopt) override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @param[in] schemaType Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<std::vector<bool>> isA(const interfaces::Query& paths, std::string_view schemaType) const override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @param[in] schemaType Ignored.
     * @param[in] instanceName Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<std::vector<bool>> hasApi(const interfaces::Query& paths,
                                                 std::string_view schemaType,
                                                 std::optional<std::string_view> instanceName = std::nullopt) const override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @param[in] typeName Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<void> definePrim(const interfaces::Query& paths, std::string_view typeName) override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] from Ignored.
     * @param[in] to Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<void> movePrim(std::string_view from, std::string_view to) override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @param[in] attribute Ignored.
     * @param[in] typeName Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<void> createPrimAttribute(const interfaces::Query& paths,
                                                 std::string_view attribute,
                                                 std::string_view typeName) override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @param[in] attribute Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<void> removePrimAttribute(const interfaces::Query& paths, std::string_view attribute) override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @param[in] attribute Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<std::vector<interfaces::AttributeConnections>> getPrimAttributeConnections(
        const interfaces::Query& paths, std::string_view attribute) const override;

    /**
     * @brief Not supported by a simulation view.
     * @param[in] paths Ignored.
     * @param[in] attribute Ignored.
     * @param[in] sources Ignored.
     * @return Always eNotSupported.
     */
    interfaces::Result<void> setPrimAttributeConnections(const interfaces::Query& paths,
                                                         std::string_view attribute,
                                                         const std::vector<interfaces::AttributeConnections>& sources) override;

private:
    interfaces::Result<bool> _step(std::optional<interfaces::Duration> interval);

    friend class Simulation;
    struct Impl;
    explicit SimulationView(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> m_impl;
};

} // namespace simulation
} // namespace isaacsim
