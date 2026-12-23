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

#include <isaacsim/client/stage/Export.h>
#include <isaacsim/common/interfaces/IContext.hpp>

#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <unordered_map>

namespace isaacsim
{
namespace client
{
namespace stage
{

namespace interfaces = isaacsim::common::interfaces;

/**
 * @class Stage
 * @brief Scene-level operations on the stage behind a simulation data context.
 * @details
 * A lightweight view that shares the context it was constructed with: it does not own a stage and does not create or
 * open one; closeStage() closes the context's stage. Create the stage through the context implementation, then pass
 * the context here and to the prim wrappers.
 *
 * Prim edits require a context that implements IPrim, and stage metadata, references and saving require a
 * context that implements IStage; otherwise the calls throw an interfaces::StatusError with
 * StatusCode::eNotSupported. Failed context operations throw an interfaces::StatusError with the failure.
 */
class ISAACSIM_CLIENT_STAGE_API Stage
{
public:
    /**
     * @brief Construct a view over a context.
     * @param[in] context Simulation context retained by the view.
     * @throws std::invalid_argument if @p context is null.
     */
    explicit Stage(std::shared_ptr<interfaces::IContext> context);

    /**
     * @brief Return the simulation context retained by this view.
     * @return The retained context.
     */
    std::shared_ptr<interfaces::IContext> getContext() const;

    /**
     * @brief Save the stage to a USD file.
     * @param[in] usdPath Destination URI.
     * @throws interfaces::StatusError if the context does not implement IStage (eNotSupported) or the save fails, for
     *         example for a closed stage (ePreconditionFailed) or an invalid destination (eInvalidArgument).
     */
    void saveStage(const std::string& usdPath) const;

    /**
     * @brief Serialize the stage to a USDA string.
     * @return USDA string representation of the stage.
     * @throws interfaces::StatusError if the context does not implement IStage (eNotSupported) or the export fails.
     */
    std::string exportStageToString() const;

    /**
     * @brief Close the stage of the context and release its resources.
     * @details Unsaved changes are discarded. The context can create a stage again.
     * @throws interfaces::StatusError if the context does not implement IStage (eNotSupported) or the stage is not
     *         created (ePreconditionFailed).
     */
    void closeStage() const;

    /**
     * @brief Add a USD reference to an existing file at the specified prim path.
     * @param[in] usdPath URI of the USD file to reference.
     * @param[in] path Stage path at which the reference prim is created.
     * @param[in] typeName USD type to assign to the reference prim (default: @c "Xform").
     * @param[in] variants Optional map of variant set names to variant selections to set on the prim after the
     *                     reference is added.
     * @throws interfaces::StatusError if the context does not implement IStage (eNotSupported), if @p variants is set
     *         and the context does not implement IPrim (eNotSupported), or if adding the reference or setting a variant
     *         selection fails. A failure while setting variants leaves the reference added.
     */
    void addReference(const std::string& usdPath,
                      const std::string& path,
                      const std::string& typeName = "Xform",
                      const std::optional<std::unordered_map<std::string, std::string>>& variants = std::nullopt) const;

    /**
     * @brief Define a new prim on the stage at the given path.
     * @details Defining an existing prim with the same type has no effect.
     * @param[in] path Absolute stage path for the new prim.
     * @param[in] typeName USD schema type name (default: @c "Xform").
     * @throws interfaces::StatusError if the context does not implement IPrim (eNotSupported) or the prim cannot be
     *         defined, for example for an invalid path (eInvalidArgument) or an existing prim of another type
     *         (eAlreadyExists).
     */
    void definePrim(const std::string& path, const std::string& typeName = "Xform") const;

    /**
     * @brief Move a prim and its descendants to another stage path.
     * @param[in] path Current absolute path of the prim to move.
     * @param[in] destinationPath Absolute destination path, which must not exist and whose parent must exist.
     * @throws interfaces::StatusError if the context does not implement IPrim (eNotSupported) or the prim cannot be
     *         moved, for example for a missing prim (eNotFound) or an existing destination (eAlreadyExists).
     */
    void movePrim(const std::string& path, const std::string& destinationPath) const;

    /**
     * @brief Remove a prim and all its descendants from the stage.
     * @param[in] path Absolute stage path of the prim to remove.
     * @throws interfaces::StatusError if the context does not implement IPrim (eNotSupported) or the prim cannot be
     *         removed, for example for a missing prim (eNotFound).
     */
    void removePrim(const std::string& path) const;

    /**
     * @brief Get the stage's up-axis token (e.g. @c "Y" or @c "Z").
     * @return The up-axis token string.
     * @throws interfaces::StatusError if the context does not implement IStage (eNotSupported), the value cannot be
     *         read, or the context reports a value that is not a string (eInvalidArgument).
     */
    std::string getUpAxis() const;

    /**
     * @brief Set the stage's up-axis.
     * @details Simulation stages are Z-up, so the USD contexts of isaacsim.context accept only @c "Z".
     * @param[in] upAxis Up-axis token, @c "Z" for a simulation stage.
     * @throws interfaces::StatusError if the context does not implement IStage (eNotSupported) or the value cannot be
     *         written, for example for an axis that the context refuses, such as @c "Y" on a USD context
     *         (eInvalidArgument).
     */
    void setUpAxis(const std::string& upAxis) const;

    /**
     * @brief Get the stage's unit scale factors.
     * @return A pair of (@c metersPerUnit, @c kilogramsPerUnit).
     * @throws interfaces::StatusError if the context does not implement IStage (eNotSupported), a value cannot be
     *         read, or the context reports a value that is not a number (eInvalidArgument).
     */
    std::tuple<double, double> getUnits() const;

    /**
     * @brief Set the stage's unit scale factors.
     * @details Simulation stages are in meters and kilograms, so the USD contexts of isaacsim.context accept only 1,
     * within 1e-6.
     * @param[in] metersPerUnit  Meters per scene unit. If not provided, the current value is unchanged.
     * @param[in] kilogramsPerUnit Kilograms per scene mass unit. If not provided, the current value is unchanged.
     * @throws interfaces::StatusError if the context does not implement IStage (eNotSupported) or a value cannot be
     *         written, for example a value other than 1 on a USD context (eInvalidArgument). When the second write
     *         fails, the first value stays written.
     */
    void setUnits(std::optional<double> metersPerUnit = std::nullopt,
                  std::optional<double> kilogramsPerUnit = std::nullopt) const;

    /**
     * @brief Get the stage's time code metadata.
     * @return A tuple of (@c startTimeCode, @c endTimeCode, @c timeCodesPerSecond).
     * @throws interfaces::StatusError if the context does not implement IStage (eNotSupported), a value cannot be
     *         read, or the context reports a value that is not a number (eInvalidArgument).
     */
    std::tuple<double, double, double> getTimeCode() const;

    /**
     * @brief Set the stage's time code metadata.
     * @param[in] startTimeCode      Start time code. If not provided, the current value is unchanged.
     * @param[in] endTimeCode        End time code. If not provided, the current value is unchanged.
     * @param[in] timeCodesPerSecond Time codes per second. If not provided, the current value is unchanged.
     * @throws interfaces::StatusError if the context does not implement IStage (eNotSupported) or a value cannot be
     *         written. Values written before a failed write stay written.
     */
    void setTimeCode(std::optional<double> startTimeCode = std::nullopt,
                     std::optional<double> endTimeCode = std::nullopt,
                     std::optional<double> timeCodesPerSecond = std::nullopt) const;

    /**
     * @brief Generate a string representation of the stage hierarchy.
     * @details Each prim is listed with its type name, in stage traversal order.
     * @param[in] mode @c "tree" for an indented tree of prim names under the pseudo-root, or @c "list" for one full
     *                 prim path per line.
     * @return A human-readable string describing the stage contents.
     * @throws std::invalid_argument if @p mode is not @c "tree" or @c "list".
     * @throws interfaces::StatusError if the prims cannot be read.
     */
    std::string generateStringRepresentation(const std::string& mode = "tree") const;

private:
    std::shared_ptr<interfaces::IContext> m_context;
};

} // namespace stage
} // namespace client
} // namespace isaacsim
