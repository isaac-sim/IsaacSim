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

#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <variant>

namespace isaacsim
{
namespace common
{
namespace interfaces
{

/**
 * @brief Serialized USD scene content.
 */
struct SerializedUsd
{
    /**
     * @brief USD text, parsed by the standard USD layer importer.
     */
    std::string contents;

    /**
     * @brief URI of the original layer, used to resolve relative asset paths.
     * @details No value resolves assets as for an anonymous layer.
     */
    std::optional<std::string> assetBaseUri;
};

/**
 * @brief Stage content to create from: a file path or URL, or serialized USD.
 */
using StageSource = std::variant<std::string, SerializedUsd>;

/**
 * @brief Stage destination to save to: a file path, or a string that receives the USD text.
 * @details A referenced string must outlive the call.
 *
 * @warning A plain std::string is always a file path, even an lvalue meant as the destination: pass std::ref(text)
 * to receive the USD text.
 */
using StageSink = std::variant<std::string, std::reference_wrapper<std::string>>;

/**
 * @class IStage
 * @brief Scene lifecycle and configuration: creation, saving, references and parameters, without simulation time or
 * lifecycle control.
 * @details A stage is created once and then authored before simulation. The interface declares no data access or prim
 * authoring: an implementation provides them by also implementing IData and IPrim. Its data access does not depend
 * on time: reads and writes at an explicit time may fail with StatusCode::eNotSupported.
 */
class IStage
{
public:
    /**
     * @brief Destroys the stage interface.
     */
    virtual ~IStage() = default;

    /**
     * @brief Creates an empty stage.
     *
     * @return Success, or StatusCode::ePreconditionFailed if the stage was already created.
     */
    virtual Result<void> create() = 0;

    /**
     * @brief Creates the stage from a file, a URL or serialized USD.
     *
     * @param[in] source Content to create the stage from.
     *
     * @return Success, or StatusCode::ePreconditionFailed if the stage was already created.
     */
    virtual Result<void> create(const StageSource& source) = 0;

    /**
     * @brief Closes the stage and releases its resources.
     * @details Unsaved changes are discarded. A closed stage can be created again.
     *
     * @return Success, or StatusCode::ePreconditionFailed if the stage is not created.
     */
    virtual Result<void> close() = 0;

    /**
     * @brief Saves the stage back to the file it was created from.
     *
     * @return Success, or StatusCode::eNotSupported if the stage was not created from a file.
     */
    virtual Result<void> save() const = 0;

    /**
     * @brief Saves the stage to a file or a string.
     *
     * @param[in] sink Destination to save the stage to.
     *
     * @return Success, or the failure.
     */
    virtual Result<void> save(const StageSink& sink) const = 0;

    /**
     * @brief Finalizes the current usage of the stage and prepares it for the next one.
     * @details For example, an implementation authored through OpenUSD can end authoring and make the stage ready for
     * simulation. Calling it again has no effect. The default implementation has no transition and does nothing;
     * implementations with a transition override it.
     *
     * @return Success, or the failure of the transition.
     */
    virtual Result<void> finalize()
    {
        return {};
    }

    /**
     * @brief Adds a USD reference to the selected prims, defining them if needed.
     *
     * @param[in] usdPath File path or URL of the referenced USD content.
     * @param[in] paths Prims to add the reference to.
     * @param[in] typeName Type of the prims to define.
     *
     * @return Success, or the failure.
     */
    virtual Result<void> addReferenceToStage(std::string_view usdPath, const Query& paths, std::string_view typeName) = 0;

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] usdPath File path or URL of the referenced USD content.
     * @param[in] paths Explicit prim paths.
     * @param[in] typeName Type of the prims to define.
     *
     * @return The result of the Query overload.
     */
    Result<void> addReferenceToStage(std::string_view usdPath, const Paths& paths, std::string_view typeName)
    {
        return addReferenceToStage(usdPath, Query(paths), typeName);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] usdPath File path or URL of the referenced USD content.
     * @param[in] paths Explicit prim paths.
     * @param[in] typeName Type of the prims to define.
     *
     * @return The result of the Query overload.
     */
    Result<void> addReferenceToStage(std::string_view usdPath,
                                     std::initializer_list<std::string> paths,
                                     std::string_view typeName)
    {
        return addReferenceToStage(usdPath, Query(paths), typeName);
    }

    /**
     * @brief Sets a named configuration parameter of a provider.
     *
     * @param[in] provider Provider that owns the parameter.
     * @param[in] name Parameter name.
     * @param[in] value Parameter value.
     *
     * @return Success, or StatusCode::eInvalidArgument for an unsupported name or value type.
     */
    virtual Result<void> setParameter(std::string_view provider, std::string_view name, Parameter value) = 0;

    /**
     * @brief Gets a named configuration parameter of a provider.
     *
     * @param[in] provider Provider that owns the parameter.
     * @param[in] name Parameter name.
     *
     * @return The parameter value, or StatusCode::eNotFound if it is not set.
     */
    virtual Result<Parameter> getParameter(std::string_view provider, std::string_view name) const = 0;
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
