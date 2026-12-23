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

#include <isaacsim/client/prims/Export.h>
#include <isaacsim/client/prims/Prim.hpp>

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace materials
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

namespace visual_materials
{

/**
 * @struct ShaderInputSpecification
 * @brief USD value type and valid range of a shader input.
 */
struct ShaderInputSpecification
{
    /** @brief USD value type name of the input: @c "asset", @c "bool", @c "int", @c "float", @c "float2" or
     * @c "float3". */
    std::string typeName;
    /** @brief Inclusive valid range of the input values, if any. Values outside the range are clipped. */
    std::optional<std::pair<double, double>> range = std::nullopt;
};

/** @brief Shader input specifications, by input name (without the @c "inputs:" namespace). */
using ShaderInputSpecifications = std::map<std::string, ShaderInputSpecification>;

/** @brief Shader input values: asset paths (a single string or one per prim), or numeric values. */
using ShaderInputValueType = std::variant<std::string, std::vector<std::string>, array::Array>;

/**
 * @class VisualMaterial
 * @brief Base class for visual (shader-based) material wrappers.
 * @details
 * Extends @c Prim over USD Material prims whose surface output is driven by a USD Shader prim. The shader of each
 * material is the source of its @c outputs:mdl:surface or @c outputs:surface connection, or else its child Shader
 * prim named @c Shader (or @c shader). The shader inputs supported by each material type are listed in the
 * documentation of the concrete subclasses.
 */
class ISAACSIM_CLIENT_PRIMS_API VisualMaterial : public isaacsim::client::prims::Prim
{
public:
    ~VisualMaterial() override = default;

    /** @brief Abstract base: define prims through a concrete subclass (e.g. @c OmniPbrMaterial::define) instead. */
    static void define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths) = delete;

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details As the base class of all visual materials, this method tests for USD Material prims with a surface
     *          shader, of any type. Use the subclass-specific @c areOfType to test for a concrete material type.
     *
     *          The paths are resolved against the context before being checked.
     *          Since this method is static, the returned array is always allocated on the CPU.
     * @param[in] context Simulation context the prims are checked in.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per resolved prim.
     * @throws std::runtime_error if the given paths do not correspond to existing prims.
     */
    static array::Array areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Return the wrapper over the surface shader prims, one per wrapped material.
     * @return Shader wrapper, whose lifetime is tied to this wrapper.
     */
    const isaacsim::client::prims::Prim& getShaders() const;

    /**
     * @brief Set the values of a shader input on the selected materials.
     * @details The input attribute is created on the shaders that do not have it yet. Numeric values outside the
     *          valid range of the input are clipped, with a warning.
     * @param[in] name    Shader input name, without the @c "inputs:" namespace (e.g. @c "diffuse_color_constant").
     * @param[in] values  Asset paths for asset inputs (a single string or one per prim), or numeric values for other
     *                    inputs (shape @c (N,1) for scalars or @c (N,K) for K-component vectors). Broadcast rules
     *                    apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if the input name is not supported, or the values do not match the input type.
     */
    void setInputValues(const std::string& name,
                        const ShaderInputValueType& values,
                        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the values of a shader input on the selected materials.
     * @param[in] name    Shader input name, without the @c "inputs:" namespace (e.g. @c "diffuse_color_constant").
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Asset paths (one per prim) for asset inputs, or numeric values (shape @c (N,1) or @c (N,K)).
     * @throws std::invalid_argument if the input name is not supported.
     * @throws interfaces::StatusError if the input is not authored on a selected shader (INVALID_ARGUMENT, with the
     * absence detail).
     */
    isaacsim::client::prims::OutputValueType getInputValues(const std::string& name,
                                                            const std::optional<array::Array>& indices = std::nullopt) const;

protected:
    /** @brief Checks whether the shader prim at a path is of a given material type. */
    using ShaderPredicate =
        std::function<bool(const std::shared_ptr<interfaces::IContext>& context, const std::string& shaderPath)>;

    /**
     * @brief Construct a VisualMaterial wrapper over existing USD Material prims, without modifying them.
     * @param[in] context         Simulation context retained by the wrapper.
     * @param[in] paths           Single path or list of paths to existing USD Material prims.
     * @param[in] inputs          Specifications of the supported shader inputs. Must outlive the wrapper.
     * @param[in] isShaderOfType  Checks whether a shader is of the wrapped material type.
     * @param[in] typeDescription Material type description, for error messages.
     * @throws std::runtime_error if a path does not correspond to an existing USD Material prim, or its surface
     *         shader is not found or is not of the wrapped material type.
     */
    VisualMaterial(std::shared_ptr<interfaces::IContext> context,
                   const interfaces::Paths& paths,
                   const ShaderInputSpecifications& inputs,
                   const ShaderPredicate& isShaderOfType,
                   const std::string& typeDescription);

    /**
     * @brief Check whether the prims at the given paths are USD Materials whose surface shader matches a predicate.
     * @param[in] context        Simulation context the prims are checked in.
     * @param[in] paths          Single path or list of paths. May include regular expressions.
     * @param[in] isShaderOfType Checks whether a shader is of the material type.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per resolved prim.
     */
    static array::Array _areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                   const interfaces::Paths& paths,
                                   const ShaderPredicate& isShaderOfType);

    /**
     * @brief Find the surface shader of each prim.
     * @param[in] context Simulation context of the prims.
     * @param[in] paths   Paths of existing prims.
     * @return Shader paths, one per prim, or an empty string for a prim without a surface shader.
     */
    static std::vector<std::string> _findShaders(const std::shared_ptr<interfaces::IContext>& context,
                                                 const std::vector<std::string>& paths);

    /**
     * @brief Define new USD Material prims, each with a child MDL Shader prim named @c Shader connected to the
     *        material's MDL surface, volume and displacement outputs.
     * @param[in] context       Simulation context of the prims.
     * @param[in] paths         Single path or list of paths to non-existing prims.
     * @param[in] sourceAsset   MDL module asset path (e.g. @c "OmniPBR.mdl").
     * @param[in] subIdentifier MDL material name within the module (e.g. @c "OmniPBR").
     * @return Paths of the defined materials.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     */
    static std::vector<std::string> _defineMdlMaterials(const std::shared_ptr<interfaces::IContext>& context,
                                                        const interfaces::Paths& paths,
                                                        const std::string& sourceAsset,
                                                        const std::string& subIdentifier);

    /** @brief Surface shaders of the wrapped materials, one per material. */
    std::optional<isaacsim::client::prims::Prim> m_shaders;
    /** @brief Specifications of the supported shader inputs. */
    const ShaderInputSpecifications* m_inputs = nullptr;
};

} // namespace visual_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
