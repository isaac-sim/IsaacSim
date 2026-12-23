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

#include <memory>
#include <optional>
#include <string>
#include <tuple>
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

namespace non_visual_materials
{

/** @brief Non-visual material attributes: a single attribute, one shared set, or one set per prim. */
using NonVisualAttributesType =
    std::variant<std::string, std::vector<std::string>, std::vector<std::vector<std::string>>>;

/**
 * @class NonVisualMaterial
 * @brief Wrapper over one or more USD Material prims carrying SimReady non-visual (sensor) material semantics.
 * @details
 * The semantics are authored as the @c omni:simready:nonvisual:base and @c omni:simready:nonvisual:coating tokens,
 * and the @c omni:simready:nonvisual:attributes token array, following the SimReady non-visual materials
 * specification, which requires the base material and leaves the coatings and attributes optional.
 *
 * A non-visual material defines no surface shader: the semantics can also be authored on a visual material (e.g.
 * an @c OmniPbrMaterial) to create a single material with both visual and non-visual properties.
 */
class ISAACSIM_CLIENT_PRIMS_API NonVisualMaterial : public isaacsim::client::prims::Prim
{
public:
    /**
     * @brief Construct a NonVisualMaterial wrapper over existing USD Material prims, without modifying them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing USD Material prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing USD Material prim.
     */
    NonVisualMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~NonVisualMaterial() override = default;

    /**
     * @brief Define new USD Material prims with the non-visual material semantics, optionally configure them, and
     *        wrap them.
     * @details Semantics that are not given are initialized to @c "none".
     * @param[in] context    Simulation context retained by the wrapper.
     * @param[in] paths      Single path or list of paths to non-existing prims.
     * @param[in] bases      Initial base materials (shape @c (N,)). Optional.
     * @param[in] coatings   Initial coatings (shape @c (N,)). Optional.
     * @param[in] attributes Initial attributes: a single attribute or one set of attributes shared by all prims, or
     *                       one set per prim (shape @c (N,)). Optional.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     * @throws std::invalid_argument if a base, coating or attribute is not supported.
     */
    static NonVisualMaterial define(
        const std::shared_ptr<interfaces::IContext>& context,
        const interfaces::Paths& paths,
        const std::optional<std::variant<std::string, std::vector<std::string>>>& bases = std::nullopt,
        const std::optional<std::variant<std::string, std::vector<std::string>>>& coatings = std::nullopt,
        const std::optional<NonVisualAttributesType>& attributes = std::nullopt);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details Tests for USD Material prims with an authored @c omni:simready:nonvisual:base, the semantics that the
     *          SimReady non-visual materials specification requires.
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
     * @brief Encode the non-visual material semantics of the prims at the given paths into material IDs.
     * @details Each ID packs the base (bits 0-7), the coating (bits 8-10) and the attribute flags (bits 11-15).
     *          Missing or unsupported semantics are encoded as @c "none" (0).
     *          Since this method is static, the returned array is always allocated on the CPU.
     * @param[in] context Simulation context the prims are read from.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @return Material IDs (dtype uint16, shape @c (N,1)), one per resolved prim.
     * @throws std::runtime_error if the given paths do not correspond to existing prims.
     */
    static array::Array encodeMaterialIds(const std::shared_ptr<interfaces::IContext>& context,
                                          const interfaces::Paths& paths);

    /**
     * @brief Decode material IDs into non-visual material semantics.
     * @param[in] ids Material IDs (shape @c (N,1)).
     * @return One (base, coating, attributes) tuple per ID. Unknown values decode as @c "none".
     * @throws std::invalid_argument if an ID is outside the unsigned 16-bit integer range.
     */
    static std::vector<std::tuple<std::string, std::string, std::vector<std::string>>> decodeMaterialIds(
        const array::Array& ids);

    /**
     * @brief Set the base materials of the selected materials.
     * @param[in] bases   Base materials (shape @c (N,)). Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a base is not supported, or the number of bases is neither 1 nor the number
     *         of selected prims.
     */
    void setBases(const std::variant<std::string, std::vector<std::string>>& bases,
                  const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the base materials of the selected materials.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Base materials, one per selected prim (@c "none" if not authored).
     */
    std::vector<std::string> getBases(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the coatings of the selected materials.
     * @param[in] coatings Coatings (shape @c (N,)). Broadcast rules apply.
     * @param[in] indices  Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a coating is not supported, or the number of coatings is neither 1 nor the
     *         number of selected prims.
     */
    void setCoatings(const std::variant<std::string, std::vector<std::string>>& coatings,
                     const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the coatings of the selected materials.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Coatings, one per selected prim (@c "none" if not authored).
     */
    std::vector<std::string> getCoatings(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the attributes of the selected materials.
     * @details The attributes are authored as a token array. An existing attribute of the same name that holds a
     *          @c string value is removed first and re-authored as a token array.
     * @param[in] attributes A single attribute or one set of attributes shared by all selected prims, or one set of
     *                       attributes per selected prim (shape @c (N,)). Broadcast rules apply.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if an attribute is not supported, or if the number of attribute sets is neither 1
     *         nor the number of selected prims.
     */
    void setAttributes(const NonVisualAttributesType& attributes,
                       const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the attributes of the selected materials.
     * @details An attribute that holds a single @c string value instead of a token array is read as a
     *          single-element set.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Attribute sets, one per selected prim (@c ["none"] if not authored).
     */
    std::vector<std::vector<std::string>> getAttributes(const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace non_visual_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
