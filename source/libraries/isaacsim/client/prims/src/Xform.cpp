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

#include "details/Arguments.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/details/TransformAccess.hpp>
#include <isaacsim/common/ovstage/details/TransformMath.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/common/string/String.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{

namespace
{

namespace transforms = isaacsim::common::ovstage::details;
namespace string = isaacsim::common::string;

std::string toBindingRelationship(const std::string& purpose)
{
    if (purpose == "all")
    {
        return "material:binding";
    }
    if (purpose == "physics")
    {
        return "material:binding:physics";
    }
    throw std::invalid_argument("Invalid material purpose: '" + purpose + "'. Supported purposes are 'all' and 'physics'");
}

} // namespace

Xform::Xform(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Xform(std::move(context), paths, "Xformable")
{
}

Xform Xform::define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    Xform xforms(context, _definePrims(context, paths, "Xform"));
    xforms.resetXformOpProperties();
    return xforms;
}

Xform::Xform(std::shared_ptr<interfaces::IContext> context,
             const interfaces::Paths& paths,
             const std::optional<std::string>& typeName)
    : Prim(std::move(context), paths, /*resolvePaths=*/true, typeName)
{
}

array::Array Xform::_resolveColors(const ColorType& colors, const std::optional<array::Array>& indices) const
{
    const int64_t count = _resolveIndexedSize(indices);
    // Color tokens resolve to one RGB triple per selected prim, while numeric values are taken as given.
    const array::Array values = std::visit(
        [this, &indices](const auto& value) -> array::Array
        {
            if constexpr (std::is_same_v<std::decay_t<decltype(value)>, array::Array>)
            {
                return value;
            }
            else
            {
                const std::vector<std::string> tokens = _resolveStringList(value, indices, "colors");
                std::vector<float> components;
                components.reserve(tokens.size() * 3);
                for (const std::string& token : tokens)
                {
                    const std::vector<float> rgb = string::resolveColor(token);
                    components.insert(components.end(), rgb.begin(), rgb.end());
                }
                return array::Array(components).reshape({ tokens.size(), 3 });
            }
        },
        colors);
    // A scalar or flat input describes a single color (an RGB triple, or a grayscale value that spreads over the three
    // channels), which a leading axis of one keeps apart from an input holding one color per prim.
    const array::Array rows = values.ndim() <= 1 ? values.reshape({ 1, -1 }) : values;
    return rows.broadcastTo({ count, 3 });
}

void Xform::_setDisplayColors(const ColorType& colors, const std::optional<array::Array>& indices) const
{
    // An empty selection writes nothing, whatever the colors.
    const int64_t count = _resolveIndexedSize(indices);
    if (count == 0)
    {
        return;
    }
    // Array-typed attributes are not broadcast by 'setAttributeValues', so the colors are laid out here. The primvar
    // holds an array of colors per prim, hence the middle one-element axis.
    this->setAttributeValues("primvars:displayColor", _resolveColors(colors, indices).reshape({ count, 1, 3 }), indices);
    // A single color per prim, so a per-point interpolation authored earlier no longer applies.
    this->_setPropertyMetadataIfSupported("primvars:displayColor", "interpolation", "constant", indices);
}

void Xform::setVisibilities(const array::Array& visibilities, const std::optional<array::Array>& indices) const
{
    // Note: this sets the authored visibility token, not the computed visibility.
    // MakeVisible/MakeInvisible is not exposed through the base-class Prim interface. Use USD APIs directly if needed.
    auto bools = visibilities.flatten().get<std::vector<bool>>();
    std::vector<std::string> tokens(bools.size());
    for (std::size_t i = 0; i < bools.size(); ++i)
    {
        tokens[i] = bools[i] ? "inherited" : "invisible";
    }
    this->setAttributeValues("visibility", tokens, indices);
}

array::Array Xform::getVisibilities(const std::optional<array::Array>& indices) const
{
    // Note: this gets the authored visibility token, not the computed visibility.
    // Requires UsdGeomImageable::ComputeVisibility, which is not available through the
    // base-class Prim interface. Use USD APIs directly if needed.
    const auto tokens = std::get<std::vector<std::string>>(this->getAttributeValues("visibility", indices));
    std::vector<bool> bools(tokens.size());
    for (std::size_t i = 0; i < tokens.size(); ++i)
    {
        bools[i] = tokens[i] != "invisible";
    }
    return array::Array(bools).reshape({ -1, 1 });
}

void Xform::bindMaterials(const Prim& materials,
                          const std::string& purpose,
                          const std::optional<array::Array>& weakerThanDescendants,
                          const std::optional<array::Array>& indices) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Xform.bindMaterials");

    const std::string relationship = toBindingRelationship(purpose);
    const auto count = static_cast<std::size_t>(_resolveIndexedSize(indices));
    if (count == 0)
    {
        return;
    }
    const auto& materialPaths = materials.paths();
    // Validate the arguments before authoring, so that invalid ones leave the prims untouched
    if (materialPaths.size() != 1 && materialPaths.size() != count)
    {
        throw std::invalid_argument("Expected one material or one material per selected prim, got " +
                                    std::to_string(materialPaths.size()) + " for " + std::to_string(count) + " prims");
    }
    if (!array::all(materials.isA("Material")).item<bool>())
    {
        throw std::invalid_argument("The materials wrapper contains prims that are not USD Materials");
    }
    // USD stores the binding strength as the 'bindMaterialAs' token of the binding relationship. Boolean flags of one
    // or one per selected prim are required, so that indices passed positionally in their place are rejected.
    std::vector<std::string> strengths;
    if (weakerThanDescendants.has_value())
    {
        const array::Array& flags = *weakerThanDescendants;
        // A scalar, a vector, or a column
        const bool isColumn = flags.ndim() < 2 || (flags.ndim() == 2 && flags.shape()[1] == 1);
        if (flags.dtype() != array::Dtype::Bool() || !isColumn || (flags.size() != 1 && flags.size() != count))
        {
            throw std::invalid_argument("Expected one boolean binding strength flag or one per selected prim (shape (" +
                                        std::to_string(count) + ", 1))");
        }
        strengths.reserve(flags.size());
        for (const bool weaker : flags.flatten().get<std::vector<bool>>())
        {
            strengths.push_back(weaker ? "weakerThanDescendants" : "strongerThanDescendants");
        }
    }
    std::vector<std::vector<std::string>> targets;
    targets.reserve(materialPaths.size());
    for (const std::string& path : materialPaths)
    {
        targets.push_back({ path });
    }
    this->applyApi("MaterialBindingAPI", std::nullopt, indices);
    this->setRelationshipTargets(relationship, targets, indices);
    if (!strengths.empty())
    {
        this->setPropertyMetadata(relationship, "bindMaterialAs", strengths, indices);
    }
}

std::vector<std::string> Xform::getBoundMaterials(const std::string& purpose,
                                                  const std::optional<array::Array>& indices) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Xform.getBoundMaterials");

    const auto targets = this->getRelationshipTargets(toBindingRelationship(purpose), indices);
    std::vector<std::string> materials;
    materials.reserve(targets.size());
    // A well-formed binding relationship has a single target
    for (const auto& primTargets : targets)
    {
        materials.push_back(primTargets.empty() ? std::string() : primTargets.front());
    }
    return materials;
}

std::tuple<array::Array, array::Array> Xform::getWorldPoses(const std::optional<array::Array>& indices,
                                                            const std::string& rotationFormat) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Xform.getWorldPoses");

    transforms::validateRotationFormat(rotationFormat);
    const auto count = static_cast<size_t>(_resolveIndexedSize(indices));
    if (count == 0)
    {
        return transforms::toPoses({}, rotationFormat);
    }
    return transforms::toPoses(
        transforms::TransformReader(*m_dataInterface).worlds(_resolveIndexedQuery(indices), _resolveIndexedPaths(indices)),
        rotationFormat);
}

void Xform::setWorldPoses(const std::optional<array::Array>& positions,
                          const std::optional<array::Array>& orientations,
                          const std::optional<array::Array>& indices,
                          const std::string& rotationFormat) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Xform.setWorldPoses");

    transforms::validateRotationFormat(rotationFormat);
    details::requireAny({ positions.has_value(), orientations.has_value() }, "'positions' and 'orientations'");
    const auto paths = _resolveIndexedPaths(indices);
    if (paths.empty())
    {
        return;
    }
    const auto query = _resolveIndexedQuery(indices);
    transforms::writeWorldPoses(*m_dataInterface, query, paths, positions, orientations, rotationFormat);
}

std::tuple<array::Array, array::Array> Xform::getLocalPoses(const std::optional<array::Array>& indices,
                                                            const std::string& rotationFormat) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Xform.getLocalPoses");

    transforms::validateRotationFormat(rotationFormat);
    const auto count = static_cast<size_t>(_resolveIndexedSize(indices));
    if (count == 0)
    {
        return transforms::toPoses({}, rotationFormat);
    }
    return transforms::toPoses(
        transforms::TransformReader(*m_dataInterface).locals(_resolveIndexedQuery(indices), _resolveIndexedPaths(indices)),
        rotationFormat);
}

void Xform::setLocalPoses(const std::optional<array::Array>& translations,
                          const std::optional<array::Array>& orientations,
                          const std::optional<array::Array>& indices,
                          const std::string& rotationFormat) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Xform.setLocalPoses");

    transforms::validateRotationFormat(rotationFormat);
    details::requireAny({ translations.has_value(), orientations.has_value() }, "'translations' and 'orientations'");
    const auto count = static_cast<size_t>(_resolveIndexedSize(indices));
    if (count == 0)
    {
        return;
    }
    const auto query = _resolveIndexedQuery(indices);
    const auto locals = transforms::TransformReader(*m_dataInterface).locals(query, _resolveIndexedPaths(indices));
    transforms::writeLocalMatrices(
        *m_dataInterface, query, transforms::replacePoses(locals, translations, orientations, rotationFormat));
}

array::Array Xform::getLocalScales(const std::optional<array::Array>& indices) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Xform.getLocalScales");

    const auto count = static_cast<size_t>(_resolveIndexedSize(indices));
    std::vector<double> scales;
    scales.reserve(count * 3);
    if (count != 0)
    {
        for (const auto& matrix : transforms::TransformReader(*m_dataInterface)
                                      .locals(_resolveIndexedQuery(indices), _resolveIndexedPaths(indices)))
        {
            const auto scale = transforms::decompose(matrix).scale;
            scales.insert(scales.end(), scale.begin(), scale.end());
        }
    }
    return array::Array(scales).reshape({ count, 3 });
}

void Xform::setLocalScales(const array::Array& scales, const std::optional<array::Array>& indices) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Xform.setLocalScales");

    const auto count = static_cast<size_t>(_resolveIndexedSize(indices));
    if (count == 0)
    {
        return;
    }
    const auto rows = transforms::expandRows(scales, count, 3);
    const auto query = _resolveIndexedQuery(indices);
    auto matrices = transforms::TransformReader(*m_dataInterface).locals(query, _resolveIndexedPaths(indices));
    for (size_t row = 0; row < count; ++row)
    {
        auto trs = transforms::decompose(matrices[row]);
        std::copy_n(rows.data() + row * 3, 3, trs.scale.data());
        matrices[row] = transforms::compose(trs);
    }
    transforms::writeLocalMatrices(*m_dataInterface, query, matrices);
}

void Xform::resetXformOpProperties() const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Xform.resetXformOpProperties");

    if (!m_paths.empty())
    {
        utils::take(m_dataInterface->write(m_query, "xform:op-order:reset", array::Array(true)));
    }
}

array::Array Xform::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("Xformable");
}

} // namespace prims
} // namespace client
} // namespace isaacsim
