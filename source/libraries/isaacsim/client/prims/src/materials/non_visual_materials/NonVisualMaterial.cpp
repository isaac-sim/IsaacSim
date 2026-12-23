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

#include "../MaterialUtils.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/materials/non_visual_materials/NonVisualMaterial.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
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
namespace non_visual_materials
{

namespace
{

// SimReady non-visual material semantics, see
// https://nvidia.github.io/simready-foundation/latest/capabilities/nonvisual_sensors/nonvisual_materials/nonvisual_attributes_table.html
struct Specification
{
    std::string_view name;
    int value;
};

// Base materials (bits 0-7 of a material ID).
constexpr Specification g_kBases[]{
    { "none", 0 }, // Default, unlabeled, or unspecified.
    { "aluminum", 1 }, // Signs, poles, etc.
    { "steel", 2 }, // Heavy construction metals.
    { "oxidized_steel", 3 }, // Rusted steel.
    { "iron", 4 }, // Manhole covers, drainage grills, etc.
    { "oxidized_iron", 5 }, // Rusted iron.
    { "silver", 6 }, // Shiny metals.
    { "brass", 7 }, // Architecture.
    { "bronze", 8 }, // Statues, etc.
    { "oxidized_Bronze_Patina", 9 }, // Old statues.
    { "tin", 10 }, // Food cans, etc.
    { "plastic", 11 }, // Generic plastics, etc.
    { "fiberglass", 12 }, // Car bumpers, etc.
    { "carbon_fiber", 13 }, // Car parts, bicycle parts, etc.
    { "vinyl", 14 }, // Car interior, etc.
    { "plexiglass", 15 }, // Light covers, etc.
    { "pvc", 16 }, // Water tubing, etc.
    { "nylon", 17 }, // Plastic bags, etc.
    { "polyester", 18 }, // Some clothing, etc.
    { "clear_glass", 19 }, // Glass that is clear with no contaminants.
    { "frosted_glass", 20 }, // Glass that has volumetric particulates/imperfections.
    { "one_way_mirror", 21 }, // Building glass panels.
    { "mirror", 22 }, // Side mirrors, etc.
    { "ceramic_glass", 23 }, // Heavy duty glass in construction.
    { "asphalt", 24 }, // Roads, etc.
    { "concrete", 25 }, // Construction.
    { "leaf_grass", 26 }, // Live vegetation.
    { "dead_leaf_grass", 27 }, // Dead vegetation.
    { "rubber", 28 }, // Tires, etc.
    { "wood", 29 }, // Construction.
    { "bark", 30 }, // Trees, vegetation.
    { "cardboard", 31 }, // Boxes, etc.
    { "paper", 32 }, // News papers, paper bags, writing paper, etc.
    { "fabric", 33 }, // Clothing.
    { "skin", 34 }, // Human, pig, etc.
    { "fur_hair", 35 }, // Human head, animal, etc.
    { "leather", 36 }, // Clothing, car interior, etc.
    { "marble", 37 }, // Construction.
    { "brick", 38 }, // Construction.
    { "stone", 39 }, // Nature, stones that have structure.
    { "gravel", 40 }, // Nature, finer stones such as pebbles.
    { "dirt", 41 }, // Nature, very fine granules such as sand/dust.
    { "mud", 42 }, // Nature, wet dirt.
    { "water", 43 }, // Nature, water fountains, lakes, rivers, etc.
    { "salt_water", 44 }, // Nature, oceans and seas, free from biologics.
    { "snow", 45 }, // Nature, frozen water droplets (crystalline).
    { "ice", 46 }, // Nature, frozen water, larger bodies.
    { "calibration_lambertian", 47 }, // Special material with defined diffuse reflectance such as target panels with
                                      // known reflectance.
};

// Coatings (bits 8-10 of a material ID).
constexpr Specification g_kCoatings[]{
    { "none", 0 }, // Default, unlabeled, or unspecified coating.
    { "paint", 1 }, // Painted.
    { "clearcoat", 2 }, // Clear-coated.
    { "paint_clearcoat", 3 }, // Painted and clear-coated.
};

// Attribute flags (bits 11-15 of a material ID), combined as a bitfield.
constexpr Specification g_kAttributes[]{
    { "none", 0 }, // Unspecified attribute.
    { "emissive", 1 }, // Energy emitting surface.
    { "retroreflective", 2 }, // Retro-reflective surface.
    { "single_sided", 4 }, // Single-sided surface (non-thin geometry).
    { "visually_transparent", 8 }, // Material is visually transparent.
};

constexpr const char* g_kBaseAttribute = "omni:simready:nonvisual:base";
constexpr const char* g_kCoatingAttribute = "omni:simready:nonvisual:coating";
constexpr const char* g_kAttributesAttribute = "omni:simready:nonvisual:attributes";
constexpr const char* g_kNone = "none";

template <std::size_t Size>
int findValue(const Specification (&specifications)[Size], std::string_view name)
{
    const auto found = std::find_if(std::begin(specifications), std::end(specifications),
                                    [name](const Specification& specification) { return specification.name == name; });
    return found == std::end(specifications) ? 0 : found->value;
}

template <std::size_t Size>
std::string findName(const Specification (&specifications)[Size], int value)
{
    const auto found = std::find_if(std::begin(specifications), std::end(specifications),
                                    [value](const Specification& specification) { return specification.value == value; });
    return found == std::end(specifications) ? g_kNone : std::string(found->name);
}

template <std::size_t Size>
void validateNames(const Specification (&specifications)[Size],
                   const std::vector<std::string>& names,
                   const std::string& description)
{
    for (const std::string& name : names)
    {
        if (std::none_of(std::begin(specifications), std::end(specifications),
                         [&name](const Specification& specification) { return specification.name == name; }))
        {
            std::string supported;
            for (const Specification& specification : specifications)
            {
                supported += (supported.empty() ? "'" : ", '") + std::string(specification.name) + "'";
            }
            throw std::invalid_argument("Invalid " + description + ": '" + name + "'. Supported values: " + supported);
        }
    }
}

/** @brief Reads a token (or legacy string) attribute of one prim, or "none" if it is missing. */
std::string readToken(const std::shared_ptr<interfaces::IContext>& context,
                      const std::string& path,
                      const std::string& attribute)
{
    return details::readString(context, path, attribute).value_or(g_kNone);
}

/** @brief Reads the attributes of one prim, as a token array or a legacy string, or ["none"] if they are missing. */
std::vector<std::string> readAttributes(const std::shared_ptr<interfaces::IContext>& context, const std::string& path)
{
    auto values = utils::getDataInterface(context).read(path, g_kAttributesAttribute);
    if (values.hasValue())
    {
        const auto& storage = values.getValue().getStorage();
        if (const auto* nested = std::get_if<interfaces::Values::NestedStringList>(&storage);
            nested && nested->size() == 1 && !nested->front().empty())
        {
            return nested->front();
        }
        if (const auto* strings = std::get_if<interfaces::Values::StringList>(&storage); strings && strings->size() == 1)
        {
            return { strings->front() };
        }
    }
    return { g_kNone };
}

/** @brief Removes the attributes authored with the former custom string type, so that they can be authored as tokens.
 */
void removeFormerAttributes(const std::shared_ptr<interfaces::IContext>& context, const std::vector<std::string>& paths)
{
    std::vector<std::string> formerPaths;
    for (const std::string& path : paths)
    {
        const auto values = utils::getDataInterface(context).read(path, g_kAttributesAttribute);
        if (values.hasValue() && std::holds_alternative<interfaces::Values::StringList>(values.getValue().getStorage()))
        {
            formerPaths.push_back(path);
        }
    }
    if (!formerPaths.empty())
    {
        utils::take(utils::getPrimInterface(context).removePrimAttribute(formerPaths, g_kAttributesAttribute));
    }
}

} // namespace

NonVisualMaterial::NonVisualMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Prim(std::move(context), paths, /*resolvePaths=*/true, "Material")
{
}

NonVisualMaterial NonVisualMaterial::define(
    const std::shared_ptr<interfaces::IContext>& context,
    const interfaces::Paths& paths,
    const std::optional<std::variant<std::string, std::vector<std::string>>>& bases,
    const std::optional<std::variant<std::string, std::vector<std::string>>>& coatings,
    const std::optional<NonVisualAttributesType>& attributes)
{
    NonVisualMaterial materials(context, _definePrims(context, paths, "Material"));
    details::removeOnFailure(context, materials.paths(),
                             [&]()
                             {
                                 materials.setBases(bases.value_or(g_kNone));
                                 materials.setCoatings(coatings.value_or(g_kNone));
                                 materials.setAttributes(attributes.value_or(g_kNone));
                             });
    return materials;
}

array::Array NonVisualMaterial::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                          const interfaces::Paths& paths)
{
    const Prim prims(context, paths);
    std::vector<bool> haveBases;
    haveBases.reserve(prims.size());
    for (const std::string& path : prims.paths())
    {
        haveBases.push_back(details::readString(context, path, g_kBaseAttribute).has_value());
    }
    return prims.isA("Material") && array::Array(haveBases).reshape({ -1, 1 });
}

array::Array NonVisualMaterial::encodeMaterialIds(const std::shared_ptr<interfaces::IContext>& context,
                                                  const interfaces::Paths& paths)
{
    const Prim prims(context, paths);
    std::vector<uint16_t> ids;
    ids.reserve(prims.size());
    for (const std::string& path : prims.paths())
    {
        const int base = findValue(g_kBases, readToken(context, path, g_kBaseAttribute)) & 0xFF;
        const int coating = findValue(g_kCoatings, readToken(context, path, g_kCoatingAttribute)) & 0x7;
        int flags = 0;
        for (const std::string& attribute : readAttributes(context, path))
        {
            flags |= findValue(g_kAttributes, attribute);
        }
        ids.push_back(static_cast<uint16_t>(base | (coating << 8) | ((flags & 0x1F) << 11)));
    }
    return array::Array(ids).reshape({ -1, 1 });
}

std::vector<std::tuple<std::string, std::string, std::vector<std::string>>> NonVisualMaterial::decodeMaterialIds(
    const array::Array& ids)
{
    std::vector<std::tuple<std::string, std::string, std::vector<std::string>>> result;
    for (const int64_t id : ids.flatten().get<std::vector<int64_t>>())
    {
        if (id < 0 || id > 0xFFFF)
        {
            throw std::invalid_argument("The given material ID (" + std::to_string(id) +
                                        ") is outside the unsigned 16-bit integer range");
        }
        const int value = static_cast<int>(id);
        std::vector<std::string> attributes;
        const int flags = (value >> 11) & 0x1F;
        for (const Specification& specification : g_kAttributes)
        {
            if (specification.value != 0 && (flags & specification.value) == specification.value)
            {
                attributes.emplace_back(specification.name);
            }
        }
        if (attributes.empty())
        {
            attributes.emplace_back(g_kNone);
        }
        result.emplace_back(
            findName(g_kBases, value & 0xFF), findName(g_kCoatings, (value >> 8) & 0x7), std::move(attributes));
    }
    return result;
}

void NonVisualMaterial::setBases(const std::variant<std::string, std::vector<std::string>>& bases,
                                 const std::optional<array::Array>& indices) const
{
    // Validate the bases and their count before modifying any prim.
    const std::vector<std::string> values = _resolveStringList(bases, indices, "bases");
    validateNames(g_kBases, values, "base");
    details::ensureAttribute(m_context, _resolveIndexedPaths(indices), g_kBaseAttribute, "token");
    this->setAttributeValues(g_kBaseAttribute, values, indices);
}

std::vector<std::string> NonVisualMaterial::getBases(const std::optional<array::Array>& indices) const
{
    std::vector<std::string> bases;
    for (const std::string& path : _resolveIndexedPaths(indices))
    {
        bases.push_back(readToken(m_context, path, g_kBaseAttribute));
    }
    return bases;
}

void NonVisualMaterial::setCoatings(const std::variant<std::string, std::vector<std::string>>& coatings,
                                    const std::optional<array::Array>& indices) const
{
    // Validate the coatings and their count before modifying any prim.
    const std::vector<std::string> values = _resolveStringList(coatings, indices, "coatings");
    validateNames(g_kCoatings, values, "coating");
    details::ensureAttribute(m_context, _resolveIndexedPaths(indices), g_kCoatingAttribute, "token");
    this->setAttributeValues(g_kCoatingAttribute, values, indices);
}

std::vector<std::string> NonVisualMaterial::getCoatings(const std::optional<array::Array>& indices) const
{
    std::vector<std::string> coatings;
    for (const std::string& path : _resolveIndexedPaths(indices))
    {
        coatings.push_back(readToken(m_context, path, g_kCoatingAttribute));
    }
    return coatings;
}

void NonVisualMaterial::setAttributes(const NonVisualAttributesType& attributes,
                                      const std::optional<array::Array>& indices) const
{
    // A single attribute or a list of attributes is one set shared by all prims.
    std::vector<std::vector<std::string>> sets;
    if (const auto* attribute = std::get_if<std::string>(&attributes))
    {
        sets = { { *attribute } };
    }
    else if (const auto* set = std::get_if<std::vector<std::string>>(&attributes))
    {
        sets = { *set };
    }
    else
    {
        sets = std::get<std::vector<std::vector<std::string>>>(attributes);
    }
    for (const auto& set : sets)
    {
        validateNames(g_kAttributes, set, "attribute");
    }
    const auto batchSize = static_cast<std::size_t>(_resolveIndexedSize(indices));
    if (sets.size() == 1)
    {
        sets.resize(batchSize, sets.front());
    }
    else if (sets.size() != batchSize)
    {
        throw std::invalid_argument("Expected 1 or " + std::to_string(batchSize) +
                                    " attribute sets in 'attributes', got " + std::to_string(sets.size()));
    }
    const std::vector<std::string> paths = _resolveIndexedPaths(indices);
    removeFormerAttributes(m_context, paths);
    details::ensureAttribute(m_context, paths, g_kAttributesAttribute, "token[]");
    this->setAttributeValues(g_kAttributesAttribute, sets, indices);
}

std::vector<std::vector<std::string>> NonVisualMaterial::getAttributes(const std::optional<array::Array>& indices) const
{
    std::vector<std::vector<std::string>> attributes;
    for (const std::string& path : _resolveIndexedPaths(indices))
    {
        attributes.push_back(readAttributes(m_context, path));
    }
    return attributes;
}

} // namespace non_visual_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
