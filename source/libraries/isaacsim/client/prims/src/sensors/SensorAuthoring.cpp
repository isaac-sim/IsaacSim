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

#include "SensorAuthoring.hpp"

#include "../details/Arguments.hpp"
#include "SensorOutputs.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/render/RenderProduct.hpp>
#include <isaacsim/client/prims/render/RenderVar.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/client/utils/Prim.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace sensors
{
namespace details
{
namespace utils = isaacsim::client::utils;
using utils::take;

void resetXformOpsIfSupported(const std::shared_ptr<interfaces::IContext>& context, const std::vector<std::string>& paths)
{
    try
    {
        prims::Xform(context, paths).resetXformOpProperties();
    }
    catch (const interfaces::StatusError& error)
    {
        if (error.getStatus().code != interfaces::StatusCode::eNotSupported)
        {
            throw;
        }
    }
}

void authorSensor(const std::shared_ptr<interfaces::IContext>& context,
                  const interfaces::Paths& paths,
                  const std::string& typeName,
                  const std::vector<std::string>& apiSchemas,
                  const std::vector<std::string>& productPaths,
                  const std::vector<Output>& outputs,
                  AuthoredSensor& authored)
{
    // Family-specific schema validation precedes this shared authoring transaction.
    const std::vector<std::string> sensors = prims::details::toStringList(paths);
    if (sensors.empty() || !std::all_of(sensors.begin(), sensors.end(), utils::isValidPrimPath))
    {
        throw std::invalid_argument("Sensor paths must be new literal prim paths, got " + formatPaths(sensors));
    }
    const auto products = productPathsFor(sensors, productPaths);
    const auto primCount = sensors.size() + products.size() * (1 + outputs.size());
    // Release the proposed-path lookup tables before creating any prims.
    {
        std::vector<std::string> allPaths;
        allPaths.reserve(primCount);
        allPaths.insert(allPaths.end(), sensors.begin(), sensors.end());
        allPaths.insert(allPaths.end(), products.begin(), products.end());
        for (const auto& product : products)
        {
            for (const auto& output : outputs)
            {
                allPaths.push_back(product + "/" + output.sourceName);
            }
        }
        const std::unordered_set<std::string_view> distinctPaths(allPaths.begin(), allPaths.end());
        if (distinctPaths.size() != allPaths.size())
        {
            throw std::invalid_argument("Sensor, product, and variable paths must be distinct");
        }
        enum class PathKind
        {
            eSensor,
            eProduct
        };
        struct Owner
        {
            PathKind kind;
            size_t index;
        };
        // The backing path vectors stay unchanged while these string views are in use.
        std::unordered_map<std::string_view, Owner> owners;
        owners.reserve(sensors.size() + products.size());
        for (size_t i = 0; i < sensors.size(); ++i)
        {
            owners.emplace(sensors[i], Owner{ PathKind::eSensor, i });
            owners.emplace(products[i], Owner{ PathKind::eProduct, i });
        }
        const auto [found, missing] = prims::Prim::resolvePaths(context, allPaths, false);
        if (!found.empty() || missing.size() != allPaths.size())
        {
            throw std::invalid_argument(
                "Sensor, product, and variable paths must be new literal prim paths; existing: " + formatPaths(found));
        }
        std::set<std::string> ancestors;
        for (std::string_view path : allPaths)
        {
            const auto owner = owners.find(path);
            for (auto parent = path.substr(0, path.rfind('/')); !parent.empty();
                 parent = parent.substr(0, parent.rfind('/')))
            {
                const auto ancestor = owners.find(parent);
                if (owner != owners.end() && ancestor != owners.end())
                {
                    const auto culprits = "'" + std::string(path) + "' inside '" + std::string(parent) + "'";
                    if (owner->second.kind == PathKind::eSensor && ancestor->second.kind == PathKind::eSensor)
                    {
                        throw std::invalid_argument("Sensor paths must not contain other sensors: " + culprits);
                    }
                    if (owner->second.kind == PathKind::eProduct && ancestor->second.kind == PathKind::eProduct)
                    {
                        throw std::invalid_argument("Product paths must not contain other products: " + culprits);
                    }
                    if (owner->second.kind == PathKind::eSensor || owner->second.index != ancestor->second.index)
                    {
                        throw std::invalid_argument("Products must not contain sensors or belong to another sensor: " +
                                                    culprits);
                    }
                }
                if (distinctPaths.count(parent) == 0)
                {
                    ancestors.emplace(parent);
                }
            }
        }
        if (!ancestors.empty())
        {
            authored.ancestors = std::get<1>(prims::Prim::resolvePaths(
                context, std::vector<std::string>(ancestors.begin(), ancestors.end()), false));
        }
    }
    auto& primInterface = utils::getPrimInterface(context);
    authored.sensors = sensors;
    authored.products = products;
    authored.created.reserve(primCount);
    auto define = [&](const std::string& path, const std::string& type)
    {
        take(primInterface.definePrim({ path }, type));
        authored.created.push_back(path);
    };
    for (const auto& path : sensors)
    {
        define(path, typeName);
    }
    prims::Prim sensorPrims(context, sensors);
    for (const auto& schema : apiSchemas)
    {
        sensorPrims.applyApi(schema);
    }
    resetXformOpsIfSupported(context, sensors);
    for (const auto& path : products)
    {
        define(path, "RenderProduct");
    }
    prims::render::RenderProduct renderProducts(context, products);
    renderProducts.setCameraPaths(sensors);
    renderProducts.setResolutions(array::Array(std::vector<int32_t>{ 640, 480 }));
    std::vector<std::vector<std::string>> ordered(products.size());
    for (auto& row : ordered)
    {
        row.reserve(outputs.size());
    }
    for (const auto& output : outputs)
    {
        std::vector<std::string> variablePaths;
        variablePaths.reserve(products.size());
        for (size_t i = 0; i < products.size(); ++i)
        {
            const auto path = products[i] + "/" + output.sourceName;
            define(path, "RenderVar");
            variablePaths.push_back(path);
            ordered[i].push_back(path);
        }
        prims::render::RenderVar variables(context, variablePaths);
        variables.setSourceNames(output.sourceName);
        variables.setDataTypes(output.dataType);
        variables.setSourceTypes("raw");
        if (!output.channels.empty())
        {
            variables.applyApi("RenderVarChannelsAPI");
            variables.createAttribute("channels", "token[]");
            variables.setAttributeValues(
                "channels", std::vector<std::vector<std::string>>(products.size(), output.channels));
        }
    }
    renderProducts.setOrderedVarPaths(ordered);
}

array::Array frameRateRows(const std::vector<std::optional<interfaces::RationalRate>>& rates, const std::string& argument)
{
    std::vector<double> values;
    values.reserve(rates.size() * 2);
    for (const auto& rate : rates)
    {
        if (!rate)
        {
            // A zero numerator selects the provider's cadence.
            values.insert(values.end(), { 0.0, 1.0 });
            continue;
        }
        // omni:sensor:frameRate holds doubles, and ovsensors reads both lanes back as integers, so each lane must be
        // one that a double holds exactly: every integer up to 2^53 is.
        constexpr uint64_t maxExact = uint64_t{ 1 } << 53;
        if (rate->numerator == 0 || rate->denominator == 0 || rate->numerator > maxExact || rate->denominator > maxExact)
        {
            throw std::invalid_argument("Invalid frame rate " + std::to_string(rate->numerator) + "/" +
                                        std::to_string(rate->denominator) + " in '" + argument +
                                        "': expected a positive numerator and denominator, each at most 2^53");
        }
        values.push_back(static_cast<double>(rate->numerator));
        values.push_back(static_cast<double>(rate->denominator));
    }
    return array::Array(values).reshape({ static_cast<int64_t>(rates.size()), 2 });
}

void writeFrameRates(const prims::Prim& sensors, const array::Array& rows, const std::optional<array::Array>& indices)
{
    sensors.createAttribute("omni:sensor:frameRate", "double2", indices);
    sensors.setAttributeValues("omni:sensor:frameRate", rows.toDtype(array::Dtype::Float64()), indices);
}

void rollbackSensor(const std::shared_ptr<interfaces::IContext>& context, const AuthoredSensor& authored)
{
    if (authored.created.empty() && authored.ancestors.empty())
    {
        return;
    }
    auto& primInterface = utils::getPrimInterface(context);
    bool removed = true;
    for (auto it = authored.created.rbegin(); it != authored.created.rend(); ++it)
    {
        removed = primInterface.removePrim({ *it }).hasValue() && removed;
    }
    for (auto it = authored.ancestors.rbegin(); it != authored.ancestors.rend(); ++it)
    {
        if (!std::get<0>(prims::Prim::resolvePaths(context, *it)).empty() &&
            utils::readChildren(context, { *it }).front().empty())
        {
            removed = primInterface.removePrim({ *it }).hasValue() && removed;
        }
    }
    if (!removed)
    {
        std::throw_with_nested(std::runtime_error("Sensor creation failed and cleanup was incomplete"));
    }
}

} // namespace details
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
