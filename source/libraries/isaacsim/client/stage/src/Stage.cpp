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

#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/client/utils/Prim.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace stage
{

namespace
{

using utils::take;

constexpr char g_kStageParameters[] = "stage";

[[noreturn]] void throwUnexpectedParameter(const char* name, const char* expected)
{
    throw interfaces::StatusError(
        interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                            "Stage parameter '" + std::string(name) + "' does not hold " + expected,
                            {} });
}

/**
 * @brief Reads a string stage parameter.
 * @throws interfaces::StatusError if the read fails, or the parameter is not a string (eInvalidArgument).
 */
std::string getStageString(const interfaces::IStage& stage, const char* name)
{
    auto parameter = take(stage.getParameter(g_kStageParameters, name));
    if (auto* value = std::get_if<std::string>(&parameter))
    {
        return std::move(*value);
    }
    throwUnexpectedParameter(name, "a string");
}

/**
 * @brief Reads a numeric stage parameter; an integer converts to double.
 * @throws interfaces::StatusError if the read fails, or the parameter is not a number (eInvalidArgument).
 */
double getStageNumber(const interfaces::IStage& stage, const char* name)
{
    const auto parameter = take(stage.getParameter(g_kStageParameters, name));
    if (const auto* value = std::get_if<double>(&parameter))
    {
        return *value;
    }
    if (const auto* value = std::get_if<std::int64_t>(&parameter))
    {
        return static_cast<double>(*value);
    }
    throwUnexpectedParameter(name, "a number");
}

void setStageNumber(interfaces::IStage& stage, const char* name, const std::optional<double>& value)
{
    if (value.has_value())
    {
        take(stage.setParameter(g_kStageParameters, name, *value));
    }
}

} // namespace

Stage::Stage(std::shared_ptr<interfaces::IContext> context) : m_context(std::move(context))
{
    utils::requireContext(m_context);
}

std::shared_ptr<interfaces::IContext> Stage::getContext() const
{
    return m_context;
}

void Stage::saveStage(const std::string& usdPath) const
{
    take(utils::getStageInterface(m_context).save(interfaces::StageSink(usdPath)));
}

std::string Stage::exportStageToString() const
{
    std::string text;
    take(utils::getStageInterface(m_context).save(interfaces::StageSink(std::ref(text))));
    return text;
}

void Stage::closeStage() const
{
    take(utils::getStageInterface(m_context).close());
}

void Stage::addReference(const std::string& usdPath,
                         const std::string& path,
                         const std::string& typeName,
                         const std::optional<std::unordered_map<std::string, std::string>>& variants) const
{
    take(utils::getStageInterface(m_context).addReferenceToStage(usdPath, path, typeName));
    if (variants.has_value())
    {
        take(utils::getPrimInterface(m_context).setVariantSelection({ path }, *variants));
    }
}

void Stage::definePrim(const std::string& path, const std::string& typeName) const
{
    take(utils::getPrimInterface(m_context).definePrim(path, typeName));
}

void Stage::movePrim(const std::string& path, const std::string& destinationPath) const
{
    take(utils::getPrimInterface(m_context).movePrim(path, destinationPath));
}

void Stage::removePrim(const std::string& path) const
{
    take(utils::getPrimInterface(m_context).removePrim(path));
}

std::tuple<double, double> Stage::getUnits() const
{
    const auto& stage = utils::getStageInterface(m_context);
    return { getStageNumber(stage, "meters-per-unit"), getStageNumber(stage, "kilograms-per-unit") };
}

void Stage::setUnits(std::optional<double> metersPerUnit, std::optional<double> kilogramsPerUnit) const
{
    auto& stage = utils::getStageInterface(m_context);
    setStageNumber(stage, "meters-per-unit", metersPerUnit);
    setStageNumber(stage, "kilograms-per-unit", kilogramsPerUnit);
}

std::string Stage::getUpAxis() const
{
    return getStageString(utils::getStageInterface(m_context), "up-axis");
}

void Stage::setUpAxis(const std::string& upAxis) const
{
    take(utils::getStageInterface(m_context).setParameter(g_kStageParameters, "up-axis", upAxis));
}

std::tuple<double, double, double> Stage::getTimeCode() const
{
    const auto& stage = utils::getStageInterface(m_context);
    return { getStageNumber(stage, "start-time-code"), getStageNumber(stage, "end-time-code"),
             getStageNumber(stage, "time-codes-per-second") };
}

void Stage::setTimeCode(std::optional<double> startTimeCode,
                        std::optional<double> endTimeCode,
                        std::optional<double> timeCodesPerSecond) const
{
    auto& stage = utils::getStageInterface(m_context);
    setStageNumber(stage, "start-time-code", startTimeCode);
    setStageNumber(stage, "end-time-code", endTimeCode);
    setStageNumber(stage, "time-codes-per-second", timeCodesPerSecond);
}

std::string Stage::generateStringRepresentation(const std::string& mode) const
{
    if (mode != "list" && mode != "tree")
    {
        throw std::invalid_argument("Invalid mode: '" + mode + "'. Valid modes are: 'list', 'tree'");
    }
    // Depth-first pre-order from the pseudo-root, as USD traverses a stage.
    std::vector<std::string> paths = utils::findMatchingPrimPaths(m_context, "/", /*traverse=*/true);
    paths.erase(std::remove(paths.begin(), paths.end(), "/"), paths.end());
    const std::vector<std::string> typeNames = utils::readStrings(m_context, paths, "usd-prim-type");
    std::ostringstream stream;
    if (mode == "tree")
    {
        stream << "/ ()";
    }
    for (std::size_t index = 0; index < paths.size(); ++index)
    {
        const std::string& path = paths[index];
        if (mode == "list")
        {
            stream << (index ? "\n" : "") << path << " (" << typeNames[index] << ")";
            continue;
        }
        const auto depth = std::count(path.begin(), path.end(), '/');
        std::string prefix;
        for (long level = 0; level < depth - 1; ++level)
        {
            prefix += "│  ";
        }
        stream << "\n" << prefix << "├─ " << path.substr(path.find_last_of('/') + 1) << " (" << typeNames[index] << ")";
    }
    return stream.str();
}

} // namespace stage
} // namespace client
} // namespace isaacsim
