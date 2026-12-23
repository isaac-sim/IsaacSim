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

#include <isaacsim/client/utils/Export.h>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/StatusError.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <initializer_list>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace utils
{

namespace interfaces = isaacsim::common::interfaces;

/**
 * @brief Returns the value of a successful result by value, or throws its failure.
 * @details Unlike `call().getValue()`, which returns a reference into the temporary result, the returned value
 * outlives the result, so it is safe in a range-based for loop or bound to `const auto&`. For `Result<void>`, only
 * checks success.
 *
 * @tparam Value Type of the value held on success, or void.
 *
 * @param[in] result Result of an interface call.
 *
 * @return The held value, or nothing for `Result<void>`.
 *
 * @throws interfaces::StatusError If the result holds a failure.
 */
template <class Value>
Value take(interfaces::Result<Value> result)
{
    return std::move(result).getValue();
}

/**
 * @brief Checks that a context is set.
 *
 * @param[in] context Simulation context.
 *
 * @return The context.
 *
 * @throws std::invalid_argument If the context is null.
 */
ISAACSIM_CLIENT_UTILS_API const std::shared_ptr<interfaces::IContext>& requireContext(
    const std::shared_ptr<interfaces::IContext>& context);

/**
 * @brief Gets the data access (IData) capability of a context.
 *
 * @param[in] context Simulation context.
 *
 * @return The context as an IData interface.
 *
 * @throws std::invalid_argument If the context is null.
 * @throws interfaces::StatusError If the context does not implement IData (NOT_SUPPORTED).
 */
ISAACSIM_CLIENT_UTILS_API interfaces::IData& getDataInterface(const std::shared_ptr<interfaces::IContext>& context);

/**
 * @brief Gets the prim authoring (IPrim) capability of a context.
 *
 * @param[in] context Simulation context.
 *
 * @return The context as an IPrim interface.
 *
 * @throws std::invalid_argument If the context is null.
 * @throws interfaces::StatusError If the context does not implement IPrim (NOT_SUPPORTED).
 */
ISAACSIM_CLIENT_UTILS_API interfaces::IPrim& getPrimInterface(const std::shared_ptr<interfaces::IContext>& context);

/**
 * @brief Gets the stage capability (creation, saving and parameters) of a context.
 *
 * @param[in] context Simulation context.
 *
 * @return The context as an IStage interface.
 *
 * @throws std::invalid_argument If the context is null.
 * @throws interfaces::StatusError If the context does not implement IStage (NOT_SUPPORTED).
 */
ISAACSIM_CLIENT_UTILS_API interfaces::IStage& getStageInterface(const std::shared_ptr<interfaces::IContext>& context);

/**
 * @brief Reads the direct children of each prim.
 * @details The pseudo-root "/" lists the root prims.
 *
 * @param[in] context Simulation context.
 * @param[in] paths Existing prims, or the pseudo-root.
 *
 * @return The child paths, one list per path. An empty @p paths returns an empty list.
 *
 * @throws std::invalid_argument If the context is null and @p paths is not empty.
 * @throws interfaces::StatusError If the read fails, for example for a missing prim.
 */
ISAACSIM_CLIENT_UTILS_API std::vector<std::vector<std::string>> readChildren(
    const std::shared_ptr<interfaces::IContext>& context, const std::vector<std::string>& paths);

/**
 * @brief Reads one string attribute per prim.
 *
 * @param[in] context Simulation context.
 * @param[in] paths Existing prims.
 * @param[in] attribute String attribute name, such as "usd-prim-type".
 *
 * @return The values, one per path. An empty @p paths returns an empty list.
 *
 * @throws std::invalid_argument If the context is null and @p paths is not empty.
 * @throws interfaces::StatusError If the read fails or the attribute does not hold strings.
 */
ISAACSIM_CLIENT_UTILS_API std::vector<std::string> readStrings(const std::shared_ptr<interfaces::IContext>& context,
                                                               const std::vector<std::string>& paths,
                                                               std::string_view attribute);

/**
 * @brief Reads one string-list attribute per prim.
 *
 * @param[in] context Simulation context.
 * @param[in] paths Existing prims.
 * @param[in] attribute String-list attribute name, such as "usd-schemas".
 *
 * @return The values, one list per path. An empty @p paths returns an empty list.
 *
 * @throws std::invalid_argument If the context is null and @p paths is not empty.
 * @throws interfaces::StatusError If the read fails or the attribute does not hold string lists.
 */
ISAACSIM_CLIENT_UTILS_API std::vector<std::vector<std::string>> readStringLists(
    const std::shared_ptr<interfaces::IContext>& context,
    const std::vector<std::string>& paths,
    std::string_view attribute);

/**
 * @brief Reads the direct children of each selected prim.
 * @details Behaves as the overload that takes a list of paths.
 *
 * @param[in] context Simulation context.
 * @param[in] paths Selection of existing prims, or the pseudo-root.
 *
 * @return The child paths, one list per selected prim.
 *
 * @throws std::invalid_argument If the context is null, unless @p paths is an empty path list.
 * @throws interfaces::StatusError If the read fails, for example for a missing prim.
 */
ISAACSIM_CLIENT_UTILS_API std::vector<std::vector<std::string>> readChildren(
    const std::shared_ptr<interfaces::IContext>& context, const interfaces::Query& paths);
/**
 * @brief Reads one string attribute per selected prim.
 * @details Behaves as the overload that takes a list of paths.
 *
 * @param[in] context Simulation context.
 * @param[in] paths Selection of existing prims.
 * @param[in] attribute String attribute name, such as "usd-prim-type".
 *
 * @return The values, one per selected prim.
 *
 * @throws std::invalid_argument If the context is null, unless @p paths is an empty path list.
 * @throws interfaces::StatusError If the read fails or the attribute does not hold strings.
 */
ISAACSIM_CLIENT_UTILS_API std::vector<std::string> readStrings(const std::shared_ptr<interfaces::IContext>& context,
                                                               const interfaces::Query& paths,
                                                               std::string_view attribute);
/**
 * @brief Reads one string-list attribute per selected prim.
 * @details Behaves as the overload that takes a list of paths.
 *
 * @param[in] context Simulation context.
 * @param[in] paths Selection of existing prims.
 * @param[in] attribute String-list attribute name, such as "usd-schemas".
 *
 * @return The values, one list per selected prim.
 *
 * @throws std::invalid_argument If the context is null, unless @p paths is an empty path list.
 * @throws interfaces::StatusError If the read fails or the attribute does not hold string lists.
 */
ISAACSIM_CLIENT_UTILS_API std::vector<std::vector<std::string>> readStringLists(
    const std::shared_ptr<interfaces::IContext>& context, const interfaces::Query& paths, std::string_view attribute);

/**
 * @brief Reads the direct children of each prim in a braced list of paths.
 * @details Behaves as the overload that takes a list of paths.
 *
 * @param[in] context Simulation context.
 * @param[in] paths Paths of existing prims, or the pseudo-root.
 *
 * @return The child paths, one list per path.
 *
 * @throws std::invalid_argument If the context is null and @p paths is not empty.
 * @throws interfaces::StatusError If the read fails, for example for a missing prim.
 */
inline std::vector<std::vector<std::string>> readChildren(const std::shared_ptr<interfaces::IContext>& context,
                                                          std::initializer_list<std::string> paths)
{
    return readChildren(context, interfaces::PrimPaths(paths));
}
/**
 * @brief Reads one string attribute per prim in a braced list of paths.
 * @details Behaves as the overload that takes a list of paths.
 *
 * @param[in] context Simulation context.
 * @param[in] paths Paths of existing prims.
 * @param[in] attribute String attribute name, such as "usd-prim-type".
 *
 * @return The values, one per path.
 *
 * @throws std::invalid_argument If the context is null and @p paths is not empty.
 * @throws interfaces::StatusError If the read fails or the attribute does not hold strings.
 */
inline std::vector<std::string> readStrings(const std::shared_ptr<interfaces::IContext>& context,
                                            std::initializer_list<std::string> paths,
                                            std::string_view attribute)
{
    return readStrings(context, interfaces::PrimPaths(paths), attribute);
}
/**
 * @brief Reads one string-list attribute per prim in a braced list of paths.
 * @details Behaves as the overload that takes a list of paths.
 *
 * @param[in] context Simulation context.
 * @param[in] paths Paths of existing prims.
 * @param[in] attribute String-list attribute name, such as "usd-schemas".
 *
 * @return The values, one list per path.
 *
 * @throws std::invalid_argument If the context is null and @p paths is not empty.
 * @throws interfaces::StatusError If the read fails or the attribute does not hold string lists.
 */
inline std::vector<std::vector<std::string>> readStringLists(const std::shared_ptr<interfaces::IContext>& context,
                                                             std::initializer_list<std::string> paths,
                                                             std::string_view attribute)
{
    return readStringLists(context, interfaces::PrimPaths(paths), attribute);
}

} // namespace utils
} // namespace client
} // namespace isaacsim
