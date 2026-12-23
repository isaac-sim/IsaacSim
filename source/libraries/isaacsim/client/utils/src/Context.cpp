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

#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace utils
{

namespace
{

template <class Storage>
Storage readStorage(const std::shared_ptr<interfaces::IContext>& context,
                    const interfaces::Query& paths,
                    std::string_view attribute,
                    const char* expected)
{
    if (const auto* list = interfaces::details::QueryAccess::pathList(paths); list && list->empty())
    {
        return {};
    }
    auto values = take(getDataInterface(context).read(paths, attribute));
    auto* storage = std::get_if<Storage>(&values.getStorage());
    if (!storage)
    {
        throw interfaces::StatusError(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                "Attribute '" + std::string(attribute) + "' does not hold " + expected,
                                {} });
    }
    return std::move(*storage);
}

} // namespace

const std::shared_ptr<interfaces::IContext>& requireContext(const std::shared_ptr<interfaces::IContext>& context)
{
    if (!context)
    {
        throw std::invalid_argument("A simulation context is required");
    }
    return context;
}

interfaces::IData& getDataInterface(const std::shared_ptr<interfaces::IContext>& context)
{
    auto* data = dynamic_cast<interfaces::IData*>(requireContext(context).get());
    if (!data)
    {
        throw interfaces::StatusError(
            interfaces::Status{ interfaces::StatusCode::eNotSupported, "The context does not implement IData", {} });
    }
    return *data;
}

interfaces::IPrim& getPrimInterface(const std::shared_ptr<interfaces::IContext>& context)
{
    auto* prim = dynamic_cast<interfaces::IPrim*>(requireContext(context).get());
    if (!prim)
    {
        throw interfaces::StatusError(
            interfaces::Status{ interfaces::StatusCode::eNotSupported, "The context does not implement IPrim", {} });
    }
    return *prim;
}

interfaces::IStage& getStageInterface(const std::shared_ptr<interfaces::IContext>& context)
{
    auto* stage = dynamic_cast<interfaces::IStage*>(requireContext(context).get());
    if (!stage)
    {
        throw interfaces::StatusError(
            interfaces::Status{ interfaces::StatusCode::eNotSupported, "The context does not implement IStage", {} });
    }
    return *stage;
}

std::vector<std::vector<std::string>> readChildren(const std::shared_ptr<interfaces::IContext>& context,
                                                   const interfaces::Query& paths)
{
    return readStringLists(context, paths, "usd-children");
}

std::vector<std::string> readStrings(const std::shared_ptr<interfaces::IContext>& context,
                                     const interfaces::Query& paths,
                                     std::string_view attribute)
{
    return readStorage<interfaces::Values::StringList>(context, paths, attribute, "strings");
}

std::vector<std::vector<std::string>> readStringLists(const std::shared_ptr<interfaces::IContext>& context,
                                                      const interfaces::Query& paths,
                                                      std::string_view attribute)
{
    return readStorage<interfaces::Values::NestedStringList>(context, paths, attribute, "string lists");
}

std::vector<std::vector<std::string>> readChildren(const std::shared_ptr<interfaces::IContext>& context,
                                                   const std::vector<std::string>& paths)
{
    return readChildren(context, interfaces::PrimPaths(paths));
}
std::vector<std::string> readStrings(const std::shared_ptr<interfaces::IContext>& context,
                                     const std::vector<std::string>& paths,
                                     std::string_view attribute)
{
    return readStrings(context, interfaces::PrimPaths(paths), attribute);
}
std::vector<std::vector<std::string>> readStringLists(const std::shared_ptr<interfaces::IContext>& context,
                                                      const std::vector<std::string>& paths,
                                                      std::string_view attribute)
{
    return readStringLists(context, interfaces::PrimPaths(paths), attribute);
}

} // namespace utils
} // namespace client
} // namespace isaacsim
