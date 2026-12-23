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

#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/local/LocalContext.hpp>

#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace local
{
namespace details
{

/**
 * @brief Test seam that LocalContext befriends: the steps of its table of stage attributes, called on one request, so
 * a test compares the table the stored read serves with the one the column reads compose.
 * @details A friend reaches every private member of LocalContext. Only the library's tests define this struct, here,
 * once; every test file that uses it includes this header.
 */
struct StageTableAccess
{
    using Request = LocalContext::StageTableRequest;

    /** @brief The checks before the columns: the request, its failure, or no value for a table physics serves. */
    static std::optional<interfaces::Result<Request>> prepare(const LocalContext& context,
                                                              const interfaces::Query& paths,
                                                              const std::vector<std::string>& attributes)
    {
        return context._prepareStageTable(paths, attributes);
    }

    /** @brief The table the stored read serves, or no value where it leaves the request to compose(). */
    static std::optional<interfaces::AttributeTable> serve(const LocalContext& context,
                                                           const interfaces::Query& paths,
                                                           const std::vector<std::string>& attributes,
                                                           const Request& request)
    {
        return context._serveStoredTable(paths, attributes, request);
    }

    /** @brief The table the column reads compose, counting the columns whose rows are a copy if @p copied is set. */
    static interfaces::Result<interfaces::AttributeTable> compose(const LocalContext& context,
                                                                  const interfaces::Query& paths,
                                                                  const std::vector<std::string>& attributes,
                                                                  Request request,
                                                                  size_t* copied = nullptr)
    {
        return context._composeStageColumns(paths, attributes, std::move(request), copied);
    }
};

} // namespace details
} // namespace local
} // namespace context
} // namespace isaacsim
