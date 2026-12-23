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

#include "Pick.hpp"
#include "isaacsim/common/array/Array.hpp"
#include "isaacsim/common/interfaces/IData.hpp"
#include "isaacsim/common/interfaces/Types.hpp"

#include <isaacsim/rendering/manager/Frame.hpp>

#include <optional>
#include <string>
#include <utility>
namespace isaacsim
{
namespace rendering
{
namespace manager
{

namespace interfaces = common::interfaces;

interfaces::Result<void> requestPick(interfaces::IData& data,
                                     const std::string& renderProductPath,
                                     const PickRequest& request)
{
    auto encoded = details::encodePickRequest(request);
    if (!encoded)
    {
        return interfaces::Unexpected(encoded.getError());
    }
    return data.write(renderProductPath, g_kPickRequestAttribute, std::move(encoded.getValue()));
}

interfaces::Result<PickResult> readPick(const interfaces::IData& data,
                                        const std::string& renderProductPath,
                                        std::optional<interfaces::Timestamp> time)
{
    auto answer = data.read(renderProductPath, g_kPickResultAttribute, time);
    if (!answer)
    {
        return interfaces::Unexpected(answer.getError());
    }
    return details::decodeStoredPickResult(answer.getValue());
}

} // namespace manager
} // namespace rendering
} // namespace isaacsim
