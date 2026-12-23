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

#include <isaacsim/common/interfaces/Types.hpp>

#include <string>
#include <utility>

namespace isaacsim
{
namespace simulation
{
namespace details
{
namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @brief Make the failure of a scheduler call.
 * @param[in] code Status code of the failure.
 * @param[in] message Message that names the offending input and what was expected.
 * @return The failure, to return as a Result.
 */
inline interfaces::Unexpected makeError(interfaces::StatusCode code, std::string message)
{
    return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
}

} // namespace details
} // namespace simulation
} // namespace isaacsim
