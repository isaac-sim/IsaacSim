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

#include "isaacsim/common/logging/LoggingHost.h"

namespace isaacsim
{
namespace common
{
namespace logging
{
namespace details
{

/**
 * @brief Attach a borrowed Carbonite logging interface as the process backend.
 *
 * @param[in] carboniteLogging Borrowed `carb::logging::ILogging*`; NULL is rejected.
 * @param[out] token Receives the registration token on success.
 * @return The result documented for `isaacsimCommonLoggingAttachCarboniteHost`.
 */
IsaacSimCommonLoggingHostResult attachCarboniteHost(void* carboniteLogging,
                                                    IsaacSimCommonLoggingHostToken& token) noexcept;

/**
 * @brief Detach the Carbonite logging interface registered under @p token.
 *
 * @param[in] token Token returned by attachCarboniteHost().
 * @return The result documented for `isaacsimCommonLoggingDetachCarboniteHost`.
 */
IsaacSimCommonLoggingHostResult detachCarboniteHost(IsaacSimCommonLoggingHostToken token) noexcept;

} // namespace details
} // namespace logging
} // namespace common
} // namespace isaacsim
