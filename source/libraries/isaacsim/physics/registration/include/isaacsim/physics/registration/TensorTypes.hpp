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

#include <cstdint>

namespace isaacsim
{
namespace physics
{
namespace registration
{

/**
 * @brief Operation directions used to classify tensor implementations.
 */
enum class ImplementationKind : int32_t
{
    /** @brief A read operation that retrieves tensor data. */
    eGet = 0,

    /** @brief A write operation that updates tensor data. */
    eSet,
};

} // namespace registration
} // namespace physics
} // namespace isaacsim
