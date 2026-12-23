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

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>

#include <memory>
#include <string>

namespace test
{

/**
 * @brief Creates an empty OpenUSD stage to use as the context of a test.
 */
inline std::shared_ptr<isaacsim::common::interfaces::IContext> makeTestContext()
{
    auto context = isaacsim::context::usd::makeUsdContext();
    REQUIRE_UNARY(context->create().hasValue());
    return context;
}

/**
 * @brief Defines a prim in a test context.
 */
inline void definePrim(const std::shared_ptr<isaacsim::common::interfaces::IContext>& context,
                       const std::string& path,
                       const std::string& typeName = "Xform")
{
    REQUIRE_UNARY(dynamic_cast<isaacsim::context::usd::UsdContext&>(*context).definePrim(path, typeName).hasValue());
}

/**
 * @brief Closes the stage of a test context.
 * @return @c true once the stage is closed.
 */
inline bool closeStage(const std::shared_ptr<isaacsim::common::interfaces::IContext>& context)
{
    return dynamic_cast<isaacsim::context::usd::UsdContext&>(*context).close().hasValue();
}

} // namespace test
