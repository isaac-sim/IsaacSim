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
#include <isaacsim/common/interfaces/StatusError.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace test
{

using isaacsim::context::usd::Backend;

/**
 * @brief Gets the name of a backend, for test case captures.
 */
inline std::string getBackendName(Backend backend)
{
    return backend == Backend::eOpenUsd ? "openusd" : "ovstage";
}

/**
 * @brief Creates an empty stage to use as the context of a test.
 */
inline std::shared_ptr<isaacsim::common::interfaces::IContext> makeTestContext(Backend backend = Backend::eOpenUsd)
{
    auto context = isaacsim::context::usd::makeUsdContext(backend);
    REQUIRE_UNARY(context->create().hasValue());
    return context;
}

/**
 * @brief Opens a USD file as the context of a test.
 */
inline std::shared_ptr<isaacsim::common::interfaces::IContext> openTestContext(const std::string& usdPath,
                                                                               Backend backend = Backend::eOpenUsd)
{
    auto context = isaacsim::context::usd::makeUsdContext(backend);
    REQUIRE_UNARY(context->create(isaacsim::common::interfaces::StageSource(usdPath)).hasValue());
    return context;
}

/**
 * @brief Runs a call and returns the status code of the StatusError it throws, or no value if it does not throw.
 */
inline std::optional<isaacsim::common::interfaces::StatusCode> getThrownCode(const std::function<void()>& call)
{
    try
    {
        call();
    }
    catch (const isaacsim::common::interfaces::StatusError& error)
    {
        return error.getStatus().code;
    }
    return std::nullopt;
}

/**
 * @brief Gets each frame rate's numerator and denominator in sensor order, with (0, 1) for the provider's cadence.
 */
inline std::vector<uint64_t> getFrameRateLanes(
    const std::vector<std::optional<isaacsim::common::interfaces::RationalRate>>& rates)
{
    std::vector<uint64_t> lanes;
    for (const auto& rate : rates)
    {
        lanes.push_back(rate ? rate->numerator : 0);
        lanes.push_back(rate ? rate->denominator : 1);
    }
    return lanes;
}

} // namespace test
