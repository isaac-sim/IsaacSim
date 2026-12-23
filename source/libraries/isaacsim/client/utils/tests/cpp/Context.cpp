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

#include "TestContext.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

using namespace isaacsim::client::utils;

namespace
{

/**
 * @brief Data-only context without IPrim or IStage capabilities.
 */
class DataOnlyContext final : public interfaces::IContext, public interfaces::IData
{
public:
    interfaces::Result<interfaces::Values> read(const interfaces::Query& /*paths*/,
                                                std::string_view /*attribute*/,
                                                std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) const override
    {
        return interfaces::Values(interfaces::Values::StringList{ "value" });
    }

    interfaces::Result<void> write(const interfaces::Query& /*paths*/,
                                   std::string_view /*attribute*/,
                                   interfaces::Values /*values*/,
                                   std::optional<interfaces::Timestamp> /*time*/ = std::nullopt) override
    {
        return {};
    }
};

/**
 * @brief Context without any capability.
 */
class EmptyContext final : public interfaces::IContext
{
};

interfaces::StatusCode getThrownCode(const std::function<void()>& call)
{
    try
    {
        call();
    }
    catch (const interfaces::StatusError& error)
    {
        return error.getStatus().code;
    }
    FAIL("Expected a StatusError");
    return interfaces::StatusCode::eInternalError;
}

} // namespace

TEST_SUITE("Context")
{

    TEST_CASE("take")
    {
        CHECK_EQ(take(interfaces::Result<int>(3)), 3);
        CHECK_NOTHROW(take(interfaces::Result<void>()));
        const interfaces::Status failure{ interfaces::StatusCode::eNotFound, "missing", {} };
        CHECK(getThrownCode([&] { take(interfaces::Result<void>(interfaces::Unexpected(failure))); }) ==
              interfaces::StatusCode::eNotFound);
        CHECK(getThrownCode([&] { (void)take(interfaces::Result<int>(interfaces::Unexpected(failure))); }) ==
              interfaces::StatusCode::eNotFound);
    }

    TEST_CASE("requireContext | getDataInterface | getPrimInterface | getStageInterface")
    {
        const std::shared_ptr<interfaces::IContext> missing;
        CHECK_THROWS_AS(requireContext(missing), std::invalid_argument);
        CHECK_THROWS_AS(getDataInterface(missing), std::invalid_argument);
        CHECK_THROWS_AS(getPrimInterface(missing), std::invalid_argument);
        CHECK_THROWS_AS(getStageInterface(missing), std::invalid_argument);

        const auto context = test::makeTestContext();
        CHECK_UNARY(requireContext(context).get() == context.get());
        CHECK_NOTHROW(getDataInterface(context));
        CHECK_NOTHROW(getPrimInterface(context));
        CHECK_NOTHROW(getStageInterface(context));

        const auto dataOnlyContext = std::make_shared<DataOnlyContext>();
        const std::shared_ptr<interfaces::IContext> dataOnly = dataOnlyContext;
        CHECK_UNARY(&getDataInterface(dataOnly) == static_cast<interfaces::IData*>(dataOnlyContext.get()));
        CHECK(getThrownCode([&] { getPrimInterface(dataOnly); }) == interfaces::StatusCode::eNotSupported);
        CHECK(getThrownCode([&] { getStageInterface(dataOnly); }) == interfaces::StatusCode::eNotSupported);

        const std::shared_ptr<interfaces::IContext> empty = std::make_shared<EmptyContext>();
        CHECK(getThrownCode([&] { getDataInterface(empty); }) == interfaces::StatusCode::eNotSupported);
        CHECK(getThrownCode([&] { getPrimInterface(empty); }) == interfaces::StatusCode::eNotSupported);
        CHECK(getThrownCode([&] { getStageInterface(empty); }) == interfaces::StatusCode::eNotSupported);
    }

    TEST_CASE("readChildren | readStrings | readStringLists")
    {
        const auto context = test::makeTestContext();
        test::definePrim(context, "/World/A", "Cube");

        CHECK_EQ(readChildren(context, { "/", "/World" }),
                 (std::vector<std::vector<std::string>>{ { "/World" }, { "/World/A" } }));
        CHECK_EQ(readStrings(context, { "/World/A" }, "usd-prim-type"), std::vector<std::string>{ "Cube" });
        CHECK_EQ(readStringLists(context, { "/World/A" }, "usd-schemas"), std::vector<std::vector<std::string>>{ {} });
        CHECK_UNARY(readStrings(context, {}, "usd-prim-type").empty());

        // Wrong value kinds and failed reads are reported as status errors
        CHECK(getThrownCode([&] { readStrings(context, { "/World/A" }, "usd-children"); }) ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(getThrownCode([&] { readChildren(context, { "/World/Missing" }); }) ==
              interfaces::StatusCode::eInvalidArgument);
    }
}
