// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>

#include <initializer_list>
#include <string>

namespace interfaces = isaacsim::common::interfaces;

TEST_SUITE("isaacsim.common.ovstage")
{
    TEST_CASE("The rules of an input that the host reads")
    {
        using isaacsim::common::ovstage::checkNativeInput;
        CHECK(checkNativeInput({ { "/World/A", "/World/B" }, "omni:xform" }, true));
        // A declaration may name no prims; the context's own inputs may not.
        CHECK(checkNativeInput({ {}, "omni:xform" }, false));
        const auto none = checkNativeInput({ {}, "omni:xform" }, true);
        REQUIRE_FALSE(none);
        CHECK_EQ(none.getError().code, interfaces::StatusCode::eInvalidArgument);
        for (const char* attribute : { "", "xform*", "_hidden", "usd-path" })
        {
            for (const bool requirePrims : { false, true })
            {
                const auto rejected = checkNativeInput({ { "/World/A" }, attribute }, requirePrims);
                REQUIRE_FALSE(rejected);
                CHECK_EQ(rejected.getError().code, interfaces::StatusCode::eInvalidArgument);
            }
        }
        // Names that only resemble the hidden ones are readable.
        CHECK(checkNativeInput({ { "/World/A" }, "usd" }, true));
        CHECK(checkNativeInput({ { "/World/A" }, "a_b" }, true));
        for (const char* path : { "World/A", "" })
        {
            const auto rejected = checkNativeInput({ { "/World/A", path }, "omni:xform" }, false);
            REQUIRE_FALSE(rejected);
            CHECK_EQ(rejected.getError().code, interfaces::StatusCode::eInvalidArgument);
        }
    }

    TEST_CASE("Attribute-name validation reports the rejected declaration")
    {
        using isaacsim::common::ovstage::checkNativeAttributeName;
        for (const auto* name : { "", "*", "a*b", "_", "usd-", "usd-path" })
        {
            const auto result = checkNativeAttributeName(name, "an output");
            REQUIRE_FALSE(result);
            CHECK_EQ(result.getError().code, interfaces::StatusCode::eInvalidArgument);
            CHECK_NE(result.getError().message.find("an output"), std::string::npos);
            CHECK_NE(result.getError().message.find("'" + std::string(name) + "'"), std::string::npos);
        }
        for (const auto* name : { "usd", "usd_path", "a_b", "omni:xform" })
        {
            CHECK(checkNativeAttributeName(name, "an output"));
        }
    }
}
