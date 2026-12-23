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

#include <doctest/doctest.h>
#include <isaacsim/common/exceptions/Exceptions.hpp>
// This suite covers the StatusError.hpp forwarding header itself.
#include <isaacsim/common/interfaces/StatusError.hpp> // IWYU pragma: keep
#include <isaacsim/common/interfaces/Types.hpp>

#include <string>

using namespace isaacsim::common::interfaces;

TEST_SUITE("StatusError")
{
    TEST_CASE("StatusError carries the failed status")
    {
        const StatusError error(
            Status{ StatusCode::eTimeout, "Participant timed out", { { "participant", std::string("physics") } } });
        CHECK_EQ(std::string(error.what()), "Participant timed out");
        CHECK_EQ(error.getStatus().code, StatusCode::eTimeout);
        CHECK_EQ(std::get<std::string>(error.getStatus().details.at("participant")), "physics");
    }

    TEST_CASE("StatusError is an Isaac Sim exception")
    {
        CHECK_THROWS_AS(throw StatusError(Status{ StatusCode::eNotFound, "missing" }),
                        isaacsim::common::exceptions::IsaacSimException);
    }
}
