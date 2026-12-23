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

/**
 * @file
 * @brief Tests the argument checks that the sensor models share.
 */

#include "../../src/Validation.hpp"
#include "isaacsim/common/interfaces/Types.hpp"

#include <doctest/doctest.h>
#include <isaacsim/sensors/models/RigidBodyState.hpp>

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

using namespace isaacsim::sensors::physics::sensor::details;
using isaacsim::common::interfaces::StatusCode;
using isaacsim::common::interfaces::StatusError;
using isaacsim::sensors::models::quat;
using isaacsim::sensors::models::vec3;

TEST_CASE("The model argument checks name what they reject")
{
    CHECK_NOTHROW(requireSchema("A", "a sensor"));
    CHECK_THROWS_WITH_AS(requireSchema("", "an IMU model"), "an IMU model needs a schema", std::invalid_argument);
    CHECK_NOTHROW(requireFinite(vec3(0.0, 1.0, 2.0), "gravity"));
    CHECK_THROWS_WITH_AS(
        requireFinite(vec3(0.0, std::nan(""), 2.0), "gravity"), "gravity must be finite", std::invalid_argument);
    CHECK_NOTHROW(requireVector(vec3(0.0, 1.0, 2.0), 3, "gravity"));
    CHECK_THROWS_WITH_AS(
        requireVector(quat(0.0, 0.0, 0.0, 1.0), 3, "gravity"), "gravity must be shaped (3,)", std::invalid_argument);
    CHECK_NOTHROW(requireSourceCount({ "/A" }, 1, "an IMU product"));
    CHECK_THROWS_WITH_AS(
        requireSourceCount({}, 1, "an IMU product"), "an IMU product must name exactly one prim, not 0", StatusError);
    CHECK_THROWS_WITH_AS(
        requireSourceCount({ "/A" }, 2, "a pair"), "a pair must name exactly 2 prims, not 1", StatusError);
    try
    {
        requireSourceCount({}, 1, "an IMU product");
        FAIL("expected a StatusError");
    }
    catch (const StatusError& error)
    {
        CHECK(error.getStatus().code == StatusCode::eInvalidArgument);
    }
}
