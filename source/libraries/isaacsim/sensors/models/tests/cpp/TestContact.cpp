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
 * @brief Tests the contact model: the threshold, the selection of records by radius, the net force and the contacts
 * tensor.
 */

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/sensors/models/contact/ContactModel.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

using isaacsim::common::array::Array;

using namespace isaacsim::sensors::models;

namespace
{

/** Rows of three numbers, in a float64 Array. */
Array rows(std::vector<double> values)
{
    const auto count = static_cast<int64_t>(values.size() / 3);
    return Array(std::move(values)).reshape({ count, 3 });
}

/** Records that push along x with 3 N at (1.5, 2, 3.25) and along y with 4 N at (4.5, 2, 3). */
ContactRecords twoRecords()
{
    return { Array(std::vector<double>{ 3.0, 4.0 }), rows({ 1.5, 2.0, 3.25, 4.5, 2.0, 3.0 }),
             rows({ 1.0, 0.0, 0.0, 0.0, 1.0, 0.0 }) };
}

} // namespace

TEST_CASE("a threshold is valid when it is finite, not negative and ascending")
{
    CHECK(isValidThreshold(ContactThreshold{}));
    CHECK(isValidThreshold(ContactThreshold{ 0.0, 0.0 }));
    CHECK_FALSE(isValidThreshold(ContactThreshold{ -1.0, 1.0 }));
    CHECK_FALSE(isValidThreshold(ContactThreshold{ 2.0, 1.0 }));
    CHECK_FALSE(isValidThreshold(ContactThreshold{ std::nan(""), 1.0 }));
    CHECK_FALSE(isValidThreshold(ContactThreshold{ 0.0, std::numeric_limits<double>::infinity() }));
}

TEST_CASE("a model keeps its threshold and radius, and refuses ones that cannot be used")
{
    const ContactModel defaults;
    CHECK(defaults.threshold().minimum == 0.01);
    CHECK(defaults.threshold().maximum == 100000.0);
    CHECK_FALSE(defaults.radius().has_value());
    CHECK(ContactModel(ContactThreshold{ 1.0, 2.0 }, 0.5).radius() == 0.5);
    CHECK_THROWS_AS(ContactModel(ContactThreshold{ 2.0, 1.0 }), std::invalid_argument);
    for (const double radius : { 0.0, -1.0, std::nan(""), std::numeric_limits<double>::infinity() })
    {
        CAPTURE(radius);
        CHECK_THROWS_AS(ContactModel(ContactThreshold{}, radius), std::invalid_argument);
    }
}

TEST_CASE("a refused threshold is named by values that read back as the ones given")
{
    // Printed to six digits, both values would read 1, and the refusal would name a valid threshold.
    CHECK_THROWS_WITH_AS(ContactModel(ContactThreshold{ 1.0000001, 1.0 }),
                         "the contact threshold must be finite, with a minimum of 0 or more that is not above the "
                         "maximum, not a minimum of 1.0000001 and a maximum of 1",
                         std::invalid_argument);
    CHECK_THROWS_WITH_AS(
        ContactModel(ContactThreshold{}, -0.1234567), doctest::Contains("not -0.1234567"), std::invalid_argument);
}

TEST_CASE("the threshold clamps a force to its maximum and drops one below its minimum")
{
    const ContactModel model(ContactThreshold{ 1.0, 10.0 });
    CHECK(model.measure(5.0).force == 5.0);
    CHECK(model.measure(5.0).inContact);
    CHECK(model.measure(1.0).inContact);
    CHECK(model.measure(50.0).force == 10.0);
    CHECK_FALSE(model.measure(0.5).inContact);
    CHECK(model.measure(0.5).force == 0.0);
    // A force of 0 is never a contact, even when the minimum is 0.
    CHECK_FALSE(ContactModel(ContactThreshold{ 0.0, 10.0 }).measure(0.0).inContact);
    // With the same minimum and maximum, a force reaches that value or is no contact.
    const ContactModel equal(ContactThreshold{ 5.0, 5.0 });
    CHECK(equal.measure(7.0).force == 5.0);
    CHECK(equal.measure(5.0).inContact);
    CHECK_FALSE(equal.measure(4.9).inContact);
}

TEST_CASE("records are selected by their distance to the sensor, and all of them without a radius")
{
    const ContactRecords records = twoRecords();
    // 0.25 from the first record and 3 from the second.
    const ContactVector sensor{ 1.5, 2.0, 3.0 };
    CHECK(ContactModel({}, 1.0).select(records, sensor).forces.flatten().get<std::vector<double>>() ==
          std::vector<double>{ 3.0 });
    CHECK(ContactModel({}, 5.0).select(records, sensor).forces.flatten().get<std::vector<double>>() ==
          std::vector<double>{ 3.0, 4.0 });
    CHECK(ContactModel({}, 0.1).select(records, sensor).forces.flatten().get<std::vector<double>>().empty());
    // A record at exactly the radius is not within it.
    CHECK(ContactModel({}, 0.25).select(records, sensor).forces.flatten().get<std::vector<double>>().empty());
    CHECK(ContactModel({}, 1.0).select(records, sensor).points.flatten().get<std::vector<double>>() ==
          std::vector<double>{ 1.5, 2.0, 3.25 });
    CHECK(ContactModel().select(records, sensor).forces.flatten().get<std::vector<double>>() ==
          std::vector<double>{ 3.0, 4.0 });
}

TEST_CASE("the reading of records adds their force vectors, so opposite forces cancel")
{
    const ContactModel model;
    CHECK(model.measure(twoRecords()).force == doctest::Approx(5.0));
    const ContactRecords opposite{ Array(std::vector<double>{ 3.0, 3.0 }), rows({ 1.0, 2.0, 3.0, 1.0, 2.0, 3.0 }),
                                   rows({ 0.0, 0.0, 1.0, 0.0, 0.0, -1.0 }) };
    CHECK_FALSE(model.measure(opposite).inContact);
    const ContactRecords none{ Array(std::vector<double>{}), rows({}), rows({}) };
    CHECK(model.measure(none).force == 0.0);
}

TEST_CASE("the contacts tensor has one vector for each channel of each record, in order")
{
    const ContactModel model;
    const Array tensor = model.contactsTensor(
        twoRecords(), { ContactChannel::ePosition, ContactChannel::eImpulse }, std::chrono::milliseconds(500));
    CHECK(tensor.shape().shape() == std::vector<int64_t>{ 2, 2, 3 });
    CHECK(tensor.flatten().get<std::vector<double>>() ==
          std::vector<double>{ 1.5, 2.0, 3.25, 1.5, 0.0, 0.0, 4.5, 2.0, 3.0, 0.0, 2.0, 0.0 });
    const ContactRecords none{ Array(std::vector<double>{}), rows({}), rows({}) };
    CHECK(model.contactsTensor(none, { ContactChannel::eNormal }, std::chrono::milliseconds(500)).shape().shape() ==
          std::vector<int64_t>{ 0, 1, 3 });
}

TEST_CASE("records of different sizes, or a value that is not finite, are refused")
{
    const ContactModel model;
    const ContactRecords mismatched{ Array(std::vector<double>{ 1.0, 2.0 }), rows({ 0.0, 0.0, 0.0 }),
                                     rows({ 0.0, 0.0, 1.0 }) };
    CHECK_THROWS_AS(model.measure(mismatched), std::invalid_argument);
    CHECK_THROWS_AS(model.measure(std::nan("")), std::invalid_argument);
    CHECK_THROWS_AS(model.measure(std::numeric_limits<double>::infinity()), std::invalid_argument);
    const ContactRecords infinite{ Array(std::vector<double>{ std::nan("") }), rows({ 0.0, 0.0, 0.0 }),
                                   rows({ 0.0, 0.0, 1.0 }) };
    CHECK_THROWS_AS(
        model.contactsTensor(infinite, { ContactChannel::eImpulse }, std::chrono::seconds(1)), std::runtime_error);
}
