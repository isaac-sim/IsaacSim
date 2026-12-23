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
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/MaskedUpdate.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

using isaacsim::common::array::Array;
using isaacsim::common::array::Dtype;
using isaacsim::common::array::Shape;
using isaacsim::common::interfaces::StatusCode;
using isaacsim::common::interfaces::details::mergeMaskedUpdate;

TEST_SUITE("MaskedUpdate")
{
    TEST_CASE("flagged cells replace the field's values in every row, and others keep theirs")
    {
        const Array current = Array(std::vector<float>{ 1, 2, 3, 4, 5, 6 }).reshape(Shape({ 2, 3 }));
        // (value, flag) pairs: replace (0, 1) and (1, 0) only.
        const Array input = Array(std::vector<float>{ 9, 0, 7, 1, 9, 0, 8, 1, 9, 0, 9, 0 }).reshape(Shape({ 2, 3, 2 }));
        const auto merged = mergeMaskedUpdate(current, input);
        REQUIRE(merged);
        REQUIRE(merged.getValue().has_value());
        const auto& updated = *merged.getValue();
        CHECK_EQ(updated.shape(), Shape({ 2, 3 }));
        CHECK_EQ(updated.flatten().get<std::vector<float>>(), std::vector<float>{ 1, 7, 3, 8, 5, 6 });
        // The published field is copied, not changed in place.
        CHECK_EQ(current.flatten().get<std::vector<float>>(), std::vector<float>{ 1, 2, 3, 4, 5, 6 });
    }

    TEST_CASE("an update without flags changes nothing")
    {
        const Array current(std::vector<float>{ 1, 2 });
        const Array input = Array(std::vector<float>{ 5, 0, 6, 0 }).reshape(Shape({ 2, 2 }));
        const auto merged = mergeMaskedUpdate(current, input);
        REQUIRE(merged);
        CHECK_FALSE(merged.getValue().has_value());
    }

    TEST_CASE("an update whose shape is not the field's plus a pair axis is refused")
    {
        const Array current = Array(std::vector<float>{ 1, 2, 3, 4 }).reshape(Shape({ 2, 2 }));
        for (const auto& shape : { Shape({ 2, 2 }), Shape({ 1, 2, 2 }), Shape({ 2, 2, 3 }) })
        {
            const Array input = Array(std::vector<float>(static_cast<size_t>(shape.size()), 1)).reshape(shape);
            const auto merged = mergeMaskedUpdate(current, input);
            REQUIRE_FALSE(merged);
            CHECK_EQ(merged.getError().code, StatusCode::eInvalidArgument);
        }
    }

    TEST_CASE("boolean and byte fields keep their dtype")
    {
        const Array flags = Array(std::vector<uint8_t>{ 0, 1, 0 }).toDtype(Dtype::Bool());
        const Array boolInput =
            Array(std::vector<uint8_t>{ 1, 1, 1, 0, 0, 1 }).toDtype(Dtype::Bool()).reshape(Shape({ 3, 2 }));
        const auto mergedFlags = mergeMaskedUpdate(flags, boolInput);
        REQUIRE(mergedFlags);
        const auto& updatedFlags = *mergedFlags.getValue();
        CHECK_EQ(updatedFlags.dtype(), Dtype::Bool());
        CHECK_EQ(updatedFlags.toDtype(Dtype::UInt8()).get<std::vector<uint8_t>>(), std::vector<uint8_t>{ 1, 1, 0 });

        const Array codes(std::vector<uint8_t>{ 0, 2, 1 });
        const Array codeInput = Array(std::vector<uint8_t>{ 2, 1, 0, 0, 1, 1 }).reshape(Shape({ 3, 2 }));
        const auto mergedCodes = mergeMaskedUpdate(codes, codeInput);
        REQUIRE(mergedCodes);
        const auto& updatedCodes = *mergedCodes.getValue();
        CHECK_EQ(updatedCodes.dtype(), Dtype::UInt8());
        CHECK_EQ(updatedCodes.get<std::vector<uint8_t>>(), std::vector<uint8_t>{ 2, 2, 1 });
    }
}
