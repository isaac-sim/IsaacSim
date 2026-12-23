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

#include "../../src/details/WorldStateRows.cpp" // Internal row helpers; the module does not export them.

#include "../../src/details/NameTable.hpp"
#include "../../src/details/UsdHelpers.hpp"
#include "../../src/details/WorldStateNative.hpp"
#include "../../src/details/WorldStateRows.hpp"

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/AppliedSchemas.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <new>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace isaacsim::usd::ovstage;
namespace interfaces = isaacsim::common::interfaces;
namespace array = isaacsim::common::array;
namespace native = isaacsim::usd::ovstage::details;

namespace
{

/** @brief An independently owned stage. */
class OwnedStage
{
public:
    int64_t stageId;

    OwnedStage() : stageId(createStage())
    {
        REQUIRE(stageId >= 0);
    }

    ~OwnedStage()
    {
        closeStage(stageId);
    }
};

/** @brief Copy a tensor in compact row-major order and return its 16-bit elements. */
std::vector<uint16_t> copyBits(const DLTensor& tensor)
{
    const auto layout = native::describeBytes(tensor);
    std::vector<uint16_t> bits(layout.size / sizeof(uint16_t));
    native::copyTensorBytes(tensor, layout, bits.data());
    return bits;
}

} // namespace

TEST_SUITE("WorldStateRows")
{
    TEST_CASE("Tensor byte copies honor host offsets and strides")
    {
        std::vector<uint16_t> storage{ 0xffff, 0x3800, 0xffff, 0x3c00, 0xffff, 0xc000 };
        const auto copy = [&](std::vector<int64_t> shape, std::vector<int64_t> strides, uint64_t offset)
        {
            DLTensor tensor{};
            tensor.data = storage.data();
            tensor.device = { kDLCPU, 0 };
            tensor.dtype = { kDLFloat, 16, 1 };
            tensor.ndim = static_cast<int32_t>(shape.size());
            tensor.shape = shape.data();
            tensor.strides = strides.empty() ? nullptr : strides.data();
            tensor.byte_offset = offset * sizeof(uint16_t);
            return copyBits(tensor);
        };
        // Strided host storage takes every second element.
        CHECK(copy({ 3 }, { 2 }, 1) == std::vector<uint16_t>{ 0x3800, 0x3c00, 0xc000 });
        // Compact host storage starts at its byte offset.
        CHECK(copy({ 2 }, {}, 3) == std::vector<uint16_t>{ 0x3c00, 0xffff });
        CHECK(copy({ 2 }, { 1 }, 4) == std::vector<uint16_t>{ 0xffff, 0xc000 });
        // Any stride on a unit axis copies correctly.
        CHECK(copy({ 1, 3 }, { 99, 1 }, 1) == std::vector<uint16_t>{ 0x3800, 0xffff, 0x3c00 });
        CHECK(copy({ 3, 1 }, { 2, 7 }, 1) == std::vector<uint16_t>{ 0x3800, 0x3c00, 0xc000 });
        // Negative strides walk backwards from the byte offset.
        CHECK(copy({ 3 }, { -2 }, 5) == std::vector<uint16_t>{ 0xc000, 0x3c00, 0x3800 });
    }

    TEST_CASE("Tensor byte copies preserve strided half data from device memory")
    {
        if (!array::Device::Cuda(0).isAvailable())
        {
            MESSAGE("No CUDA device; skipping");
            return;
        }
        const auto device = array::Array(std::vector<uint16_t>{ 0xffff, 0x3800, 0xffff, 0x3c00, 0xffff, 0xc000 })
                                .toDevice(array::Device::Cuda(0));
        DLTensor tensor = array::toDLPackBorrowed(device);
        int64_t count = 3;
        int64_t stride = 2;
        tensor.dtype = { kDLFloat, 16, 1 };
        tensor.shape = &count;
        tensor.strides = &stride;
        tensor.byte_offset = sizeof(uint16_t);
        REQUIRE(tensor.device.device_type == kDLCUDA);
        CHECK(copyBits(tensor) == std::vector<uint16_t>{ 0x3800, 0x3c00, 0xc000 });
    }

    TEST_CASE("Read rows copy strided and lane rows into one array and reject mismatched rows")
    {
        std::vector<uint16_t> shorts{ 0xffff, 0x3800, 0xffff, 0x3c00, 0xffff, 0xc000 };
        std::vector<float> floats{ 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f };
        const auto row = [](void* data, DLDataType dtype, std::vector<int64_t>& shape, std::vector<int64_t>* strides)
        {
            DLTensor tensor{};
            tensor.data = data;
            tensor.device = { kDLCPU, 0 };
            tensor.dtype = dtype;
            tensor.ndim = static_cast<int32_t>(shape.size());
            tensor.shape = shape.empty() ? nullptr : shape.data();
            tensor.strides = strides ? strides->data() : nullptr;
            return tensor;
        };
        const auto code = [](const std::vector<DLTensor>& rows) -> std::optional<interfaces::StatusCode>
        {
            try
            {
                native::copyNumericRows(rows, "value");
            }
            catch (const interfaces::Status& status)
            {
                return status.code;
            }
            return std::nullopt;
        };
        // A strided row copies only its own elements next to a compact one.
        std::vector<int64_t> three{ 3 };
        std::vector<int64_t> everyOther{ 2 };
        auto strided = row(shorts.data(), { kDLUInt, 16, 1 }, three, &everyOther);
        strided.byte_offset = sizeof(uint16_t);
        const auto mixed =
            native::copyNumericRows({ strided, row(shorts.data(), { kDLUInt, 16, 1 }, three, nullptr) }, "value");
        CHECK(mixed.shape() == array::Shape({ 2, 3 }));
        std::vector<uint16_t> bits(6);
        std::memcpy(bits.data(), mixed.data(), bits.size() * sizeof(uint16_t));
        CHECK(bits == std::vector<uint16_t>{ 0x3800, 0x3c00, 0xc000, 0xffff, 0x3800, 0xffff });
        // Negative strides walk backwards from the byte offset.
        std::vector<int64_t> backwards{ -2 };
        auto reversed = row(shorts.data(), { kDLUInt, 16, 1 }, three, &backwards);
        reversed.byte_offset = 5 * sizeof(uint16_t);
        const auto backward = native::copyNumericRows({ reversed }, "value");
        std::memcpy(bits.data(), backward.data(), 3 * sizeof(uint16_t));
        CHECK(std::vector<uint16_t>(bits.begin(), bits.begin() + 3) == std::vector<uint16_t>{ 0xc000, 0x3c00, 0x3800 });
        // A unit axis may carry any stride.
        std::vector<int64_t> oneByThree{ 1, 3 };
        std::vector<int64_t> unitStride{ 99, 1 };
        const auto unit =
            native::copyNumericRows({ row(floats.data(), { kDLFloat, 32, 1 }, oneByThree, &unitStride) }, "value");
        CHECK(unit.shape() == array::Shape({ 1, 1, 3 }));
        CHECK(std::memcmp(unit.data(), floats.data(), 3 * sizeof(float)) == 0);
        // Empty rows and rows of high rank copy without a rank limit.
        std::vector<int64_t> empty{ 0 };
        const auto none = native::copyNumericRows({ row(floats.data(), { kDLFloat, 32, 1 }, empty, nullptr),
                                                    row(nullptr, { kDLFloat, 32, 1 }, empty, nullptr) },
                                                  "value");
        CHECK(none.shape() == array::Shape({ 2, 0 }));
        std::vector<int64_t> deep(17, 1);
        const auto high = native::copyNumericRows({ row(floats.data(), { kDLFloat, 32, 1 }, deep, nullptr) }, "value");
        CHECK(high.shape().ndim() == 18);
        CHECK(*static_cast<const float*>(high.data()) == 1.0f);
        // Strided rows carry into inner axes, keep lanes together, and walk negative axes.
        std::vector<int32_t> ints(24);
        std::iota(ints.begin(), ints.end(), 0);
        const auto integers = [&](std::vector<DLTensor> rows)
        {
            const auto copied = native::copyNumericRows(rows, "value");
            std::vector<int32_t> result(copied.shape().size());
            std::memcpy(result.data(), copied.data(), result.size() * sizeof(int32_t));
            return result;
        };
        std::vector<int64_t> twoByThree{ 2, 3 };
        std::vector<int64_t> transposed{ 1, 2 };
        CHECK(integers({ row(ints.data(), { kDLInt, 32, 1 }, twoByThree, &transposed) }) ==
              std::vector<int32_t>{ 0, 2, 4, 1, 3, 5 });
        std::vector<int64_t> pairsBackwards{ -2 };
        auto pairs = row(ints.data(), { kDLInt, 32, 2 }, three, &pairsBackwards);
        pairs.byte_offset = 8 * sizeof(int32_t);
        CHECK(integers({ pairs }) == std::vector<int32_t>{ 8, 9, 4, 5, 0, 1 });
        std::vector<int64_t> threeByTwo{ 3, 2 };
        std::vector<int64_t> bothBackwards{ -4, -1 };
        auto flipped = row(ints.data(), { kDLInt, 32, 1 }, threeByTwo, &bothBackwards);
        flipped.byte_offset = 11 * sizeof(int32_t);
        CHECK(integers({ flipped }) == std::vector<int32_t>{ 11, 10, 7, 6, 3, 2 });
        std::vector<int64_t> deepShape(20, 1);
        std::vector<int64_t> deepStrides(20, 1);
        deepShape.back() = 3;
        deepStrides.back() = 2;
        CHECK(integers({ row(ints.data(), { kDLInt, 32, 1 }, deepShape, &deepStrides) }) ==
              std::vector<int32_t>{ 0, 2, 4 });
        std::vector<int64_t> negative{ -1 };
        try
        {
            native::copyNumericRows({ row(ints.data(), { kDLInt, 32, 1 }, negative, nullptr) }, "value");
            FAIL("A negative dimension was accepted");
        }
        catch (const interfaces::Status& status)
        {
            CHECK(status.code == interfaces::StatusCode::eInternalError);
            CHECK(status.message == "Negative native tensor dimension");
        }
        // Half rows copy their exact bit patterns; bfloat16 has no array dtype and is rejected.
        const auto halves = native::copyNumericRows({ row(shorts.data(), { kDLFloat, 16, 1 }, three, nullptr) }, "value");
        CHECK(halves.dtype() == array::Dtype::Float16());
        std::vector<uint16_t> halfBits(3);
        std::memcpy(halfBits.data(), halves.data(), halfBits.size() * sizeof(uint16_t));
        CHECK(halfBits == std::vector<uint16_t>(shorts.begin(), shorts.begin() + 3));
        CHECK_THROWS_AS(native::copyNumericRows({ row(shorts.data(), { kDLBfloat, 16, 1 }, three, nullptr) }, "value"),
                        std::invalid_argument);
        // A strided device row copies only its own elements, whatever stride its unit axes carry.
        if (array::Device::Cuda(0).isAvailable())
        {
            const auto device = array::Array(shorts).toDevice(array::Device::Cuda(0));
            DLTensor tensor = array::toDLPackBorrowed(device);
            tensor.dtype = { kDLUInt, 16, 1 };
            tensor.ndim = 1;
            tensor.shape = three.data();
            tensor.strides = everyOther.data();
            tensor.byte_offset = sizeof(uint16_t);
            REQUIRE(tensor.device.device_type == kDLCUDA);
            const auto copied = native::copyNumericRows({ tensor, tensor }, "value");
            std::memcpy(bits.data(), copied.data(), bits.size() * sizeof(uint16_t));
            CHECK(bits == std::vector<uint16_t>{ 0x3800, 0x3c00, 0xc000, 0x3800, 0x3c00, 0xc000 });
            std::vector<int64_t> unitRow{ 1, 3 };
            std::vector<int64_t> unitBackwards{ -50, 2 };
            tensor.ndim = 2;
            tensor.shape = unitRow.data();
            tensor.strides = unitBackwards.data();
            const auto unitDevice = native::copyNumericRows({ tensor }, "value");
            std::memcpy(bits.data(), unitDevice.data(), 3 * sizeof(uint16_t));
            CHECK(std::vector<uint16_t>(bits.begin(), bits.begin() + 3) ==
                  std::vector<uint16_t>{ 0x3800, 0x3c00, 0xc000 });
        }
        // Lanes count as a trailing axis, so a three-lane scalar joins rows of three components.
        std::vector<int64_t> scalar;
        const auto lanes = native::copyNumericRows({ row(floats.data(), { kDLFloat, 32, 3 }, scalar, nullptr),
                                                     row(floats.data() + 3, { kDLFloat, 32, 1 }, three, nullptr) },
                                                   "value");
        CHECK(lanes.shape() == array::Shape({ 2, 3 }));
        std::vector<float> values(6);
        std::memcpy(values.data(), lanes.data(), values.size() * sizeof(float));
        CHECK(values == floats);
        // Rows of other shapes or scalar types cannot share one array.
        std::vector<int64_t> two{ 2 };
        CHECK(code({ row(floats.data(), { kDLFloat, 32, 1 }, three, nullptr),
                     row(floats.data(), { kDLFloat, 32, 1 }, two, nullptr) }) == interfaces::StatusCode::eInvalidArgument);
        CHECK(code({ row(floats.data(), { kDLFloat, 32, 1 }, three, nullptr),
                     row(floats.data(), { kDLInt, 32, 1 }, three, nullptr) }) == interfaces::StatusCode::eInvalidArgument);
        // Native layout faults are internal; other devices are not supported.
        CHECK(code({ row(floats.data(), { kDLFloat, 0, 1 }, three, nullptr) }) == interfaces::StatusCode::eInternalError);
        CHECK(code({ row(nullptr, { kDLFloat, 32, 1 }, three, nullptr) }) == interfaces::StatusCode::eInternalError);
        auto vulkan = row(floats.data(), { kDLFloat, 32, 1 }, three, nullptr);
        vulkan.device = { kDLVulkan, 0 };
        CHECK(code({ vulkan }) == interfaces::StatusCode::eNotSupported);
    }


    TEST_CASE("Element components fold into lanes only within the lane range")
    {
        // Array writes pass each element's components as lanes.
        const auto fold = [](const std::vector<int64_t>& components, uint16_t lanes)
        {
            const DLDataType type{ kDLFloat, 32, lanes };
            return native::foldElementLanes(type, components.data(), components.data() + components.size());
        };
        CHECK(fold({}, 1).lanes == 1);
        CHECK(fold({ 3 }, 1).lanes == 3);
        CHECK(fold({ 4, 4 }, 2).lanes == 32);
        CHECK(fold({ 255, 257 }, 1).lanes == 65535);
        CHECK(fold({ 3 }, 1).bits == 32);
        CHECK_THROWS(fold({ 256, 256 }, 1));
        CHECK_THROWS(fold({ 32768 }, 2));
        CHECK_THROWS(fold({ 0 }, 1));
        CHECK_THROWS(fold({ 3 }, 0));
    }


    TEST_CASE("A column reads as stored only as host, compact numbers of an element type a stage read holds")
    {
        std::vector<float> values(12, 1.0F);
        int64_t shape[]{ 2, 3 };
        int64_t strides[]{ 3, 1 };
        int64_t gaps[]{ 6, 1 };
        DLTensor tensor{};
        tensor.data = values.data();
        tensor.device = { kDLCPU, 0 };
        tensor.ndim = 2;
        tensor.dtype = { kDLFloat, 32, 1 };
        tensor.shape = shape;
        const auto column = [&](const DLTensor& first, size_t count = 1)
        {
            isaacsim::common::ovstage::ReadColumnView group{};
            group.semantic = OVSTAGE_SEMANTIC_POINT;
            group.data.tensors = &first;
            group.data.tensor_count = static_cast<uint32_t>(count);
            return group;
        };
        CHECK(native::readsAsStored(column(tensor)));
        DLTensor strided = tensor;
        strided.strides = strides;
        CHECK(native::readsAsStored(column(strided))); // Explicit compact strides.

        auto group = column(tensor);
        group.semantic = OVSTAGE_SEMANTIC_TOKEN_ID;
        CHECK_FALSE(native::readsAsStored(group));
        group = column(tensor, 0);
        CHECK_FALSE(native::readsAsStored(group));
        group = column(tensor);
        group.data.cuda_sync.stream = 1;
        CHECK_FALSE(native::readsAsStored(group));
        group = column(tensor);
        group.data.cuda_sync.wait_event = 1;
        CHECK_FALSE(native::readsAsStored(group));

        DLTensor other = tensor;
        other.device = { kDLCUDA, 0 };
        CHECK_FALSE(native::readsAsStored(column(other)));
        other = tensor;
        other.byte_offset = 4;
        CHECK_FALSE(native::readsAsStored(column(other)));
        other = tensor;
        other.strides = gaps;
        CHECK_FALSE(native::readsAsStored(column(other)));
        for (const DLDataType type :
             { DLDataType{ kDLBfloat, 16, 1 }, DLDataType{ kDLComplex, 64, 1 }, DLDataType{ kDLBool, 1, 1 },
               DLDataType{ kDLInt, 128, 1 }, DLDataType{ kDLFloat, 8, 1 } })
        {
            other = tensor;
            other.dtype = type;
            CAPTURE(static_cast<int>(type.code));
            CAPTURE(static_cast<int>(type.bits));
            CHECK_FALSE(native::readsAsStored(column(other)));
        }
        for (const DLDataType type :
             { DLDataType{ kDLBool, 8, 1 }, DLDataType{ kDLInt, 8, 1 }, DLDataType{ kDLUInt, 16, 1 },
               DLDataType{ kDLInt, 64, 1 }, DLDataType{ kDLFloat, 16, 1 }, DLDataType{ kDLFloat, 64, 1 } })
        {
            other = tensor;
            other.dtype = type;
            CHECK(native::readsAsStored(column(other)));
        }

        // Every tensor of a ragged column must share the first one's element type, on the host and compact.
        std::array<DLTensor, 2> rows{ tensor, tensor };
        CHECK(native::readsAsStored(column(rows[0], rows.size())));
        rows[1].dtype = { kDLFloat, 64, 1 };
        CHECK_FALSE(native::readsAsStored(column(rows[0], rows.size())));
        rows[1] = tensor;
        rows[1].device = { kDLCUDA, 0 };
        CHECK_FALSE(native::readsAsStored(column(rows[0], rows.size())));
        rows[1] = tensor;
        rows[1].strides = gaps;
        CHECK_FALSE(native::readsAsStored(column(rows[0], rows.size())));
    }

    TEST_CASE("Read rows resolve group prims through offsets and index maps")
    {
        OwnedStage stage;
        const std::vector<std::string> paths{ "/A", "/B/C", "/D" };
        for (const auto& path : paths)
        {
            definePrim(stage.stageId, path, "Xform");
        }
        auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(stage.stageId));
        auto* dictionary = ovstage_get_path_dictionary(instance);
        std::vector<ovx_string_t> strings;
        for (const auto& path : paths)
        {
            strings.push_back({ path.data(), path.size() });
        }
        ovx_primpath_list_t list = OVX_INVALID_PRIMPATH_LIST;
        native::checkDictionary(dictionary, path_dictionary_create_path_list_from_strings(
                                                dictionary, strings.data(), strings.size(), &list));
        const auto resolve = [&](const ovstage_prim_group_t& prims)
        {
            std::vector<std::string> result;
            for (size_t row = 0; row < prims.count; ++row)
            {
                result.push_back(native::resolvePath(dictionary, prims, row));
            }
            return result;
        };
        ovstage_prim_group_t prims{};
        prims.list = list;
        prims.offset = 1;
        prims.count = 2;
        CHECK(resolve(prims) == std::vector<std::string>{ "/B/C", "/D" });
        const std::vector<uint32_t> order{ 2, 0, 1 };
        prims.offset = 0;
        prims.count = 3;
        prims.index_map = order.data();
        CHECK(resolve(prims) == std::vector<std::string>{ "/D", "/A", "/B/C" });
        {
            // An unused row can be invalid; resolving other rows must stay lazy.
            const uint32_t sparseOrder[]{ 2, 0, 999 };
            prims.index_map = sparseOrder;
            native::NameTable names;
            native::ReadGroupPaths cached(dictionary, names, prims, true);
            CHECK(cached.get(1) == "/A");
            CHECK(cached.get(0) == "/D");
            CHECK(cached.get(1) == "/A");
            CHECK_THROWS_AS(cached.get(2), interfaces::Status);
            CHECK_THROWS_AS(cached.get(3), interfaces::Status);
            CHECK(cached.copy(1) == "/A");
            CHECK_THROWS_AS(cached.copy(3), interfaces::Status);
            CHECK_THROWS_AS(cached.id(3), interfaces::Status);

            // Without a cache, a row's path is resolved on each call, and the same rows are refused.
            native::ReadGroupPaths uncached(dictionary, names, prims, false);
            CHECK(uncached.copy(1) == "/A");
            CHECK(uncached.get(1) == uncached.copy(1));
            CHECK(uncached.copy(0) == "/D");
            CHECK_THROWS_AS(uncached.copy(2), interfaces::Status);
            CHECK_THROWS_AS(uncached.copy(3), interfaces::Status);
            CHECK_THROWS_AS(uncached.get(3), interfaces::Status);

            prims.index_map = nullptr;
            prims.offset = 1;
            prims.count = 2;
            native::ReadGroupPaths other(dictionary, names, prims, true);
            CHECK(other.get(0) == "/B/C");
            CHECK(other.get(1) == "/D");
            CHECK(cached.get(0) == "/D");
        }
        path_dictionary_release_path_list_reference(dictionary, list);
    }
}

TEST_CASE("Retained native groups keep every column alive across fetches and failures")
{
    struct Fixture
    {
        ovstage_read_column_t columns[2]{};
        size_t fetches = 0;
        size_t releases = 0;
        ovstage_api_status_t terminal = OVSTAGE_ERROR_END_OF_ITERATION;
    } fixture;
    fixture.columns[0].attribute = ovx_token_t{ 7 };
    fixture.columns[1].attribute = ovx_token_t{ 8 };
    ovstage_data_plane_vtable_t api{};
    api.fetch_read_next = [](ovstage_data_plane_context_t* context, ovstage_read_handle_t, ovstage_timeout_ns_t,
                             ovstage_read_group_t* groups, size_t capacity, size_t* count)
    {
        auto& state = *reinterpret_cast<Fixture*>(context);
        CHECK(capacity == 1);
        *count = 0;
        if (state.fetches == 2)
        {
            return state.terminal;
        }
        groups[0] = {};
        groups[0].read_group_id = ovstage_read_group_id_t{ ++state.fetches };
        groups[0].columns = state.columns;
        groups[0].column_count = 2;
        *count = 1;
        return OVSTAGE_OK;
    };
    api.release_groups = [](ovstage_data_plane_context_t* context, const ovstage_read_group_t* groups, size_t count)
    {
        auto& state = *reinterpret_cast<Fixture*>(context);
        CHECK(count == 1);
        CHECK(groups[0].columns == state.columns);
        CHECK(groups[0].column_count == 2);
        CHECK(groups[0].read_group_id.raw_id == ++state.releases);
        return OVSTAGE_OK;
    };
    ovstage_instance_t stage{};
    stage.data_plane = { &api, reinterpret_cast<ovstage_data_plane_context_t*>(&fixture) };
    {
        native::RetainedRead read(&stage);
        const auto* first = read.nextGroup();
        REQUIRE(first != nullptr);
        CHECK(first->column_count == 2);
        REQUIRE(read.nextGroup() != nullptr);
        SUBCASE("completion")
        {
            CHECK(read.nextGroup() == nullptr);
        }
        SUBCASE("fetch failure")
        {
            fixture.terminal = OVSTAGE_ERROR_INVALID_ARGUMENT;
            CHECK_THROWS_AS(read.nextGroup(), interfaces::Status);
        }
        CHECK(first->columns[0].attribute == ovx_token_t{ 7 });
        CHECK(first->columns[1].attribute == ovx_token_t{ 8 });
        CHECK(fixture.releases == 0);
    }
    CHECK(fixture.releases == 2);
}

TEST_CASE("Retained reads consume every column and release the original group once")
{
    struct Fixture
    {
        ovstage_read_column_t columns[2]{};
        size_t fetches = 0;
        size_t releases = 0;
    } fixture;
    fixture.columns[0].attribute = ovx_token_t{ 7 };
    fixture.columns[1].attribute = ovx_token_t{ 8 };
    ovstage_data_plane_vtable_t api{};
    api.fetch_read_next = [](ovstage_data_plane_context_t* context, ovstage_read_handle_t, ovstage_timeout_ns_t,
                             ovstage_read_group_t* groups, size_t capacity, size_t* count)
    {
        auto& state = *reinterpret_cast<Fixture*>(context);
        CHECK(capacity == 1);
        if (state.fetches++ != 0)
        {
            *count = 0;
            return OVSTAGE_ERROR_END_OF_ITERATION;
        }
        groups[0] = {};
        groups[0].prims.count = 3;
        groups[0].columns = state.columns;
        groups[0].column_count = 2;
        *count = 1;
        return OVSTAGE_OK;
    };
    api.release_groups = [](ovstage_data_plane_context_t* context, const ovstage_read_group_t* groups, size_t count)
    {
        auto& state = *reinterpret_cast<Fixture*>(context);
        CHECK(count == 1);
        CHECK(groups[0].columns == state.columns);
        CHECK(groups[0].column_count == 2);
        ++state.releases;
        return OVSTAGE_OK;
    };
    ovstage_instance_t stage{};
    stage.data_plane = { &api, reinterpret_cast<ovstage_data_plane_context_t*>(&fixture) };
    {
        native::RetainedRead read(&stage);
        const auto* first = read.next();
        REQUIRE(first != nullptr);
        CHECK(first->attribute == fixture.columns[0].attribute);
        CHECK(first->prims.count == 3);
        SUBCASE("consume both columns")
        {
            const auto* second = read.next();
            REQUIRE(second != nullptr);
            CHECK(second->attribute == fixture.columns[1].attribute);
            CHECK(second->prims.count == 3);
            CHECK(first->attribute == fixture.columns[0].attribute);
            CHECK(read.next() == nullptr);
        }
        SUBCASE("stop after the first column")
        {
            CHECK(fixture.fetches == 1);
        }
        CHECK(fixture.releases == 0);
    }
    CHECK(fixture.releases == 1);
}

namespace
{

/** @brief Fake data plane serving groups of two columns each, counting fetches and releases per group. */
struct GroupFixture
{
    static constexpr size_t s_kGroups = 2;
    ovstage_read_column_t columns[s_kGroups][2]{};
    size_t fetches = 0;
    std::vector<uint64_t> released;
    ovstage_data_plane_vtable_t api{};
    ovstage_instance_t stage{};

    GroupFixture()
    {
        for (size_t group = 0; group < s_kGroups; ++group)
        {
            columns[group][0].attribute = ovx_token_t{ 10 * (group + 1) + 1 };
            columns[group][1].attribute = ovx_token_t{ 10 * (group + 1) + 2 };
        }
        api.fetch_read_next = [](ovstage_data_plane_context_t* context, ovstage_read_handle_t, ovstage_timeout_ns_t,
                                 ovstage_read_group_t* groups, size_t capacity, size_t* count)
        {
            auto& state = *reinterpret_cast<GroupFixture*>(context);
            CHECK(capacity == 1);
            *count = 0;
            if (state.fetches == s_kGroups)
            {
                return OVSTAGE_ERROR_END_OF_ITERATION;
            }
            groups[0] = {};
            groups[0].read_group_id = ovstage_read_group_id_t{ state.fetches + 1 };
            groups[0].columns = state.columns[state.fetches];
            groups[0].column_count = 2;
            groups[0].prims.count = 1;
            ++state.fetches;
            *count = 1;
            return OVSTAGE_OK;
        };
        api.release_groups = [](ovstage_data_plane_context_t* context, const ovstage_read_group_t* groups, size_t count)
        {
            auto& state = *reinterpret_cast<GroupFixture*>(context);
            REQUIRE(count == 1);
            state.released.push_back(groups[0].read_group_id.raw_id);
            return OVSTAGE_OK;
        };
        stage.data_plane = { &api, reinterpret_cast<ovstage_data_plane_context_t*>(this) };
    }
};

/** @brief One token-array schema column of one ordinal over the rows of a fake group. */
struct SchemaColumn
{
    std::vector<std::vector<uint64_t>> rows;
    std::vector<int64_t> shapes;
    std::vector<DLTensor> tensors;
    isaacsim::common::ovstage::ReadColumnView view{};

    SchemaColumn(ovstage_ordinal_t ordinal, std::vector<std::vector<uint64_t>> values) : rows(std::move(values))
    {
        shapes.resize(rows.size());
        for (size_t row = 0; row < rows.size(); ++row)
        {
            shapes[row] = static_cast<int64_t>(rows[row].size());
            DLTensor tensor{};
            tensor.data = rows[row].data();
            tensor.device = { kDLCPU, 0 };
            tensor.ndim = 1;
            tensor.dtype = { kDLUInt, 64, 1 };
            tensor.shape = &shapes[row];
            tensors.push_back(tensor);
        }
        view.ordinal = ordinal;
        view.is_array = true;
        view.semantic = OVSTAGE_SEMANTIC_TOKEN_ID;
        view.data.tensors = tensors.data();
        view.data.tensor_count = static_cast<uint32_t>(tensors.size());
        view.prims.count = static_cast<uint32_t>(rows.size());
    }
};

std::vector<uint64_t> ids(const isaacsim::common::ovstage::AppliedSchemaSet& set)
{
    std::vector<uint64_t> result;
    for (const auto token : set.getTokens())
    {
        result.push_back(token.raw_id);
    }
    return result;
}

} // namespace

TEST_CASE("Read group leases release each fetched group exactly once")
{
    GroupFixture fixture;
    using isaacsim::common::ovstage::ReadGroupLease;
    SUBCASE("a throwing consumer")
    {
        CHECK_THROWS_AS(
            [&]
            {
                ReadGroupLease group;
                REQUIRE(group.fetch(&fixture.stage, OVSTAGE_INVALID_READ_HANDLE) == OVSTAGE_OK);
                CHECK(group->read_group_id.raw_id == 1);
                throw std::runtime_error("consumer failed");
            }(),
            std::runtime_error);
        CHECK(fixture.released == std::vector<uint64_t>{ 1 });
    }
    SUBCASE("fetching releases the held group, and the end of the read holds none")
    {
        {
            ReadGroupLease group;
            REQUIRE(group.fetch(&fixture.stage, OVSTAGE_INVALID_READ_HANDLE) == OVSTAGE_OK);
            REQUIRE(group.fetch(&fixture.stage, OVSTAGE_INVALID_READ_HANDLE) == OVSTAGE_OK);
            CHECK(fixture.released == std::vector<uint64_t>{ 1 });
            CHECK(group.fetch(&fixture.stage, OVSTAGE_INVALID_READ_HANDLE) == OVSTAGE_ERROR_END_OF_ITERATION);
            CHECK_FALSE(group);
            CHECK(fixture.released == std::vector<uint64_t>{ 1, 2 });
        }
        CHECK(fixture.released == std::vector<uint64_t>{ 1, 2 });
    }
    SUBCASE("moving transfers the release")
    {
        {
            ReadGroupLease source;
            REQUIRE(source.fetch(&fixture.stage, OVSTAGE_INVALID_READ_HANDLE) == OVSTAGE_OK);
            ReadGroupLease target(std::move(source));
            CHECK_FALSE(source);
            REQUIRE(target);
            ReadGroupLease other;
            REQUIRE(other.fetch(&fixture.stage, OVSTAGE_INVALID_READ_HANDLE) == OVSTAGE_OK);
            other = std::move(target);
            // Assignment releases the group the target held.
            CHECK(fixture.released == std::vector<uint64_t>{ 2 });
            CHECK(other->read_group_id.raw_id == 1);
        }
        CHECK(fixture.released == std::vector<uint64_t>{ 2, 1 });
    }
}

TEST_CASE("Retained reads walk the columns of several multi-column groups")
{
    GroupFixture fixture;
    SUBCASE("next() resets the column index at each group")
    {
        {
            native::RetainedRead read(&fixture.stage);
            std::vector<uint64_t> attributes;
            std::vector<const isaacsim::common::ovstage::ReadColumnView*> columns;
            while (const auto* column = read.next())
            {
                attributes.push_back(column->attribute.raw_id);
                columns.push_back(column);
            }
            CHECK(attributes == std::vector<uint64_t>{ 11, 12, 21, 22 });
            // Every returned column stays valid while the read retains its group.
            CHECK(columns[0]->attribute.raw_id == 11);
            CHECK(columns[1]->attribute.raw_id == 12);
            CHECK(read.next() == nullptr);
            CHECK(fixture.released.empty());
        }
        CHECK(fixture.released.size() == 2);
    }
    SUBCASE("nextGroup() after next() skips the rest of the current group")
    {
        {
            native::RetainedRead read(&fixture.stage);
            const auto* first = read.next();
            REQUIRE(first != nullptr);
            CHECK(first->attribute.raw_id == 11);
            const auto* second = read.nextGroup();
            REQUIRE(second != nullptr);
            CHECK(second->columns[0].attribute.raw_id == 21);
            // The group returned by nextGroup() counts as consumed, so next() moves past it.
            CHECK(read.next() == nullptr);
            CHECK(first->attribute.raw_id == 11);
        }
        CHECK(fixture.released.size() == 2);
    }
}

TEST_CASE("Applied schema sets unite the rows of both schema columns whatever their ordinals")
{
    using isaacsim::common::ovstage::AppliedSchemaSet;
    // Population publishes the registered and the authored schemas; the applied set is their union, without
    // duplicates. Column ordinals only report how recently any prim changed, so they do not order the columns.
    SchemaColumn registered(3, { { 1, 2 } });
    SchemaColumn authored(-3, { { 2, 3 } });
    {
        AppliedSchemaSet set;
        set.merge(registered.view, 0);
        set.merge(authored.view, 0);
        CHECK(ids(set) == std::vector<uint64_t>{ 1, 2, 3 });
        CHECK(set.getOrdinal() == 3);
        CHECK(set.contains(ovx_token_t{ 3 }));
        CHECK_FALSE(set.contains(ovx_token_t{ 4 }));
    }
    {
        AppliedSchemaSet set;
        set.merge(authored.view, 0);
        set.merge(registered.view, 0);
        CHECK(ids(set) == std::vector<uint64_t>{ 2, 3, 1 });
    }
    {
        // A tombstone holds no schema but still counts as a value.
        SchemaColumn removed(5, { {} });
        removed.view.is_delete = true;
        AppliedSchemaSet set;
        set.merge(removed.view, 0);
        CHECK(set.getTokens().empty());
        CHECK(set.getOrdinal() == 5);
        set.merge(authored.view, 0);
        CHECK(ids(set) == std::vector<uint64_t>{ 2, 3 });
    }
    {
        // A masked-out row carries no value, and an index map selects each row's tensor.
        SchemaColumn sparse(6, { { 7 }, { 8 } });
        const uint64_t mask[]{ 0b10 };
        const uint32_t order[]{ 1, 0 };
        sparse.view.data.mask = mask;
        sparse.view.data.count = 2;
        sparse.view.data.index_map = order;
        AppliedSchemaSet first;
        first.merge(sparse.view, 0);
        CHECK(first.getTokens().empty());
        CHECK(first.getOrdinal() == OVSTAGE_ORDINAL_MIN);
        AppliedSchemaSet second;
        second.merge(sparse.view, 1);
        CHECK(ids(second) == std::vector<uint64_t>{ 7 });
        CHECK(second.getOrdinal() == 6);
    }
}

TEST_CASE("Applied schemas merge every column of a group per prim row")
{
    using isaacsim::common::ovstage::AppliedSchemaSet;
    SchemaColumn registered(-1, { { 1 }, { 2 }, { 3 } });
    SchemaColumn authored(-1, { { 4 }, { 5 }, { 6 } });
    ovstage_read_column_t columns[]{ registered.view, authored.view };
    ovstage_read_group_t group{};
    group.columns = columns;
    group.column_count = 2;
    group.prims.count = 3;
    std::vector<AppliedSchemaSet> sets(3);
    std::vector<size_t> visited;
    isaacsim::common::ovstage::mergeAppliedSchemas(group,
                                                   [&](size_t row) -> AppliedSchemaSet*
                                                   {
                                                       visited.push_back(row);
                                                       return row == 1 ? nullptr : &sets[row];
                                                   });
    CHECK(visited == std::vector<size_t>{ 0, 1, 2 });
    CHECK(ids(sets[0]) == std::vector<uint64_t>{ 1, 4 });
    CHECK(sets[1].getTokens().empty());
    CHECK(ids(sets[2]) == std::vector<uint64_t>{ 3, 6 });
}

TEST_CASE("Query, read and group leases release in reverse order of acquisition, once each")
{
    struct Events
    {
        std::vector<std::string> log;
    };
    static Events* s_events = nullptr;
    Events events;
    s_events = &events;
    GroupFixture fixture;
    fixture.api.release_groups = [](ovstage_data_plane_context_t*, const ovstage_read_group_t* groups, size_t count)
    {
        REQUIRE(count == 1);
        s_events->log.push_back("group " + std::to_string(groups[0].read_group_id.raw_id));
        return OVSTAGE_OK;
    };
    fixture.api.release_read = [](ovstage_data_plane_context_t*, ovstage_read_handle_t read)
    {
        s_events->log.push_back("read " + std::to_string(read.raw_id));
        return ovstage_enqueue_result_t{ OVSTAGE_OK, ovstage_op_id_t{ 30 } };
    };
    fixture.api.release_query = [](ovstage_data_plane_context_t*, ovstage_query_handle_t query)
    {
        s_events->log.push_back("query " + std::to_string(query.raw_id));
        return ovstage_enqueue_result_t{ OVSTAGE_OK, ovstage_op_id_t{ 40 } };
    };
    fixture.api.wait_op =
        [](ovstage_data_plane_context_t*, ovstage_op_id_t op, ovstage_timeout_ns_t, ovstage_op_wait_result_t*)
    {
        s_events->log.push_back("wait " + std::to_string(op.raw_id));
        return OVSTAGE_OK;
    };
    fixture.api.release_op = [](ovstage_data_plane_context_t*, ovstage_op_id_t op)
    {
        s_events->log.push_back("op " + std::to_string(op.raw_id));
        return OVSTAGE_OK;
    };
    SUBCASE("a consumer that throws while holding every lease")
    {
        CHECK_THROWS_AS(
            [&]
            {
                isaacsim::common::ovstage::QueryLease query(&fixture.stage);
                *query.getHandleSlot() = ovstage_query_handle_t{ 4 };
                isaacsim::common::ovstage::ReadLease read(&fixture.stage);
                *read.getHandleSlot() = ovstage_read_handle_t{ 3 };
                isaacsim::common::ovstage::ReadGroupLease group;
                REQUIRE(read.fetch(group) == OVSTAGE_OK);
                throw std::runtime_error("consumer failed");
            }(),
            std::runtime_error);
        CHECK(events.log ==
              std::vector<std::string>{ "group 1", "read 3", "wait 30", "op 30", "query 4", "wait 40", "op 40" });
    }
    SUBCASE("empty leases release nothing")
    {
        {
            isaacsim::common::ovstage::QueryLease query(&fixture.stage);
            isaacsim::common::ovstage::ReadLease read(&fixture.stage);
            isaacsim::common::ovstage::ReadGroupLease group;
        }
        CHECK(events.log.empty());
    }
    s_events = nullptr;
}

TEST_CASE("Path queries report a rejected path list by throwing or as invalid")
{
    OwnedStage owned;
    auto* instance = static_cast<ovstage_instance_t*>(getStagePtr(owned.stageId));
    REQUIRE(instance != nullptr);
    // An empty name between separators is not a prim path.
    const std::vector<std::string> rejected{ "/A//B" };
    const native::NativePathQuery quiet(instance, rejected, std::nothrow);
    CHECK_FALSE(quiet.valid());
    CHECK_THROWS_AS(native::NativePathQuery(instance, rejected), interfaces::Status);
    const native::NativePathQuery accepted(instance, std::vector<std::string>{ "/Missing" }, std::nothrow);
    CHECK(accepted.valid());
}

TEST_CASE("Applied schema reads pair a prim's columns by identity across groups, rows and lists")
{
    OwnedStage owned;
    auto* real = static_cast<ovstage_instance_t*>(getStagePtr(owned.stageId));
    REQUIRE(real != nullptr);
    struct Fixture
    {
        path_dictionary_instance_t* dictionary = nullptr;
        std::vector<ovstage_read_group_t> groups;
        size_t fetched = 0;
    } fixture;
    fixture.dictionary = ovstage_get_path_dictionary(real);
    const ovx_string_t forward[]{ { "/A", 2 }, { "/B", 2 } };
    const ovx_string_t reversed[]{ { "/B", 2 }, { "/C", 2 }, { "/A", 2 } };
    isaacsim::common::ovstage::PathListLease forwardList(fixture.dictionary);
    isaacsim::common::ovstage::PathListLease reversedList(fixture.dictionary);
    REQUIRE(
        path_dictionary_create_path_list_from_strings(fixture.dictionary, forward, 2, forwardList.getHandleSlot()).status ==
        OVX_API_SUCCESS);
    REQUIRE(path_dictionary_create_path_list_from_strings(fixture.dictionary, reversed, 3, reversedList.getHandleSlot())
                .status == OVX_API_SUCCESS);
    // usd-schemas lists /A then /B contiguously; usd-metadata:apiSchemas arrives in a later group through another
    // list, sparse and in the other order: row 0 is /A (list index 2), row 1 is /B (list index 0).
    SchemaColumn registered(1, { { 1 }, { 2 } });
    SchemaColumn authored(1, { { 11 }, { 12 } });
    ovstage_read_column_t first[]{ registered.view };
    ovstage_read_column_t second[]{ authored.view };
    const uint32_t gather[]{ 2, 0 };
    fixture.groups.resize(2);
    fixture.groups[0].columns = first;
    fixture.groups[0].column_count = 1;
    fixture.groups[0].prims = { forwardList.get(), 0, 2, nullptr };
    fixture.groups[1].columns = second;
    fixture.groups[1].column_count = 1;
    fixture.groups[1].prims = { reversedList.get(), 0, 2, gather };
    ovstage_data_plane_vtable_t api{};
    api.get_path_dictionary = [](ovstage_data_plane_context_t* context)
    { return reinterpret_cast<Fixture*>(context)->dictionary; };
    api.fetch_read_next = [](ovstage_data_plane_context_t* context, ovstage_read_handle_t, ovstage_timeout_ns_t,
                             ovstage_read_group_t* groups, size_t, size_t* count)
    {
        auto& state = *reinterpret_cast<Fixture*>(context);
        *count = 0;
        if (state.fetched == state.groups.size())
        {
            return OVSTAGE_ERROR_END_OF_ITERATION;
        }
        groups[0] = state.groups[state.fetched++];
        groups[0].read_group_id = ovstage_read_group_id_t{ state.fetched };
        *count = 1;
        return OVSTAGE_OK;
    };
    api.release_groups = [](ovstage_data_plane_context_t*, const ovstage_read_group_t*, size_t) { return OVSTAGE_OK; };
    ovstage_instance_t stage{};
    stage.data_plane = { &api, reinterpret_cast<ovstage_data_plane_context_t*>(&fixture) };

    std::array<ovx_primpath_t, 2> prims{};
    REQUIRE(path_dictionary_create_paths_from_strings(fixture.dictionary, forward, 2, prims.data()).status ==
            OVX_API_SUCCESS);
    std::array<isaacsim::common::ovstage::AppliedSchemaSet, 2> sets;
    const isaacsim::common::ovstage::ReadLease read(&stage);
    CHECK(isaacsim::common::ovstage::mergeAppliedSchemaRead(
              &stage, read,
              [&](ovx_primpath_t prim) -> isaacsim::common::ovstage::AppliedSchemaSet*
              {
                  for (size_t index = 0; index < prims.size(); ++index)
                  {
                      if (prims[index] == prim)
                      {
                          return &sets[index];
                      }
                  }
                  return nullptr;
              }) == OVSTAGE_OK);
    CHECK(ids(sets[0]) == std::vector<uint64_t>{ 1, 11 });
    CHECK(ids(sets[1]) == std::vector<uint64_t>{ 2, 12 });
}
