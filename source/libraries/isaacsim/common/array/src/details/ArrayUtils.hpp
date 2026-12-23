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

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace array
{

class Array;
class Device;
class Dtype;
class Shape;

namespace details
{

class Storage;

/**
 * @brief Returns the C-contiguous row-major element strides for @p shape.
 * @param[in] shape Shape to compute strides for.
 * @return One stride in elements per axis.
 * @throws std::invalid_argument if a dimension of @p shape is negative.
 * @throws std::overflow_error if a stride cannot be represented as `int64_t`.
 */
std::vector<int64_t> computeContiguousStrides(const Shape& shape);

/**
 * @brief Returns the number of bytes spanned from element 0 to the last element reachable through @p strides.
 * @param[in] shape Shape of the view.
 * @param[in] strides Element strides of the view, one per axis.
 * @param[in] dtype Element type of the view.
 * @return The span in bytes, or 0 for an empty shape.
 * @throws std::invalid_argument if the stride rank differs from the shape rank, a stride is negative, or a
 *         dimension of @p shape is negative.
 * @throws std::overflow_error if the span cannot be represented as `size_t`.
 */
size_t computeStorageSpanNbytes(const Shape& shape, const std::vector<int64_t>& strides, const Dtype& dtype);

/**
 * @brief Returns whether two arrays are backed by the same allocation.
 * @details Views over disjoint parts of one allocation share it too. Two borrowed aliases of one external
 *          allocation, such as DLPack imports of different views, can go undetected; see
 *          @ref haveOverlappingBytes().
 * @param[in] first First array.
 * @param[in] second Second array.
 * @return `true` if both arrays are backed by the same allocation.
 */
bool haveSharedStorage(const Array& first, const Array& second);

/**
 * @brief Returns whether the byte ranges two arrays span on one device intersect.
 * @details Compares addresses, so it also detects borrowed aliases that @ref haveSharedStorage() misses. The range
 *          runs from element 0 to the last element reachable through the strides, so interleaved views that never
 *          touch the same element still count as overlapping.
 * @param[in] first First array.
 * @param[in] second Second array.
 * @return `true` if both arrays are non-empty, reside on the same device, and their byte ranges intersect.
 */
bool haveOverlappingBytes(const Array& first, const Array& second);

/**
 * @brief Returns whether two arrays address the same element, of the same dtype, at every position.
 * @details An element-wise operation that reads each element before writing it may then read @p first while
 *          writing @p second, and a copy from one to the other has nothing to do.
 * @param[in] first First array.
 * @param[in] second Second array.
 * @return `true` if both arrays start at the same address with the same shape, strides, and dtype.
 */
bool isSameView(const Array& first, const Array& second);

/**
 * @brief Returns the internal CUDA stream on which this library queues transfers and kernels.
 * @details Lazily created once per device. The result is a native `cudaStream_t` reinterpreted as an
 *          integer, matching the convention of @ref acquireRead().
 */
std::uintptr_t operationStream(const Device& device);

/**
 * @brief Library-internal gateway to the private state of @ref Array.
 * @details Array grants friendship to this one type rather than to each internal caller, so the
 *          public header does not have to name them. `ManagedAccess.cpp` reaches the shared
 *          allocation and the read-only check through it.
 */
class ArrayStorageFactory
{
public:
    /**
     * @brief Creates an Array over @p buffer with an explicit initial writeability.
     * @details Same as @ref Array::fromBuffer() with explicit strides, except that @p writeable sets the
     *          initial @ref Array::isWriteable() state; replicating strides still make the result read-only.
     * @param[in] buffer Shared pointer to the byte buffer.
     * @param[in] capacity Size in bytes of the allocation beginning at @p buffer.
     * @param[in] shape Shape of the array.
     * @param[in] dtype Element type.
     * @param[in] device Device on which the buffer resides.
     * @param[in] offset Byte offset within @p buffer at which element 0 begins.
     * @param[in] strides Element strides for each axis.
     * @param[in] writeable Whether writes through the result are permitted.
     * @return A new Array backed by @p buffer.
     * @throws std::invalid_argument under the same conditions as @ref Array::fromBuffer().
     * @throws std::overflow_error if the strided buffer span cannot be represented.
     */
    static Array fromBuffer(std::shared_ptr<std::byte[]> buffer,
                            size_t capacity,
                            const Shape& shape,
                            Dtype dtype,
                            const Device& device,
                            size_t offset,
                            const std::vector<int64_t>& strides,
                            bool writeable);

    /** @brief Returns the reference-counted allocation shared by every view over @p array. */
    static const std::shared_ptr<Storage>& storageOf(const Array& array);

    /**
     * @brief Throws unless @p array permits writes, naming @p callerName in the message.
     * @throws std::runtime_error if @p array is read-only.
     */
    static void requireWriteable(const Array& array, const std::string& callerName);
};

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim
