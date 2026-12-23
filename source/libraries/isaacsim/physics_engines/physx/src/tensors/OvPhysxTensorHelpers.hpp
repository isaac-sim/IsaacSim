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

// Pure, dependency-light tensor helpers shared by OvPhysxEntityViews.cpp and its
// unit tests. Kept free of ovphysx / USD headers so the in-process doctest suite
// can compile them directly without linking the backend .so.

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/Array.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{

/**
 * @brief Describes an array as a borrowed DLTensor that ovphysx can read.
 * @details A boolean array is described as `uint8`, which is how ovphysx reads booleans.
 * @param[in] source Array to describe; it must outlive the returned tensor, which borrows its data and shape.
 * @return The borrowed tensor.
 */
inline DLTensor convertToDLTensor(const isaacsim::common::array::Array& source)
{
    namespace array = isaacsim::common::array;
    DLTensor tensor = array::toDLPackBorrowed(source);
    if (source.dtype() == array::Dtype::Bool())
    {
        tensor.dtype = { static_cast<uint8_t>(kDLUInt), 8, 1 };
    }
    return tensor;
}

/**
 * @brief Describes an array as a borrowed DLTensor whose data pointer comes from a read access.
 * @param[in] source Array to describe; it must outlive the returned tensor.
 * @param[in] access Read access to @p source; it must outlive the returned tensor.
 * @return The borrowed tensor, with a null data pointer when @p source is empty.
 */
inline DLTensor convertToDLTensor(const isaacsim::common::array::Array& source,
                                  const isaacsim::common::array::ArrayReadAccess& access)
{
    DLTensor tensor = convertToDLTensor(source);
    tensor.data = source.size() ? const_cast<void*>(access.data()) : nullptr;
    tensor.byte_offset = 0;
    return tensor;
}

/**
 * @brief Describes an array as a borrowed DLTensor whose data pointer comes from a write access.
 * @param[in] source Array to describe; it must outlive the returned tensor.
 * @param[in] access Write access to @p source; it must outlive the returned tensor.
 * @return The borrowed tensor, with a null data pointer when @p source is empty.
 */
inline DLTensor convertToDLTensor(const isaacsim::common::array::Array& source,
                                  const isaacsim::common::array::ArrayWriteAccess& access)
{
    DLTensor tensor = convertToDLTensor(source);
    tensor.data = source.size() ? access.data() : nullptr;
    tensor.byte_offset = 0;
    return tensor;
}

/**
 * @brief Returns a byte pointer into owned storage that keeps the owner alive.
 * @details The result is not a private copy. A buffer that a view reuses is overwritten by the next read, so callers
 * that need to retain the values must copy them.
 * @tparam OwnerType Type of the owning object.
 * @param[in] owner Object that owns the storage; the result shares its ownership.
 * @param[in] data Pointer into the storage of @p owner.
 * @return An aliasing pointer to @p data that shares ownership with @p owner.
 */
template <typename OwnerType>
inline std::shared_ptr<std::byte[]> shareBytes(const std::shared_ptr<OwnerType>& owner, void* data)
{
    return std::shared_ptr<std::byte[]>(owner, static_cast<std::byte*>(data));
}

/**
 * @brief Checks that an index array is a dense 1-D `int32` block.
 * @param[in] indices Index array to check.
 * @param[in] label Text prefixed to the exception message.
 * @throws std::runtime_error If @p indices is not `int32`, not 1-D, not C-contiguous, or non-empty without data.
 */
inline void requireInt32Indices(const isaacsim::common::array::Array& indices, const char* label)
{
    namespace array = isaacsim::common::array;
    if (indices.dtype() != array::Dtype::Int32())
    {
        throw std::runtime_error(std::string(label) + ": indices must use the manager's int32 convention");
    }
    if (indices.ndim() != 1)
    {
        throw std::runtime_error(std::string(label) + ": indices must be 1-D");
    }
    if (!indices.isContiguous())
    {
        throw std::runtime_error(std::string(label) + ": indices must be C-contiguous");
    }
    if (indices.size() > 0 && indices.data() == nullptr)
    {
        throw std::runtime_error(std::string(label) + ": non-empty indices have no data");
    }
}

/**
 * @brief Checks that a caller-supplied output buffer can receive data of a given shape and dtype.
 * @details The element count is compared rather than the shape, so an `[N, 1]` buffer is accepted for `[N]` data.
 * @param[in] output Output buffer to check.
 * @param[in] shape Shape of the data to write.
 * @param[in] dtype Dtype of the data to write.
 * @param[in] label Text prefixed to the exception message.
 * @throws std::runtime_error If @p output has a different dtype or element count, is not C-contiguous, or is not
 * writeable.
 * @throws std::invalid_argument If @p shape has a negative dimension.
 * @throws std::overflow_error If the element count of @p shape overflows `size_t`.
 */
inline void requireMatchingOutput(const isaacsim::common::array::Array& output,
                                  const isaacsim::common::array::Shape& shape,
                                  isaacsim::common::array::Dtype dtype,
                                  const char* label)
{
    if (output.dtype() != dtype)
    {
        throw std::runtime_error(std::string(label) + ": out buffer dtype mismatch");
    }
    if (output.size() != shape.size())
    {
        throw std::runtime_error(std::string(label) + ": out buffer element count mismatch");
    }
    // Callers view the buffer under `shape` with reshape(), which silently detaches a non-contiguous
    // array into a copy the caller never sees written.
    if (!output.isContiguous())
    {
        throw std::runtime_error(std::string(label) + ": out buffer must be C-contiguous");
    }
    // A broadcast buffer would otherwise fault on the mutable data() deep inside the write.
    if (!output.isWriteable())
    {
        throw std::runtime_error(std::string(label) + ": out buffer must be writeable");
    }
}

} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
