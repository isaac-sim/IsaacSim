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

#include "isaacsim/common/array/Array.hpp"
#include "isaacsim/common/array/Export.h"

#include <dlpack/dlpack.h>

#include <future>
#include <optional>
#include <string>

namespace isaacsim
{
namespace common
{
namespace array
{

/**
 * @brief Maps a DLPack element type to the matching Dtype.
 * @details
 * Only the type code and bit width are mapped; the lane count is ignored, so a vectorized type maps to the Dtype of
 * one lane. Supported types are 8-bit bool, 8/16/32/64-bit signed and unsigned integers, and 16/32/64-bit floats.
 *
 * @param[in] dataType DLPack element type.
 * @return The Dtype of one lane, or no value if Array has no matching Dtype.
 */
ISAACSIM_COMMON_ARRAY_API std::optional<Dtype> fromDLPackDtype(const DLDataType& dataType) noexcept;

/**
 * @brief Describes a DLPack element type, including one that Array does not support.
 * @param[in] dataType DLPack element type.
 * @return The type code, bit width and lane count, such as `code=2 bits=8 lanes=1`.
 */
ISAACSIM_COMMON_ARRAY_API std::string toString(const DLDataType& dataType);

/**
 * @brief Creates an Array view of a DLPack tensor without copying its data.
 * @details
 * The tensor must use a supported scalar dtype, reside on a CPU or CUDA device, and use non-negative element strides.
 * A null strides pointer selects a C-contiguous layout.
 *
 * The returned Array borrows the tensor's data allocation. The owner of @p tensor must keep the allocation alive for
 * the lifetime of the returned Array and every view derived from it. Shape and dtype metadata are copied.
 *
 * This function does not perform stream synchronization.
 *
 * @param[in] tensor DLPack tensor to view.
 * @return An Array that aliases the tensor's data.
 * @throws std::invalid_argument if the tensor metadata is invalid or unsupported.
 * @throws std::overflow_error if the tensor rank, element count, or byte offset cannot be represented.
 */
ISAACSIM_COMMON_ARRAY_API Array fromDLPackBorrowed(const DLTensor& tensor);

/**
 * @brief Consumes an owned unversioned DLPack tensor and returns a zero-copy Array.
 * @details The managed tensor's deleter is called after the returned Array and all of its views are
 *          released. For CUDA, @p producerStream is the native stream on which the producer made
 *          the tensor ready; value 0 selects the legacy default stream.
 *
 * The unversioned `DLManagedTensor` carries no flags field, so a producer cannot advertise
 * read-only status and the imported Array is writeable. Prefer `fromDLPackVersioned()` instead.
 *
 * Ownership of @p tensor transfers on entry once @p tensor and its deleter are non-null. If this
 * function then throws, the library has either released the tensor through its deleter or, after a
 * CUDA failure leaves the producer's completion unknown, deliberately retained it; in both cases the
 * caller must not delete the tensor.
 *
 * @param[in] tensor Managed tensor whose ownership is transferred to the returned Array.
 * @param[in] producerStream Native CUDA producer stream, or 0 for CPU and the CUDA legacy default stream.
 * @return An Array that retains the managed tensor allocation.
 * @throws std::invalid_argument if @p tensor or its deleter is null, if the tensor metadata is invalid
 *         or unsupported (as for fromDLPackBorrowed()), if a CUDA tensor's data does not reside on its
 *         declared device, if a CPU tensor is given a non-zero @p producerStream, or if a CUDA
 *         @p producerStream does not belong to the tensor's device.
 * @throws std::overflow_error if the tensor rank, element count, or byte offset cannot be represented.
 * @throws isaacsim::common::exceptions::CudaRuntimeError if a CUDA query or recording the producer
 *         event fails.
 */
ISAACSIM_COMMON_ARRAY_API Array fromDLPackManaged(DLManagedTensor* tensor, std::uintptr_t producerStream = 0);

/**
 * @brief Consumes an owned versioned DLPack tensor and returns a zero-copy Array.
 * @details Ownership and CUDA producer readiness follow `fromDLPackManaged()`: once @p tensor and its
 *          deleter are non-null, ownership transfers on entry. If this function throws, the library has
 *          released the tensor or, after a CUDA failure, deliberately retained it; the caller must not
 *          delete it. When the tensor sets the DLPack read-only flag, the returned Array is read-only.
 * @param[in] tensor Versioned managed tensor whose ownership is transferred to the returned Array.
 * @param[in] producerStream Native CUDA producer stream, or 0 for CPU and the CUDA legacy default stream.
 * @return An Array that retains the managed tensor allocation and honors its flags.
 * @throws std::invalid_argument if @p tensor or its deleter is null, if the tensor declares an
 *         incompatible DLPack major version, if the tensor metadata is invalid or unsupported (as for
 *         fromDLPackBorrowed()), if a CUDA tensor's data does not reside on its declared device, if a
 *         CPU tensor is given a non-zero @p producerStream, or if a CUDA @p producerStream does not
 *         belong to the tensor's device.
 * @throws std::overflow_error if the tensor rank, element count, or byte offset cannot be represented.
 * @throws isaacsim::common::exceptions::CudaRuntimeError if a CUDA query or recording the producer
 *         event fails.
 */
ISAACSIM_COMMON_ARRAY_API Array fromDLPackVersioned(DLManagedTensorVersioned* tensor, std::uintptr_t producerStream = 0);

/**
 * @brief Imports an owned tensor whose producer completion is signaled by a host future.
 * @details No CUDA event or stream wait is inserted during import. Managed reads, writes, copies,
 *          and owned DLPack exports wait on the calling CPU thread until @p producerReady succeeds.
 *          Metadata and raw pointer access remain nonblocking; raw pointer users must establish
 *          readiness themselves. Views share the same readiness. Dropping an unread Array defers
 *          its tensor deleter only while producer completion is pending, without blocking the dropping thread.
 *          Retained CUDA access completions can independently defer reclamation. An exceptional or abandoned
 *          future makes access fail and quarantines the tensor instead of freeing possibly active
 *          producer memory. The producer must fulfill the future only after all its writes finish.
 * @param[in] tensor Versioned tensor transferred to this call, including on metadata validation failure.
 * @param[in] producerReady Valid future confirming producer completion on success; deferred-launch futures are
 * rejected.
 * @return An Array retaining the tensor allocation and honoring its read-only flag.
 * @throws std::invalid_argument if the tensor, deleter, future, version, or metadata is invalid.
 *         Invalid tensor/deleter/future arguments do not transfer ownership. Metadata validation
 *         failures may wait for producer completion before invoking the deleter.
 * @throws std::overflow_error if the tensor rank, element count, or byte offset cannot be represented.
 */
ISAACSIM_COMMON_ARRAY_API Array fromDLPackVersionedDeferred(DLManagedTensorVersioned* tensor,
                                                            std::shared_future<void> producerReady);

/**
 * @brief Creates a borrowed DLPack tensor view of an Array without copying its data.
 * @details
 * The returned tensor aliases @p array and points into its shape metadata. It remains valid only while @p array is
 * alive and is neither moved from nor assigned. The strides pointer is null for a C-contiguous layout and otherwise
 * points into the Array's stride metadata.
 *
 * This function does not perform stream synchronization.
 *
 * @warning Never pass a temporary. The result points into @p array's own shape and stride vectors, which
 *          every Array owns individually, so `toDLPackBorrowed(a.contiguous())` leaves the tensor dangling
 *          as soon as the full expression ends. This holds however @p array is produced -- @ref
 *          Array::contiguous() returns by value even when it forwards an already-contiguous array, so the
 *          temporary carries its own metadata either way. Bind the operand to a named variable that
 *          outlives the tensor.
 *
 * @param[in] array Array to view.
 * @return A DLPack tensor that aliases the Array's data and metadata, with `data` addressing element 0
 *         and `byte_offset` set to 0.
 * @throws std::invalid_argument if the Array has invalid shape metadata.
 * @throws std::overflow_error if the Array rank or element count cannot be represented by DLPack.
 */
ISAACSIM_COMMON_ARRAY_API DLTensor toDLPackBorrowed(const Array& array);

/**
 * @brief Exports an owned DLPack tensor retaining the Array allocation and metadata.
 * @details The caller owns the result and must eventually call its deleter. For CUDA,
 *          @p consumerStream is ordered after the Array's last recorded write, and allocation
 *          retirement is fenced when the managed tensor is deleted. The published view must be
 *          treated as read-only; this legacy structure has no field in which to advertise that flag.
 *          `data` addresses element 0 and `byte_offset` is 0, so a consumer that ignores
 *          `byte_offset` still reads the right elements from an offset view.
 *
 *          The exported tensor retains scoped read access to the allocation until its deleter is called.
 *          Until then, acquireWrite() and set() on any view of the allocation block on other threads and
 *          throw std::runtime_error on the thread that exported it, and tryAcquireWrite() returns an empty
 *          optional.
 * @param[in] array Array to export.
 * @param[in] consumerStream Native CUDA consumer stream, or 0 for CPU and the CUDA legacy default stream.
 * @return Heap-allocated managed tensor owned by the caller.
 * @throws std::overflow_error if the array rank exceeds the DLPack `int32_t` range.
 * @throws std::invalid_argument if @p consumerStream is invalid for the array, as for acquireRead().
 * @throws std::runtime_error if the calling thread holds a write scope over the allocation, or the
 *         storage was quarantined after a CUDA synchronization failure.
 * @throws isaacsim::common::exceptions::CudaRuntimeError if ordering @p consumerStream after the last
 *         write fails.
 */
ISAACSIM_COMMON_ARRAY_API DLManagedTensor* toDLPackManaged(const Array& array, std::uintptr_t consumerStream = 0);

/**
 * @brief Exports an owned, read-only versioned DLPack tensor.
 * @details The exported tensor retains scoped read access and advertises
 *          `DLPACK_FLAG_BITMASK_READ_ONLY`. The caller must eventually call its deleter.
 *          `data` addresses element 0 and `byte_offset` is 0, so a consumer that ignores
 *          `byte_offset` still reads the right elements from an offset view.
 *
 *          Until the deleter is called, acquireWrite() and set() on any view of the allocation block on
 *          other threads and throw std::runtime_error on the thread that exported it, and tryAcquireWrite()
 *          returns an empty optional.
 * @param[in] array Array to export.
 * @param[in] consumerStream Native CUDA consumer stream, or 0 for CPU and the CUDA legacy default stream.
 * @return Heap-allocated versioned managed tensor owned by the caller.
 * @throws std::overflow_error if the array rank exceeds the DLPack `int32_t` range.
 * @throws std::invalid_argument if @p consumerStream is invalid for the array, as for acquireRead().
 * @throws std::runtime_error if the calling thread holds a write scope over the allocation, or the
 *         storage was quarantined after a CUDA synchronization failure.
 * @throws isaacsim::common::exceptions::CudaRuntimeError if ordering @p consumerStream after the last
 *         write fails.
 */
ISAACSIM_COMMON_ARRAY_API DLManagedTensorVersioned* toDLPackVersioned(const Array& array,
                                                                      std::uintptr_t consumerStream = 0);

} // namespace array
} // namespace common
} // namespace isaacsim
