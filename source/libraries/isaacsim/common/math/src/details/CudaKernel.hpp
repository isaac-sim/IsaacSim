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
#include <cuda.h>
#include <memory>
#include <string>

namespace isaacsim
{
namespace common
{

namespace system
{
// Forward-declared so that the CUDA kernel sources, which include this header for its enums,
// do not need the isaacsim-common-system headers.
class SharedLibrary;
} // namespace system

namespace math
{
namespace details
{

/**
 * @brief Per-quaternion operation of the unary kernel.
 * @details Normalize and inverse map a quaternion of zero length to the identity. Conjugate negates the vector part.
 */
enum class QuaternionUnaryOp : int32_t
{
    eNormalize, //!< Scales each quaternion to unit length.
    eConjugate, //!< Negates the vector part of each quaternion.
    eInverse, //!< Conjugates and divides by the squared length.
};

/**
 * @brief Loads the separately compiled CUDA kernel library and exposes its kernels.
 * @details
 * Mirrors isaacsim::common::array::details::CudaKernel: the first use of getInstance() loads the sibling shared
 * library `isaacsim-common-math-cuda-kernels` from the directory of this module through
 * isaacsim::common::system::SharedLibrary. If that library is missing or fails
 * to load, isLoaded() returns false and every kernel method throws `CudaRuntimeError`, or returns false when its
 * `throwIfInvalid` argument is false. This module never crashes as a result on a machine with no CUDA toolkit or
 * driver.
 *
 * Every kernel reads and writes `float64` and takes quaternions in `xyzw` order. Rotation.cpp reorders `wxyz` operands
 * with array::take() before it calls a kernel. Pointers are device pointers to contiguous memory. Each kernel launches
 * on @p stream and returns without waiting for it to finish.
 */
class CudaKernel
{
public:
    /**
     * @brief Returns the process-wide kernel library, loading it on the first call.
     * @param[in] throwIfInvalid Whether to throw if the library is not loaded.
     * @return The instance. If @p throwIfInvalid is false, check isLoaded() before a launch.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the library is not loaded and @p throwIfInvalid is
     * true.
     */
    static CudaKernel& getInstance(bool throwIfInvalid = true);

    /**
     * @brief Reports whether the sibling kernel library was found and loaded.
     * @return True if the kernels can be launched.
     */
    bool isLoaded() const;

    /**
     * @brief Applies an operation to each quaternion of a batch.
     * @param[in] source Device pointer to `count * 4` doubles.
     * @param[out] destination Device pointer to `count * 4` doubles. It may equal @p source.
     * @param[in] count Number of quaternions.
     * @param[in] operation Operation to apply.
     * @param[in] stream Stream to launch on, or nullptr for the default stream.
     * @param[in] throwIfInvalid Whether to throw instead of returning false on a failure.
     * @return True if the kernel launched, false on a failure when @p throwIfInvalid is false.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the library is not loaded or the launch fails, and
     *         @p throwIfInvalid is true.
     */
    bool unaryOp(const void* source,
                 void* destination,
                 size_t count,
                 QuaternionUnaryOp operation,
                 CUstream stream = nullptr,
                 bool throwIfInvalid = true) const;

    /**
     * @brief Computes the Hamilton product of two batches, with @p b applied first.
     * @param[in] a Device pointer to `aCount * 4` doubles, the left operand.
     * @param[in] aCount Number of quaternions in @p a: 1 or @p count. One quaternion broadcasts against a batch.
     * @param[in] b Device pointer to `bCount * 4` doubles, the right operand.
     * @param[in] bCount Number of quaternions in @p b: 1 or @p count.
     * @param[out] destination Device pointer to `count * 4` doubles.
     * @param[in] count Number of products.
     * @param[in] stream Stream to launch on, or nullptr for the default stream.
     * @param[in] throwIfInvalid Whether to throw instead of returning false on a failure.
     * @return True if the kernel launched, false on a failure when @p throwIfInvalid is false.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the library is not loaded or the launch fails, and
     *         @p throwIfInvalid is true.
     */
    bool multiply(const void* a,
                  size_t aCount,
                  const void* b,
                  size_t bCount,
                  void* destination,
                  size_t count,
                  CUstream stream = nullptr,
                  bool throwIfInvalid = true) const;

    /**
     * @brief Computes the four-element dot product of each pair of quaternions.
     * @param[in] a Device pointer to `aCount * 4` doubles.
     * @param[in] aCount Number of quaternions in @p a: 1 or @p count. One quaternion broadcasts against a batch.
     * @param[in] b Device pointer to `bCount * 4` doubles.
     * @param[in] bCount Number of quaternions in @p b: 1 or @p count.
     * @param[out] destination Device pointer to `count` doubles.
     * @param[in] count Number of dot products.
     * @param[in] stream Stream to launch on, or nullptr for the default stream.
     * @param[in] throwIfInvalid Whether to throw instead of returning false on a failure.
     * @return True if the kernel launched, false on a failure when @p throwIfInvalid is false.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the library is not loaded or the launch fails, and
     *         @p throwIfInvalid is true.
     */
    bool dot(const void* a,
             size_t aCount,
             const void* b,
             size_t bCount,
             void* destination,
             size_t count,
             CUstream stream = nullptr,
             bool throwIfInvalid = true) const;

    /**
     * @brief Rotates vectors by quaternions, or by their inverses.
     * @details The quaternions are normalized first.
     * @param[in] quaternions Device pointer to `quaternionCount * 4` doubles.
     * @param[in] quaternionCount Number of quaternions: 1 or @p count. One quaternion broadcasts against a batch.
     * @param[in] vectors Device pointer to `vectorCount * 3` doubles.
     * @param[in] vectorCount Number of vectors: 1 or @p count.
     * @param[out] destination Device pointer to `count * 3` doubles.
     * @param[in] count Number of rotated vectors.
     * @param[in] inverse Whether to rotate by the inverse of each quaternion.
     * @param[in] stream Stream to launch on, or nullptr for the default stream.
     * @param[in] throwIfInvalid Whether to throw instead of returning false on a failure.
     * @return True if the kernel launched, false on a failure when @p throwIfInvalid is false.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the library is not loaded or the launch fails, and
     *         @p throwIfInvalid is true.
     */
    bool rotate(const void* quaternions,
                size_t quaternionCount,
                const void* vectors,
                size_t vectorCount,
                void* destination,
                size_t count,
                bool inverse,
                CUstream stream = nullptr,
                bool throwIfInvalid = true) const;

    /**
     * @brief Averages a batch of quaternions into one mean rotation.
     * @details
     * Signs are aligned against the first quaternion before summation, as the host algorithm does. The kernel uses a
     * single CUDA block with a grid-stride reduction, so it has no batch-size limit. Rotation.cpp handles an empty
     * batch before it calls this method.
     * @param[in] source Device pointer to `count * 4` doubles.
     * @param[out] destination Device pointer to 4 doubles.
     * @param[in] count Number of quaternions. It must be at least 1.
     * @param[in] stream Stream to launch on, or nullptr for the default stream.
     * @param[in] throwIfInvalid Whether to throw instead of returning false on a failure.
     * @return True if the kernel launched, false on a failure when @p throwIfInvalid is false.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the library is not loaded or the launch fails, and
     *         @p throwIfInvalid is true.
     */
    bool average(const void* source,
                 void* destination,
                 size_t count,
                 CUstream stream = nullptr,
                 bool throwIfInvalid = true) const;

    CudaKernel(const CudaKernel&) = delete;
    CudaKernel& operator=(const CudaKernel&) = delete;

private:
    // The kernel library returns `cudaError_t` and takes `cudaStream_t`. Those are ABI-compatible with
    // `int` and `CUstream`, so this module needs only the driver header, as isaacsim.common.array does.
    using UnaryOpFunction = int (*)(const void*, void*, size_t, int32_t, CUstream);
    using MultiplyFunction = int (*)(const void*, size_t, const void*, size_t, void*, size_t, CUstream);
    using DotFunction = int (*)(const void*, size_t, const void*, size_t, void*, size_t, CUstream);
    using RotateFunction = int (*)(const void*, size_t, const void*, size_t, void*, size_t, int32_t, CUstream);
    using AverageFunction = int (*)(const void*, void*, size_t, CUstream);

    CudaKernel();
    ~CudaKernel();

    template <typename Function, typename... Arguments>
    bool _launch(const char* callerName, Function function, bool throwIfInvalid, Arguments... arguments) const;

    std::string m_loadError;
    std::unique_ptr<system::SharedLibrary> m_library;
    UnaryOpFunction m_unaryOp{ nullptr };
    MultiplyFunction m_multiply{ nullptr };
    DotFunction m_dot{ nullptr };
    RotateFunction m_rotate{ nullptr };
    AverageFunction m_average{ nullptr };
};

} // namespace details
} // namespace math
} // namespace common
} // namespace isaacsim
