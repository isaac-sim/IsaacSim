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

#include "isaacsim/common/array/Dtype.hpp"
#include "isaacsim/common/array/Export.h"

#include <cstddef>
#include <cstdint>
#include <cuda.h>
#include <memory>
#include <string>
#include <vector>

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

namespace array
{
namespace details
{

/** @brief Element-wise unary operation selected at runtime. */
enum class UnaryOp : int32_t
{
    /** @brief Element-wise arithmetic negation. */
    eNegative,

    /** @brief Element-wise absolute value. */
    eAbsolute,

    /** @brief Element-wise square root. The operand reaches the kernel already floating-point. */
    eSqrt,
};

/** @brief Element-wise unary test selected at runtime. Produces a boolean result for every operand kind. */
enum class UnaryPredicateOp : int32_t
{
    /** @brief Element-wise logical negation. */
    eLogicalNot,

    /** @brief Element-wise test for a finite value. */
    eIsFinite,

    /** @brief Element-wise test for NaN. */
    eIsNan,

    /** @brief Element-wise test for positive or negative infinity. */
    eIsInfinite,
};

/** @brief Element-wise binary operation selected at runtime. */
enum class BinaryOp : int32_t
{
    /** @brief Element-wise sum. */
    eAdd,

    /** @brief Element-wise difference. */
    eSubtract,

    /** @brief Element-wise product. */
    eMultiply,

    /** @brief Element-wise quotient. */
    eDivide,

    /** @brief Element-wise exponentiation. Both operands reach the kernel already floating-point. */
    ePower,
};

/**
 * @brief Element-wise binary test selected at runtime. Produces a boolean result for every operand kind.
 * @details The logical operations reach the kernel with boolean operands.
 */
enum class BinaryPredicateOp : int32_t
{
    /** @brief Element-wise `a < b`. */
    eLess,

    /** @brief Element-wise `a <= b`. */
    eLessEqual,

    /** @brief Element-wise `a > b`. */
    eGreater,

    /** @brief Element-wise `a >= b`. */
    eGreaterEqual,

    /** @brief Element-wise `a == b`. */
    eEqual,

    /** @brief Element-wise `a != b`. */
    eNotEqual,

    /** @brief Element-wise `a AND b`. */
    eLogicalAnd,

    /** @brief Element-wise `a OR b`. */
    eLogicalOr,

    /** @brief Element-wise `a XOR b`. */
    eLogicalXor,
};

/**
 * @brief Row-wise reduction selected at runtime.
 * @details
 * `eAll` and `eAny` reduce to a boolean regardless of the operand kind; the remaining
 * operations reduce to a value of the operand's own kind.
 */
enum class ReduceOp : int32_t
{
    /** @brief Whether every element evaluates to `true`. */
    eAll,

    /** @brief Whether any element evaluates to `true`. */
    eAny,

    /** @brief Sum of every element. */
    eSum,

    /** @brief Product of every element. */
    eProd,

    /** @brief Smallest element. Undefined for an empty operand, which the host rejects. */
    eMin,

    /** @brief Largest element. Undefined for an empty operand, which the host rejects. */
    eMax,
};

/**
 * @brief Lazily loads the optional, separately-compiled CUDA kernel library and exposes its kernels.
 * @details
 * The kernels are compiled by nvcc, at configure time, into a sibling shared library
 * (`isaacsim-common-array-cuda-kernels`) that is statically linked against the CUDA runtime and
 * never linked into `isaacsim-common-array` itself. This class `dlopen`s that sibling library
 * next to `isaacsim-common-array`, on first use. If the sibling library was not built (no vendored
 * `nvcc` at configure time) or fails to load, @ref isLoaded() returns `false` and every kernel call
 * reports failure either by throwing @ref CudaRuntimeError or by returning `false`, depending on its
 * `throwIfInvalid` argument. `isaacsim-common-array` itself still loads on a machine with no CUDA
 * toolkit or driver installed. Call `getInstance(false)` to probe availability via
 * @ref isLoaded() without throwing.
 */
class ISAACSIM_COMMON_ARRAY_API CudaKernel
{
public:
    /**
     * @brief Returns the process-wide, lazily-loaded kernel library.
     * @param[in] throwIfInvalid If `true`, throws when the kernel library is not loaded.
     * @return The kernel library instance, which may be unloaded when @p throwIfInvalid is `false`.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if the kernel library is not loaded and
     *         @p throwIfInvalid is `true`.
     */
    static CudaKernel& getInstance(bool throwIfInvalid = true);

    /**
     * @brief Returns whether the sibling kernel library was found and successfully loaded.
     * @return `true` if the kernel library and all of its kernels were loaded, otherwise `false`.
     */
    bool isLoaded() const;

    /**
     * @brief Casts a device-resident buffer from one supported dtype to another.
     * @details
     * Supports every @ref Dtype::Kind pair (all 11 scalar kinds), dispatched at runtime to a
     * `static_cast`-equivalent element-wise kernel templated on the concrete source/destination
     * C++ types.
     * @param[in] source Device pointer to `count` elements of @p sourceKind.
     * @param[out] destination Device pointer to `count` elements of @p destinationKind.
     * @param[in] count Number of elements to cast.
     * @param[in] sourceKind Element kind of @p source.
     * @param[in] destinationKind Element kind of @p destination.
     * @param[in] stream CUDA stream to launch on, or `nullptr` for the default stream.
     * @param[in] throwIfInvalid If `true`, throws @ref CudaRuntimeError on failure; otherwise returns `false`.
     * @return `true` on success, `false` on failure when @p throwIfInvalid is `false`.
     */
    bool cast(const void* source,
              void* destination,
              size_t count,
              Dtype::Kind sourceKind,
              Dtype::Kind destinationKind,
              CUstream stream = nullptr,
              bool throwIfInvalid = true) const;

    /**
     * @brief Copies elements between two device-resident strided layouts.
     * @details
     * Element-wise gather: for every element of the shared logical shape, reads `source` at the dot
     * product of the multi-index with @p sourceStrides and writes `destination` at its dot product
     * with @p destinationStrides. A source stride of 0 marks a broadcast axis (source size 1, or an
     * axis absent from the source that was implicitly prepended), so every position along that axis
     * reads the same source element; contiguous @p destinationStrides make this a compacting gather.
     *
     * The copy is ordered on @p stream. Small layouts travel as a by-value kernel argument; larger ones
     * are uploaded to a scratch buffer allocated and released on @p stream. Neither blocks the calling
     * thread, so a fault during execution surfaces on a later operation on @p stream rather than from
     * this call. On a device without memory pools, a large layout instead blocks the calling thread
     * until @p stream has finished all work, including this copy, and reports a fault from this call.
     * @param[in] source Device pointer to the logical first source element.
     * @param[out] destination Device pointer to the logical first destination element.
     * @param[in] sourceStrides Per-axis source strides in elements.
     * @param[in] destinationStrides Per-axis destination strides in elements.
     * @param[in] shape Shared logical shape of the source and destination.
     * @param[in] elementSize Size of one element in bytes.
     * @param[in] totalElements Number of logical elements to copy.
     * @param[in] stream CUDA stream to launch on, or `nullptr` for the default stream.
     * @param[in] throwIfInvalid If `true`, throws @ref CudaRuntimeError on failure; otherwise returns `false`.
     * @return `true` on success, or `false` on failure when @p throwIfInvalid is `false`.
     */
    bool copyStrided(const void* source,
                     void* destination,
                     const std::vector<int64_t>& sourceStrides,
                     const std::vector<int64_t>& destinationStrides,
                     const std::vector<int64_t>& shape,
                     size_t elementSize,
                     size_t totalElements,
                     CUstream stream = nullptr,
                     bool throwIfInvalid = true) const;

    /**
     * @brief Copies elements between two device-resident strided layouts, scattering along one axis.
     * @details
     * Same as @ref copyStrided(), except that along @p axis the destination position is
     * `positions[j]` rather than `j`: `destination[..., positions[j], ...] = source[..., j, ...]`.
     * @p shape is the source's logical shape, so `shape[axis]` equals `positions.size()`. When a
     * position repeats, which element lands there is unspecified.
     *
     * Ordered on @p stream like @ref copyStrided().
     * @param[in] source Device pointer to the logical first source element.
     * @param[out] destination Device pointer to the logical first destination element.
     * @param[in] sourceStrides Per-axis source strides in elements.
     * @param[in] destinationStrides Per-axis destination strides in elements.
     * @param[in] shape Logical shape of the source.
     * @param[in] axis Axis along which @p positions apply.
     * @param[in] positions Host-side destination position along @p axis for each source position, already
     *            resolved to the destination's range.
     * @param[in] elementSize Size of one element in bytes.
     * @param[in] totalElements Number of logical elements to copy.
     * @param[in] stream CUDA stream to launch on, or `nullptr` for the default stream.
     * @param[in] throwIfInvalid If `true`, throws @ref CudaRuntimeError on failure; otherwise returns `false`.
     * @return `true` on success, or `false` on failure when @p throwIfInvalid is `false`.
     */
    bool scatterStrided(const void* source,
                        void* destination,
                        const std::vector<int64_t>& sourceStrides,
                        const std::vector<int64_t>& destinationStrides,
                        const std::vector<int64_t>& shape,
                        size_t axis,
                        const std::vector<int64_t>& positions,
                        size_t elementSize,
                        size_t totalElements,
                        CUstream stream = nullptr,
                        bool throwIfInvalid = true) const;

    /**
     * @brief Queues a scaled indexed copy between distinct float32 buffers on a CUDA stream.
     * @details The kernel reads one source index and one scale per lane, and each lane writes a
     *          distinct destination index. The caller keeps all device buffers alive until the stream
     *          has completed the copy.
     * @param[in] source Device buffer containing every referenced source element.
     * @param[in,out] destination Device buffer containing every referenced destination element.
     * @param[in] sourceIndices Device buffer of @p count in-range source indices.
     * @param[in] destinationIndices Device buffer of @p count unique, in-range destination indices.
     * @param[in] scales Device buffer of @p count scale factors.
     * @param[in] count Number of lanes.
     * @param[in] stream CUDA stream on which to queue the copy.
     * @throws isaacsim::common::exceptions::CudaRuntimeError If the kernel library is not loaded or kernel
     *         submission fails.
     */
    void indexedCopy(const float* source,
                     float* destination,
                     const int64_t* sourceIndices,
                     const int64_t* destinationIndices,
                     const float* scales,
                     size_t count,
                     CUstream stream) const;

    /**
     * @brief Gathers slices of a device-resident buffer along a single axis.
     * @details
     * Views the source as the three-dimensional shape `(outer, axisSize, inner)` and the
     * destination as `(outer, indexCount, inner)`, so that
     * `destination[o][j][i] == source[o][indices[j]][i]` -- the layout-independent form of NumPy's
     * `take()` along one axis. `outer` is not passed separately because it is recoverable from
     * @p totalElements, which is `outer * indices.size() * inner`.
     *
     * The gather is ordered on @p stream. Up to 64 indices travel as a by-value kernel argument; more
     * are uploaded to a scratch buffer allocated and released on @p stream. Neither blocks the calling
     * thread, except on a device without memory pools with more than 64 indices.
     * @param[in] source Device pointer to the source buffer.
     * @param[out] destination Device pointer to @p totalElements elements of @p elementSize bytes.
     * @param[in] indices Host-side source position along the indexed axis for each destination
     * position, already resolved to the range `[0, axisSize)`.
     * @param[in] axisSize Size of the indexed axis in the source.
     * @param[in] inner Product of the axis sizes following the indexed axis.
     * @param[in] elementSize Size, in bytes, of one element.
     * @param[in] totalElements Total number of elements in the destination.
     * @param[in] stream CUDA stream to launch on, or `nullptr` for the default stream.
     * @param[in] throwIfInvalid If `true`, throws @ref CudaRuntimeError on failure; otherwise returns `false`.
     * @return `true` on success, `false` on failure when @p throwIfInvalid is `false`.
     */
    bool take(const void* source,
              void* destination,
              const std::vector<int64_t>& indices,
              size_t axisSize,
              size_t inner,
              size_t elementSize,
              size_t totalElements,
              CUstream stream = nullptr,
              bool throwIfInvalid = true) const;

    /**
     * @brief Applies an element-wise binary operation to device-resident operands laid out by strides.
     * @details
     * Each operand and the destination are read and written through element strides over @p shape.
     * A stride of 0 replicates an axis, so a broadcast operand is read in place. Every pointer addresses
     * element 0 of its layout. Merge the axes that every layout traverses as one beforehand: a dense
     * operation then has a single axis, which the kernel indexes without a division.
     * @param[in] source1 Device pointer to the first operand.
     * @param[in] source2 Device pointer to the second operand.
     * @param[out] destination Device pointer to the destination.
     * @param[in] strides1 Element strides of the first operand, one per axis.
     * @param[in] strides2 Element strides of the second operand, one per axis.
     * @param[in] destinationStrides Element strides of the destination, one per axis.
     * @param[in] shape Logical shape shared by both operands and the destination.
     * @param[in] count Number of elements in @p shape.
     * @param[in] kind Element kind shared by both operands and the destination.
     * @param[in] operation Operation to apply.
     * @param[in] stream CUDA stream to launch on, or `nullptr` for the default stream.
     * @param[in] throwIfInvalid If `true`, throws @ref CudaRuntimeError on failure; otherwise returns `false`.
     * @return `true` on success, `false` on failure when @p throwIfInvalid is `false`.
     */
    bool binaryOp(const void* source1,
                  const void* source2,
                  void* destination,
                  const std::vector<int64_t>& strides1,
                  const std::vector<int64_t>& strides2,
                  const std::vector<int64_t>& destinationStrides,
                  const std::vector<int64_t>& shape,
                  size_t count,
                  Dtype::Kind kind,
                  BinaryOp operation,
                  CUstream stream = nullptr,
                  bool throwIfInvalid = true) const;

    /**
     * @brief Applies an element-wise binary test to device-resident operands laid out by strides.
     * @details Same as @ref binaryOp(), except that the destination holds booleans.
     * @param[in] source1 Device pointer to the first operand.
     * @param[in] source2 Device pointer to the second operand.
     * @param[out] destination Device pointer to the boolean destination.
     * @param[in] strides1 Element strides of the first operand, one per axis.
     * @param[in] strides2 Element strides of the second operand, one per axis.
     * @param[in] destinationStrides Element strides of the destination, one per axis.
     * @param[in] shape Logical shape shared by both operands and the destination.
     * @param[in] count Number of elements in @p shape.
     * @param[in] kind Element kind shared by both operands.
     * @param[in] operation Test to apply.
     * @param[in] stream CUDA stream to launch on, or `nullptr` for the default stream.
     * @param[in] throwIfInvalid If `true`, throws @ref CudaRuntimeError on failure; otherwise returns `false`.
     * @return `true` on success, `false` on failure when @p throwIfInvalid is `false`.
     */
    bool binaryPredicateOp(const void* source1,
                           const void* source2,
                           void* destination,
                           const std::vector<int64_t>& strides1,
                           const std::vector<int64_t>& strides2,
                           const std::vector<int64_t>& destinationStrides,
                           const std::vector<int64_t>& shape,
                           size_t count,
                           Dtype::Kind kind,
                           BinaryPredicateOp operation,
                           CUstream stream = nullptr,
                           bool throwIfInvalid = true) const;

    /**
     * @brief Applies an element-wise unary operation to a device-resident buffer.
     * @details
     * The source and the destination hold @p count elements of @p kind.
     * @param[in] source Device pointer to the operand.
     * @param[out] destination Device pointer to `count` elements of @p kind.
     * @param[in] count Number of elements to process.
     * @param[in] kind Element kind of @p source.
     * @param[in] operation Operation to apply.
     * @param[in] stream CUDA stream to launch on, or `nullptr` for the default stream.
     * @param[in] throwIfInvalid If `true`, throws @ref CudaRuntimeError on failure; otherwise returns `false`.
     * @return `true` on success, `false` on failure when @p throwIfInvalid is `false`.
     */
    bool unaryOp(const void* source,
                 void* destination,
                 size_t count,
                 Dtype::Kind kind,
                 UnaryOp operation,
                 CUstream stream = nullptr,
                 bool throwIfInvalid = true) const;

    /**
     * @brief Applies an element-wise unary test to a device-resident buffer.
     * @details The source holds @p count elements of @p kind. The destination holds @p count booleans.
     * @param[in] source Device pointer to the operand.
     * @param[out] destination Device pointer to `count` booleans.
     * @param[in] count Number of elements to process.
     * @param[in] kind Element kind of @p source.
     * @param[in] operation Test to apply.
     * @param[in] stream CUDA stream to launch on, or `nullptr` for the default stream.
     * @param[in] throwIfInvalid If `true`, throws @ref CudaRuntimeError on failure; otherwise returns `false`.
     * @return `true` on success, `false` on failure when @p throwIfInvalid is `false`.
     */
    bool unaryPredicateOp(const void* source,
                          void* destination,
                          size_t count,
                          Dtype::Kind kind,
                          UnaryPredicateOp operation,
                          CUstream stream = nullptr,
                          bool throwIfInvalid = true) const;

    /**
     * @brief Reduces each row of a device-resident buffer to a single element via a @ref ReduceOp.
     * @details
     * The source holds @p rows contiguous rows of @p rowLength elements of @p kind each, and the
     * destination receives one element per row: a boolean for @ref ReduceOp::eAll and
     * @ref ReduceOp::eAny, and an element of @p kind for every other operation, so the caller is
     * expected to have cast the operand to the accumulator kind beforehand.
     *
     * An empty row yields the reduction's identity (`true` for @ref ReduceOp::eAll, `false` for
     * @ref ReduceOp::eAny, 0 for @ref ReduceOp::eSum, and 1 for @ref ReduceOp::eProd), as in
     * NumPy. @ref ReduceOp::eMin and @ref ReduceOp::eMax have no identity and read each row's first
     * element, so the caller must reject an empty row before calling. Zero rows launch nothing.
     * @param[in] source Device pointer to the operand.
     * @param[out] destination Device pointer to @p rows elements of the destination kind.
     * @param[in] rows Number of rows, and of results.
     * @param[in] rowLength Number of elements reduced into each result.
     * @param[in] kind Element kind of @p source.
     * @param[in] operation Reduction to apply.
     * @param[in] stream CUDA stream to launch on, or `nullptr` for the default stream.
     * @param[in] throwIfInvalid If `true`, throws @ref CudaRuntimeError on failure; otherwise returns `false`.
     * @return `true` on success, `false` on failure when @p throwIfInvalid is `false`.
     */
    bool reduceOp(const void* source,
                  void* destination,
                  size_t rows,
                  size_t rowLength,
                  Dtype::Kind kind,
                  ReduceOp operation,
                  CUstream stream = nullptr,
                  bool throwIfInvalid = true) const;

    CudaKernel(const CudaKernel&) = delete;
    CudaKernel& operator=(const CudaKernel&) = delete;

private:
    // The kernel library is compiled by nvcc against the CUDA runtime and declares these entry
    // points as `cudaError_t f(..., cudaStream_t)`. They are resolved here through the driver's
    // vocabulary instead, which is ABI-identical and keeps the runtime headers out of the host
    // build: `cudaStream_t` and `CUstream` are the same opaque handle, and `cudaError_t` is an
    // int-sized enum. Only success is interpreted -- a non-zero code is reported verbatim rather
    // than mapped, since it is a runtime code and not a `CUresult`.
    using CastFunction = int (*)(const void*, void*, size_t, int32_t, int32_t, CUstream);
    using CopyStridedFunction = int (*)(const void*, void*, const int64_t*, size_t, size_t, size_t, CUstream);
    using ScatterStridedFunction =
        int (*)(const void*, void*, const int64_t*, size_t, size_t, size_t, size_t, size_t, CUstream);
    using IndexedCopyFunction =
        int (*)(const float*, float*, const int64_t*, const int64_t*, const float*, size_t, CUstream);
    using TakeFunction = int (*)(const void*, void*, const int64_t*, size_t, size_t, size_t, size_t, size_t, CUstream);
    using BinaryOpFunction =
        int (*)(const void*, const void*, void*, const int64_t*, size_t, size_t, int32_t, int32_t, CUstream);
    using BinaryPredicateOpFunction =
        int (*)(const void*, const void*, void*, const int64_t*, size_t, size_t, int32_t, int32_t, CUstream);
    using UnaryOpFunction = int (*)(const void*, void*, size_t, int32_t, int32_t, CUstream);
    using UnaryPredicateOpFunction = int (*)(const void*, void*, size_t, int32_t, int32_t, CUstream);
    using ReduceOpFunction = int (*)(const void*, void*, size_t, size_t, int32_t, int32_t, CUstream);

    CudaKernel();
    ~CudaKernel();

    std::string m_loadError;
    std::unique_ptr<system::SharedLibrary> m_library;
    CastFunction m_cast{ nullptr };
    CopyStridedFunction m_copyStrided{ nullptr };
    ScatterStridedFunction m_scatterStrided{ nullptr };
    IndexedCopyFunction m_indexedCopy{ nullptr };
    TakeFunction m_take{ nullptr };
    BinaryOpFunction m_binaryOp{ nullptr };
    BinaryPredicateOpFunction m_binaryPredicateOp{ nullptr };
    UnaryOpFunction m_unaryOp{ nullptr };
    UnaryPredicateOpFunction m_unaryPredicateOp{ nullptr };
    ReduceOpFunction m_reduceOp{ nullptr };
};

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim
