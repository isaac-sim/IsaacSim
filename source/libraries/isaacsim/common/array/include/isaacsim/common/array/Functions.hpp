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
#include "isaacsim/common/array/ArrayLike.hpp"
#include "isaacsim/common/array/Axes.hpp"
#include "isaacsim/common/array/Export.h"

#include <cstdint>
#include <initializer_list>
#include <optional>
#include <vector>

/**
 * @file Functions.hpp
 * @brief Free functions that create @ref isaacsim::common::array::Array instances, rearrange their
 *        elements, and apply element-wise arithmetic, logical, and reduction operations.
 * @details
 * Every function here is named after, and behaves like, its NumPy counterpart, including
 * broadcasting, type promotion, and the treatment of empty and 0-D operands. Rather than repeat
 * that on each declaration, the documentation below mentions NumPy only where this library
 * deliberately departs from it, or where the corresponding NumPy spelling helps to locate the
 * equivalent call.
 *
 * An @ref isaacsim::common::array::Array carries per-axis element strides, so an operation that
 * NumPy satisfies with a view returns a view here too: @ref isaacsim::common::array::transpose()
 * aliases its operand's buffer, and writes through the result are visible through the operand. The
 * parts that @ref isaacsim::common::array::split() returns alias their operand too. Operations that
 * cannot be expressed as a strided view -- @ref isaacsim::common::array::take(),
 * @ref isaacsim::common::array::concatenate(), @ref isaacsim::common::array::stack(), and every
 * arithmetic or reduction function -- return a newly allocated array. Call
 * @ref isaacsim::common::array::Array::copy() on a view when an independent buffer is required.
 *
 * @note The arithmetic and reduction functions (everything here except `empty()`, `zeros()`, `ones()`,
 *       `transpose()`, `take()`, `concatenate()`, `stack()`, and `split()`) throw std::invalid_argument
 *       when they would compute in `float16`: `float16` arrays support storage and casts only. The
 *       comparisons, the logical operations including `logicalNot()`, and the value tests (`isFinite()`,
 *       `isNan()`, and `isInfinite()`) accept `float16` operands: they widen them to `float32` or read
 *       their truth value, neither of which changes the result.
 *
 * @note For a CUDA operand, every function here except `empty()`, `zeros()`, `transpose()`, and
 *       `split()` runs kernels from the optional `isaacsim-common-array-cuda-kernels` library, and throws
 *       isaacsim::common::exceptions::CudaRuntimeError when that library was not built or failed to
 *       load. The same applies to @ref isaacsim::common::array::Array::copy() of a non-contiguous CUDA
 *       array, to a converting @ref isaacsim::common::array::Array::toDtype() on CUDA, and to
 *       @ref isaacsim::common::array::Array::set() on a CUDA array when either side is non-contiguous.
 */

namespace isaacsim
{
namespace common
{
namespace array
{

/**
 * @brief Creates an array of the given shape without initializing its elements.
 * @details
 * The returned array owns a freshly allocated buffer whose contents are unspecified: read an
 * element before writing it and you get whatever the allocator handed back. Use it only when every
 * element is about to be overwritten; reach for `zeros()` or `ones()` otherwise.
 *
 * A zero-element shape still allocates, so `Array::data()` is a valid, distinct pointer rather than null.
 *
 * @param[in] shape  Shape of the new array. An empty shape produces a 0-D array holding one element.
 * @param[in] dtype  Element type. Defaults to `float64`.
 * @param[in] device Device on which to allocate. Defaults to the CPU.
 * @return A new Array with uninitialized elements.
 */
ISAACSIM_COMMON_ARRAY_API Array empty(const Shape& shape,
                                      Dtype dtype = Dtype::Float64(),
                                      const Device& device = Device::Cpu());

/**
 * @brief Creates an array of the given shape with every element set to zero.
 * @details
 * Zero is written as a zeroed byte pattern, which is the representation of `0` for every supported
 * dtype: `false` for `bool`, `0` for the integers, and `+0.0` for `float32` and `float64`.
 *
 * @param[in] shape  Shape of the new array. An empty shape produces a 0-D array holding one element.
 * @param[in] dtype  Element type. Defaults to `float64`.
 * @param[in] device Device on which to allocate. Defaults to the CPU.
 * @return A new Array whose elements are all zero.
 */
ISAACSIM_COMMON_ARRAY_API Array zeros(const Shape& shape,
                                      Dtype dtype = Dtype::Float64(),
                                      const Device& device = Device::Cpu());

/**
 * @brief Creates an array of the given shape with every element set to one.
 * @details
 * The value is cast to `dtype`, so the elements are `true` for `bool`, `1` for the integers, and
 * `1.0` for `float32` and `float64`.
 *
 * @param[in] shape  Shape of the new array. An empty shape produces a 0-D array holding one element.
 * @param[in] dtype  Element type. Defaults to `float64`.
 * @param[in] device Device on which to allocate. Defaults to the CPU.
 * @return A new Array whose elements are all one.
 */
ISAACSIM_COMMON_ARRAY_API Array ones(const Shape& shape,
                                     Dtype dtype = Dtype::Float64(),
                                     const Device& device = Device::Cpu());

/**
 * @brief Adds two arrays element-wise.
 * @details
 * The operands are broadcast against each other: dimensions are compared
 * from the trailing axis, and each must either be equal or be 1. Both operands are then cast to
 * their common promoted dtype, which is also the dtype of the result. Promotion follows the same
 * rules, so mixing a signed and an unsigned integer widens to a signed type large enough to hold
 * both (falling back to `float64` when no such integer type exists), and mixing an integer with
 * `float32` widens to `float64` when the integer is wider than `float32`'s mantissa.
 *
 * Boolean operands are added as a logical OR.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep, which is
 * converted to an Array on the other operand's device. A vector or `std::array` keeps the dtype of its elements. A
 * scalar is weak, as a Python number is in NumPy: an integer scalar takes the dtype of an integer or
 * floating-point operand, and a floating-point scalar that of a floating-point operand, so
 * `a + 0.1` stays `float32` for a `float32` array. Against a boolean operand an integer scalar is
 * `int64`, and against a boolean or integer operand a floating-point scalar is `float64`. A boolean
 * scalar keeps its dtype. Against a `float16` operand a scalar is `float32` instead, since `float16`
 * arrays support no arithmetic, so `half + 1` computes in `float32`. An integer scalar outside the range
 * of an integer operand's dtype, or beyond `int64` against a boolean operand, raises
 * std::overflow_error, as NumPy raises `OverflowError`; `divide()` computes integers in `float64` and
 * does not raise. Pass a 0-D Array instead of a scalar to keep its dtype.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new Array holding the element-wise sum.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::overflow_error if an integer scalar is out of range for an integer operand's dtype.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array add(const Array& a, const Array& b);

/** @copydoc add(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array add(const Array& a, const ArrayLike& b);

/** @copydoc add(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array add(const ArrayLike& a, const Array& b);

/**
 * @brief Subtracts two arrays element-wise.
 * @details
 * The operands are broadcast against each other and cast to their common promoted dtype
 * (see `add()` for a description of the shared broadcasting and promotion rules).
 * Subtracting boolean arrays is not supported.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new Array holding the element-wise difference.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, both operands are boolean, or a 2-D value operand has rows of
 *         different lengths.
 * @throws std::overflow_error if an integer scalar is out of range for an integer operand's dtype.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array subtract(const Array& a, const Array& b);

/** @copydoc subtract(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array subtract(const Array& a, const ArrayLike& b);

/** @copydoc subtract(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array subtract(const ArrayLike& a, const Array& b);

/**
 * @brief Multiplies two arrays element-wise.
 * @details
 * The operands are broadcast against each other and cast to their common promoted dtype
 * (see `add()` for a description of the shared broadcasting and promotion rules).
 * Boolean operands are multiplied as a logical AND.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new Array holding the element-wise product.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::overflow_error if an integer scalar is out of range for an integer operand's dtype.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array multiply(const Array& a, const Array& b);

/** @copydoc multiply(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array multiply(const Array& a, const ArrayLike& b);

/** @copydoc multiply(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array multiply(const ArrayLike& a, const Array& b);

/**
 * @brief Divides two arrays element-wise using true division.
 * @details
 * The operands are broadcast against each other (see `add()` for a description of the
 * shared broadcasting and promotion rules). The result is always floating-point: it is `float32` only
 * when the promoted dtype of the operands is already `float32`, and `float64` otherwise, so boolean
 * and integer operands produce a `float64` result. Division by zero therefore yields infinity or NaN
 * rather than being undefined.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new Array holding the element-wise quotient.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::overflow_error if an integer scalar is beyond `int64` against a boolean operand.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array divide(const Array& a, const Array& b);

/** @copydoc divide(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array divide(const Array& a, const ArrayLike& b);

/** @copydoc divide(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array divide(const ArrayLike& a, const Array& b);

/**
 * @brief Raises each element of the first operand to the power of the second.
 * @details
 * The operands are broadcast against each other (see `add()` for a description of the
 * shared broadcasting and promotion rules). Unlike NumPy, the result is always floating point:
 * boolean and integer operands are promoted to `float64` first, as they are for true division.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Base.
 * @param[in] b Exponent.
 * @return A new Array holding the element-wise power.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::overflow_error if an integer scalar is out of range for an integer operand's dtype.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array power(const Array& a, const Array& b);

/** @copydoc power(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array power(const Array& a, const ArrayLike& b);

/** @copydoc power(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array power(const ArrayLike& a, const Array& b);

/**
 * @brief Negates an array element-wise.
 * @details
 * The result keeps the operand's dtype, shape, and device. Integer negation wraps around on
 * overflow, so negating the minimum value of a signed type reproduces that value and
 * negating an unsigned value wraps modulo the type's range.
 *
 * Negating a boolean array is not supported; use `logicalNot()` instead.
 *
 * @param[in] a Operand.
 * @return A new Array holding the element-wise negation.
 * @throws std::invalid_argument if the operand is boolean.
 */
ISAACSIM_COMMON_ARRAY_API Array negative(const Array& a);

/**
 * @brief Computes the element-wise absolute value.
 * @details
 * The result keeps the operand's dtype, shape, and device. The operation is the identity for
 * unsigned and boolean operands. The absolute value of the minimum value of a
 * signed integer type overflows and reproduces that value.
 *
 * @param[in] a Operand.
 * @return A new Array holding the element-wise absolute value.
 */
ISAACSIM_COMMON_ARRAY_API Array absolute(const Array& a);

/**
 * @brief Computes the element-wise square root.
 * @details
 * The result is always floating point: a boolean or integer operand is promoted to `float64` first,
 * as true division promotes its operands. A negative operand yields a quiet NaN rather than
 * throwing, which is what `std::sqrt()` and NumPy both do.
 *
 * @param[in] a Operand.
 * @return A new Array holding the element-wise square root.
 */
ISAACSIM_COMMON_ARRAY_API Array sqrt(const Array& a);

/**
 * @brief Tests element-wise whether a value is finite, that is neither infinite nor NaN.
 * @details
 * The result is a boolean Array with the operand's shape and device. Boolean and integer elements are
 * always finite. A `float16` operand is tested as well, although `float16` arrays support no arithmetic.
 *
 * @note Named after NumPy's `numpy.isfinite`.
 *
 * @param[in] a Operand.
 * @return A new boolean Array holding the element-wise test.
 */
ISAACSIM_COMMON_ARRAY_API Array isFinite(const Array& a);

/**
 * @brief Tests element-wise whether a value is NaN.
 * @details
 * The result is a boolean Array with the operand's shape and device. Boolean and integer elements are
 * never NaN. A `float16` operand is tested as well, although `float16` arrays support no arithmetic.
 *
 * @note Named after NumPy's `numpy.isnan`.
 *
 * @param[in] a Operand.
 * @return A new boolean Array holding the element-wise test.
 */
ISAACSIM_COMMON_ARRAY_API Array isNan(const Array& a);

/**
 * @brief Tests element-wise whether a value is positive or negative infinity.
 * @details
 * The result is a boolean Array with the operand's shape and device. Boolean and integer elements are
 * never infinite. A `float16` operand is tested as well, although `float16` arrays support no arithmetic.
 *
 * @note Named after NumPy's `numpy.isinf`.
 *
 * @param[in] a Operand.
 * @return A new boolean Array holding the element-wise test.
 */
ISAACSIM_COMMON_ARRAY_API Array isInfinite(const Array& a);

/**
 * @brief Computes the element-wise truth value of `a < b`.
 * @details
 * The operands are broadcast against each other and compared in their common promoted dtype (see
 * `add()` for a description of the shared broadcasting and promotion rules). The result is always
 * a boolean Array with the broadcast shape, on the operands' device. Every comparison with NaN is
 * `false`, except `notEqual()`, which is `true`.
 *
 * Two exceptions to the promotion rules keep the comparison exact. A signed integer and a `uint64`
 * operand, which promote to `float64`, are compared by value without rounding. Operands that promote
 * to `float16` are compared in `float32`, which holds every `float16` value.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted. A `double` scalar therefore compares a `float32` array in
 * `float32`, so `a == 0.1` is `true` where `a` holds `0.1f`; against a `float16` operand a scalar stays
 * `float16`. Unlike arithmetic, an integer scalar outside the range of an integer operand's dtype is
 * still compared by value, so `uint8Array < 300` is `true` everywhere.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array less(const Array& a, const Array& b);

/** @copydoc less(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array less(const Array& a, const ArrayLike& b);

/** @copydoc less(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array less(const ArrayLike& a, const Array& b);

/**
 * @brief Computes the element-wise truth value of `a <= b`.
 * @details
 * The operands are broadcast against each other and compared in their common promoted dtype (see
 * `less()` for a description of the shared comparison rules). The result is always a boolean Array
 * with the broadcast shape, on the operands' device.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array lessEqual(const Array& a, const Array& b);

/** @copydoc lessEqual(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array lessEqual(const Array& a, const ArrayLike& b);

/** @copydoc lessEqual(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array lessEqual(const ArrayLike& a, const Array& b);

/**
 * @brief Computes the element-wise truth value of `a > b`.
 * @details
 * The operands are broadcast against each other and compared in their common promoted dtype (see
 * `less()` for a description of the shared comparison rules). The result is always a boolean Array
 * with the broadcast shape, on the operands' device.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array greater(const Array& a, const Array& b);

/** @copydoc greater(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array greater(const Array& a, const ArrayLike& b);

/** @copydoc greater(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array greater(const ArrayLike& a, const Array& b);

/**
 * @brief Computes the element-wise truth value of `a >= b`.
 * @details
 * The operands are broadcast against each other and compared in their common promoted dtype (see
 * `less()` for a description of the shared comparison rules). The result is always a boolean Array
 * with the broadcast shape, on the operands' device.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array greaterEqual(const Array& a, const Array& b);

/** @copydoc greaterEqual(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array greaterEqual(const Array& a, const ArrayLike& b);

/** @copydoc greaterEqual(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array greaterEqual(const ArrayLike& a, const Array& b);

/**
 * @brief Computes the element-wise truth value of `a == b`.
 * @details
 * The operands are broadcast against each other and compared in their common promoted dtype (see
 * `less()` for a description of the shared comparison rules). The result is always a boolean Array
 * with the broadcast shape, on the operands' device. To test whether two arrays are equal as a whole,
 * reduce the result with `all()`.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array equal(const Array& a, const Array& b);

/** @copydoc equal(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array equal(const Array& a, const ArrayLike& b);

/** @copydoc equal(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array equal(const ArrayLike& a, const Array& b);

/**
 * @brief Computes the element-wise truth value of `a != b`.
 * @details
 * The operands are broadcast against each other and compared in their common promoted dtype (see
 * `less()` for a description of the shared comparison rules). The result is always a boolean Array
 * with the broadcast shape, on the operands' device. A comparison with NaN is `true`.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array notEqual(const Array& a, const Array& b);

/** @copydoc notEqual(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array notEqual(const Array& a, const ArrayLike& b);

/** @copydoc notEqual(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array notEqual(const ArrayLike& a, const Array& b);

/**
 * @brief Computes the element-wise truth value of `NOT x`.
 * @details
 * Accepts operands of any dtype, including `float16`: an element is treated as `true` when it is
 * non-zero (so `NaN` is `true`), and the result is always a boolean Array with the operand's shape and
 * device. Use it to invert a mask without first casting it to `bool`.
 *
 * @param[in] a Operand.
 * @return A new boolean Array holding the element-wise logical negation.
 */
ISAACSIM_COMMON_ARRAY_API Array logicalNot(const Array& a);

/**
 * @brief Computes the element-wise truth value of `a AND b`.
 * @details
 * Accepts operands of any dtype, including `float16`: an element is treated as `true` when it is
 * non-zero (so `NaN` is `true`), as in `logicalNot()`. The operands are broadcast against each other,
 * and the result is always a boolean Array with the broadcast shape, on the operands' device.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise logical conjunction.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array logicalAnd(const Array& a, const Array& b);

/** @copydoc logicalAnd(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array logicalAnd(const Array& a, const ArrayLike& b);

/** @copydoc logicalAnd(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array logicalAnd(const ArrayLike& a, const Array& b);

/**
 * @brief Computes the element-wise truth value of `a OR b`.
 * @details
 * The operands are broadcast against each other and read as truth values (see `logicalAnd()` for a
 * description of the shared rules). The result is always a boolean Array with the broadcast shape, on
 * the operands' device.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise logical disjunction.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array logicalOr(const Array& a, const Array& b);

/** @copydoc logicalOr(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array logicalOr(const Array& a, const ArrayLike& b);

/** @copydoc logicalOr(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array logicalOr(const ArrayLike& a, const Array& b);

/**
 * @brief Computes the element-wise truth value of `a XOR b`.
 * @details
 * The operands are broadcast against each other and read as truth values (see `logicalAnd()` for a
 * description of the shared rules). The result is always a boolean Array with the broadcast shape, on
 * the operands' device.
 *
 * Either operand may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see
 * `add()` for how it is converted.
 *
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise exclusive disjunction.
 * @throws std::invalid_argument if the operands reside on different devices, their shapes are not
 *         broadcast-compatible, or a 2-D value operand has rows of different lengths.
 * @throws std::runtime_error if a value operand is converted for a CUDA device that is not available.
 */
ISAACSIM_COMMON_ARRAY_API Array logicalXor(const Array& a, const Array& b);

/** @copydoc logicalXor(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array logicalXor(const Array& a, const ArrayLike& b);

/** @copydoc logicalXor(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array logicalXor(const ArrayLike& a, const Array& b);

/**
 * @brief Tests whether all array elements, or all along the given axes, evaluate to `true`.
 * @details
 * Accepts operands of any dtype: an element is treated as `true` when it is non-zero (so `NaN` is
 * `true`). By default the whole array is reduced, regardless of its rank, to a 0-D result; read it
 * with `item<bool>()`. Otherwise only the axes listed in @p axis are reduced, as in NumPy, so
 * `all(a, 1)` on a `{N, 3}` array tests each row and returns N booleans. The result is a boolean Array on the
 * operand's device, so a CUDA result stays on the device. An empty reduction yields `true`.
 *
 * @param[in] a        Operand.
 * @param[in] axis     Axes to reduce: one axis such as `1`, a list such as `{0, 2}`, or `std::nullopt`
 *                     (the default) to reduce every axis, as `axis=None` does in NumPy. Negative
 *                     entries count from the last axis. An empty `std::vector<int64_t>` reduces no
 *                     axis, as `axis=()` does. See @ref Axes.
 * @param[in] keepdims If `true`, each reduced axis stays in the result with length 1, so the result
 *                     broadcasts against the operand.
 * @return A new boolean Array holding the reduction, with the reduced axes removed, or kept with length 1
 *         when @p keepdims is set.
 * @throws std::invalid_argument if an entry of @p axis is out of range or repeated, or for a float16
 *         operand; cast it to float32 first.
 */
ISAACSIM_COMMON_ARRAY_API Array all(const Array& a, const Axes& axis = std::nullopt, bool keepdims = false);

/**
 * @brief Tests whether any array element along the given axes evaluates to `true`.
 * @details
 * Accepts operands of any dtype: an element is treated as `true` when it is non-zero (so `NaN` is
 * `true`). @p axis and @p keepdims select the result's axes as in `all()`. The result is a boolean
 * Array on the operand's device. An empty reduction yields `false`.
 *
 * @param[in] a        Operand.
 * @param[in] axis     Axes to reduce: one axis such as `1`, a list such as `{0, 2}`, or `std::nullopt`
 *                     (the default) to reduce every axis, as `axis=None` does in NumPy. Negative
 *                     entries count from the last axis. An empty `std::vector<int64_t>` reduces no
 *                     axis, as `axis=()` does. See @ref Axes.
 * @param[in] keepdims If `true`, each reduced axis stays in the result with length 1, so the result
 *                     broadcasts against the operand.
 * @return A new boolean Array holding the reduction.
 * @throws std::invalid_argument if an entry of @p axis is out of range or repeated, or for a float16
 *         operand; cast it to float32 first.
 */
ISAACSIM_COMMON_ARRAY_API Array any(const Array& a, const Axes& axis = std::nullopt, bool keepdims = false);

/**
 * @brief Sums array elements along the given axes.
 * @details
 * @p axis and @p keepdims select the result's axes as in `all()`. The result stays on the operand's
 * device, so a CUDA result stays on the device. The sum accumulates in a wider dtype than the
 * operand so that narrow integers do not overflow: boolean and signed integer operands accumulate in
 * `int64`, unsigned integer operands in `uint64`, and floating-point operands keep their own dtype.
 * An empty reduction sums to 0.
 *
 * @note The summation order is unspecified and differs between devices: the CPU accumulates
 *       sequentially while the CUDA path folds partial sums in a tree. Integer results are
 *       identical either way, but a floating-point sum may differ in its last bits between the two,
 *       and neither reproduces NumPy's pairwise summation exactly.
 *
 * @param[in] a        Operand.
 * @param[in] axis     Axes to reduce: one axis such as `1`, a list such as `{0, 2}`, or `std::nullopt`
 *                     (the default) to reduce every axis, as `axis=None` does in NumPy. Negative
 *                     entries count from the last axis. An empty `std::vector<int64_t>` reduces no
 *                     axis, as `axis=()` does. See @ref Axes.
 * @param[in] keepdims If `true`, each reduced axis stays in the result with length 1, so the result
 *                     broadcasts against the operand.
 * @return A new Array holding the sums.
 * @throws std::invalid_argument if an entry of @p axis is out of range or repeated, or for a float16
 *         operand; cast it to float32 first.
 */
ISAACSIM_COMMON_ARRAY_API Array sum(const Array& a, const Axes& axis = std::nullopt, bool keepdims = false);

/**
 * @brief Multiplies array elements along the given axes.
 * @details
 * @p axis and @p keepdims select the result's axes as in `all()`. The result stays on the operand's
 * device. The product accumulates in the same widened dtype as `sum()`. An empty reduction has a
 * product of 1.
 *
 * @param[in] a        Operand.
 * @param[in] axis     Axes to reduce: one axis such as `1`, a list such as `{0, 2}`, or `std::nullopt`
 *                     (the default) to reduce every axis, as `axis=None` does in NumPy. Negative
 *                     entries count from the last axis. An empty `std::vector<int64_t>` reduces no
 *                     axis, as `axis=()` does. See @ref Axes.
 * @param[in] keepdims If `true`, each reduced axis stays in the result with length 1, so the result
 *                     broadcasts against the operand.
 * @return A new Array holding the products.
 * @throws std::invalid_argument if an entry of @p axis is out of range or repeated, or for a float16
 *         operand; cast it to float32 first.
 */
ISAACSIM_COMMON_ARRAY_API Array prod(const Array& a, const Axes& axis = std::nullopt, bool keepdims = false);

// Not named `min`: <windows.h> defines `min` and `max` as function-like macros, and the preprocessor
// runs before name lookup, so `array::min(a)` would fail to compile wherever <windows.h> is included
// without NOMINMAX.
/**
 * @brief Returns the smallest array element along the given axes.
 * @details
 * @p axis and @p keepdims select the result's axes as in `all()`. The result keeps the operand's
 * dtype and device, so a CUDA result stays on the device. `NaN` propagates: a floating-point
 * reduction that reads one yields `NaN`.
 *
 * @note Named after NumPy's `numpy.amin` alias.
 *
 * @param[in] a        Operand.
 * @param[in] axis     Axes to reduce: one axis such as `1`, a list such as `{0, 2}`, or `std::nullopt`
 *                     (the default) to reduce every axis, as `axis=None` does in NumPy. Negative
 *                     entries count from the last axis. An empty `std::vector<int64_t>` reduces no
 *                     axis, as `axis=()` does. See @ref Axes.
 * @param[in] keepdims If `true`, each reduced axis stays in the result with length 1, so the result
 *                     broadcasts against the operand.
 * @return A new Array holding the smallest elements.
 * @throws std::invalid_argument if a reduced axis has length 0, since an empty reduction has no
 *         minimum; if an entry of @p axis is out of range or repeated; or for a float16 operand.
 */
ISAACSIM_COMMON_ARRAY_API Array amin(const Array& a, const Axes& axis = std::nullopt, bool keepdims = false);

/**
 * @brief Returns the largest array element along the given axes.
 * @details
 * @p axis and @p keepdims select the result's axes as in `all()`. The result keeps the operand's
 * dtype and device, so a CUDA result stays on the device. `NaN` propagates: a floating-point
 * reduction that reads one yields `NaN`.
 *
 * @note Named after NumPy's `numpy.amax` alias.
 *
 * @param[in] a        Operand.
 * @param[in] axis     Axes to reduce: one axis such as `1`, a list such as `{0, 2}`, or `std::nullopt`
 *                     (the default) to reduce every axis, as `axis=None` does in NumPy. Negative
 *                     entries count from the last axis. An empty `std::vector<int64_t>` reduces no
 *                     axis, as `axis=()` does. See @ref Axes.
 * @param[in] keepdims If `true`, each reduced axis stays in the result with length 1, so the result
 *                     broadcasts against the operand.
 * @return A new Array holding the largest elements.
 * @throws std::invalid_argument if a reduced axis has length 0, since an empty reduction has no
 *         maximum; if an entry of @p axis is out of range or repeated; or for a float16 operand.
 */
ISAACSIM_COMMON_ARRAY_API Array amax(const Array& a, const Axes& axis = std::nullopt, bool keepdims = false);

/**
 * @brief Averages array elements along the given axes.
 * @details
 * @p axis and @p keepdims select the result's axes as in `all()`. The result stays on the operand's
 * device. The mean is computed in floating point, as in NumPy: a `float32` or `float64` operand
 * keeps its dtype, and any other operand is computed and returned as `float64`. It accumulates in
 * that dtype, so a long `float32` reduction is subject to the same rounding as `sum()`. An empty
 * reduction yields `NaN`.
 *
 * @param[in] a        Operand.
 * @param[in] axis     Axes to reduce: one axis such as `1`, a list such as `{0, 2}`, or `std::nullopt`
 *                     (the default) to reduce every axis, as `axis=None` does in NumPy. Negative
 *                     entries count from the last axis. An empty `std::vector<int64_t>` reduces no
 *                     axis, as `axis=()` does. See @ref Axes.
 * @param[in] keepdims If `true`, each reduced axis stays in the result with length 1, so the result
 *                     broadcasts against the operand.
 * @return A new floating-point Array holding the means.
 * @throws std::invalid_argument if an entry of @p axis is out of range or repeated, or for a float16
 *         operand; cast it to float32 first.
 */
ISAACSIM_COMMON_ARRAY_API Array mean(const Array& a, const Axes& axis = std::nullopt, bool keepdims = false);

/**
 * @brief Computes the Euclidean (L2) norm of array elements along the given axes.
 * @details
 * Returns the square root of the sum of squared elements, so `norm(v, -1)` on a `{N, 3}` array
 * gives the length of each of its N vectors. @p axis and @p keepdims select the result's axes as in
 * `all()`. The dtype follows `mean()`: `float32` and `float64` operands keep their dtype, and any
 * other operand computes in `float64`. The squares are not rescaled, so elements beyond the square
 * root of the dtype's maximum overflow to infinity, as in NumPy. An empty reduction yields 0.
 *
 * @note After `numpy.linalg.norm` with its default `ord`. Unlike NumPy, any number of axes may be
 *       reduced; NumPy rejects more than two.
 *
 * @param[in] a        Operand.
 * @param[in] axis     Axes to reduce: one axis such as `1`, a list such as `{0, 2}`, or `std::nullopt`
 *                     (the default) to reduce every axis, as `axis=None` does in NumPy. Negative
 *                     entries count from the last axis. An empty `std::vector<int64_t>` reduces no
 *                     axis, as `axis=()` does. See @ref Axes.
 * @param[in] keepdims If `true`, each reduced axis stays in the result with length 1, so the result
 *                     broadcasts against the operand.
 * @return A new floating-point Array holding the norms.
 * @throws std::invalid_argument if an entry of @p axis is out of range or repeated, or for a float16
 *         operand; cast it to float32 first.
 */
ISAACSIM_COMMON_ARRAY_API Array norm(const Array& a, const Axes& axis = std::nullopt, bool keepdims = false);

/**
 * @brief Permutes an array's axes.
 * @details
 * Axis `i` of the result is axis `axes[i]` of the operand, so the result has shape
 * `{a.shape()[axes[0]], a.shape()[axes[1]], ...}`. @p axes must be a permutation of
 * `[0, a.ndim())`; negative entries count from the last axis, as elsewhere in this library. Omitting
 * @p axes reverses the axis order, so a 0-D or 1-D operand comes back unchanged. The result keeps
 * the operand's dtype and device.
 *
 * No data is copied: the result is a zero-copy view that permutes @p a's shape and strides over the
 * same buffer, so writes through either array are visible through the other. Call
 * @ref isaacsim::common::array::Array::copy() on the result for an independent, compacted array.
 *
 * @param[in] a    Operand.
 * @param[in] axes Permutation of the operand's axes, one entry per dimension, such as `{1, 0}`, or
 *                 `std::nullopt` (the default) to reverse the axis order. See @ref Axes.
 * @return A strided Array view of @p a with permuted axes.
 * @throws std::invalid_argument if @p axes does not hold exactly one entry per dimension of @p a,
 *         if any entry is out of range, or if any axis is repeated.
 */
ISAACSIM_COMMON_ARRAY_API Array transpose(const Array& a, const Axes& axes = std::nullopt);

/**
 * @brief Gathers elements along a single axis by index.
 * @details
 * Selects the positions listed in @p indices along @p axis, so the result has the operand's shape
 * with that axis resized to `indices.size()`. When @p axis is omitted the operand is flattened
 * first and the result is 1-D. Negative entries in @p indices count from the end of the axis, and a
 * negative @p axis counts from the last axis. Indices may repeat, which duplicates elements, and
 * may be empty, which produces a zero-sized axis. A 0-D operand is treated as 1-D of size 1 whether
 * or not an axis is given. The result keeps the operand's dtype and device, and holds a copy rather
 * than a view of the elements.
 *
 * @param[in] a       Operand.
 * @param[in] indices Positions to gather along @p axis.
 * @param[in] axis    Axis to gather along, or `std::nullopt` to gather from the flattened operand.
 * @return A new Array holding the gathered elements.
 * @throws std::invalid_argument if @p axis is out of range for the operand.
 * @throws std::out_of_range if any entry of @p indices is out of range for that axis.
 */
ISAACSIM_COMMON_ARRAY_API Array take(const Array& a,
                                     const std::vector<int64_t>& indices,
                                     const std::optional<int64_t>& axis = std::nullopt);

/**
 * @brief Joins arrays end to end along an existing axis.
 * @details
 * The operands must have the same number of dimensions and agree in length on every axis except
 * @p axis; the result's @p axis is the sum of theirs. A negative @p axis counts from the last axis.
 * With @p axis `std::nullopt`, every operand is flattened first and the result is 1-D. The result
 * takes the promoted dtype of all operands, as `numpy.concatenate()` does, and resides on their
 * common device. It is a newly allocated array, even for a single operand.
 *
 * @param[in] arrays Operands, in order; at least one.
 * @param[in] axis   Axis to join along, or `std::nullopt` to join the flattened operands. Defaults to 0.
 * @return A new Array holding the operands' elements one after another along @p axis.
 * @throws std::invalid_argument if @p arrays is empty, if the operands reside on different devices,
 *         if an operand is 0-D and @p axis has a value, if the operands' dimension counts differ, if
 *         @p axis is out of range, or if the operands' lengths differ on an axis other than @p axis.
 */
ISAACSIM_COMMON_ARRAY_API Array concatenate(const std::vector<Array>& arrays, const std::optional<int64_t>& axis = 0);

/**
 * @brief Joins same-shaped arrays along a new axis.
 * @details
 * The result has one more dimension than the operands, inserted at position @p axis, and its length
 * there is `arrays.size()`: `stack({a, b}, 0).at(1)` holds the elements of `b`. @p axis may range over
 * `[-(ndim + 1), ndim]`, where `ndim` is the operands' dimension count; a negative value counts from
 * the end of the result's axes. The result takes the promoted dtype of all operands, resides on their
 * common device, and is a newly allocated array.
 *
 * @param[in] arrays Operands, in order; at least one, all of the same shape.
 * @param[in] axis   Position of the new axis in the result. Defaults to 0.
 * @return A new Array holding the operands stacked along the new axis.
 * @throws std::invalid_argument if @p arrays is empty, if the operands reside on different devices or
 *         differ in shape, or if @p axis is out of range.
 */
ISAACSIM_COMMON_ARRAY_API Array stack(const std::vector<Array>& arrays, int64_t axis = 0);

/**
 * @brief Splits an array into equal parts along an axis.
 * @details
 * Divides @p axis into @p sections parts of `a.shape()[axis] / sections` positions each, as
 * `numpy.split()` does with an integer. The parts are views sharing @p a's buffer and inheriting its
 * @ref isaacsim::common::array::Array::isWriteable(), so writes through a part are visible through
 * @p a. A negative @p axis counts from the last axis.
 *
 * @param[in] a        Operand; at least 1-D.
 * @param[in] sections Number of parts; must divide the length of @p axis.
 * @param[in] axis     Axis to split along. Defaults to 0.
 * @return @p sections views of @p a, in order.
 * @throws std::invalid_argument if @p sections is not positive or does not divide the length of
 *         @p axis, or if @p axis is out of range.
 */
ISAACSIM_COMMON_ARRAY_API std::vector<Array> split(const Array& a, int64_t sections, int64_t axis = 0);

/**
 * @brief Splits an array along an axis at the given positions.
 * @details
 * The parts are `[0, indices[0])`, `[indices[0], indices[1])`, ..., `[indices.back(), end)` along
 * @p axis, so `indices.size() + 1` parts come back, as `numpy.split()` does with a list. Each
 * boundary follows Python slice rules: a negative position counts from the end of the axis, a
 * position past the end stops there, and a part whose end precedes its start is empty. The parts
 * are views sharing @p a's buffer and inheriting its
 * @ref isaacsim::common::array::Array::isWriteable(). A negative @p axis counts from the last axis.
 *
 * @param[in] a       Operand; at least 1-D.
 * @param[in] indices Positions along @p axis at which a new part starts.
 * @param[in] axis    Axis to split along. Defaults to 0.
 * @return `indices.size() + 1` views of @p a, in order.
 * @throws std::invalid_argument if @p axis is out of range.
 */
ISAACSIM_COMMON_ARRAY_API std::vector<Array> split(const Array& a, const std::vector<int64_t>& indices, int64_t axis = 0);

/**
 * @brief Splits an array along an axis at the positions of a braced list.
 * @details
 * Takes `split(a, {2})` as the single split position 2, as `numpy.split(a, [2])` does, instead of as
 * two equal sections. See the `std::vector` overload.
 *
 * @param[in] a       Operand; at least 1-D.
 * @param[in] indices Positions along @p axis at which a new part starts.
 * @param[in] axis    Axis to split along. Defaults to 0.
 * @return `indices.size() + 1` views of @p a, in order.
 * @throws std::invalid_argument if @p axis is out of range.
 */
inline std::vector<Array> split(const Array& a, std::initializer_list<int64_t> indices, int64_t axis = 0)
{
    return split(a, std::vector<int64_t>(indices), axis);
}

/**
 * @brief Operator form of `add()`.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new Array holding the element-wise sum.
 */
ISAACSIM_COMMON_ARRAY_API Array operator+(const Array& a, const Array& b);

/** @copydoc operator+(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator+(const Array& a, const ArrayLike& b);

/** @copydoc operator+(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator+(const ArrayLike& a, const Array& b);

/**
 * @brief Operator form of `subtract()`.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new Array holding the element-wise difference.
 */
ISAACSIM_COMMON_ARRAY_API Array operator-(const Array& a, const Array& b);

/** @copydoc operator-(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator-(const Array& a, const ArrayLike& b);

/** @copydoc operator-(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator-(const ArrayLike& a, const Array& b);

/**
 * @brief Operator form of `multiply()`.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new Array holding the element-wise product.
 */
ISAACSIM_COMMON_ARRAY_API Array operator*(const Array& a, const Array& b);

/** @copydoc operator*(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator*(const Array& a, const ArrayLike& b);

/** @copydoc operator*(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator*(const ArrayLike& a, const Array& b);

/**
 * @brief Operator form of `divide()`.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new Array holding the element-wise quotient.
 */
ISAACSIM_COMMON_ARRAY_API Array operator/(const Array& a, const Array& b);

/** @copydoc operator/(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator/(const Array& a, const ArrayLike& b);

/** @copydoc operator/(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator/(const ArrayLike& a, const Array& b);

/**
 * @brief Operator form of `less()`.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 */
ISAACSIM_COMMON_ARRAY_API Array operator<(const Array& a, const Array& b);

/** @copydoc operator<(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator<(const Array& a, const ArrayLike& b);

/** @copydoc operator<(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator<(const ArrayLike& a, const Array& b);

/**
 * @brief Operator form of `lessEqual()`.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 */
ISAACSIM_COMMON_ARRAY_API Array operator<=(const Array& a, const Array& b);

/** @copydoc operator<=(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator<=(const Array& a, const ArrayLike& b);

/** @copydoc operator<=(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator<=(const ArrayLike& a, const Array& b);

/**
 * @brief Operator form of `greater()`.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 */
ISAACSIM_COMMON_ARRAY_API Array operator>(const Array& a, const Array& b);

/** @copydoc operator>(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator>(const Array& a, const ArrayLike& b);

/** @copydoc operator>(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator>(const ArrayLike& a, const Array& b);

/**
 * @brief Operator form of `greaterEqual()`.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 */
ISAACSIM_COMMON_ARRAY_API Array operator>=(const Array& a, const Array& b);

/** @copydoc operator>=(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator>=(const Array& a, const ArrayLike& b);

/** @copydoc operator>=(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator>=(const ArrayLike& a, const Array& b);

/**
 * @brief Operator form of `equal()`.
 * @details As in NumPy, the result is an element-wise boolean Array rather than a single `bool`. Reduce it
 *          with `all()` to test whether two arrays are equal as a whole.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 */
ISAACSIM_COMMON_ARRAY_API Array operator==(const Array& a, const Array& b);

/** @copydoc operator==(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator==(const Array& a, const ArrayLike& b);

/** @copydoc operator==(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator==(const ArrayLike& a, const Array& b);

/**
 * @brief Operator form of `notEqual()`.
 * @details As in NumPy, the result is an element-wise boolean Array rather than a single `bool`. Reduce it
 *          with `any()` to test whether two arrays differ anywhere.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise comparison.
 */
ISAACSIM_COMMON_ARRAY_API Array operator!=(const Array& a, const Array& b);

/** @copydoc operator!=(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator!=(const Array& a, const ArrayLike& b);

/** @copydoc operator!=(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator!=(const ArrayLike& a, const Array& b);

/**
 * @brief Operator form of `logicalAnd()`.
 * @details Unlike the built-in operator, both operands are always evaluated: there is no short-circuit.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise logical conjunction.
 */
ISAACSIM_COMMON_ARRAY_API Array operator&&(const Array& a, const Array& b);

/** @copydoc operator&&(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator&&(const Array& a, const ArrayLike& b);

/** @copydoc operator&&(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator&&(const ArrayLike& a, const Array& b);

/**
 * @brief Operator form of `logicalOr()`.
 * @details Unlike the built-in operator, both operands are always evaluated: there is no short-circuit.
 * @param[in] a Left-hand operand.
 * @param[in] b Right-hand operand.
 * @return A new boolean Array holding the element-wise logical disjunction.
 */
ISAACSIM_COMMON_ARRAY_API Array operator||(const Array& a, const Array& b);

/** @copydoc operator||(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator||(const Array& a, const ArrayLike& b);

/** @copydoc operator||(const Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array operator||(const ArrayLike& a, const Array& b);

/**
 * @brief Adds @p b to @p a in place.
 * @details
 * Computes `add(a, b)` and writes the result into the buffer @p a already refers to, so every array sharing that
 * buffer sees the change: a copy-constructed handle, or a view returned by @ref Array::at() without an advanced
 * index. Write `a = a + b` instead to bind @p a to a new buffer and leave the others untouched. Every element of
 * @p b is read before it is overwritten, so @p b may overlap @p a, as `a += transpose(a)` does. When the result keeps
 * @p a's dtype, it is written straight into @p a's buffer, also through a strided view, with no temporary array.
 *
 * The result must keep @p a's shape and fit its dtype, as in NumPy:
 * - @p b broadcasts to @p a, but may not enlarge it, so a `{3}` array cannot take a `{2, 1}` operand.
 * - The result's dtype is cast to @p a's dtype under NumPy's `same_kind` rule: a cast may narrow within a kind,
 *   or move up the order `bool`, unsigned integer, signed integer, floating point, but never down it. An `int32`
 *   array therefore accepts an `int64` operand but not `0.5`, and a `uint8` array accepts `1` but not an `int8`
 *   array, whose promoted `int16` result is signed.
 *
 * Every check runs before anything is written, so @p a is left unchanged when one of them throws.
 *
 * As with assignment, only a named array can be updated: `a.at(0) += b` does not compile. Bind the view to a name
 * first, or call @ref Array::set().
 *
 * @p b may instead be a scalar, or a `std::vector` or `std::array` nested up to four levels deep; see `add()` for
 * how it is converted.
 *
 * @param[in,out] a Array to update. Its shape, dtype, and device are unchanged.
 * @param[in] b Right-hand operand.
 * @return @p a.
 * @throws std::runtime_error if @p a is not @ref Array::isWriteable(), which is checked before anything is computed,
 *         or if @p b is a value converted for a CUDA device that is not available.
 * @throws std::invalid_argument if `add()` throws it, if the result's shape differs from @p a's, or
 *         if the result's dtype cannot be cast to @p a's under the `same_kind` rule.
 * @throws std::overflow_error if @p b is an integer scalar out of the range `add()` accepts.
 * @throws isaacsim::common::exceptions::CudaRuntimeError if a CUDA operation of the computation or the write fails.
 *         This is the only failure that can leave @p a partially updated.
 */
ISAACSIM_COMMON_ARRAY_API Array& operator+=(Array& a, const Array& b);

/** @copydoc operator+=(Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array& operator+=(Array& a, const ArrayLike& b);

/** @brief Deleted: only a named array can be updated in place, on every compiler. */
Array& operator+=(Array&& a, const Array& b) = delete;

/** @copydoc operator+=(Array&&, const Array&) */
Array& operator+=(Array&& a, const ArrayLike& b) = delete;

/**
 * @brief Subtracts @p b from @p a in place.
 * @details Computes `subtract(a, b)` and writes the result into @p a, under the rules of `operator+=()`.
 * @param[in,out] a Array to update. Its shape, dtype, and device are unchanged.
 * @param[in] b Right-hand operand.
 * @return @p a.
 * @throws std::runtime_error if @p a is not @ref Array::isWriteable(), which is checked before anything is computed,
 *         or if @p b is a value converted for a CUDA device that is not available.
 * @throws std::invalid_argument if `subtract()` throws it, if the result's shape differs from @p a's, or
 *         if the result's dtype cannot be cast to @p a's under the `same_kind` rule.
 * @throws std::overflow_error if @p b is an integer scalar out of the range `subtract()` accepts.
 * @throws isaacsim::common::exceptions::CudaRuntimeError if a CUDA operation of the computation or the write fails.
 *         This is the only failure that can leave @p a partially updated.
 */
ISAACSIM_COMMON_ARRAY_API Array& operator-=(Array& a, const Array& b);

/** @copydoc operator-=(Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array& operator-=(Array& a, const ArrayLike& b);

/** @brief Deleted: only a named array can be updated in place, on every compiler. */
Array& operator-=(Array&& a, const Array& b) = delete;

/** @copydoc operator-=(Array&&, const Array&) */
Array& operator-=(Array&& a, const ArrayLike& b) = delete;

/**
 * @brief Multiplies @p a by @p b in place.
 * @details Computes `multiply(a, b)` and writes the result into @p a, under the rules of `operator+=()`.
 * @param[in,out] a Array to update. Its shape, dtype, and device are unchanged.
 * @param[in] b Right-hand operand.
 * @return @p a.
 * @throws std::runtime_error if @p a is not @ref Array::isWriteable(), which is checked before anything is computed,
 *         or if @p b is a value converted for a CUDA device that is not available.
 * @throws std::invalid_argument if `multiply()` throws it, if the result's shape differs from @p a's, or
 *         if the result's dtype cannot be cast to @p a's under the `same_kind` rule.
 * @throws std::overflow_error if @p b is an integer scalar out of the range `multiply()` accepts.
 * @throws isaacsim::common::exceptions::CudaRuntimeError if a CUDA operation of the computation or the write fails.
 *         This is the only failure that can leave @p a partially updated.
 */
ISAACSIM_COMMON_ARRAY_API Array& operator*=(Array& a, const Array& b);

/** @copydoc operator*=(Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array& operator*=(Array& a, const ArrayLike& b);

/** @brief Deleted: only a named array can be updated in place, on every compiler. */
Array& operator*=(Array&& a, const Array& b) = delete;

/** @copydoc operator*=(Array&&, const Array&) */
Array& operator*=(Array&& a, const ArrayLike& b) = delete;

/**
 * @brief Divides @p a by @p b in place.
 * @details Computes `divide(a, b)` and writes the result into @p a, under the rules of `operator+=()`. True
 *          division always produces a floating-point result, so only a floating-point @p a can be divided in
 *          place, as in NumPy.
 * @param[in,out] a Array to update. Its shape, dtype, and device are unchanged.
 * @param[in] b Right-hand operand.
 * @return @p a.
 * @throws std::runtime_error if @p a is not @ref Array::isWriteable(), which is checked before anything is computed,
 *         or if @p b is a value converted for a CUDA device that is not available.
 * @throws std::invalid_argument if `divide()` throws it, if the result's shape differs from @p a's, or if @p a is
 *         a boolean or integer array.
 * @throws std::overflow_error if @p b is an integer scalar beyond `int64` against a boolean @p a.
 * @throws isaacsim::common::exceptions::CudaRuntimeError if a CUDA operation of the computation or the write fails.
 *         This is the only failure that can leave @p a partially updated.
 */
ISAACSIM_COMMON_ARRAY_API Array& operator/=(Array& a, const Array& b);

/** @copydoc operator/=(Array&, const Array&) */
ISAACSIM_COMMON_ARRAY_API Array& operator/=(Array& a, const ArrayLike& b);

/** @brief Deleted: only a named array can be updated in place, on every compiler. */
Array& operator/=(Array&& a, const Array& b) = delete;

/** @copydoc operator/=(Array&&, const Array&) */
Array& operator/=(Array&& a, const ArrayLike& b) = delete;

/**
 * @brief Operator form of `negative()`.
 * @param[in] a Operand.
 * @return A new Array holding the element-wise negation.
 */
ISAACSIM_COMMON_ARRAY_API Array operator-(const Array& a);

/**
 * @brief Operator form of `logicalNot()`.
 * @param[in] a Operand.
 * @return A new boolean Array holding the element-wise logical negation.
 */
ISAACSIM_COMMON_ARRAY_API Array operator!(const Array& a);

} // namespace array
} // namespace common
} // namespace isaacsim
