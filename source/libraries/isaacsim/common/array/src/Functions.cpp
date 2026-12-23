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

#include "isaacsim/common/array/Functions.hpp"

#include "details/ArrayUtils.hpp"
#include "details/CudaKernel.hpp"

#include <isaacsim/common/array/ArrayLike.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/ManagedAccess.hpp>
#include <isaacsim/common/cuda/CudaRuntime.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cuda.h>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace array
{

namespace
{

// Materializes a new array by gathering slices of `source` along a single axis. Views `source` as
// the three-dimensional shape (outer, axisSize, inner) and the destination as
// (outer, indices.size(), inner), so that destination[o][j][i] == source[o][indices[j]][i] -- the
// layout-independent form of NumPy's take() along one axis. Because `inner` elements are
// contiguous in both operands, the copy proceeds in `inner`-sized blocks rather than element by
// element. `indices` must already be resolved to the range [0, axisSize).
Array gatherAxis(const Array& source,
                 const std::vector<int64_t>& indices,
                 size_t outer,
                 size_t axisSize,
                 size_t inner,
                 const Shape& destinationShape)
{
    const size_t elementSize = source.dtype().size();
    const size_t indexCount = indices.size();
    const size_t totalElements = destinationShape.size();
    const Device device = source.device();

    Array result = empty(destinationShape, source.dtype(), device);
    if (totalElements == 0)
    {
        return result;
    }

    // CUDA
    if (device.isCuda())
    {
        DeviceGuard deviceGuard(device);
        const std::uintptr_t stream = details::operationStream(device);
        ArrayReadAccess sourceAccess = acquireRead(source, stream);
        ArrayWriteAccess resultAccess = acquireWrite(result, stream);
        details::CudaKernel::getInstance().take(sourceAccess.data(), resultAccess.data(), indices, axisSize, inner,
                                                elementSize, totalElements, reinterpret_cast<CUstream>(stream));
        return result;
    }
    // CPU
    else
    {
        ArrayReadAccess sourceAccess = acquireRead(source);
        ArrayWriteAccess resultAccess = acquireWrite(result);
        const std::byte* sourceData = static_cast<const std::byte*>(sourceAccess.data());
        std::byte* destinationData = static_cast<std::byte*>(resultAccess.data());
        const size_t blockSize = inner * elementSize;

        for (size_t outerIndex = 0; outerIndex < outer; ++outerIndex)
        {
            for (size_t position = 0; position < indexCount; ++position)
            {
                const size_t sourceOffset = (outerIndex * axisSize + static_cast<size_t>(indices[position])) * inner;
                const size_t destinationOffset = (outerIndex * indexCount + position) * inner;
                std::memcpy(destinationData + destinationOffset * elementSize, sourceData + sourceOffset * elementSize,
                            blockSize);
            }
        }
        return result;
    }
}

// NumPy's axis normalization: a negative axis counts from the last one, and the result is always a
// valid index into an array of `ndim` dimensions.
int64_t resolveAxis(int64_t axis, size_t ndim, std::string_view callerName)
{
    const int64_t resolved = axis < 0 ? axis + static_cast<int64_t>(ndim) : axis;
    if (resolved < 0 || resolved >= static_cast<int64_t>(ndim))
    {
        throw std::invalid_argument(std::string(callerName) + "(): axis " + std::to_string(axis) +
                                    " is out of range for an array of " + std::to_string(ndim) + " dimensions");
    }
    return resolved;
}

// NumPy's broadcasting of two shapes against each other.
Shape broadcastShapes(const Shape& a, const Shape& b, std::string_view callerName)
{
    const size_t ndim = std::max(a.ndim(), b.ndim());
    std::vector<int64_t> result(ndim, 1);
    for (size_t i = 0; i < ndim; ++i)
    {
        const int64_t axis = -1 - static_cast<int64_t>(i);
        const int64_t dimensionA = i < a.ndim() ? a[axis] : 1;
        const int64_t dimensionB = i < b.ndim() ? b[axis] : 1;
        if (dimensionA != dimensionB && dimensionA != 1 && dimensionB != 1)
        {
            throw std::invalid_argument(std::string(callerName) + "(): cannot broadcast arrays of shapes " +
                                        a.toString() + " and " + b.toString());
        }
        result[ndim - 1 - i] = dimensionA == 1 ? dimensionB : dimensionA;
    }
    return Shape(result);
}

template <typename T, typename Result, typename Operation>
void applyElementWise(const T* source, Result* destination, size_t count, Operation operation)
{
    for (size_t i = 0; i < count; ++i)
    {
        destination[i] = operation(source[i]);
    }
}

// Element strides of the two operands and the destination of an element-wise operation over one shape.
// A stride of 0 replicates an axis of an operand, which is how a broadcast operand is read in place.
struct ElementWiseLayout
{
    std::vector<int64_t> shape;
    std::vector<int64_t> first;
    std::vector<int64_t> second;
    std::vector<int64_t> destination;
};

// Merges the axes of an element-wise layout that every operand and the destination traverse as one. An axis of
// length 1 is dropped, and an axis whose stride is the next axis's stride times that axis's length, in all three
// layouts, folds into the next axis. A dense operation then has a single axis of unit strides, and a broadcast one
// keeps only the axes where an operand replicates, so the loops and kernels index as few axes as possible.
ElementWiseLayout mergeAxes(const ElementWiseLayout& layout)
{
    ElementWiseLayout merged;
    for (size_t axis = 0; axis < layout.shape.size(); ++axis)
    {
        const int64_t size = layout.shape[axis];
        if (size == 1)
        {
            continue;
        }
        if (!merged.shape.empty())
        {
            const size_t outer = merged.shape.size() - 1;
            if (merged.first[outer] == layout.first[axis] * size && merged.second[outer] == layout.second[axis] * size &&
                merged.destination[outer] == layout.destination[axis] * size)
            {
                merged.shape[outer] *= size;
                merged.first[outer] = layout.first[axis];
                merged.second[outer] = layout.second[axis];
                merged.destination[outer] = layout.destination[axis];
                continue;
            }
        }
        merged.shape.push_back(size);
        merged.first.push_back(layout.first[axis]);
        merged.second.push_back(layout.second[axis]);
        merged.destination.push_back(layout.destination[axis]);
    }
    return merged;
}

// Whether a merged layout reads and writes every element in order: no axes, or one axis of unit strides.
bool isDense(const ElementWiseLayout& layout)
{
    return layout.shape.empty() ||
           (layout.shape.size() == 1 && layout.first[0] == 1 && layout.second[0] == 1 && layout.destination[0] == 1);
}

// Applies `operation` to every element pair of two operands laid out by `layout`, which holds at least one
// element. The innermost axis runs as a plain loop over its strides, so a dense or replicated inner axis still
// vectorizes; the outer axes advance the three offsets incrementally rather than recomputing them.
template <typename T, typename Result, typename Operation>
void applyStrided(const T* source1, const T* source2, Result* destination, const ElementWiseLayout& layout, Operation operation)
{
    const size_t ndim = layout.shape.size();
    if (ndim == 0)
    {
        *destination = operation(*source1, *source2);
        return;
    }
    const size_t last = ndim - 1;
    const int64_t inner = layout.shape[last];
    const int64_t innerFirst = layout.first[last];
    const int64_t innerSecond = layout.second[last];
    const int64_t innerDestination = layout.destination[last];
    // A dense inner axis, such as each row of `{N, 3} + {3}`, takes plain indexing, which lets the loop vectorize.
    const bool unitInner = innerFirst == 1 && innerSecond == 1 && innerDestination == 1;
    std::vector<int64_t> index(last, 0);
    int64_t first = 0;
    int64_t second = 0;
    int64_t target = 0;
    for (bool done = false; !done;)
    {
        if (unitInner)
        {
            for (int64_t i = 0; i < inner; ++i)
            {
                destination[target + i] = operation(source1[first + i], source2[second + i]);
            }
        }
        else
        {
            for (int64_t i = 0; i < inner; ++i)
            {
                destination[target + i * innerDestination] =
                    operation(source1[first + i * innerFirst], source2[second + i * innerSecond]);
            }
        }
        done = true;
        for (size_t axis = last; axis-- > 0;)
        {
            if (++index[axis] < layout.shape[axis])
            {
                first += layout.first[axis];
                second += layout.second[axis];
                target += layout.destination[axis];
                done = false;
                break;
            }
            index[axis] = 0;
            first -= layout.first[axis] * (layout.shape[axis] - 1);
            second -= layout.second[axis] * (layout.shape[axis] - 1);
            target -= layout.destination[axis] * (layout.shape[axis] - 1);
        }
    }
}

// Applies `operation` to every element pair, through `layout` when it is given, and otherwise over `count`
// dense elements.
template <typename T, typename Result, typename Operation>
void applyElementWise(const T* source1,
                      const T* source2,
                      Result* destination,
                      size_t count,
                      const ElementWiseLayout* layout,
                      Operation operation)
{
    if (layout)
    {
        applyStrided(source1, source2, destination, *layout, operation);
        return;
    }
    for (size_t i = 0; i < count; ++i)
    {
        destination[i] = operation(source1[i], source2[i]);
    }
}

// Applies `operation` to each element of the source. The operation is resolved once, outside the loop, so each arm
// compiles down to a tight, vectorizable loop.
template <typename T>
void applyUnaryOp(const T* source, T* destination, size_t count, details::UnaryOp operation)
{
    // Negation of a boolean is rejected by the caller; absolute value of a boolean is the identity.
    if constexpr (std::is_same_v<T, bool>)
    {
        static_cast<void>(operation);
        applyElementWise(source, destination, count, [](bool value) { return value; });
    }
    else
    {
        switch (operation)
        {
        case details::UnaryOp::eNegative:
            // Unsigned negation is written as `0 - value` so that it wraps modulo the type's range
            // without tripping compiler warnings about applying unary minus to an unsigned type.
            return applyElementWise(source, destination, count, [](T value) { return static_cast<T>(T{} - value); });
        case details::UnaryOp::eAbsolute:
            if constexpr (std::is_unsigned_v<T>)
            {
                return applyElementWise(source, destination, count, [](T value) { return value; });
            }
            else if constexpr (std::is_floating_point_v<T>)
            {
                // std::fabs() rather than a comparison, so that the absolute value of -0.0 is +0.0.
                return applyElementWise(
                    source, destination, count, [](T value) { return static_cast<T>(std::fabs(value)); });
            }
            else
            {
                return applyElementWise(
                    source, destination, count, [](T value) { return static_cast<T>(value < T{} ? -value : value); });
            }
        case details::UnaryOp::eSqrt:
            if constexpr (std::is_floating_point_v<T>)
            {
                return applyElementWise(
                    source, destination, count, [](T value) { return static_cast<T>(std::sqrt(value)); });
            }
            else
            {
                // The caller promotes a boolean or integer operand to float64 before dispatching,
                // so this is unreachable; throwing beats leaving the result uninitialized.
                throw std::logic_error("applyUnaryOp(): square root of a non-floating-point operand");
            }
        }
        throw std::logic_error("applyUnaryOp(): unknown operation");
    }
}

// Applies `operation` to each element of the source, producing a boolean. Boolean and integer values are
// always finite, never NaN, and never infinite, as in NumPy.
template <typename T>
void applyUnaryPredicateOp(const T* source, bool* destination, size_t count, details::UnaryPredicateOp operation)
{
    switch (operation)
    {
    case details::UnaryPredicateOp::eLogicalNot:
        return applyElementWise(source, destination, count, [](T value) { return !static_cast<bool>(value); });
    case details::UnaryPredicateOp::eIsFinite:
        return applyElementWise(source, destination, count,
                                [](T value)
                                {
                                    if constexpr (std::is_floating_point_v<T>)
                                    {
                                        return static_cast<bool>(std::isfinite(value));
                                    }
                                    return true;
                                });
    case details::UnaryPredicateOp::eIsNan:
        return applyElementWise(source, destination, count,
                                [](T value)
                                {
                                    if constexpr (std::is_floating_point_v<T>)
                                    {
                                        return static_cast<bool>(std::isnan(value));
                                    }
                                    return false;
                                });
    case details::UnaryPredicateOp::eIsInfinite:
        return applyElementWise(source, destination, count,
                                [](T value)
                                {
                                    if constexpr (std::is_floating_point_v<T>)
                                    {
                                        return static_cast<bool>(std::isinf(value));
                                    }
                                    return false;
                                });
    }
    throw std::logic_error("applyUnaryPredicateOp(): unknown operation");
}

// Calls `apply` with the element function of `operation`, which produces a boolean. Every comparison against NaN
// is false except `!=`, as in IEEE 754 and NumPy. The logical operations receive boolean operands, but the cast
// keeps them valid for every instantiation. The operation is resolved once, outside the loop that `apply` runs.
template <typename T, typename Apply>
void selectBinaryPredicateOp(details::BinaryPredicateOp operation, const Apply& apply)
{
    switch (operation)
    {
    case details::BinaryPredicateOp::eLess:
        return apply([](T a, T b) { return a < b; });
    case details::BinaryPredicateOp::eLessEqual:
        return apply([](T a, T b) { return a <= b; });
    case details::BinaryPredicateOp::eGreater:
        return apply([](T a, T b) { return a > b; });
    case details::BinaryPredicateOp::eGreaterEqual:
        return apply([](T a, T b) { return a >= b; });
    case details::BinaryPredicateOp::eEqual:
        return apply([](T a, T b) { return a == b; });
    case details::BinaryPredicateOp::eNotEqual:
        return apply([](T a, T b) { return a != b; });
    case details::BinaryPredicateOp::eLogicalAnd:
        return apply([](T a, T b) { return static_cast<bool>(a) && static_cast<bool>(b); });
    case details::BinaryPredicateOp::eLogicalOr:
        return apply([](T a, T b) { return static_cast<bool>(a) || static_cast<bool>(b); });
    case details::BinaryPredicateOp::eLogicalXor:
        return apply([](T a, T b) { return static_cast<bool>(a) != static_cast<bool>(b); });
    }
    throw std::logic_error("selectBinaryPredicateOp(): unknown operation");
}

// Calls `apply` with the element function of `operation`. The operation is resolved once, outside the loop that
// `apply` runs, so each arm compiles down to a tight, vectorizable loop.
template <typename T, typename Apply>
void selectBinaryOp(details::BinaryOp operation, const Apply& apply)
{
    // Boolean addition is a logical OR and boolean multiplication a logical AND.
    // Booleans never reach the other two operations: subtraction is rejected and division promotes
    // to a floating-point dtype.
    if constexpr (std::is_same_v<T, bool>)
    {
        switch (operation)
        {
        case details::BinaryOp::eAdd:
            return apply([](bool a, bool b) { return a || b; });
        case details::BinaryOp::eMultiply:
            return apply([](bool a, bool b) { return a && b; });
        default:
            throw std::logic_error("selectBinaryOp(): unsupported boolean operation");
        }
    }
    else
    {
        switch (operation)
        {
        case details::BinaryOp::eAdd:
            return apply([](T a, T b) { return static_cast<T>(a + b); });
        case details::BinaryOp::eSubtract:
            return apply([](T a, T b) { return static_cast<T>(a - b); });
        case details::BinaryOp::eMultiply:
            return apply([](T a, T b) { return static_cast<T>(a * b); });
        case details::BinaryOp::ePower:
            if constexpr (std::is_floating_point_v<T>)
            {
                return apply([](T base, T exponent) { return static_cast<T>(std::pow(base, exponent)); });
            }
            else
            {
                // The caller promotes boolean and integer operands to float64 before dispatching.
                break;
            }
        case details::BinaryOp::eDivide:
            return apply([](T a, T b) { return static_cast<T>(a / b); });
        }
        throw std::logic_error("selectBinaryOp(): unknown operation");
    }
}

// Arithmetic is not defined on float16, so reject an operation that would compute in it before choosing a device
// path; the CUDA kernels must not be asked to dispatch it.
void rejectFloat16(Dtype dtype, std::string_view callerName)
{
    if (dtype == Dtype::Float16())
    {
        throw std::invalid_argument(std::string(callerName) +
                                    "(): float16 arrays support storage and casts only; cast to float32 first");
    }
}

Array applyUnaryOp(const Array& a, details::UnaryOp operation, std::string_view callerName)
{
    rejectFloat16(a.dtype(), callerName);
    // Negation of a boolean is not supported.
    if (operation == details::UnaryOp::eNegative && a.dtype() == Dtype::Bool())
    {
        throw std::invalid_argument(std::string(callerName) +
                                    "(): boolean negative is not supported; use logicalNot() instead");
    }
    // The operations keep the operand's dtype, except that a square root is computed in floating point
    // whatever it was given, as true division is.
    Dtype dtype = a.dtype();
    if (operation == details::UnaryOp::eSqrt && !dtype.isFloating())
    {
        dtype = Dtype::Float64();
    }
    const Device device = a.device();
    const Shape& shape = a.shape();
    const size_t count = shape.size();
    // Only a square root needs its operand converted; toDtype() to the dtype an operand already has
    // is free, so the others are unaffected. Every operand is also made contiguous, since a
    // non-contiguous view (a broadcast or transpose) cannot be read element-by-element through a raw
    // pointer; toDtype() already returns a contiguous buffer, so the extra call is a free no-op there.
    const Array source = operation == details::UnaryOp::eSqrt ? a.toDtype(dtype).contiguous() : a.contiguous();
    Array result = empty(shape, dtype, device);

    // CUDA
    if (device.isCuda())
    {
        DeviceGuard deviceGuard(device);
        const std::uintptr_t stream = details::operationStream(device);
        ArrayReadAccess sourceAccess = acquireRead(source, stream);
        ArrayWriteAccess resultAccess = acquireWrite(result, stream);
        details::CudaKernel::getInstance().unaryOp(sourceAccess.data(), resultAccess.data(), count,
                                                   source.dtype().kind(), operation, reinterpret_cast<CUstream>(stream));
        return result;
    }
    // CPU
    else
    {
        ArrayReadAccess sourceAccess = acquireRead(source);
        ArrayWriteAccess resultAccess = acquireWrite(result);
        Dtype::dispatchByKind(source.dtype().kind(),
                              [&](auto sample)
                              {
                                  using T = decltype(sample);
                                  applyUnaryOp(static_cast<const T*>(sourceAccess.data()),
                                               static_cast<T*>(resultAccess.data()), count, operation);
                              });
        return result;
    }
}

Array applyUnaryPredicateOp(const Array& a, details::UnaryPredicateOp operation)
{
    // float16 widens to float32 exactly, including infinities and NaN, so a float16 operand is tested in
    // float32 rather than rejected. Every operand is made contiguous, as in applyUnaryOp().
    const Array source = (a.dtype() == Dtype::Float16() ? a.toDtype(Dtype::Float32()) : a).contiguous();
    const Device device = source.device();
    const size_t count = source.size();
    Array result = empty(source.shape(), Dtype::Bool(), device);

    // CUDA
    if (device.isCuda())
    {
        DeviceGuard deviceGuard(device);
        const std::uintptr_t stream = details::operationStream(device);
        ArrayReadAccess sourceAccess = acquireRead(source, stream);
        ArrayWriteAccess resultAccess = acquireWrite(result, stream);
        details::CudaKernel::getInstance().unaryPredicateOp(sourceAccess.data(), resultAccess.data(), count,
                                                            source.dtype().kind(), operation,
                                                            reinterpret_cast<CUstream>(stream));
        return result;
    }
    // CPU
    else
    {
        ArrayReadAccess sourceAccess = acquireRead(source);
        ArrayWriteAccess resultAccess = acquireWrite(result);
        Dtype::dispatchByKind(source.dtype().kind(),
                              [&](auto sample)
                              {
                                  using T = decltype(sample);
                                  applyUnaryPredicateOp(static_cast<const T*>(sourceAccess.data()),
                                                        static_cast<bool*>(resultAccess.data()), count, operation);
                              });
        return result;
    }
}

Dtype reductionDtype(details::ReduceOp operation, Dtype dtype)
{
    switch (operation)
    {
    case details::ReduceOp::eAll:
    case details::ReduceOp::eAny:
        return Dtype::Bool();
    case details::ReduceOp::eMin:
    case details::ReduceOp::eMax:
        return dtype;
    case details::ReduceOp::eSum:
    case details::ReduceOp::eProd:
        if (dtype.isFloating())
        {
            return dtype;
        }
        // Boolean is neither signed nor unsigned here, so it accumulates in int64.
        return dtype.isUnsigned() ? Dtype::UInt64() : Dtype::Int64();
    }
    throw std::logic_error("reductionDtype(): unknown operation");
}

// eAll and eAny: reduces to a boolean for every operand kind. Both algorithms stop at the first
// element that decides the result, and their empty-range answers are the identities NumPy returns
// for an empty array. The CUDA path folds every element instead, so it agrees on the value but not
// on how much it reads.
template <typename T, bool IsAll>
bool allAnyReduce(const T* source, size_t count)
{
    auto isTrue = [](T value) { return static_cast<bool>(value); };
    if constexpr (IsAll)
    {
        return std::all_of(source, source + count, isTrue);
    }
    else
    {
        return std::any_of(source, source + count, isTrue);
    }
}

// eMin and eMax: reduces to an element of T, non-empty since the caller rejects an empty operand
// for the extremum reductions. This is the only pair booleans reach: sum and product promote a
// boolean operand to an integer accumulator.
template <typename T, bool IsMin>
T minMaxReduce(const T* source, size_t count)
{
    if constexpr (std::is_same_v<T, bool>)
    {
        if constexpr (IsMin)
        {
            return std::all_of(source, source + count, [](bool value) { return value; });
        }
        else
        {
            return std::any_of(source, source + count, [](bool value) { return value; });
        }
    }
    else
    {
        // NumPy propagates NaN through the extremum reductions. Every comparison against NaN is
        // false, so min_element()/max_element() would silently skip it: test for it up front.
        if constexpr (std::is_floating_point_v<T>)
        {
            if (std::any_of(source, source + count, [](T value) { return std::isnan(value); }))
            {
                return std::numeric_limits<T>::quiet_NaN();
            }
        }
        if constexpr (IsMin)
        {
            return *std::min_element(source, source + count);
        }
        else
        {
            return *std::max_element(source, source + count);
        }
    }
}

// eSum and eProd: reduces to an element of T, which the caller has already promoted to the
// accumulator kind. Booleans never reach this pair -- sum and product promote a boolean operand to
// an integer accumulator before calling -- so the arithmetic below is guarded out of
// the T=bool instantiation, which would otherwise warn on multiplying two booleans.
template <typename T, bool IsSum>
T sumProdReduce(const T* source, size_t count)
{
    if constexpr (std::is_same_v<T, bool>)
    {
        return T{ !IsSum };
    }
    else if constexpr (IsSum)
    {
        return std::accumulate(
            source, source + count, T{}, [](T total, T value) { return static_cast<T>(total + value); });
    }
    else
    {
        return std::accumulate(
            source, source + count, static_cast<T>(1), [](T total, T value) { return static_cast<T>(total * value); });
    }
}

// How a reduction maps its operand onto rows: the kept axes come first and the reduced axes last, so
// that once the operand is permuted into that order and made contiguous, each result is one
// contiguous row of `rowLength` elements.
struct ReductionLayout
{
    // Operand axes in kept-then-reduced order, each group in ascending order.
    std::vector<int64_t> permutation;
    // Result shape: the kept axes, with a 1 in place of each reduced axis when `keepdims` is set.
    Shape resultShape;
    // Number of operand elements reduced into each result element.
    size_t rowLength = 1;
};

ReductionLayout reductionLayout(const Array& a,
                                const std::optional<std::vector<int64_t>>& axis,
                                bool keepdims,
                                std::string_view callerName)
{
    const size_t ndim = a.ndim();
    std::vector<bool> isReduced(ndim, !axis.has_value());
    if (axis.has_value())
    {
        for (const int64_t requested : *axis)
        {
            const auto resolved = static_cast<size_t>(resolveAxis(requested, ndim, callerName));
            if (isReduced[resolved])
            {
                throw std::invalid_argument(std::string(callerName) + "(): axis " + std::to_string(resolved) +
                                            " appears more than once");
            }
            isReduced[resolved] = true;
        }
    }

    ReductionLayout layout;
    std::vector<int64_t> reducedAxes;
    std::vector<int64_t> resultDimensions;
    for (size_t i = 0; i < ndim; ++i)
    {
        const auto axisIndex = static_cast<int64_t>(i);
        const int64_t dimension = a.shape()[axisIndex];
        if (isReduced[i])
        {
            reducedAxes.push_back(axisIndex);
            layout.rowLength *= static_cast<size_t>(dimension);
            if (keepdims)
            {
                resultDimensions.push_back(1);
            }
        }
        else
        {
            layout.permutation.push_back(axisIndex);
            resultDimensions.push_back(dimension);
        }
    }
    layout.permutation.insert(layout.permutation.end(), reducedAxes.begin(), reducedAxes.end());
    layout.resultShape = Shape(resultDimensions);
    return layout;
}

// The extremum of an empty row is undefined, so a reduction over a zero-sized axis is rejected
// whenever it has no identity, even if there are no rows to fill, as in NumPy.
bool hasIdentity(details::ReduceOp operation)
{
    return operation != details::ReduceOp::eMin && operation != details::ReduceOp::eMax;
}

Array applyReduceOp(const Array& a,
                    const std::optional<std::vector<int64_t>>& axis,
                    bool keepdims,
                    details::ReduceOp operation,
                    std::string_view callerName)
{
    rejectFloat16(a.dtype(), callerName);
    const ReductionLayout layout = reductionLayout(a, axis, keepdims, callerName);
    const size_t rowLength = layout.rowLength;
    if (!hasIdentity(operation) && rowLength == 0)
    {
        throw std::invalid_argument(std::string(callerName) + "(): a reduction over zero elements has no identity");
    }

    const Device device = a.device();
    const Dtype dtype = reductionDtype(operation, a.dtype());
    const bool isBooleanResult = operation == details::ReduceOp::eAll || operation == details::ReduceOp::eAny;
    // all() and any() read the operand in its own dtype and narrow it to a boolean while reducing;
    // every other reduction accumulates in the result dtype, so the operand is cast up front. The
    // permutation is a view, and is only copied when the reduced axes are not already last.
    const Array permuted = transpose(a, layout.permutation);
    const Array source = (isBooleanResult ? permuted : permuted.toDtype(dtype)).contiguous();
    Array result = empty(layout.resultShape, dtype, device);
    const size_t rows = result.size();

    // CUDA
    if (device.isCuda())
    {
        DeviceGuard deviceGuard(device);
        const std::uintptr_t stream = details::operationStream(device);
        ArrayReadAccess sourceAccess = acquireRead(source, stream);
        ArrayWriteAccess resultAccess = acquireWrite(result, stream);
        details::CudaKernel::getInstance().reduceOp(sourceAccess.data(), resultAccess.data(), rows, rowLength,
                                                    source.dtype().kind(), operation, reinterpret_cast<CUstream>(stream));
        return result;
    }
    // CPU
    else
    {
        ArrayReadAccess sourceAccess = acquireRead(source);
        ArrayWriteAccess resultAccess = acquireWrite(result);
        Dtype::dispatchByKind(source.dtype().kind(),
                              [&](auto sample)
                              {
                                  using T = decltype(sample);
                                  const auto* values = static_cast<const T*>(sourceAccess.data());
                                  auto* booleans = static_cast<bool*>(resultAccess.data());
                                  auto* elements = static_cast<T*>(resultAccess.data());
                                  for (size_t row = 0; row < rows; ++row)
                                  {
                                      const T* rowValues = values + row * rowLength;
                                      switch (operation)
                                      {
                                      case details::ReduceOp::eAll:
                                          booleans[row] = allAnyReduce<T, true>(rowValues, rowLength);
                                          break;
                                      case details::ReduceOp::eAny:
                                          booleans[row] = allAnyReduce<T, false>(rowValues, rowLength);
                                          break;
                                      case details::ReduceOp::eMin:
                                          elements[row] = minMaxReduce<T, true>(rowValues, rowLength);
                                          break;
                                      case details::ReduceOp::eMax:
                                          elements[row] = minMaxReduce<T, false>(rowValues, rowLength);
                                          break;
                                      case details::ReduceOp::eSum:
                                          elements[row] = sumProdReduce<T, true>(rowValues, rowLength);
                                          break;
                                      case details::ReduceOp::eProd:
                                          elements[row] = sumProdReduce<T, false>(rowValues, rowLength);
                                          break;
                                      }
                                  }
                              });
        return result;
    }
}

// mean() and norm() compute in floating point: a floating-point operand keeps its dtype, and any
// other casts to float64, as in NumPy.
Dtype floatingResultDtype(Dtype dtype, std::string_view callerName)
{
    rejectFloat16(dtype, callerName);
    return dtype.isFloating() ? dtype : Dtype::Float64();
}

// An operand of a binary operation, cast to the computation dtype and broadcast to `shape` as a view: a replicated
// axis is read through a zero stride rather than copied. Only an operand of another dtype is copied, by the cast.
Array prepareOperand(const Array& operand, Dtype dtype, const Shape& shape)
{
    return (operand.dtype() == dtype ? operand : operand.toDtype(dtype)).broadcastTo(shape);
}

void requireSameDevice(const Array& a, const Array& b, std::string_view callerName)
{
    if (a.device() != b.device())
    {
        throw std::invalid_argument(std::string(callerName) + "(): arrays reside on different devices: " +
                                    a.device().toString() + " and " + b.device().toString());
    }
}

// The CUDA launches of both kinds of binary operation.
void launchCuda(const void* source1,
                const void* source2,
                void* destination,
                const ElementWiseLayout& layout,
                size_t count,
                Dtype::Kind kind,
                details::BinaryOp operation,
                CUstream stream)
{
    details::CudaKernel::getInstance().binaryOp(source1, source2, destination, layout.first, layout.second,
                                                layout.destination, layout.shape, count, kind, operation, stream);
}

void launchCuda(const void* source1,
                const void* source2,
                void* destination,
                const ElementWiseLayout& layout,
                size_t count,
                Dtype::Kind kind,
                details::BinaryPredicateOp operation,
                CUstream stream)
{
    details::CudaKernel::getInstance().binaryPredicateOp(source1, source2, destination, layout.first, layout.second,
                                                         layout.destination, layout.shape, count, kind, operation,
                                                         stream);
}

// The host element functions of both kinds of binary operation, and the element type each writes.
template <typename T, typename Apply>
void selectOperation(details::BinaryOp operation, const Apply& apply)
{
    selectBinaryOp<T>(operation, apply);
}

template <typename T, typename Apply>
void selectOperation(details::BinaryPredicateOp operation, const Apply& apply)
{
    selectBinaryPredicateOp<T>(operation, apply);
}

template <typename T, typename Operation>
using OperationResult = std::conditional_t<std::is_same_v<Operation, details::BinaryOp>, T, bool>;

// Applies a binary operation to `first` and `second`, which hold `dtype` elements and have `destination`'s shape,
// and writes the result into `destination`, which may be a strided view. The layout's axes are merged first, so a
// dense operation reaches the CUDA kernel as one axis and takes the CPU's plain loop.
//
// An operand that shares `destination`'s memory other than element for element is copied first, so that every
// element is read before it is overwritten, as NumPy does. An operand that is `destination`'s own view over the same
// allocation is read through the write access instead of a read access of its own: a storage admits no reader while
// its writer is active.
template <typename Operation>
void runElementWise(Array first, Array second, Array& destination, Dtype dtype, Operation operation)
{
    const size_t count = destination.size();
    if (count == 0)
    {
        return;
    }
    const auto readsDestination = [&destination](Array& operand)
    {
        const bool shared = details::haveSharedStorage(operand, destination);
        if (details::isSameView(operand, destination))
        {
            return shared;
        }
        // The byte ranges also catch borrowed aliases, such as two DLPack imports of overlapping views, whose
        // allocations look unrelated.
        if (shared || details::haveOverlappingBytes(operand, destination))
        {
            operand = operand.copy();
        }
        return false;
    };
    const bool firstIsDestination = readsDestination(first);
    const bool secondIsDestination = readsDestination(second);
    const ElementWiseLayout layout =
        mergeAxes({ destination.shape().shape(), first.strides(), second.strides(), destination.strides() });

    // The operands' read accesses are taken before the destination's write access, in the order Array::set() uses.
    const Device device = destination.device();
    DeviceGuard deviceGuard(device);
    const std::uintptr_t stream = device.isCuda() ? details::operationStream(device) : 0;
    std::optional<ArrayReadAccess> firstAccess;
    std::optional<ArrayReadAccess> secondAccess;
    if (!firstIsDestination)
    {
        firstAccess.emplace(acquireRead(first, stream));
    }
    if (!secondIsDestination)
    {
        secondAccess.emplace(acquireRead(second, stream));
    }
    ArrayWriteAccess destinationAccess = acquireWrite(destination, stream);
    const void* source1 = firstAccess ? firstAccess->data() : destinationAccess.data();
    const void* source2 = secondAccess ? secondAccess->data() : destinationAccess.data();

    // CUDA
    if (device.isCuda())
    {
        launchCuda(source1, source2, destinationAccess.data(), layout, count, dtype.kind(), operation,
                   reinterpret_cast<CUstream>(stream));
        return;
    }
    // CPU
    const bool dense = isDense(layout);
    Dtype::dispatchByKind(dtype.kind(),
                          [&](auto sample)
                          {
                              using T = decltype(sample);
                              using Result = OperationResult<T, Operation>;
                              selectOperation<T>(operation,
                                                 [&](auto element)
                                                 {
                                                     applyElementWise(static_cast<const T*>(source1),
                                                                      static_cast<const T*>(source2),
                                                                      static_cast<Result*>(destinationAccess.data()),
                                                                      count, dense ? nullptr : &layout, element);
                                                 });
                          });
}

// The dtype an arithmetic operation computes in, after rejecting the operand dtypes it does not support.
Dtype arithmeticDtype(const Array& a, const Array& b, details::BinaryOp operation, std::string_view callerName)
{
    Dtype dtype = Dtype::promoteDtypes(a.dtype(), b.dtype());
    // - Boolean subtract is not supported
    if (operation == details::BinaryOp::eSubtract && dtype == Dtype::Bool())
    {
        throw std::invalid_argument(std::string(callerName) + "(): boolean subtract is not supported");
    }
    // - True division and exponentiation: boolean and integer operands are computed in
    //   floating-point.
    if ((operation == details::BinaryOp::eDivide || operation == details::BinaryOp::ePower) && !dtype.isFloating())
    {
        dtype = Dtype::Float64();
    }
    // Operands are cast to the computation dtype, so float16 operands are fine whenever it is wider.
    rejectFloat16(dtype, callerName);
    return dtype;
}

Array applyBinaryOp(const Array& a, const Array& b, details::BinaryOp operation, std::string_view callerName)
{
    requireSameDevice(a, b, callerName);
    const Dtype dtype = arithmeticDtype(a, b, operation, callerName);
    const Shape shape = broadcastShapes(a.shape(), b.shape(), callerName);
    Array result = empty(shape, dtype, a.device());
    runElementWise(prepareOperand(a, dtype, shape), prepareOperand(b, dtype, shape), result, dtype, operation);
    return result;
}

// Every enumerator is listed rather than a default, so that -Wswitch flags an operation added later until it
// is classified.
bool isLogical(details::BinaryPredicateOp operation)
{
    switch (operation)
    {
    case details::BinaryPredicateOp::eLogicalAnd:
    case details::BinaryPredicateOp::eLogicalOr:
    case details::BinaryPredicateOp::eLogicalXor:
        return true;
    case details::BinaryPredicateOp::eLess:
    case details::BinaryPredicateOp::eLessEqual:
    case details::BinaryPredicateOp::eGreater:
    case details::BinaryPredicateOp::eGreaterEqual:
    case details::BinaryPredicateOp::eEqual:
    case details::BinaryPredicateOp::eNotEqual:
        return false;
    }
    throw std::logic_error("isLogical(): unknown operation");
}

Array applyBinaryPredicateOp(const Array& a, const Array& b, details::BinaryPredicateOp operation, std::string_view callerName)
{
    requireSameDevice(a, b, callerName);

    // The logical operations only read each element's truth value, so their operands are cast to boolean,
    // which every dtype supports. The comparisons compute in the promoted dtype, and float16 in float32,
    // which holds every float16 value exactly.
    Dtype dtype = isLogical(operation) ? Dtype::Bool() : Dtype::promoteDtypes(a.dtype(), b.dtype());
    if (dtype == Dtype::Float16())
    {
        dtype = Dtype::Float32();
    }

    const Shape shape = broadcastShapes(a.shape(), b.shape(), callerName);
    Array result = empty(shape, Dtype::Bool(), a.device());
    runElementWise(prepareOperand(a, dtype, shape), prepareOperand(b, dtype, shape), result, dtype, operation);
    return result;
}

// Applies a comparison. A signed integer and a uint64 operand promote to float64, which cannot hold every
// 64-bit integer, so NumPy compares that pair exactly instead: a negative signed value is less than every
// unsigned one, and any other pair of values fits in uint64 and compares exactly there.
Array applyComparison(const Array& a, const Array& b, details::BinaryPredicateOp operation, std::string_view callerName)
{
    if (!a.dtype().isIntegral() || !b.dtype().isIntegral() || !Dtype::promoteDtypes(a.dtype(), b.dtype()).isFloating())
    {
        return applyBinaryPredicateOp(a, b, operation, callerName);
    }
    // The exact path below runs several operations, so reject mismatched devices and shapes before the first.
    // broadcastShapes() is called only for its validation; each operation broadcasts its own operands.
    requireSameDevice(a, b, callerName);
    static_cast<void>(broadcastShapes(a.shape(), b.shape(), callerName));
    // Only a signed integer paired with a uint64 promotes to float64, so the unsigned operand is already uint64.
    const bool isSignedFirst = a.dtype().isSigned();
    const Array& signedOperand = isSignedFirst ? a : b;
    const Array& unsignedOperand = isSignedFirst ? b : a;
    // Negative signed values wrap to large unsigned ones here; the sign mask below overrides their result.
    const Array signedAsUnsigned = signedOperand.toDtype(Dtype::UInt64());
    const Array comparison = isSignedFirst ?
                                 applyBinaryPredicateOp(signedAsUnsigned, unsignedOperand, operation, callerName) :
                                 applyBinaryPredicateOp(unsignedOperand, signedAsUnsigned, operation, callerName);
    // Where the signed value is negative, the operation alone decides the result: the signed operand is the
    // smaller one. If that makes the result true, OR the comparison with `signed < 0`; otherwise AND it with
    // `signed >= 0`. The zero has the signed operand's own dtype, so the test does not widen the operand.
    const bool isTrueWhenNegative =
        operation == details::BinaryPredicateOp::eNotEqual ||
        (isSignedFirst ?
             operation == details::BinaryPredicateOp::eLess || operation == details::BinaryPredicateOp::eLessEqual :
             operation == details::BinaryPredicateOp::eGreater || operation == details::BinaryPredicateOp::eGreaterEqual);
    const Array signMask = applyBinaryPredicateOp(
        signedOperand, Array(int64_t{ 0 }, signedOperand.dtype(), signedOperand.device()),
        isTrueWhenNegative ? details::BinaryPredicateOp::eLess : details::BinaryPredicateOp::eGreaterEqual, callerName);
    return applyBinaryPredicateOp(
        comparison, signMask,
        isTrueWhenNegative ? details::BinaryPredicateOp::eLogicalOr : details::BinaryPredicateOp::eLogicalAnd,
        callerName);
}

// What a value operand is converted for, which decides two cases the weak-scalar rule leaves open.
enum class ScalarUse
{
    // An integer scalar outside the range of an integer operand's dtype raises std::overflow_error, as NumPy raises
    // OverflowError. Against a float16 operand the scalar is float32, since float16 has no arithmetic.
    eArithmetic,

    // As eArithmetic, except that an out-of-range integer scalar keeps its own dtype: true division computes integer
    // operands in float64, so NumPy never raises there.
    eTrueDivision,

    // An out-of-range integer scalar keeps its own dtype, so the comparison still sees its exact value, as NumPy's
    // comparisons do. Against a float16 operand the scalar is float16, which the comparison widens exactly.
    eComparison,
};

// The smallest and largest value of an integer dtype.
std::pair<int64_t, uint64_t> integerRange(Dtype dtype)
{
    switch (dtype.kind())
    {
    case Dtype::Kind::eInt8:
        return { std::numeric_limits<int8_t>::min(), std::numeric_limits<int8_t>::max() };
    case Dtype::Kind::eInt16:
        return { std::numeric_limits<int16_t>::min(), std::numeric_limits<int16_t>::max() };
    case Dtype::Kind::eInt32:
        return { std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max() };
    case Dtype::Kind::eInt64:
        return { std::numeric_limits<int64_t>::min(), std::numeric_limits<int64_t>::max() };
    case Dtype::Kind::eUInt8:
        return { 0, std::numeric_limits<uint8_t>::max() };
    case Dtype::Kind::eUInt16:
        return { 0, std::numeric_limits<uint16_t>::max() };
    case Dtype::Kind::eUInt32:
        return { 0, std::numeric_limits<uint32_t>::max() };
    case Dtype::Kind::eUInt64:
        return { 0, std::numeric_limits<uint64_t>::max() };
    default:
        throw std::logic_error("integerRange(): " + dtype.toString() + " is not an integer dtype");
    }
}

// Whether an integer value fits in an integer dtype.
template <typename T>
bool fitsIn(T value, Dtype dtype)
{
    const auto [minimum, maximum] = integerRange(dtype);
    if constexpr (std::is_signed_v<T>)
    {
        if (value < 0)
        {
            return static_cast<int64_t>(value) >= minimum;
        }
    }
    return static_cast<uint64_t>(value) <= maximum;
}

// Converts the value operand of an element-wise function to an Array on the other operand's device. A vector
// or std::array keeps the dtype of its elements. A scalar is weak, as a Python number is in NumPy 2: an integer
// scalar takes the dtype of an integer or floating-point operand, and a floating-point scalar that of a
// floating-point operand. Against a boolean operand an integer scalar is int64, and against a boolean or integer
// operand a floating-point scalar is float64. A boolean scalar keeps its dtype, which promotion already resolves
// to the other operand's. `use` settles out-of-range integers and float16 operands.
Array valueOperand(const ArrayLike& value, const Array& other, ScalarUse use, std::string_view callerName)
{
    const Device& device = other.device();
    const Dtype otherDtype = other.dtype();
    // The dtype a scalar takes against a floating-point operand.
    const Dtype floatingDtype =
        otherDtype == Dtype::Float16() && use != ScalarUse::eComparison ? Dtype::Float32() : otherDtype;
    const auto outOfRange = [&](auto item)
    {
        return std::overflow_error(std::string(callerName) + "(): integer scalar " + std::to_string(item) +
                                   " is out of range for dtype " + otherDtype.toString());
    };
    return std::visit(
        [&](const auto& item) -> Array
        {
            using T = std::decay_t<decltype(item)>;
            if constexpr (!std::is_arithmetic_v<T> || std::is_same_v<T, bool>)
            {
                return Array(value, std::nullopt, device);
            }
            else if constexpr (std::is_floating_point_v<T>)
            {
                if (!otherDtype.isFloating())
                {
                    return Array(value, Dtype::Float64(), device);
                }
                // Casting a double beyond float32's range is undefined behavior, so give such a value the
                // infinity it rounds to, as NumPy does.
                if (floatingDtype == Dtype::Float32() && std::isfinite(item) &&
                    std::abs(static_cast<double>(item)) > static_cast<double>(std::numeric_limits<float>::max()))
                {
                    return Array(std::copysign(std::numeric_limits<double>::infinity(), static_cast<double>(item)),
                                 floatingDtype, device);
                }
                return Array(value, floatingDtype, device);
            }
            else
            {
                if (otherDtype.isFloating())
                {
                    return Array(value, floatingDtype, device);
                }
                if (otherDtype == Dtype::Bool())
                {
                    // NumPy raises for an integer beyond int64 against a boolean operand, comparisons included.
                    if (!fitsIn(item, Dtype::Int64()))
                    {
                        throw outOfRange(item);
                    }
                    return Array(value, Dtype::Int64(), device);
                }
                if (fitsIn(item, otherDtype))
                {
                    return Array(value, otherDtype, device);
                }
                if (use != ScalarUse::eArithmetic)
                {
                    return Array(value, std::nullopt, device);
                }
                throw outOfRange(item);
            }
        },
        value.value());
}

// Position of a dtype's kind in NumPy's `same_kind` order: bool < unsigned < signed < floating.
int castKindRank(Dtype dtype)
{
    if (dtype.isFloating())
    {
        return 3;
    }
    if (dtype.isIntegral())
    {
        return dtype.isSigned() ? 2 : 1; // signed : unsigned
    }
    return 0; // bool
}

void requireWriteable(const Array& target, std::string_view operatorName)
{
    if (!target.isWriteable())
    {
        throw std::runtime_error(std::string(operatorName) + "(): the array is read-only");
    }
}

// Implements an in-place operator as NumPy does, writing the operation's result into `target`. The operand
// broadcasts to `target` but may not enlarge it, and the result casts to `target`'s dtype under the `same_kind` rule.
// When `target` already has the computation dtype, the result is written straight into it, strided or not; otherwise
// it is computed into a temporary first. Every check runs before anything is written, so `target` is untouched when
// one throws.
Array& updateInPlace(Array& target, const Array& b, details::BinaryOp operation, std::string_view operatorName)
{
    requireWriteable(target, operatorName);
    requireSameDevice(target, b, operatorName);
    const Dtype dtype = arithmeticDtype(target, b, operation, operatorName);
    const Shape resultShape = broadcastShapes(target.shape(), b.shape(), operatorName);
    if (resultShape != target.shape())
    {
        throw std::invalid_argument(std::string(operatorName) + "(): cannot write a result of shape " +
                                    resultShape.toString() + " into an array of shape " + target.shape().toString());
    }
    if (castKindRank(dtype) > castKindRank(target.dtype()))
    {
        throw std::invalid_argument(std::string(operatorName) + "(): cannot cast the result from " + dtype.toString() +
                                    " to " + target.dtype().toString() + " under the same_kind rule");
    }

    const Shape& shape = target.shape();
    if (target.dtype() == dtype)
    {
        runElementWise(prepareOperand(target, dtype, shape), prepareOperand(b, dtype, shape), target, dtype, operation);
        return target;
    }
    Array result = empty(shape, dtype, target.device());
    runElementWise(prepareOperand(target, dtype, shape), prepareOperand(b, dtype, shape), result, dtype, operation);
    target.set(result);
    return target;
}

// The dtype that joining `arrays` produces, as numpy.result_type() gives it. Also checks that there is at least one
// operand and that all reside on one device. Pairwise promotion is not associative -- int16 and uint16 promote to
// int32, which then promotes with float32 to float64 -- so, as NumPy does, the floating-point operands are promoted
// first and each other operand is promoted into that result: {int16, uint16, float32} gives float32 in any order.
Dtype joinedDtype(const std::vector<Array>& arrays, std::string_view callerName)
{
    if (arrays.empty())
    {
        throw std::invalid_argument(std::string(callerName) + "(): needs at least one array");
    }
    std::optional<Dtype> floating;
    for (const Array& array : arrays)
    {
        requireSameDevice(arrays.front(), array, callerName);
        if (array.dtype().isFloating())
        {
            floating = floating.has_value() ? Dtype::promoteDtypes(*floating, array.dtype()) : array.dtype();
        }
    }
    Dtype dtype = floating.value_or(arrays.front().dtype());
    for (const Array& array : arrays)
    {
        dtype = Dtype::promoteDtypes(dtype, array.dtype());
    }
    return dtype;
}

// An index expression that selects every position of the axes before `axis` and `item` on `axis`.
Index indexAlongAxis(int64_t axis, IndexItem item)
{
    std::vector<IndexItem> items(static_cast<size_t>(axis), slice());
    items.push_back(std::move(item));
    return Index(std::move(items));
}

} // namespace

Array empty(const Shape& shape, Dtype dtype, const Device& device)
{
    const size_t byteCount = shape.size() * dtype.size();

    // CUDA
    if (device.isCuda())
    {
        // A zero-element array still allocates one byte: cuMemAlloc() rejects a zero size, which
        // data() would then hand out as if it addressed elements. `new std::byte[0]` already returns
        // a valid distinct pointer, so the CPU branch needs no such guard.
        void* devicePointer = nullptr;
        {
            DeviceGuard deviceGuard(device);
            cuda::CudaRuntime::getInstance().allocate(&devicePointer, std::max<size_t>(byteCount, 1));
        }
        // Runs from a shared_ptr destructor, which is a noexcept context: anything escaping here
        // calls std::terminate. cudaFree() is asked not to throw, and the catch-all covers
        // cuda::CudaRuntime::getInstance() and DeviceGuard's constructor, both of which can fail during
        // process teardown or after a cudaDeviceReset(). Leaking an allocation that is already
        // being torn down beats aborting the process.
        //
        auto deleter = [device](std::byte* pointer) noexcept
        {
            try
            {
                DeviceGuard deleterDeviceGuard(device);
                cuda::CudaRuntime::getInstance().deallocate(pointer, false);
            }
            catch (...)
            {
            }
        };
        return Array::fromBuffer(std::shared_ptr<std::byte[]>(static_cast<std::byte*>(devicePointer), std::move(deleter)),
                                 std::max<size_t>(byteCount, 1), shape, dtype, device);
    }
    // CPU
    else
    {
        // Deliberately not value-initialized: the elements are unspecified, as in numpy.empty().
        return Array::fromBuffer(std::shared_ptr<std::byte[]>(new std::byte[byteCount]), byteCount, shape, dtype, device);
    }
}

Array zeros(const Shape& shape, Dtype dtype, const Device& device)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.zeros");

    Array result = empty(shape, dtype, device);
    const size_t byteCount = result.nbytes();
    if (byteCount == 0)
    {
        return result;
    }

    // A zeroed byte pattern is the representation of 0 for every supported dtype -- false for bool,
    // 0 for the integers, and +0.0 for the IEEE floats -- so a plain memset covers all of them.
    // CUDA
    if (device.isCuda())
    {
        DeviceGuard deviceGuard(device);
        ArrayWriteAccess resultAccess = acquireWrite(result);
        cuda::CudaRuntime::getInstance().fill(resultAccess.data(), 0, byteCount);
    }
    // CPU
    else
    {
        ArrayWriteAccess resultAccess = acquireWrite(result);
        std::memset(resultAccess.data(), 0, byteCount);
    }
    return result;
}

Array ones(const Shape& shape, Dtype dtype, const Device& device)
{
    if (shape.size() == 0)
    {
        return empty(shape, dtype, device);
    }
    // Unlike zeros(), one has no dtype-independent byte pattern (float 1.0f is 0x3F800000), so this
    // casts a scalar to `dtype`, broadcasts it, and materializes writable dense storage.
    return Array(int32_t{ 1 }, dtype, device).broadcastTo(shape, true);
}

Array add(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.add");

    return applyBinaryOp(a, b, details::BinaryOp::eAdd, "add");
}

Array add(const Array& a, const ArrayLike& b)
{
    return add(a, valueOperand(b, a, ScalarUse::eArithmetic, "add"));
}

Array add(const ArrayLike& a, const Array& b)
{
    return add(valueOperand(a, b, ScalarUse::eArithmetic, "add"), b);
}

Array subtract(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.subtract");

    return applyBinaryOp(a, b, details::BinaryOp::eSubtract, "subtract");
}

Array subtract(const Array& a, const ArrayLike& b)
{
    return subtract(a, valueOperand(b, a, ScalarUse::eArithmetic, "subtract"));
}

Array subtract(const ArrayLike& a, const Array& b)
{
    return subtract(valueOperand(a, b, ScalarUse::eArithmetic, "subtract"), b);
}

Array multiply(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.multiply");

    return applyBinaryOp(a, b, details::BinaryOp::eMultiply, "multiply");
}

Array multiply(const Array& a, const ArrayLike& b)
{
    return multiply(a, valueOperand(b, a, ScalarUse::eArithmetic, "multiply"));
}

Array multiply(const ArrayLike& a, const Array& b)
{
    return multiply(valueOperand(a, b, ScalarUse::eArithmetic, "multiply"), b);
}

Array divide(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.divide");

    return applyBinaryOp(a, b, details::BinaryOp::eDivide, "divide");
}

Array divide(const Array& a, const ArrayLike& b)
{
    return divide(a, valueOperand(b, a, ScalarUse::eTrueDivision, "divide"));
}

Array divide(const ArrayLike& a, const Array& b)
{
    return divide(valueOperand(a, b, ScalarUse::eTrueDivision, "divide"), b);
}

Array negative(const Array& a)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.negative");

    return applyUnaryOp(a, details::UnaryOp::eNegative, "negative");
}

Array absolute(const Array& a)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.absolute");

    return applyUnaryOp(a, details::UnaryOp::eAbsolute, "absolute");
}

Array sqrt(const Array& a)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.sqrt");

    return applyUnaryOp(a, details::UnaryOp::eSqrt, "sqrt");
}

Array isFinite(const Array& a)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.isFinite");

    return applyUnaryPredicateOp(a, details::UnaryPredicateOp::eIsFinite);
}

Array isNan(const Array& a)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.isNan");

    return applyUnaryPredicateOp(a, details::UnaryPredicateOp::eIsNan);
}

Array isInfinite(const Array& a)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.isInfinite");

    return applyUnaryPredicateOp(a, details::UnaryPredicateOp::eIsInfinite);
}

Array less(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.less");

    return applyComparison(a, b, details::BinaryPredicateOp::eLess, "less");
}

Array less(const Array& a, const ArrayLike& b)
{
    return less(a, valueOperand(b, a, ScalarUse::eComparison, "less"));
}

Array less(const ArrayLike& a, const Array& b)
{
    return less(valueOperand(a, b, ScalarUse::eComparison, "less"), b);
}

Array lessEqual(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.lessEqual");

    return applyComparison(a, b, details::BinaryPredicateOp::eLessEqual, "lessEqual");
}

Array lessEqual(const Array& a, const ArrayLike& b)
{
    return lessEqual(a, valueOperand(b, a, ScalarUse::eComparison, "lessEqual"));
}

Array lessEqual(const ArrayLike& a, const Array& b)
{
    return lessEqual(valueOperand(a, b, ScalarUse::eComparison, "lessEqual"), b);
}

Array greater(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.greater");

    return applyComparison(a, b, details::BinaryPredicateOp::eGreater, "greater");
}

Array greater(const Array& a, const ArrayLike& b)
{
    return greater(a, valueOperand(b, a, ScalarUse::eComparison, "greater"));
}

Array greater(const ArrayLike& a, const Array& b)
{
    return greater(valueOperand(a, b, ScalarUse::eComparison, "greater"), b);
}

Array greaterEqual(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.greaterEqual");

    return applyComparison(a, b, details::BinaryPredicateOp::eGreaterEqual, "greaterEqual");
}

Array greaterEqual(const Array& a, const ArrayLike& b)
{
    return greaterEqual(a, valueOperand(b, a, ScalarUse::eComparison, "greaterEqual"));
}

Array greaterEqual(const ArrayLike& a, const Array& b)
{
    return greaterEqual(valueOperand(a, b, ScalarUse::eComparison, "greaterEqual"), b);
}

Array equal(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.equal");

    return applyComparison(a, b, details::BinaryPredicateOp::eEqual, "equal");
}

Array equal(const Array& a, const ArrayLike& b)
{
    return equal(a, valueOperand(b, a, ScalarUse::eComparison, "equal"));
}

Array equal(const ArrayLike& a, const Array& b)
{
    return equal(valueOperand(a, b, ScalarUse::eComparison, "equal"), b);
}

Array notEqual(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.notEqual");

    return applyComparison(a, b, details::BinaryPredicateOp::eNotEqual, "notEqual");
}

Array notEqual(const Array& a, const ArrayLike& b)
{
    return notEqual(a, valueOperand(b, a, ScalarUse::eComparison, "notEqual"));
}

Array notEqual(const ArrayLike& a, const Array& b)
{
    return notEqual(valueOperand(a, b, ScalarUse::eComparison, "notEqual"), b);
}

Array logicalNot(const Array& a)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.logicalNot");

    return applyUnaryPredicateOp(a, details::UnaryPredicateOp::eLogicalNot);
}

Array logicalAnd(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.logicalAnd");

    return applyBinaryPredicateOp(a, b, details::BinaryPredicateOp::eLogicalAnd, "logicalAnd");
}

Array logicalAnd(const Array& a, const ArrayLike& b)
{
    return logicalAnd(a, valueOperand(b, a, ScalarUse::eComparison, "logicalAnd"));
}

Array logicalAnd(const ArrayLike& a, const Array& b)
{
    return logicalAnd(valueOperand(a, b, ScalarUse::eComparison, "logicalAnd"), b);
}

Array logicalOr(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.logicalOr");

    return applyBinaryPredicateOp(a, b, details::BinaryPredicateOp::eLogicalOr, "logicalOr");
}

Array logicalOr(const Array& a, const ArrayLike& b)
{
    return logicalOr(a, valueOperand(b, a, ScalarUse::eComparison, "logicalOr"));
}

Array logicalOr(const ArrayLike& a, const Array& b)
{
    return logicalOr(valueOperand(a, b, ScalarUse::eComparison, "logicalOr"), b);
}

Array logicalXor(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.logicalXor");

    return applyBinaryPredicateOp(a, b, details::BinaryPredicateOp::eLogicalXor, "logicalXor");
}

Array logicalXor(const Array& a, const ArrayLike& b)
{
    return logicalXor(a, valueOperand(b, a, ScalarUse::eComparison, "logicalXor"));
}

Array logicalXor(const ArrayLike& a, const Array& b)
{
    return logicalXor(valueOperand(a, b, ScalarUse::eComparison, "logicalXor"), b);
}

Array power(const Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.power");

    return applyBinaryOp(a, b, details::BinaryOp::ePower, "power");
}

Array power(const Array& a, const ArrayLike& b)
{
    return power(a, valueOperand(b, a, ScalarUse::eArithmetic, "power"));
}

Array power(const ArrayLike& a, const Array& b)
{
    return power(valueOperand(a, b, ScalarUse::eArithmetic, "power"), b);
}

Array all(const Array& a, const Axes& axis, bool keepdims)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.all");

    return applyReduceOp(a, axis.values(), keepdims, details::ReduceOp::eAll, "all");
}

Array any(const Array& a, const Axes& axis, bool keepdims)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.any");

    return applyReduceOp(a, axis.values(), keepdims, details::ReduceOp::eAny, "any");
}

Array sum(const Array& a, const Axes& axis, bool keepdims)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.sum");

    return applyReduceOp(a, axis.values(), keepdims, details::ReduceOp::eSum, "sum");
}

Array prod(const Array& a, const Axes& axis, bool keepdims)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.prod");

    return applyReduceOp(a, axis.values(), keepdims, details::ReduceOp::eProd, "prod");
}

Array amin(const Array& a, const Axes& axis, bool keepdims)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.amin");

    return applyReduceOp(a, axis.values(), keepdims, details::ReduceOp::eMin, "amin");
}

Array amax(const Array& a, const Axes& axis, bool keepdims)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.amax");

    return applyReduceOp(a, axis.values(), keepdims, details::ReduceOp::eMax, "amax");
}

Array mean(const Array& a, const Axes& axis, bool keepdims)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.mean");

    const Dtype dtype = floatingResultDtype(a.dtype(), "mean");
    const size_t count = reductionLayout(a, axis.values(), keepdims, "mean").rowLength;
    // An empty row divides 0 by 0, so its mean is NaN, as in NumPy.
    return applyReduceOp(a.toDtype(dtype), axis.values(), keepdims, details::ReduceOp::eSum, "mean") /
           static_cast<double>(count);
}

Array norm(const Array& a, const Axes& axis, bool keepdims)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.norm");

    const Array values = a.toDtype(floatingResultDtype(a.dtype(), "norm"));
    return sqrt(applyReduceOp(values * values, axis.values(), keepdims, details::ReduceOp::eSum, "norm"));
}

Array operator+(const Array& a, const Array& b)
{
    return add(a, b);
}

Array operator+(const Array& a, const ArrayLike& b)
{
    return add(a, b);
}

Array operator+(const ArrayLike& a, const Array& b)
{
    return add(a, b);
}

Array operator-(const Array& a, const Array& b)
{
    return subtract(a, b);
}

Array operator-(const Array& a, const ArrayLike& b)
{
    return subtract(a, b);
}

Array operator-(const ArrayLike& a, const Array& b)
{
    return subtract(a, b);
}

Array operator*(const Array& a, const Array& b)
{
    return multiply(a, b);
}

Array operator*(const Array& a, const ArrayLike& b)
{
    return multiply(a, b);
}

Array operator*(const ArrayLike& a, const Array& b)
{
    return multiply(a, b);
}

Array operator/(const Array& a, const Array& b)
{
    return divide(a, b);
}

Array operator/(const Array& a, const ArrayLike& b)
{
    return divide(a, b);
}

Array operator/(const ArrayLike& a, const Array& b)
{
    return divide(a, b);
}

Array operator<(const Array& a, const Array& b)
{
    return less(a, b);
}

Array operator<(const Array& a, const ArrayLike& b)
{
    return less(a, b);
}

Array operator<(const ArrayLike& a, const Array& b)
{
    return less(a, b);
}

Array operator<=(const Array& a, const Array& b)
{
    return lessEqual(a, b);
}

Array operator<=(const Array& a, const ArrayLike& b)
{
    return lessEqual(a, b);
}

Array operator<=(const ArrayLike& a, const Array& b)
{
    return lessEqual(a, b);
}

Array operator>(const Array& a, const Array& b)
{
    return greater(a, b);
}

Array operator>(const Array& a, const ArrayLike& b)
{
    return greater(a, b);
}

Array operator>(const ArrayLike& a, const Array& b)
{
    return greater(a, b);
}

Array operator>=(const Array& a, const Array& b)
{
    return greaterEqual(a, b);
}

Array operator>=(const Array& a, const ArrayLike& b)
{
    return greaterEqual(a, b);
}

Array operator>=(const ArrayLike& a, const Array& b)
{
    return greaterEqual(a, b);
}

Array operator==(const Array& a, const Array& b)
{
    return equal(a, b);
}

Array operator==(const Array& a, const ArrayLike& b)
{
    return equal(a, b);
}

Array operator==(const ArrayLike& a, const Array& b)
{
    return equal(a, b);
}

Array operator!=(const Array& a, const Array& b)
{
    return notEqual(a, b);
}

Array operator!=(const Array& a, const ArrayLike& b)
{
    return notEqual(a, b);
}

Array operator!=(const ArrayLike& a, const Array& b)
{
    return notEqual(a, b);
}

Array operator&&(const Array& a, const Array& b)
{
    return logicalAnd(a, b);
}

Array operator&&(const Array& a, const ArrayLike& b)
{
    return logicalAnd(a, b);
}

Array operator&&(const ArrayLike& a, const Array& b)
{
    return logicalAnd(a, b);
}

Array operator||(const Array& a, const Array& b)
{
    return logicalOr(a, b);
}

Array operator||(const Array& a, const ArrayLike& b)
{
    return logicalOr(a, b);
}

Array operator||(const ArrayLike& a, const Array& b)
{
    return logicalOr(a, b);
}

Array& operator+=(Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.operator+=");

    return updateInPlace(a, b, details::BinaryOp::eAdd, "operator+=");
}

Array& operator+=(Array& a, const ArrayLike& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.operator+=");

    // Checked before the value is converted, which may raise std::overflow_error or upload to a device.
    requireWriteable(a, "operator+=");
    return updateInPlace(
        a, valueOperand(b, a, ScalarUse::eArithmetic, "operator+="), details::BinaryOp::eAdd, "operator+=");
}

Array& operator-=(Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.operator-=");

    return updateInPlace(a, b, details::BinaryOp::eSubtract, "operator-=");
}

Array& operator-=(Array& a, const ArrayLike& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.operator-=");

    // Checked before the value is converted, which may raise std::overflow_error or upload to a device.
    requireWriteable(a, "operator-=");
    return updateInPlace(
        a, valueOperand(b, a, ScalarUse::eArithmetic, "operator-="), details::BinaryOp::eSubtract, "operator-=");
}

Array& operator*=(Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.operator*=");

    return updateInPlace(a, b, details::BinaryOp::eMultiply, "operator*=");
}

Array& operator*=(Array& a, const ArrayLike& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.operator*=");

    // Checked before the value is converted, which may raise std::overflow_error or upload to a device.
    requireWriteable(a, "operator*=");
    return updateInPlace(
        a, valueOperand(b, a, ScalarUse::eArithmetic, "operator*="), details::BinaryOp::eMultiply, "operator*=");
}

Array& operator/=(Array& a, const Array& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.operator/=");

    return updateInPlace(a, b, details::BinaryOp::eDivide, "operator/=");
}

Array& operator/=(Array& a, const ArrayLike& b)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.operator/=");

    // Checked before the value is converted, which may raise std::overflow_error or upload to a device.
    requireWriteable(a, "operator/=");
    return updateInPlace(
        a, valueOperand(b, a, ScalarUse::eTrueDivision, "operator/="), details::BinaryOp::eDivide, "operator/=");
}

Array transpose(const Array& a, const Axes& axes)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.transpose");

    const size_t ndim = a.ndim();

    const std::optional<std::vector<int64_t>>& permutation = axes.values();
    std::vector<int64_t> reversedAxes;
    if (!permutation.has_value())
    {
        reversedAxes.resize(ndim);
        std::iota(reversedAxes.rbegin(), reversedAxes.rend(), int64_t{ 0 });
    }

    const std::vector<int64_t>& requestedAxes = permutation.has_value() ? *permutation : reversedAxes;
    if (requestedAxes.size() != ndim)
    {
        throw std::invalid_argument("transpose(): expected one axis per dimension, got " +
                                    std::to_string(requestedAxes.size()) + " for an array of shape " +
                                    a.shape().toString());
    }

    std::vector<int64_t> resolvedAxes(ndim);
    std::vector<bool> visited(ndim, false);
    for (size_t i = 0; i < ndim; ++i)
    {
        const int64_t axis = resolveAxis(requestedAxes[i], ndim, "transpose");
        if (visited[static_cast<size_t>(axis)])
        {
            throw std::invalid_argument("transpose(): axis " + std::to_string(axis) + " appears more than once");
        }
        visited[static_cast<size_t>(axis)] = true;
        resolvedAxes[i] = axis;
    }

    std::vector<int64_t> destinationStrides(ndim);
    std::vector<int64_t> destinationShape(ndim);
    for (size_t i = 0; i < ndim; ++i)
    {
        destinationStrides[i] = a.strides()[static_cast<size_t>(resolvedAxes[i])];
        destinationShape[i] = a.shape()[resolvedAxes[i]];
    }
    // Shares the operand's buffer, offset, and writeability; only the shape and strides differ.
    return a._viewWithLayout(Shape(destinationShape), std::move(destinationStrides));
}

Array take(const Array& a, const std::vector<int64_t>& indices, const std::optional<int64_t>& axis)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.take");

    // NumPy's default axis=None gathers from the flattened operand and yields a 1-D result. A 0-D
    // operand is also flattened even when an axis is given, because NumPy treats it as 1-D of size
    // 1 there rather than rejecting it: np.take(np.array(1.0), [0], axis=0) is array([1.0]), and
    // its axis=1 error reports "an array of dimension 1".
    const bool gathersAlongAxis = axis.has_value() && a.ndim() > 0;
    const Array source = (gathersAlongAxis ? a : a.flatten()).contiguous();
    const int64_t resolvedAxis = resolveAxis(axis.value_or(0), source.ndim(), "take");
    const size_t ndim = source.ndim();
    const int64_t axisSize = source.shape()[resolvedAxis];

    std::vector<int64_t> resolvedIndices(indices.size());
    for (size_t i = 0; i < indices.size(); ++i)
    {
        const int64_t index = indices[i] < 0 ? indices[i] + axisSize : indices[i];
        if (index < 0 || index >= axisSize)
        {
            // NumPy separates the two failures the same way: an out-of-range axis is an AxisError,
            // which is a ValueError, while an out-of-range index is an IndexError. Array::at()
            // already reports an out-of-range index as std::out_of_range.
            throw std::out_of_range("take(): index " + std::to_string(indices[i]) + " is out of range for axis " +
                                    std::to_string(resolvedAxis) + " of size " + std::to_string(axisSize));
        }
        resolvedIndices[i] = index;
    }

    // Collapse the operand to (outer, axisSize, inner): every axis other than the indexed one only
    // contributes to the size of a contiguous block that moves as a unit.
    size_t outer = 1;
    size_t inner = 1;
    for (size_t i = 0; i < ndim; ++i)
    {
        const int64_t dimension = source.shape()[static_cast<int64_t>(i)];
        if (static_cast<int64_t>(i) < resolvedAxis)
        {
            outer *= static_cast<size_t>(dimension);
        }
        else if (static_cast<int64_t>(i) > resolvedAxis)
        {
            inner *= static_cast<size_t>(dimension);
        }
    }

    std::vector<int64_t> destinationShape = source.shape().shape();
    destinationShape[static_cast<size_t>(resolvedAxis)] = static_cast<int64_t>(resolvedIndices.size());
    return gatherAxis(source, resolvedIndices, outer, static_cast<size_t>(axisSize), inner, Shape(destinationShape));
}

Array concatenate(const std::vector<Array>& arrays, const std::optional<int64_t>& axis)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.concatenate");

    const Dtype dtype = joinedDtype(arrays, "concatenate");
    if (!axis.has_value())
    {
        // NumPy's axis=None joins the flattened operands.
        std::vector<Array> flattened;
        flattened.reserve(arrays.size());
        for (const Array& array : arrays)
        {
            flattened.push_back(array.flatten());
        }
        return concatenate(flattened, 0);
    }

    const Array& first = arrays.front();
    const size_t ndim = first.ndim();
    if (ndim == 0)
    {
        throw std::invalid_argument("concatenate(): 0-D arrays cannot be concatenated");
    }
    const int64_t resolvedAxis = resolveAxis(*axis, ndim, "concatenate");

    std::vector<int64_t> resultShape = first.shape().shape();
    resultShape[static_cast<size_t>(resolvedAxis)] = 0;
    for (size_t i = 0; i < arrays.size(); ++i)
    {
        const Shape& shape = arrays[i].shape();
        if (shape.ndim() != ndim)
        {
            throw std::invalid_argument("concatenate(): array 0 has " + std::to_string(ndim) + " dimensions but array " +
                                        std::to_string(i) + " has " + std::to_string(shape.ndim()));
        }
        for (size_t dimension = 0; dimension < ndim; ++dimension)
        {
            if (static_cast<int64_t>(dimension) != resolvedAxis &&
                shape[static_cast<int64_t>(dimension)] != resultShape[dimension])
            {
                throw std::invalid_argument("concatenate(): array 0 has shape " + first.shape().toString() +
                                            " but array " + std::to_string(i) + " has shape " + shape.toString() +
                                            "; only axis " + std::to_string(resolvedAxis) + " may differ");
            }
        }
        resultShape[static_cast<size_t>(resolvedAxis)] += shape[resolvedAxis];
    }

    Array result = empty(Shape(resultShape), dtype, first.device());
    int64_t start = 0;
    for (const Array& array : arrays)
    {
        const int64_t length = array.shape()[resolvedAxis];
        if (array.size() > 0)
        {
            result.set(indexAlongAxis(resolvedAxis, slice(start, start + length)), array);
        }
        start += length;
    }
    return result;
}

Array stack(const std::vector<Array>& arrays, int64_t axis)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.common.array");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Functions.stack");

    const Dtype dtype = joinedDtype(arrays, "stack");
    const Shape& shape = arrays.front().shape();
    for (size_t i = 1; i < arrays.size(); ++i)
    {
        if (arrays[i].shape() != shape)
        {
            throw std::invalid_argument("stack(): array 0 has shape " + shape.toString() + " but array " +
                                        std::to_string(i) + " has shape " + arrays[i].shape().toString() +
                                        "; all arrays must have the same shape");
        }
    }
    const int64_t resolvedAxis = resolveAxis(axis, shape.ndim() + 1, "stack");

    std::vector<int64_t> resultShape = shape.shape();
    resultShape.insert(resultShape.begin() + resolvedAxis, static_cast<int64_t>(arrays.size()));
    Array result = empty(Shape(resultShape), dtype, arrays.front().device());
    if (shape.size() > 0)
    {
        for (size_t i = 0; i < arrays.size(); ++i)
        {
            result.set(indexAlongAxis(resolvedAxis, static_cast<int64_t>(i)), arrays[i]);
        }
    }
    return result;
}

std::vector<Array> split(const Array& a, int64_t sections, int64_t axis)
{
    if (sections <= 0)
    {
        throw std::invalid_argument("split(): the number of sections must be positive, got " + std::to_string(sections));
    }
    const int64_t resolvedAxis = resolveAxis(axis, a.ndim(), "split");
    const int64_t length = a.shape()[resolvedAxis];
    if (length % sections != 0)
    {
        throw std::invalid_argument("split(): axis " + std::to_string(resolvedAxis) + " of length " +
                                    std::to_string(length) + " does not divide into " + std::to_string(sections) +
                                    " equal sections");
    }

    const int64_t step = length / sections;
    std::vector<int64_t> indices(static_cast<size_t>(sections - 1));
    for (size_t i = 0; i < indices.size(); ++i)
    {
        indices[i] = static_cast<int64_t>(i + 1) * step;
    }
    return split(a, indices, resolvedAxis);
}

std::vector<Array> split(const Array& a, const std::vector<int64_t>& indices, int64_t axis)
{
    const int64_t resolvedAxis = resolveAxis(axis, a.ndim(), "split");

    // Each part is the Python slice between two consecutive boundaries, as numpy.split() takes it,
    // so negative, out-of-range, and decreasing boundaries need no handling here.
    std::vector<Array> parts;
    parts.reserve(indices.size() + 1);
    int64_t start = 0;
    for (const int64_t index : indices)
    {
        parts.push_back(a.at(indexAlongAxis(resolvedAxis, slice(start, index))));
        start = index;
    }
    parts.push_back(a.at(indexAlongAxis(resolvedAxis, slice(start, std::nullopt))));
    return parts;
}

Array operator-(const Array& a)
{
    return negative(a);
}

Array operator!(const Array& a)
{
    return logicalNot(a);
}

} // namespace array
} // namespace common
} // namespace isaacsim
