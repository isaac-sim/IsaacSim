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

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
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

namespace details
{

/**
 * @brief Nesting depth and element type of a scalar or nested `std::vector` type.
 * @details A scalar type has depth 0 and is its own element type; each `std::vector` level adds one.
 * @tparam T A scalar element type, or a `std::vector` nested any number of levels around one.
 */
template <typename T>
struct NestedVectorTraits
{
    /**
     * @brief Innermost element type.
     */
    using Element = T;
    /**
     * @brief Number of `std::vector` levels around @c Element.
     */
    static constexpr size_t s_kDepth = 0;
};

/**
 * @brief Specialization that adds one nesting level for each `std::vector`.
 * @tparam T Value type of the vector.
 */
template <typename T>
struct NestedVectorTraits<std::vector<T>>
{
    /**
     * @brief Innermost element type.
     */
    using Element = typename NestedVectorTraits<T>::Element;
    /**
     * @brief Number of `std::vector` levels around @c Element.
     */
    static constexpr size_t s_kDepth = NestedVectorTraits<T>::s_kDepth + 1;
};

/**
 * @brief Deepest `std::vector` or `std::array` nesting accepted by @c ArrayLike and
 *        @c Array::get().
 */
inline constexpr size_t g_kMaxNestingDepth = 4;

/**
 * @brief Nesting depth, element type, and shape of a scalar or nested `std::array` type.
 * @details A scalar type has depth 0 and is its own element type; each `std::array` level adds one.
 * @tparam T A scalar element type, or a `std::array` nested any number of levels around one.
 */
template <typename T>
struct NestedStdArrayTraits
{
    /**
     * @brief Innermost element type.
     */
    using Element = T;
    /**
     * @brief `std::vector` type with the same nesting as @c T.
     */
    using Vector = T;
    /**
     * @brief Number of `std::array` levels around @c Element.
     */
    static constexpr size_t s_kDepth = 0;
    /**
     * @brief Returns the length of each nesting level, outermost first.
     * @return An empty list.
     */
    static constexpr std::array<uint64_t, 0> shape()
    {
        return {};
    }
};

/**
 * @brief Specialization that adds one nesting level for each `std::array`.
 * @tparam T Value type of the array.
 * @tparam N Length of the array.
 */
template <typename T, size_t N>
struct NestedStdArrayTraits<std::array<T, N>>
{
    /**
     * @brief Innermost element type.
     */
    using Element = typename NestedStdArrayTraits<T>::Element;
    /**
     * @brief `std::vector` type with the same nesting as `std::array<T, N>`.
     */
    using Vector = std::vector<typename NestedStdArrayTraits<T>::Vector>;
    /**
     * @brief Number of `std::array` levels around @c Element.
     */
    static constexpr size_t s_kDepth = NestedStdArrayTraits<T>::s_kDepth + 1;
    /**
     * @brief Returns the length of each nesting level, outermost first.
     * @return @c N followed by the shape of @c T.
     */
    static constexpr std::array<uint64_t, s_kDepth> shape()
    {
        std::array<uint64_t, s_kDepth> result{};
        result[0] = N;
        const auto inner = NestedStdArrayTraits<T>::shape();
        for (size_t i = 0; i < inner.size(); ++i)
        {
            result[i + 1] = inner[i];
        }
        return result;
    }
};

/**
 * @brief Returns the nested `std::vector` equivalent of a scalar or nested `std::array`.
 * @tparam T A scalar, or a `std::array` nested any number of levels around one.
 * @param[in] value Value to convert.
 * @return @p value itself for a scalar, otherwise a `std::vector` per `std::array` level holding the same elements.
 */
template <typename T>
typename details::NestedStdArrayTraits<T>::Vector toNestedVector(const T& value)
{
    if constexpr (NestedStdArrayTraits<T>::s_kDepth == 0)
    {
        return value;
    }
    else
    {
        typename NestedStdArrayTraits<T>::Vector result;
        result.reserve(value.size());
        for (const auto& item : value)
        {
            result.push_back(toNestedVector(item));
        }
        return result;
    }
}

/**
 * @brief Whether `std::array` type @c T nests a supported element type 1 to 4 levels deep.
 * @details
 * The element must be a non-cv arithmetic type: an element that is itself a `std::vector` could otherwise pass,
 * since its equivalent nested `std::vector` may still be a @c Value alternative. These checks come first so that
 * `std::conjunction` never instantiates `std::vector` of a cv-qualified element, which is ill-formed. Requiring a
 * @c Value alternative also bounds the depth at 4.
 * @tparam T Type to check.
 * @tparam Value Variant the equivalent nested `std::vector` must construct.
 */
template <typename T, typename Value>
inline constexpr bool g_kIsSupportedStdArray =
    std::conjunction_v<std::bool_constant<std::is_arithmetic_v<typename details::NestedStdArrayTraits<T>::Element> &&
                                          !std::is_const_v<typename details::NestedStdArrayTraits<T>::Element> &&
                                          !std::is_volatile_v<typename details::NestedStdArrayTraits<T>::Element>>,
                       std::is_constructible<Value, typename details::NestedStdArrayTraits<T>::Vector>>;

} // namespace details

#define ISAACSIM_COMMON_ARRAY_DIM0(T) T
#define ISAACSIM_COMMON_ARRAY_DIM1(T) std::vector<T>
#define ISAACSIM_COMMON_ARRAY_DIM2(T) std::vector<std::vector<T>>
#define ISAACSIM_COMMON_ARRAY_DIM3(T) std::vector<std::vector<std::vector<T>>>
#define ISAACSIM_COMMON_ARRAY_DIM4(T) std::vector<std::vector<std::vector<std::vector<T>>>>
#define ISAACSIM_COMMON_ARRAY_SCALARS(D)                                                                               \
    D(bool), D(int8_t), D(int16_t), D(int32_t), D(int64_t), D(uint8_t), D(uint16_t), D(uint32_t), D(uint64_t),         \
        D(float), D(double)

/**
 * @brief Scalar, nested `std::vector`, or nested `std::array` input accepted by the Array constructors,
 *        setters, and element-wise functions.
 * @details
 * Implicitly constructible from any value that @c Value accepts, and from a `std::array` nested 1 to 4
 * levels deep around a supported element type. Each `std::array` level adds one dimension, so
 * `std::array<std::array<float, 3>, 2>` produces an array of shape (2, 3). The elements of a `std::array`
 * are copied into the equivalent nested `std::vector`, and its lengths are kept as the static shape, so
 * zero-length levels keep the lengths below them: `std::array<std::array<float, 3>, 0>` produces shape (0, 3).
 */
class ArrayLike
{
public:
    /**
     * @brief Variant type covering all scalar and 1-D to 4-D `std::vector` values.
     * @details
     * Scalar alternatives produce a 0-D array. `std::vector<T>` alternatives produce a 1-D array, and
     * each further level of `std::vector` nesting, up to `std::vector<std::vector<std::vector<std::vector<T>>>>`,
     * adds one dimension. Supported element types are `bool`, the fixed-width integer types from
     * `<cstdint>`, `float`, and `double`.
     */
    using Value = std::variant<ISAACSIM_COMMON_ARRAY_SCALARS(ISAACSIM_COMMON_ARRAY_DIM0),
                               ISAACSIM_COMMON_ARRAY_SCALARS(ISAACSIM_COMMON_ARRAY_DIM1),
                               ISAACSIM_COMMON_ARRAY_SCALARS(ISAACSIM_COMMON_ARRAY_DIM2),
                               ISAACSIM_COMMON_ARRAY_SCALARS(ISAACSIM_COMMON_ARRAY_DIM3),
                               ISAACSIM_COMMON_ARRAY_SCALARS(ISAACSIM_COMMON_ARRAY_DIM4)>;

    /**
     * @brief Constructs an ArrayLike from a scalar or nested `std::vector`.
     * @tparam T Type of @p value; any type @c Value is constructible from.
     * @param[in] value Scalar or nested vector.
     */
    template <typename T,
              std::enable_if_t<!std::is_same_v<std::decay_t<T>, ArrayLike> && std::is_constructible_v<Value, T&&>, int> = 0>
    ArrayLike(T&& value) : m_value(std::forward<T>(value))
    {
    }

    /**
     * @brief Constructs an ArrayLike from a 1-D to 4-D nested `std::array`.
     * @tparam T Value type of the outermost `std::array`: a supported element type or another `std::array`.
     * @tparam N Length of the outermost `std::array`.
     * @param[in] value Nested `std::array`.
     */
    template <typename T, size_t N, std::enable_if_t<details::g_kIsSupportedStdArray<std::array<T, N>, Value>, int> = 0>
    ArrayLike(const std::array<T, N>& value)
        : m_value(details::toNestedVector(value)),
          m_staticShape(_padShape(details::NestedStdArrayTraits<std::array<T, N>>::shape())),
          m_depth(details::NestedStdArrayTraits<std::array<T, N>>::s_kDepth)
    {
    }

    /**
     * @brief Returns the scalar or nested `std::vector` value.
     * @return The held variant.
     */
    const Value& value() const noexcept
    {
        return m_value;
    }

    /**
     * @brief Returns the length of each nesting level when it is known from the input type.
     * @details Only a `std::array` input has a static shape; the shape of a nested `std::vector` is known
     *          only from its contents.
     * @return The `std::array` lengths, outermost first, or no value for a scalar or nested `std::vector`.
     */
    std::optional<std::vector<uint64_t>> staticShape() const
    {
        if (m_depth == 0)
        {
            return std::nullopt;
        }
        return std::vector<uint64_t>(m_staticShape.begin(), m_staticShape.begin() + m_depth);
    }

private:
    // Copies `shape` into the leading entries of a full-width shape, leaving the rest zero.
    template <size_t Depth>
    static constexpr std::array<uint64_t, details::g_kMaxNestingDepth> _padShape(const std::array<uint64_t, Depth>& shape)
    {
        static_assert(Depth <= details::g_kMaxNestingDepth, "ArrayLike: std::array nesting deeper than 4 levels");
        std::array<uint64_t, details::g_kMaxNestingDepth> result{};
        for (size_t i = 0; i < Depth; ++i)
        {
            result[i] = shape[i];
        }
        return result;
    }

    Value m_value;
    // Lengths of the first `m_depth` nesting levels. A std::array input has 1 to 4 levels, so a depth of 0 means
    // the shape is not known from the input type.
    std::array<uint64_t, details::g_kMaxNestingDepth> m_staticShape{};
    size_t m_depth = 0;
};

#undef ISAACSIM_COMMON_ARRAY_SCALARS
#undef ISAACSIM_COMMON_ARRAY_DIM4
#undef ISAACSIM_COMMON_ARRAY_DIM3
#undef ISAACSIM_COMMON_ARRAY_DIM2
#undef ISAACSIM_COMMON_ARRAY_DIM1
#undef ISAACSIM_COMMON_ARRAY_DIM0

} // namespace array
} // namespace common
} // namespace isaacsim
