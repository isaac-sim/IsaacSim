// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// This file is included at the bottom of Array.hpp — do not include it directly.

namespace isaacsim
{
namespace common
{
namespace array
{

namespace details
{

// Builds a nested std::vector or nested std::array of type T from the strided elements at `data`. `dimensions` and
// `byteStrides` hold one entry per remaining nesting level of T, and `readElement` converts the element at a byte
// address. For a std::array level, the caller has checked that `dimensions` matches its length.
template <typename T, typename ReadElement>
T readNestedContainer(const std::byte* data,
                      const size_t* dimensions,
                      const ptrdiff_t* byteStrides,
                      const ReadElement& readElement)
{
    if constexpr (NestedVectorTraits<T>::s_kDepth == 0 && NestedStdArrayTraits<T>::s_kDepth == 0)
    {
        return readElement(data);
    }
    else
    {
        T result{};
        if constexpr (NestedVectorTraits<T>::s_kDepth > 0)
        {
            result.resize(dimensions[0]);
        }
        for (size_t i = 0; i < result.size(); ++i)
        {
            result[i] = readNestedContainer<typename T::value_type>(
                data + static_cast<ptrdiff_t>(i) * byteStrides[0], dimensions + 1, byteStrides + 1, readElement);
        }
        return result;
    }
}

} // namespace details

template <typename T>
T Array::get() const
{
    using Traits = std::conditional_t<(details::NestedStdArrayTraits<T>::s_kDepth > 0),
                                      details::NestedStdArrayTraits<T>, details::NestedVectorTraits<T>>;
    using Element = typename Traits::Element;
    constexpr size_t depth = Traits::s_kDepth;
    static_assert(std::is_arithmetic_v<Element>,
                  "Array::get(): T must be arithmetic or a nested std::vector or std::array of one");
    static_assert(depth <= details::g_kMaxNestingDepth,
                  "Array::get(): std::vector or std::array nesting deeper than 4 levels is not supported");

    if (this->device().isCuda())
    {
        return this->toDevice(Device::Cpu()).get<T>();
    }

    ArrayReadAccess access = acquireRead(*this);
    const auto* data = static_cast<const std::byte*>(access.data());

    if constexpr (depth == 0)
    {
        if (this->size() != 1)
        {
            throw std::runtime_error("Array::get(): scalar type requested but array is not scalar");
        }
        return _getItem<T>(data);
    }
    else
    {
        const size_t ndim = this->ndim();
        if (ndim > depth)
        {
            throw std::runtime_error("Array::get(): " + std::to_string(depth) +
                                     "D container type requested but array has ndim > " + std::to_string(depth));
        }
        // A lower-rank array reads as if it had leading axes of length 1; a zero stride keeps them in bounds.
        std::array<size_t, depth> dimensions{};
        std::array<ptrdiff_t, depth> byteStrides{};
        const size_t padding = depth - ndim;
        const auto elementSize = static_cast<ptrdiff_t>(m_dtype.size());
        for (size_t axis = 0; axis < depth; ++axis)
        {
            if (axis < padding)
            {
                dimensions[axis] = 1;
                continue;
            }
            const auto sourceAxis = static_cast<int64_t>(axis - padding);
            dimensions[axis] = static_cast<size_t>(m_shape[sourceAxis]);
            byteStrides[axis] = static_cast<ptrdiff_t>(m_strides[static_cast<size_t>(sourceAxis)]) * elementSize;
        }
        if constexpr (details::NestedStdArrayTraits<T>::s_kDepth > 0)
        {
            constexpr auto expected = details::NestedStdArrayTraits<T>::shape();
            if (!std::equal(dimensions.begin(), dimensions.end(), expected.begin()))
            {
                throw std::runtime_error("Array::get(): requested std::array lengths " +
                                         Shape(std::vector<uint64_t>(expected.begin(), expected.end())).toString() +
                                         " do not match array shape " + m_shape.toString());
            }
        }
        return details::readNestedContainer<T>(data, dimensions.data(), byteStrides.data(),
                                               [this](const std::byte* element) { return _getItem<Element>(element); });
    }
}

template <typename T>
T Array::item() const
{
    if (this->size() != 1)
    {
        throw std::runtime_error("Array::item() called on a non-scalar array");
    }
    if (this->device().isCuda())
    {
        return this->toDevice(Device::Cpu()).item<T>();
    }

    ArrayReadAccess access = acquireRead(*this);
    return _getItem<T>(static_cast<const std::byte*>(access.data()));
}

template <typename T>
void Array::_setItem(std::byte* data, const T& value)
{
    switch (m_dtype.kind())
    {
    case Dtype::Kind::eBool:
    {
        bool x = static_cast<bool>(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    case Dtype::Kind::eInt8:
    {
        int8_t x = static_cast<int8_t>(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    case Dtype::Kind::eInt16:
    {
        int16_t x = static_cast<int16_t>(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    case Dtype::Kind::eInt32:
    {
        int32_t x = static_cast<int32_t>(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    case Dtype::Kind::eInt64:
    {
        int64_t x = static_cast<int64_t>(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    case Dtype::Kind::eUInt8:
    {
        uint8_t x = static_cast<uint8_t>(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    case Dtype::Kind::eUInt16:
    {
        uint16_t x = static_cast<uint16_t>(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    case Dtype::Kind::eUInt32:
    {
        uint32_t x = static_cast<uint32_t>(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    case Dtype::Kind::eUInt64:
    {
        uint64_t x = static_cast<uint64_t>(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    case Dtype::Kind::eFloat16:
    {
        Half x(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    case Dtype::Kind::eFloat32:
    {
        float x = static_cast<float>(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    case Dtype::Kind::eFloat64:
    {
        double x = static_cast<double>(value);
        std::memcpy(data, &x, m_dtype.size());
        break;
    }
    default:
        throw std::runtime_error("Array: unknown dtype in _setItem");
    }
}

template <typename T>
T Array::_getItem(const std::byte* data) const
{
    switch (m_dtype.kind())
    {
    case Dtype::Kind::eBool:
    {
        bool value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    case Dtype::Kind::eInt8:
    {
        int8_t value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    case Dtype::Kind::eInt16:
    {
        int16_t value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    case Dtype::Kind::eInt32:
    {
        int32_t value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    case Dtype::Kind::eInt64:
    {
        int64_t value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    case Dtype::Kind::eUInt8:
    {
        uint8_t value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    case Dtype::Kind::eUInt16:
    {
        uint16_t value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    case Dtype::Kind::eUInt32:
    {
        uint32_t value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    case Dtype::Kind::eUInt64:
    {
        uint64_t value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    case Dtype::Kind::eFloat16:
    {
        Half value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    case Dtype::Kind::eFloat32:
    {
        float value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    case Dtype::Kind::eFloat64:
    {
        double value;
        std::memcpy(&value, data, sizeof(value));
        return static_cast<T>(value);
    }
    default:
        throw std::runtime_error("Array::_getItem(): unknown dtype");
    }
}

} // namespace array
} // namespace common
} // namespace isaacsim
