// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// This file is included at the bottom of Array.hpp — do not include it directly. Index's constructors
// build IndexItem values, which hold an Array, so they are defined once Array is complete.

namespace isaacsim
{
namespace common
{
namespace array
{

inline Index::Index(std::initializer_list<IndexItem> items) : m_items(items)
{
}

inline Index::Index(std::vector<IndexItem> items) : m_items(std::move(items))
{
}

template <typename Item, typename>
Index::Index(Item&& item)
{
    if constexpr (std::is_integral_v<std::decay_t<Item>>)
    {
        if constexpr (std::is_unsigned_v<std::decay_t<Item>> && sizeof(Item) >= sizeof(int64_t))
        {
            if (item > static_cast<std::decay_t<Item>>(std::numeric_limits<int64_t>::max()))
            {
                throw std::out_of_range("Array index: index " + std::to_string(item) + " is out of range");
            }
        }
        m_items.emplace_back(static_cast<int64_t>(item));
    }
    else
    {
        m_items.emplace_back(std::forward<Item>(item));
    }
}

} // namespace array
} // namespace common
} // namespace isaacsim
