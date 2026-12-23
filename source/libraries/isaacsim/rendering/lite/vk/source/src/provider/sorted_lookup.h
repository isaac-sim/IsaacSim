// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <bit>
#include <cstddef>
#include <type_traits>

namespace ovr {

// A read-only pass over an ordered map or set. Dense, ordered requests share
// one forward walk; sparse requests retain logarithmic lookup. The container
// must outlive this object and must not be mutated during the pass. No state
// survives the pass, and neither keys nor mapped values are copied.
template<class Container>
class SortedLookup {
public:
    using Key = typename Container::key_type;
    using Iterator = typename Container::const_iterator;

    SortedLookup(const Container& rows, size_t requests, bool enabled = true)
        : rows_(rows), cursor_(rows.begin()), less_(rows.key_comp()) {
        const size_t depth = std::bit_width(rows.size());
        // Compare one traversal with requests * tree depth without overflow.
        walk_ = enabled && depth &&
            requests >= rows.size() / depth + (rows.size() % depth != 0);
    }

    Iterator find(const Key& query) {
        if (!walk_) return rows_.find(query);
        // A backward request or an exhausted walk remains an exact lookup.
        // Do not retain the query: it may be a temporary string.
        if (cursor_ == rows_.end() || less_(query, key(*cursor_)))
            return rows_.find(query);
        while (cursor_ != rows_.end() && less_(key(*cursor_), query)) ++cursor_;
        return cursor_ != rows_.end() && !less_(query, key(*cursor_))
            ? cursor_ : rows_.end();
    }

private:
    static const Key& key(const typename Container::value_type& value) {
        if constexpr (std::is_same_v<typename Container::value_type, Key>)
            return value;
        else
            return value.first;
    }

    const Container& rows_;
    Iterator cursor_;
    typename Container::key_compare less_;
    bool walk_ = false;
};

} // namespace ovr
