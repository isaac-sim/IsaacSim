// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "byte_payload.h"
#include <string_view>
#include <unordered_map>

namespace ovr::source {
// One full read owns this table. Keys point into its frozen owned values, never
// into an SDK lease. Source addresses may be recycled between groups. Columns
// retain their own immutable owner after this table dies; writes detach normally.
template<class Hash = std::hash<std::string_view>>
class ReadContentPayloads {
    std::unordered_map<std::string_view, BytePayload, Hash> owned_;
public:
    size_t reusedRows{}, reusedBytes{};
    size_t size() const { return owned_.size(); }

    template<class Copy>
    bool assign(BytePayload& output, const uint8_t* source, size_t size, Copy copy) {
        const std::string_view borrowed(reinterpret_cast<const char*>(source), size);
        if (const auto found = owned_.find(borrowed); found != owned_.end()) {
            output = found->second;
            ++reusedRows;
            reusedBytes += size;
            return true;
        }
        if (!copy()) return false;
        output.freeze();
        const std::string_view owned(reinterpret_cast<const char*>(output.data()), output.size());
        owned_.emplace(owned, output);
        return true;
    }
};
} // namespace ovr::source
