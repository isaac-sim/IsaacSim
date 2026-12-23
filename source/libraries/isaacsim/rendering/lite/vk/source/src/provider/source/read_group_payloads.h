// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "byte_payload.h"
#include <functional>
#include <unordered_map>

namespace ovr::source {
// Lives strictly inside ONE leased public read group. Equal borrowed ranges
// denote the same bytes while that group is alive. Copy the first occurrence
// into owned storage; later logical rows share that immutable allocation.
// Never retain source addresses across group release, reads or ordinals.
class ReadGroupPayloads {
    struct Range {
        const uint8_t* data;
        size_t size;
        bool operator==(const Range&) const = default;
    };
    struct Hash {
        size_t operator()(const Range& range) const {
            const auto address = std::hash<const uint8_t*>{}(range.data);
            return address ^ (std::hash<size_t>{}(range.size) + (address << 6) + (address >> 2));
        }
    };
    std::unordered_map<Range, BytePayload, Hash> owned_;
public:
    template<class Copy>
    bool assign(BytePayload& output, const uint8_t* source, size_t size,
                Copy copy, bool& reused) {
        const Range range{source, size};
        const auto found = owned_.find(range);
        reused = found != owned_.end();
        if (reused) {
            output = found->second;
            return true;
        }
        if (!copy()) return false;
        output.freeze();
        owned_.emplace(range, output);
        return true;
    }
};
} // namespace ovr::source
