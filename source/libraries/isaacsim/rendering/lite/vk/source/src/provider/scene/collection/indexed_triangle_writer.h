// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <bit>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

namespace ovr::provider::collection {
// Exact streaming interning: only one triangle of expanded attributes is live.
// The table stores output vertex IDs, never pointers invalidated by growth.
// Byte identity preserves authored seams, signed zero and NaN payloads.
class IndexedTriangleWriter {
public:
    std::array<float, 9> points{}, normals{};
    std::array<float, 6> uv{};
    IndexedTriangleWriter(std::vector<float>& p, std::vector<float>& n,
                          std::vector<float>& st, std::vector<uint32_t>& indices)
        : p_(p), n_(n), uv_(st), indices_(indices), table_(256) {}
    void finish(bool continueFan) {
        if (indices_.size() > size_t(std::numeric_limits<int>::max())-3)
            throw std::length_error("Indexed triangle stream exceeds scene capacity");
        for (size_t corner = 0; corner < 3; ++corner) {
            if (continueFan && corner < 2) {
                // Same source corners in the next triangle of this polygon;
                // attribute lookup/diagnostics still run in the shared walker.
                indices_.push_back(corner ? previousLast_ : first_);
                continue;
            }
            if (p_.size()/3 >= table_.size()/2) grow();
            const float* p = points.data()+corner*3;
            const float* n = normals.data()+corner*3;
            const float* st = uv.data()+corner*2;
            size_t slot = hash(p,n,st) & (table_.size()-1);
            while (table_[slot]) {
                const size_t id = table_[slot]-1;
                if (!std::memcmp(p,p_.data()+id*3,12) &&
                    !std::memcmp(n,n_.data()+id*3,12) &&
                    !std::memcmp(st,uv_.data()+id*2,8)) break;
                slot = (slot+1) & (table_.size()-1);
            }
            if (!table_[slot]) {
                if (p_.size()/3 >= uint32_t(std::numeric_limits<int>::max()))
                    throw std::length_error("Indexed mesh exceeds scene capacity");
                p_.insert(p_.end(),p,p+3);
                n_.insert(n_.end(),n,n+3);
                uv_.insert(uv_.end(),st,st+2);
                table_[slot] = uint32_t(p_.size()/3);
            }
            indices_.push_back(table_[slot]-1);
            if (!corner) first_ = table_[slot]-1;
            if (corner == 2) previousLast_ = table_[slot]-1;
        }
    }
private:
    static uint32_t hash(const float* p,const float* n,const float* uv) {
        uint32_t h = 2166136261u;
        for (unsigned i=0;i<8;++i) {
            const float value = i<3 ? p[i] : i<6 ? n[i-3] : uv[i-6];
            h = (h ^ std::bit_cast<uint32_t>(value))*16777619u;
        }
        // Float mantissas often leave low bits empty; avalanche before masking.
        h ^= h>>16; h *= 0x7feb352du; h ^= h>>15;
        return h;
    }
    void grow() {
        std::vector<uint32_t> next(table_.size()*2);
        for (size_t id=0;id<p_.size()/3;++id) {
            size_t slot=hash(p_.data()+id*3,n_.data()+id*3,uv_.data()+id*2)&(next.size()-1);
            while(next[slot]) slot=(slot+1)&(next.size()-1);
            next[slot]=uint32_t(id+1);
        }
        table_.swap(next);
    }
    std::vector<float>& p_;
    std::vector<float>& n_;
    std::vector<float>& uv_;
    std::vector<uint32_t>& indices_;
    std::vector<uint32_t> table_;
    uint32_t first_{}, previousLast_{};
};
} // namespace ovr::provider::collection
