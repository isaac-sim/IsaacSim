// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <memory>
#include <span>
#include <vector>
namespace ovr::lighting {
// Immutable once constructed. Changed samples require a new owner/identity.
class PhotometricLookup {
public:
    PhotometricLookup(uint32_t width,uint32_t height,std::vector<float> samples);
    uint32_t width() const {return width_;}
    uint32_t height() const {return height_;}
    std::span<const float> samples() const {return samples_;}
private:
    const uint32_t width_,height_;
    const std::vector<float> samples_;
};
using PhotometricLookupPtr=std::shared_ptr<const PhotometricLookup>;
}
