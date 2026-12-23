// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/photometry.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>
namespace ovr::lighting {
// Separate from the camera/shadow LightRecord. Inputs must follow final GPU
// light ordering. No profile is {UINT32_MAX,0,0,0}; other offsets are float words.
struct PhotometricRecord {
    // polar: the profile's polar axis (encodePhotometricPolar), or zero for the light's own
    // direction.
    uint32_t offset{}, width{}, height{}, polar{};
};
// A unit vector as two 15-bit octahedral coordinates and a set high bit, so zero means none
// (photometric_light.glsl decodes it).
inline uint32_t encodePhotometricPolar(const std::array<float, 3> &axis) {
    const float sum = std::abs(axis[0]) + std::abs(axis[1]) + std::abs(axis[2]);
    if (!(sum > 0) || !std::isfinite(sum)) return 0;
    float x = axis[0] / sum, y = axis[1] / sum;
    if (axis[2] < 0) {
        const float fx = (1 - std::abs(y)) * (x >= 0 ? 1.f : -1.f);
        const float fy = (1 - std::abs(x)) * (y >= 0 ? 1.f : -1.f);
        x = fx;
        y = fy;
    }
    const auto quantize = [](float v) {
        return uint32_t(std::lround((std::clamp(v, -1.f, 1.f) * .5f + .5f) * 32767));
    };
    return 0x80000000u | quantize(x) | quantize(y) << 15;
}
static_assert(sizeof(PhotometricRecord)==16);
class PhotometricResources {
public:
    PhotometricResources(const PhotometricResources&)=delete;
    PhotometricResources& operator=(const PhotometricResources&)=delete;
    // polar holds each profile's encoded polar axis (encodePhotometricPolar), or is empty for none.
    static std::shared_ptr<const PhotometricResources>
    prepare(std::span<const PhotometricLookupPtr> profiles, size_t byteBudget,
            std::shared_ptr<const PhotometricResources> previous = {},
            std::span<const uint32_t> polar = {});
    std::span<const PhotometricRecord> records() const {return records_;}
    std::span<const float> samples() const {return samples_;}
    size_t byteSize() const {return records_.size()*sizeof(PhotometricRecord)+samples_.size()*sizeof(float);}
private:
    PhotometricResources()=default;
    std::vector<PhotometricLookupPtr> owners_;
    std::vector<uint32_t> polar_;
    std::vector<PhotometricRecord> records_;
    std::vector<float> samples_;
};
}
