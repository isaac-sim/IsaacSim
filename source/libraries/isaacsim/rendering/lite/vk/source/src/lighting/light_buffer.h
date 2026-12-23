// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "photometric_resources.h"
#include <ovr/detail/cluster.h>
#include <array>
#include <cstring>
#include <stdexcept>
namespace ovr::lighting {
// LightRecord prefix remains unchanged. A read-only tail shares its descriptor;
// the consumer uses the real light count, never the storage buffer's length.
// Tail: a four-word header, photometric metadata and samples, then the
// far-field light grid (light_far_field.h), whose first word header[3] names.
struct LightBufferLayout {
    uint32_t headerWord{},metadataWord{},sampleWord{},farFieldWord{},words{};
    size_t bytes() const {return size_t(words)*4;}
};
inline LightBufferLayout lightBufferLayout(size_t lightCount,
    const PhotometricResources* profiles,size_t byteBudget,size_t farFieldWords=8) {
    if(profiles && !profiles->records().empty() && profiles->records().size()!=lightCount)
        throw std::invalid_argument("Photometry must follow final light ordering");
    if(lightCount>UINT32_MAX)
        throw std::length_error("Light count exceeds address range");
    const uint64_t header=uint64_t(lightCount)*(sizeof(detail::LightRecord)/4);
    // Words header+4: per-shadow-view farthest blocker (256 words, H54), its
    // 16x16 blocker grid (256 x 256 words, H56), both written by the GPU
    // (shadow_range.comp) and +inf until measured, then each view's axes
    // (256 x 12 words, written by the host).
    const uint64_t metadata=header+4+256+65536+3072;
    const uint64_t samples=metadata+(profiles?profiles->records().size()*4:0);
    const uint64_t farField=samples+(profiles?profiles->samples().size():0);
    const uint64_t words=farField+std::max<uint64_t>(farFieldWords,8);
    if(words>UINT32_MAX || words>byteBudget/4)
        throw std::length_error("Light buffer exceeds publication budget/address range");
    return {uint32_t(header),uint32_t(metadata),uint32_t(samples),uint32_t(farField),uint32_t(words)};
}
// Match prepareLights' stable directional partition without reordering callers.
inline std::shared_ptr<const PhotometricResources> prepareLightPhotometry(
    std::span<const Light> lights, size_t byteBudget,
    std::shared_ptr<const PhotometricResources> previous = {}) {
    if (std::none_of(lights.begin(), lights.end(), [](const Light& l) {return bool(l.photometry);}))
        return {};
    std::vector<PhotometricLookupPtr> profiles;
    std::vector<uint32_t> polar;
    profiles.reserve(lights.size());
    polar.reserve(lights.size());
    for (bool directional : {true, false})
        for (const auto& light : lights) {
            if ((light.type == LightType::Directional) != directional) continue;
            profiles.push_back(light.photometry);
            polar.push_back(light.photometry ? encodePhotometricPolar(light.photometricPolar) : 0);
        }
    return PhotometricResources::prepare(profiles, byteBudget, std::move(previous), polar);
}
// Only the tail is written. Per-frame transform updates can continue copying the
// ordinary LightRecord prefix without touching shared photometry data.
inline void writeLightPhotometry(std::span<std::byte> destination,size_t lightCount,
    const PhotometricResources* profiles,size_t farFieldWords=8) {
    const auto layout=lightBufferLayout(lightCount,profiles,destination.size(),farFieldWords);
    const std::array<uint32_t,4> header{
        uint32_t(profiles?profiles->records().size():0),layout.metadataWord,layout.sampleWord,layout.farFieldWord};
    std::memcpy(destination.data()+size_t(layout.headerWord)*4,header.data(),sizeof(header));
    {
        const uint32_t unbounded=0x7f800000u;
        for(uint32_t word=0;word<256+65536;++word)
            std::memcpy(destination.data()+(size_t(layout.headerWord)+4+word)*4,&unbounded,4);
        std::memset(destination.data()+(size_t(layout.headerWord)+4+256+65536)*4,0,3072*4);
    }
    if(profiles && !profiles->records().empty()) {
        std::memcpy(destination.data()+size_t(layout.metadataWord)*4,profiles->records().data(),profiles->records().size_bytes());
        if(!profiles->samples().empty())
            std::memcpy(destination.data()+size_t(layout.sampleWord)*4,profiles->samples().data(),profiles->samples().size_bytes());
    }
}
}
