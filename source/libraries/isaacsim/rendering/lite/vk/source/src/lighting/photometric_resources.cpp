// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "photometric_resources.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
namespace ovr::lighting {
PhotometricLookup::PhotometricLookup(uint32_t width,uint32_t height,std::vector<float> samples)
    :width_(width),height_(height),samples_(std::move(samples)) {
    if(width<2 || height<2 || uint64_t(width)*height!=samples_.size() || samples_.size()>=UINT32_MAX)
        throw std::invalid_argument("Invalid photometric lookup dimensions");
    for(float value:samples_)if(!std::isfinite(value) || value<0)
        throw std::invalid_argument("Invalid photometric lookup sample");
    for(uint32_t y=0;y<height;++y)
        if(samples_[size_t(y)*width]!=samples_[size_t(y)*width+width-1])
            throw std::invalid_argument("Photometric lookup must close its horizontal seam");
}
std::shared_ptr<const PhotometricResources>
PhotometricResources::prepare(std::span<const PhotometricLookupPtr> profiles, size_t budget,
                              std::shared_ptr<const PhotometricResources> previous,
                              std::span<const uint32_t> polar) {
    if (!polar.empty() && polar.size() != profiles.size())
        throw std::invalid_argument("Photometric polar axes must match the profiles");
    const std::vector<uint32_t> polarAxes(polar.begin(), polar.end());
    if(profiles.size()>UINT32_MAX || profiles.size()>budget/sizeof(PhotometricRecord))
        throw std::length_error("Photometric metadata exceeds publication budget");
    if (previous && profiles.size() == previous->owners_.size() &&
        std::equal(profiles.begin(), profiles.end(), previous->owners_.begin()) &&
        previous->polar_ == polarAxes) {
        if(previous->byteSize()>budget)throw std::length_error("Photometric samples exceed publication budget");
        return previous;
    }
    // Determine unique storage and validate the complete budget before allocating
    // a new sample payload. Pointer identity is safe because owners stay alive.
    std::unordered_map<const PhotometricLookup*,uint32_t> offsets;
    size_t words=0,remaining=budget-profiles.size()*sizeof(PhotometricRecord);
    for(const auto& profile:profiles)if(profile && !offsets.contains(profile.get())) {
        const size_t count=profile->samples().size();
        if(count>remaining/sizeof(float) || count>=UINT32_MAX-words)
            throw std::length_error("Photometric samples exceed publication budget or address range");
        offsets.emplace(profile.get(),uint32_t(words));words+=count;remaining-=count*sizeof(float);
    }
    auto result=std::shared_ptr<PhotometricResources>(new PhotometricResources);
    result->owners_.assign(profiles.begin(),profiles.end());
    result->polar_ = polarAxes;
    result->records_.reserve(profiles.size());result->samples_.resize(words);
    for(const auto& [owner,offset]:offsets)
        std::copy(owner->samples().begin(),owner->samples().end(),result->samples_.begin()+offset);
    for (size_t i = 0; i < profiles.size(); ++i) {
        const auto &profile = profiles[i];
        result->records_.push_back(profile ? PhotometricRecord{offsets.at(profile.get()),
                                                               profile->width(), profile->height(),
                                                               polarAxes.empty() ? 0 : polarAxes[i]}
                                           : PhotometricRecord{UINT32_MAX, 0, 0, 0});
    }
    return result;
}
}
