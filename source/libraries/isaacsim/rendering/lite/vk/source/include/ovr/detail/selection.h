// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/selection.h>
#include <cmath>
#include <stdexcept>
namespace ovr::detail {
struct SelectionScene {
  Instance identity;
  Draw whole;
  InstanceView instances;
  std::span<const Draw> draws;
  SelectionScene(const SelectionRequest& r,uint32_t indices,uint32_t textures) {
    if(!r.width || !r.height || uint64_t(r.width)*r.height>=UINT32_MAX ||
       r.rectangle.x>r.width || r.rectangle.y>r.height ||
       r.rectangle.width>r.width-r.rectangle.x || r.rectangle.height>r.height-r.rectangle.y)
      throw std::invalid_argument("Invalid selection extent or rectangle");
    for(float x:r.viewProjection)if(!std::isfinite(x))throw std::invalid_argument("Non-finite selection camera");
    instances=r.instanceView();
    if(instances.empty())instances=InstanceView(std::span(&identity,1));
    if(instances.size()>UINT32_MAX || (!r.eligible.empty() && r.eligible.size()!=instances.size()))
      throw std::invalid_argument("Invalid selection instance/eligibility count");
    for(uint32_t value:r.eligible)if(value>1)throw std::invalid_argument("Selection eligibility must be 0 or 1");
    for(size_t index=0;index<instances.size();++index){
      const auto& i=instances.material(index);
      for(float x:instances.transform(index))if(!std::isfinite(x))throw std::invalid_argument("Non-finite selection transform");
      if(i.opacityTexture < -1 || (i.opacityTexture>=0 && uint32_t(i.opacityTexture)>=textures) ||
         i.opacityChannel<0 || i.opacityChannel>3 || !std::isfinite(i.opacity) ||
         !std::isfinite(i.opacityThreshold) || !std::isfinite(i.tint[3]))
        throw std::invalid_argument("Invalid selection opacity");
    }
    whole={0,indices,0,uint32_t(instances.size())};
    draws=r.draws.empty()?std::span(&whole,1):r.draws;
    for(const auto& d:draws)
      if(d.firstIndex>indices || d.indexCount>indices-d.firstIndex || d.indexCount%3 ||
         d.firstInstance>instances.size() || d.instanceCount>instances.size()-d.firstInstance)
        throw std::invalid_argument("Selection draw outside resident geometry");
  }
};
}
