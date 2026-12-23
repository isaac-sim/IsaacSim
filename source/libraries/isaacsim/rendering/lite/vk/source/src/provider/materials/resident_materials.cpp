// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "material_scene.h"
#include <ovr/mdl/common.h>
#include <ovr/detail/material_records.h>
#include <ovr/detail/material_record_layout.h>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace ovr::materials {
void resolveCollectedMaterialRecords(std::span<MaterialSlot> slots,
    std::span<const int32_t> remap, std::span<const Texture> images) {
  resolveCollectedMaterialRecords(slots,[&](const CollectedMaterialImage& source) {
    const auto index=source.sceneImage;
    if(source.normal || index<0 || size_t(index)>=remap.size() || remap[index]<0 ||
       size_t(remap[index])>=images.size())
      throw std::invalid_argument("Direct material image was not uploaded");
    const auto image=uint32_t(remap[index]);
    const auto& view=images[image];
    return mdl::DiffuseResource{image,view.width,view.height,std::bit_cast<uint32_t>(1.f)};
  });
}
void resolveCollectedMaterialRecords(std::span<MaterialSlot> slots,
    const CollectedImageResolver& resolve) {
  std::unordered_map<const CollectedMaterialRecord*,std::shared_ptr<const ResidentMaterialRecord>> shared;
  for(auto& slot:slots) {
    if(!slot.collected) continue;
    if(slot.resident || slot.program || slot.rasterProgram || slot.common.bindings || slot.common.kind)
      throw std::invalid_argument("Collected material has multiple owners");
    const auto* source=slot.collected.get();
    auto found=shared.find(source);
    if(found==shared.end()) {
      if(source->images.empty() || source->images[0]!=CollectedMaterialImage{})
        throw std::invalid_argument("Collected material requires invalid resource zero");
      if(source->kind!=OVR_MATERIAL_INSTANCE_DIFFUSE && source->kind!=OVR_MATERIAL_INSTANCE_RASTER)
        throw std::invalid_argument("Invalid collected material kind");
      auto packet=std::make_shared<ResidentMaterialRecord>();
      packet->arguments=source->arguments;
      packet->kind=source->kind;
      packet->resources.push_back({UINT32_MAX,0,0,std::bit_cast<uint32_t>(1.f)});
      for(size_t i=1;i<source->images.size();++i) {
        const auto resource=resolve(source->images[i]);
        if(resource.image==UINT32_MAX || !resource.width || !resource.height)
          throw std::invalid_argument("Direct material image has no extent");
        packet->resources.push_back(resource);
      }
      found=shared.emplace(source,std::move(packet)).first;
    }
    slot.resident=found->second;
    slot.collected.reset();
  }
}

void MaterialScene::appendResidentRecords(std::span<const MaterialSlot> slots,
                                          uint32_t imageBase) {
  constexpr size_t limit=std::numeric_limits<int32_t>::max();
  std::unordered_map<const ResidentMaterialRecord*,mdl::DiffuseRecord> shared;
  uint32_t shaderClass=UINT32_MAX;
  for(size_t i=0;i<slots.size();++i) {
    const auto* record=slots[i].resident.get();
    if(!record) continue;
    if(auto old=shared.find(record);old!=shared.end()) {
      batch_.records[i]=old->second;
      continue;
    }
    // Check before relocation/allocation. The native validator also checks
    // every referenced property, lookup, coefficient and resource index.
    detail::validateCommonMaterialRecords(std::as_bytes(std::span(record->arguments)),
        std::as_bytes(std::span(record->resources)),std::array<uint32_t,1>{0},
        std::array<uint32_t,1>{record->kind});
    if(record->kind!=OVR_MATERIAL_INSTANCE_DIFFUSE &&
       record->kind!=OVR_MATERIAL_INSTANCE_RASTER)
      throw std::invalid_argument("Invalid resident material kind");
    uint32_t resourceBase{};
    std::memcpy(&resourceBase,record->arguments.data()+OVR_MATERIAL_RESOURCE_BASE*4,4);
    if(resourceBase!=0 || record->resources.empty() ||
       record->resources[0].image!=UINT32_MAX)
      throw std::invalid_argument("Resident packet must use a local resource table");
    for(size_t t=1;t<record->resources.size();++t) {
      const auto &resource=record->resources[t];
      const float gamma=std::bit_cast<float>(resource.gammaBits);
      if(resource.image>=imageBase || !resource.width || !resource.height ||
         !std::isfinite(gamma) || gamma<=0)
        throw std::invalid_argument("Resident image is outside the retained scene table");
    }
    const size_t offset=(batch_.arguments.size()+15)&~size_t(15);
    if(offset>limit || record->arguments.size()>limit-offset ||
       record->resources.size()>UINT32_MAX-batch_.resources.size())
      throw std::length_error("Resident material arena exceeds shader offset range");
    resourceBase=uint32_t(batch_.resources.size());
    batch_.resources.insert(batch_.resources.end(),record->resources.begin(),record->resources.end());
    batch_.arguments.resize(offset,0);
    batch_.arguments.insert(batch_.arguments.end(),record->arguments.begin(),record->arguments.end());
    std::memcpy(batch_.arguments.data()+offset+OVR_MATERIAL_RESOURCE_BASE*4,&resourceBase,4);
    if(!commonRecords_ && shaderClass==UINT32_MAX) {
      if(batch_.shaderClasses.size()>=UINT32_MAX)
        throw std::length_error("Too many material shader classes");
      shaderClass=uint32_t(batch_.shaderClasses.size());
      batch_.shaderClasses.push_back(mdl::commonDiffuseShader());
    }
    const mdl::DiffuseRecord mapped{commonRecords_ ? record->kind : shaderClass,
                                    uint32_t(offset/4)};
    shared.emplace(record,mapped);
    batch_.records[i]=mapped;
  }
  if(!commonRecords_ && !shared.empty()) {
    // Remove placeholder source used to assemble the other slots. Different
    // numeric resident records share one class and existing MDL classes stay.
    std::vector<uint32_t> remap(batch_.shaderClasses.size(),UINT32_MAX);
    std::vector<std::string> used;
    for(auto &record:batch_.records) {
      auto &index=remap.at(record.shaderClass);
      if(index==UINT32_MAX) {
        index=uint32_t(used.size());
        used.push_back(std::move(batch_.shaderClasses[record.shaderClass]));
      }
      record.shaderClass=index;
    }
    batch_.shaderClasses=std::move(used);
  }
}
} // namespace ovr::materials
