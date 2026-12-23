// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "material_scene.h"
#include <algorithm>
#include <cstring>
#include <ovr/mdl/common.h>
#include <ovr/mdl/raster_shader.h>
#include <limits>
#include <stdexcept>
#include <unordered_map>
namespace ovr::materials {
namespace {
bool blended(const mdl::DiffuseProgram &program) {
  const auto &opacity=program.opacity;
  if(opacity.expression) return true;
  if(!opacity.compact) return opacity.constant[0]<1.f;
  // Prove coverage from the bound expression, never from sampled texture
  // pixels. Filtering can make a binary texture fractional; a comparison or
  // binary-valued select after filtering still produces exact coverage.
  const auto graph=mdl::specializeCompact(*opacity.compact,program.bindings.textures.size());
  std::vector<uint8_t> binary(graph.nodes.size());
  for(size_t i=0;i<graph.nodes.size();++i) {
    const auto& node=graph.nodes[i];
    if(node.components!=1) continue;
    using Op=mdl::CompactOp;
    switch(node.op) {
    case Op::Constant:
      binary[i]=node.value[0]==0.f || node.value[0]==1.f;
      break;
    case Op::Less: case Op::LessEqual: case Op::Greater:
    case Op::GreaterEqual: case Op::Equal: case Op::NotEqual:
      binary[i]=1;
      break;
    case Op::Select:
      binary[i]=binary[node.inputs[1]] && binary[node.inputs[2]];
      break;
    case Op::Saturate:
      binary[i]=binary[node.inputs[0]];
      break;
    default: break;
    }
  }
  return !binary[graph.output];
}
std::shared_ptr<const mdl::DiffuseProgram> commonProgram() {
  static const auto program=[] {
    auto result=std::make_shared<mdl::DiffuseProgram>();
    result->baseColor.constant={1,1,1,1};
    return result;
  }();
  return program;
}
} // namespace
std::optional<std::vector<MaterialSlot>> commonDiffuseSlots(std::span<const MaterialSlot> slots) {
  std::vector<MaterialSlot> result(slots.begin(), slots.end());
  std::unordered_map<const mdl::DiffuseProgram *,std::shared_ptr<const mdl::ProgramBindings>> packets;
  for (auto &slot : result) {
    if (slot.rasterProgram || slot.collected) return std::nullopt;
    if (!slot.program) continue;
    if (slot.resident || slot.common.bindings || slot.common.kind)
      throw std::invalid_argument("Material slot has multiple packet owners");
    auto [packet,inserted]=packets.try_emplace(slot.program.get());
    if (inserted) {
      auto bindings=mdl::prepareCommonRecord(*slot.program);
      if (!bindings) return std::nullopt;
      packet->second=std::make_shared<const mdl::ProgramBindings>(std::move(*bindings));
    }
    slot.blending=blended(*slot.program);
    slot.common={packet->second,OVR_MATERIAL_INSTANCE_DIFFUSE};
    slot.program.reset();
  }
  return result;
}
std::vector<uint8_t> MaterialScene::blendPipelineClasses(
    std::span<const float> opacityThresholds) const {
  if(commonRecords_ || opacityThresholds.size()!=blending_.size())
    throw std::invalid_argument("Blend pipeline demand requires specialized material thresholds");
  std::vector<uint8_t> result(batch_.shaderClasses.size());
  for(size_t i=0;i<blending_.size();++i)
    if(blending_[i] && !(opacityThresholds[i]>0))
      result.at(batch_.records.at(i).shaderClass)=1;
  return result;
}
MaterialScene::MaterialScene(std::span<const std::shared_ptr<const mdl::DiffuseProgram>> programs)
    : batch_(mdl::prepareSharedDiffuseBatch(programs)) {
  blending_.reserve(programs.size());
  programmed_.assign(programs.size(),1);
  for (const auto &program : programs) {
    blending_.push_back(blended(*program));
  }
  classifyCoverage();
}
MaterialScene::MaterialScene(std::span<const MaterialSlot> slots, uint32_t imageBase,
                             bool rasterLit, MaterialEvaluation evaluation)
    : commonRecords_(evaluation==MaterialEvaluation::CommonRecords) {
  for(const auto& slot:slots)
    if(slot.collected) throw std::invalid_argument("Unresolved scene material image references");
  if(commonRecords_) {
    std::vector<mdl::CommonMaterialSlot> records;
    records.reserve(slots.size());
    for(const auto &slot:slots) {
      if(slot.program || slot.rasterProgram)
        throw std::invalid_argument("Common scene contains a specialized program");
      if(slot.resident && (slot.common.bindings || slot.common.kind))
        throw std::invalid_argument("Material slot has multiple packet owners");
      records.push_back(slot.common);
      programmed_.push_back(bool(slot.common.bindings) || bool(slot.resident));
      blending_.push_back(slot.blending);
      uvTransforms_.push_back(slot.uvTransform);
    }
    batch_=mdl::prepareCommonMaterialBatch(records);
    for(auto &resource:batch_.resources) {
      if(resource.image==UINT32_MAX) continue;
      if(resource.image>=UINT32_MAX-imageBase)
        throw std::length_error("Material image index exceeds texture array");
      resource.image+=imageBase;
    }
    appendResidentRecords(slots,imageBase);
    classifyCoverage();
    return;
  }
  std::vector<mdl::MaterialProgramSlot> programs;
  const bool rasterPrograms=rasterLit || std::any_of(slots.begin(),slots.end(),
      [](const auto& slot) {return bool(slot.rasterProgram);});
  programs.reserve(slots.size());
  programmed_.reserve(slots.size());
  bool hasCommon=false;
  const auto common=commonProgram();
  for (const auto &slot:slots) {
    if(slot.common.bindings || slot.common.kind)
      throw std::invalid_argument("Specialized scene contains a common packet");
    if (slot.program && slot.rasterProgram)
      throw std::invalid_argument("Material slot has both diffuse and raster programs");
    if (slot.resident && (slot.program || slot.rasterProgram))
      throw std::invalid_argument("Material slot has multiple program owners");
    if (slot.resident && rasterPrograms)
      throw std::invalid_argument("Resident raster records require common evaluation");
    const bool commonSlot=!slot.program && !slot.rasterProgram && !slot.resident;
    programmed_.push_back(!commonSlot);
    uvTransforms_.push_back(slot.uvTransform);
    const mdl::DiffuseProgram *direct=slot.program ? slot.program.get() :
                                      slot.rasterProgram.get();
    hasCommon|=commonSlot;
    programs.push_back({slot.program ? slot.program :
                        (commonSlot || slot.resident ? common : nullptr),slot.rasterProgram});
    // Fractional or unknown program opacity may blend. A positive Instance threshold still
    // selects cutout coverage; common slots retain their legacy classification.
    blending_.push_back(slot.rasterProgram ? blended(*slot.rasterProgram) :
                        slot.program ? blended(*slot.program) : slot.blending);
  }
  batch_=mdl::prepareSharedMaterialBatch(programs);
  if(hasCommon) {
    if(batch_.shaderClasses.size()>=UINT32_MAX)
      throw std::length_error("Too many material shader classes");
    auto source=mdl::assembleDiffuseShader(*common).source;
    const auto version=source.find('\n');
    if(version==source.npos || !source.starts_with("#version "))
      throw std::logic_error("Common material version directive missing");
    source.insert(version+1,"#define OVR_STANDARD_MATERIAL 1\n");
    const auto commonClass=uint32_t(batch_.shaderClasses.size());
    batch_.shaderClasses.push_back(std::move(source));
    for(size_t i=0;i<slots.size();++i)
      if(!slots[i].program && !slots[i].rasterProgram && !slots[i].resident)
        batch_.records[i].shaderClass=commonClass;
    // The placeholder class may be shared with a real constant MDL material.
    // Keep only classes referenced after assigning the distinct common shader.
    std::vector<uint32_t> remap(batch_.shaderClasses.size(),UINT32_MAX);
    std::vector<std::string> used;
    used.reserve(batch_.shaderClasses.size());
    for(auto &record:batch_.records) {
      auto &index=remap[record.shaderClass];
      if(index==UINT32_MAX) {
        index=uint32_t(used.size());
        used.push_back(std::move(batch_.shaderClasses[record.shaderClass]));
      }
      record.shaderClass=index;
    }
    batch_.shaderClasses=std::move(used);
  }
  for(auto &resource:batch_.resources) {
    if(resource.image==UINT32_MAX) continue;
    if(resource.image>=UINT32_MAX-imageBase)
      throw std::length_error("Material image index exceeds texture array");
    resource.image+=imageBase;
  }
  appendResidentRecords(slots,imageBase);
  std::vector<const mdl::RasterProgram *> rasterClasses(
      batch_.shaderClasses.size(),nullptr);
  for(size_t i=0;i<slots.size();++i)
    if(slots[i].rasterProgram)
      rasterClasses[batch_.records[i].shaderClass]=slots[i].rasterProgram.get();
  if(rasterLit || std::any_of(rasterClasses.begin(),rasterClasses.end(),
                             [](const auto *program) {return program!=nullptr;}))
    rasterDispatchSource_=mdl::assembleRasterDispatchShader(rasterClasses);
  classifyCoverage();
}
void MaterialScene::classifyCoverage() {
  // This owner assembled every record with the fixed diffuse header, including
  // generated Lit and resident packets. Classify once per material generation;
  // frame publication only maps the retained result into instance order.
  needsCoverage_.assign(batch_.records.size(),0);
  for(size_t i=0;i<batch_.records.size();++i) {
    if(!programmed_[i]) continue; // Legacy Instance fields own fallback coverage.
    const size_t offset=size_t(batch_.records[i].argumentWord)*4;
    if(offset>batch_.arguments.size() ||
       batch_.arguments.size()-offset<OVR_MATERIAL_HEADER_WORDS*4)
      throw std::logic_error("Prepared material coverage header is incomplete");
    float opacity;
    uint32_t expression;
    std::memcpy(&opacity,batch_.arguments.data()+offset+3*4,4);
    std::memcpy(&expression,batch_.arguments.data()+offset+
                           OVR_MATERIAL_OPACITY_OFFSET*4,4);
    needsCoverage_[i]=opacity!=1.f || expression!=0;
  }
}
std::vector<Texture> MaterialScene::textures() const {
  std::vector<Texture> result;
  result.reserve(batch_.images.size());
  for (const auto &image : batch_.images) {
    const auto format=image->format==mdl::ProgramTextureFormat::Rgba8Unorm
        ? TextureFormat::Rgba8 : TextureFormat::Rgba32Float;
    result.push_back({image->width,image->height,image->pixels,false,{},format});
  }
  return result;
}
MaterialInstanceRecords MaterialScene::instances(std::span<const uint32_t> indices) const {
  for(auto index:indices)
    if(index>=batch_.records.size()) throw std::invalid_argument("Instance material outside prepared scene");
  MaterialInstanceRecords result;
  result.argumentWords.reserve(indices.size());
  result.shaderClasses.reserve(indices.size());
  result.blending.reserve(indices.size());
  result.needsCoverage.reserve(indices.size());
  for(auto index:indices) {
    result.argumentWords.push_back(batch_.records[index].argumentWord);
    result.shaderClasses.push_back(batch_.records[index].shaderClass);
    result.blending.push_back(blending_[index]);
    result.needsCoverage.push_back(needsCoverage_[index]);
    if(!uvTransforms_.empty()) result.uvTransforms.push_back(uvTransforms_[index]);
  }
  return result;
}
} // namespace ovr::materials
