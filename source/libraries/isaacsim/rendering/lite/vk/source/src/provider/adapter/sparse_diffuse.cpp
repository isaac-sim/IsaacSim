// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "material_worker.h"
#include <ovr/mdl/common.h>
#include <ovr/detail/material_record_layout.h>
#ifdef OVR_BUILD_MDL
namespace ovr::provider::adapter {
bool prepareSparseDiffuse(const GpuMaterialParams& material,
    ovr::materials::MaterialSlot& slot,BackgroundTextureDecoder& decoder,uint32_t imageBase,
    std::vector<BackgroundFallbackTexture>& images,const std::function<bool()>& cancelled) {
    bool tiled=false;
    for(int role:{0,6})if(material.tex_indices[role]>=0)
        tiled|=decoder.tiled(uint32_t(material.tex_indices[role]));
    if(!tiled)return false;
    if(material.use_vertex_color && material.tex_indices[0]<0)
        throw std::runtime_error("Tiled diffuse material requires constant or textured base color");
    auto record=std::make_shared<ovr::materials::ResidentMaterialRecord>();
    record->kind=OVR_MATERIAL_INSTANCE_DIFFUSE;
    ovr::mdl::DiffuseProgram constants;
    std::copy_n(material.base_color,3,constants.baseColor.constant.begin());
    constants.opacity.constant[0]=material.opacity*material.base_color[3];
    record->arguments=ovr::mdl::prepareCommonRecord(constants)->arguments;
    record->resources.push_back({UINT32_MAX,0,0,std::bit_cast<uint32_t>(1.f)});
    const auto resource=[&](BackgroundFallbackTexture image) {
        auto found=std::find_if(images.begin(),images.end(),[&](const auto& old) {
            return old.image==image.image && old.srgb==image.srgb;
        });
        const size_t index=size_t(found-images.begin());
        if(found==images.end())images.push_back(std::move(image));
        if(index>=UINT32_MAX-imageBase)throw std::length_error("Too many tiled images");
        const auto& view=images[index];
        record->resources.push_back({imageBase+uint32_t(index),view.image->width,
                                     view.image->height,std::bit_cast<uint32_t>(1.f)});
        return uint32_t(record->resources.size()-1);
    };
    const auto append=[&](uint32_t header,const std::vector<uint32_t>& words) {
        const size_t offset=(record->arguments.size()+15)&~size_t(15);
        if(offset>INT32_MAX || words.size()>(INT32_MAX-offset)/4)
            throw std::length_error("Sparse material packet exceeds address range");
        record->arguments.resize(offset+words.size()*4);
        std::memcpy(record->arguments.data()+offset,words.data(),words.size()*4);
        const uint32_t address=uint32_t(offset);
        std::memcpy(record->arguments.data()+header*4,&address,4);
    };
    for(int role:{0,6}) {
        const int index=material.tex_indices[role];
        if(index<0)continue;
        if(!decoder.contains(uint32_t(index)))
            throw std::runtime_error("Tiled diffuse material has an uncaptured image");
        ovr::mdl::CommonLookup lookup;
        lookup.sampling=ovr::mdl::TextureSampling::NativeFootprint;
        lookup.uv[1].coordinate=1;
        if(decoder.tiled(uint32_t(index))) {
            // Resident geometry already contains the fallback material's UV
            // transform. Recover its tile coordinate, then flip within the tile.
            lookup.uv[1].count=1;
            lookup.uv[1].steps[0]={ovr::mdl::UvOperation::ReverseSubtract,1};
            lookup.tiles.emplace();lookup.flipTileV=true;
            for(auto& [source,image]:decoder.readTiles(uint32_t(index),cancelled))
                lookup.tiles->push_back({source.u,source.v,resource(std::move(image))});
        } else {
            lookup.sample.texture=resource(decoder.read(uint32_t(index),false,false));
            lookup.sample.wrapU=lookup.sample.wrapV=1;
        }
        if(role==0) {
            ovr::mdl::CommonColor color;
            color.texture=std::move(lookup);
            std::copy_n(material.base_color,3,color.colors[0].begin());
            append(OVR_MATERIAL_COLOR_OFFSET,ovr::mdl::packCommon(color,record->resources.size()));
        } else {
            if(material.opacity_texture_channel<0 || material.opacity_texture_channel>3)
                throw std::runtime_error("Invalid tiled opacity channel");
            ovr::mdl::CommonScalar opacity;
            opacity.lookup=std::move(lookup);opacity.mode=ovr::mdl::CommonScalarMode::Range;
            opacity.channel=uint32_t(material.opacity_texture_channel);
            opacity.high=material.opacity*material.base_color[3];
            append(OVR_MATERIAL_OPACITY_OFFSET,ovr::mdl::packCommon(opacity,record->resources.size()));
        }
    }
    slot.program.reset();slot.common={};slot.collected.reset();
    slot.resident=std::move(record);slot.uvTransform={1,1,0,0};
    slot.blending=material.opacity*material.base_color[3]<1 || material.tex_indices[6]>=0;
    return true;
}
} // namespace ovr::provider::adapter
#endif
