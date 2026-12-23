// SPDX-License-Identifier: Apache-2.0
#include "context.h"
#include "direct_material.h"
#include <ovr/mdl/common.h>
#include <ovr/detail/material_record_layout.h>
#include <cmath>
#include <cstdlib>
#include <string>
#include <numbers>

namespace ovr::provider::collection {
std::shared_ptr<const ovr::materials::CollectedMaterialRecord> direct_material_record(
    const ovr::source::SceneReadContext& context, const std::string& shader,
    const MaterialCoordinates& coordinates, const GpuMaterialParams& material) {
    float colorBias[4]{};
    const auto& colorSource=coordinates.textures[TEX_DIFFUSE_COLOR];
    if(!colorSource.image.empty())
        read_color4(context,colorSource.image,"inputs:bias",colorBias);
    const bool hasColorBias=colorBias[0]!=0 || colorBias[1]!=0 || colorBias[2]!=0;
    // The ordinary texture path samples with REPEAT. An explicitly authored
    // black, clamp or mirror wrap needs this record's per-lookup sampler, and
    // so does an unauthored one (useMetadata): with no wrap metadata in the
    // image, UsdUVTexture specifies black, and RTX renders black outside
    // [0,1] (extended/materials/wrap_modes). OVR_UNAUTHORED_WRAP=repeat keeps
    // such textures on the ordinary REPEAT path.
    static const bool unauthoredBlack=[] {
        const char* value=std::getenv("OVR_UNAUTHORED_WRAP");
        return !(value && std::string(value)=="repeat");
    }();
    bool authoredWrap=false;
    for(int slot:{TEX_DIFFUSE_COLOR,TEX_OPACITY,TEX_NORMAL,TEX_ROUGHNESS,TEX_METALLIC,TEX_EMISSIVE_COLOR}) {
        const auto& source=coordinates.textures[slot];
        if(material.tex_indices[slot]<0 || source.image.empty()) continue;
        for(const char* input:{"inputs:wrapS","inputs:wrapT"}) {
            const auto value=read_material_token(context,source.image,input);
            authoredWrap|=value=="black" || value=="clamp" || value=="mirror" ||
                (unauthoredBlack && (value.empty() || value=="useMetadata"));
        }
    }
    if(authoredWrap && (read_str_attr(context,shader,"info:id")!="UsdPreviewSurface" ||
                        material.use_specular_workflow))
        authoredWrap=false;
    if(!coordinates.transformed() && !hasColorBias && !authoredWrap) return {};
    if(coordinates.textures[TEX_OCCLUSION].affine)
        throw std::runtime_error("Transformed occlusion requires an occlusion lookup record: "+shader);
    const bool surface=coordinates.textures[TEX_NORMAL].affine ||
        coordinates.textures[TEX_ROUGHNESS].affine || coordinates.textures[TEX_METALLIC].affine ||
        coordinates.textures[TEX_EMISSIVE_COLOR].affine;
    if(surface && material.use_specular_workflow)
        throw std::runtime_error("Direct surface records require metallic workflow: "+shader);
    if(read_str_attr(context,shader,"info:id")!="UsdPreviewSurface")
        throw std::runtime_error("Direct lookup record requires UsdPreviewSurface: "+shader);
    auto record=std::make_shared<ovr::materials::CollectedMaterialRecord>();
    ovr::mdl::RasterProgram constants;
    std::copy_n(material.base_color,3,constants.baseColor.constant.begin());
    constants.opacity.constant[0]=material.opacity*material.base_color[3];
    if(surface) {
        const auto squared=[](float v) { v=std::clamp(v,0.f,1.f);return v*v; };
        constants.roughness.constant[0]=squared(material.roughness);
        constants.metallic.constant[0]=material.metallic;
        if(!std::isfinite(material.ior) || material.ior<=0)
            throw std::runtime_error("Material IOR must be finite and positive: "+shader);
        const double f=(double(material.ior)-1)/(double(material.ior)+1);
        constants.specular.constant[0]=float(f*f/.08);
        constants.coat.constant[0]=material.clearcoat;
        constants.coatRoughness.constant[0]=squared(material.clearcoat_roughness);
        for(size_t c=0;c<3;++c)
            constants.emission.constant[c]=material.emissive_color[c]*material.emissive_color[3]*
                std::numbers::pi_v<float>;
        record->kind=OVR_MATERIAL_INSTANCE_RASTER;
        record->arguments=ovr::mdl::prepareCommonRecord(constants)->arguments;
    } else record->arguments=ovr::mdl::prepareCommonRecord(
        static_cast<const ovr::mdl::DiffuseProgram&>(constants))->arguments;
    record->images.push_back({});
    const auto property=[&](uint32_t channel) {
        uint32_t table;
        std::memcpy(&table,record->arguments.data()+OVR_MATERIAL_SURFACE_OFFSET*4,4);
        return table/4+channel*OVR_MATERIAL_PROPERTY_WORDS+OVR_MATERIAL_PROPERTY_OFFSET;
    };
    const auto append=[&](uint32_t header,const std::vector<uint32_t>& words) {
        const size_t offset=(record->arguments.size()+15)&~size_t(15);
        if(offset>INT32_MAX || words.size()>(INT32_MAX-offset)/4)
            throw std::length_error("Direct material record exceeds shader address range");
        record->arguments.resize(offset+words.size()*4);
        std::memcpy(record->arguments.data()+offset,words.data(),words.size()*4);
        const uint32_t address=uint32_t(offset);
        std::memcpy(record->arguments.data()+header*4,&address,4);
    };
    const auto wrap=[&](const std::string& image,const char* input) -> uint32_t {
        const auto value=read_material_token(context,image,input);
        // The ordinary decoded-image registry does not retain wrap metadata.
        // USD specifies black when no wrap metadata is available.
        if(value.empty() || value=="useMetadata" || value=="black") return 3;
        if(value=="repeat") return 1;
        if(value=="clamp") return 0;
        if(value=="mirror") return 2;
        throw std::runtime_error("Unsupported texture wrapping: "+image+"."+input+"="+value);
    };
    for(int slot:{TEX_DIFFUSE_COLOR,TEX_OPACITY,TEX_NORMAL,TEX_ROUGHNESS,TEX_METALLIC,TEX_EMISSIVE_COLOR}) {
        if(!surface && slot!=TEX_DIFFUSE_COLOR && slot!=TEX_OPACITY) continue;
        if(material.tex_indices[slot]<0) continue;
        const auto& source=coordinates.textures[slot];
        if(source.image.empty())
            throw std::runtime_error("Missing direct texture source: "+shader);
        // The raster material slots resolve their own sparse UDIM images
        // after interpolation. Keep them out of the ordinary image program.
        if(material.udim[slot].bounds[2]>0 || material.udim_scale_u!=1 || material.udim_scale_v!=1 ||
           g_pending_udim.count(material.tex_indices[slot]))
            return {};
        ovr::mdl::CommonLookup lookup;
        lookup.sampling=ovr::mdl::TextureSampling::NativeFootprint;
        lookup.sample={uint32_t(record->images.size()),
                       wrap(source.image,"inputs:wrapS"),wrap(source.image,"inputs:wrapT")};
        record->images.push_back({material.tex_indices[slot]});
        lookup.uv[1].coordinate=1;
        if(source.affine) {
            // Vertices and ordinary images both reverse authored V. Convert
            // F * authoredTransform * F once; leave geometry/other maps alone.
            const auto& a=*source.affine;
            lookup.affine={{{a[0][0],-a[0][1],a[0][1]+a[0][2]},
                            {-a[1][0],a[1][1],1-a[1][1]-a[1][2]}}};
        }
        float scale[4]{1,1,1,1};
        read_color4(context,source.image,"inputs:scale",scale);
        float bias[4]{};
        read_color4(context,source.image,"inputs:bias",bias);
        if(slot==TEX_NORMAL) {
            if(source.output!="outputs:rgb")
                throw std::runtime_error("Direct normal lookup requires RGB output: "+source.image);
            ovr::NormalTextureConversion conversion;
            std::copy_n(scale,3,conversion.scale.begin());
            std::copy_n(bias,3,conversion.bias.begin());
            for(size_t c=0;c<3;++c)
                if(!std::isfinite(conversion.scale[c]) || !std::isfinite(conversion.bias[c]))
                    throw std::runtime_error("Nonfinite normal texture reader coefficients: "+source.image);
            if(lookup.sample.wrapU==3 || lookup.sample.wrapV==3) {
                double length=0;
                for(float value:conversion.bias)length+=double(value)*value;
                conversion.encodedZero={0,0,1};
                if(length>1e-20)
                    for(size_t c=0;c<3;++c)
                        conversion.encodedZero[c]=float(conversion.bias[c]/std::sqrt(length));
            }
            record->images.back().normal=conversion;
            ovr::mdl::CommonNormal normal;
            normal.preparedMoments=true;
            normal.preparedZero=conversion.encodedZero;
            normal.lookup=lookup;
            append(property(OVR_MATERIAL_NORMAL),ovr::mdl::packCommon(normal,record->images.size()));
        } else if(slot==TEX_DIFFUSE_COLOR || slot==TEX_EMISSIVE_COLOR) {
            if(source.output!="outputs:rgb")
                throw std::runtime_error("Direct color lookup requires RGB output: "+source.image);
            ovr::mdl::CommonColor color;
            color.texture=lookup;
            std::copy_n(scale,3,color.colors[0].begin());
            if(slot==TEX_EMISSIVE_COLOR)
                for(size_t c=0;c<3;++c) { color.colors[0][c]*=std::numbers::pi_v<float>;bias[c]*=std::numbers::pi_v<float>; }
            if(bias[0]!=0 || bias[1]!=0 || bias[2]!=0) {
                color.mode=ovr::mdl::CommonColorMode::TextureScaleBias;
                std::copy_n(bias,3,color.colors[1].begin());
            }
            append(slot==TEX_DIFFUSE_COLOR ? OVR_MATERIAL_COLOR_OFFSET : property(OVR_MATERIAL_EMISSION),
                   ovr::mdl::packCommon(color,record->images.size()));
        } else {
            ovr::mdl::CommonScalar scalar;
            scalar.mode=ovr::mdl::CommonScalarMode::Range;
            scalar.lookup=lookup;
            const auto channel=texture_output_channel(source.image+"."+source.output,-1);
            if(channel<0) throw std::runtime_error("Unsupported direct scalar texture output: "+source.image+"."+source.output);
            scalar.channel=uint32_t(channel);
            const float factor=slot==TEX_OPACITY ? material.base_color[3] : 1.f;
            scalar.low=bias[channel]*factor;
            scalar.high=(bias[channel]+scale[channel])*factor;
            scalar.square=slot==TEX_ROUGHNESS;
            scalar.clampOutput=slot==TEX_ROUGHNESS || slot==TEX_METALLIC;
            const auto header=slot==TEX_OPACITY ? OVR_MATERIAL_OPACITY_OFFSET :
                property(slot==TEX_ROUGHNESS ? OVR_MATERIAL_ROUGHNESS : OVR_MATERIAL_METALLIC);
            append(header,ovr::mdl::packCommon(scalar,record->images.size()));
        }
    }
    return record;
}
} // namespace ovr::provider::collection
