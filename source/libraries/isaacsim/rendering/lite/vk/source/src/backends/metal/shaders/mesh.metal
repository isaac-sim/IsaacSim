// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <metal_stdlib>
#include "../../../../include/ovr/detail/udim.h"
#include "../../../../include/ovr/detail/surface_identity_layout.h"
using namespace metal;

// Material, shadow, environment and SSAO paths parallel the Vulkan shaders.
// Textures bind directly to the fragment
// texture table as an array (no argument buffer); OVR_MAX_TEXTURES must match
// kMaxTextures in renderer.mm.
#define OVR_MAX_TEXTURES 96

constant float PI = 3.141592653589793;

// Opacity evaluation is a function-constant specialization: the opaque pipeline
// variants set it false (materialAlpha returns 1, no discard), the opacity
// variants set it true. Mirrors the Vulkan `evaluateOpacity` spec constant.
constant bool evaluateOpacity [[function_constant(0)]];

// Same one-based page offsets as sparse_udim.glsl. Resolve inside
// the fragment, keeping derivatives of the continuous mesh coordinates.
static float4 materialImage(array<texture2d<float>, OVR_MAX_TEXTURES> textures,
                            sampler samp, int index, float2 uv, float4 missing) {
  if (index < OVR_UDIM_TAG) return textures[index].sample(samp, uv);
  float2 dx = dfdx(uv), dy = dfdy(uv);
  float2 st(uv.x, 1.0f - uv.y);
  if (!all(st >= float2(0)) || !all(st < float2(OVR_UDIM_COLUMNS, OVR_UDIM_ROWS))) return missing;
  int table = index & OVR_UDIM_TABLE_MASK;
  uint2 cell(st);
  if (cell.x >= textures[table].get_width() || cell.y >= textures[table].get_height()) return missing;
  float code = textures[table].read(cell).r;
  if (!(code > 0 && code <= 1)) return missing;
  int tile = int(code * 255.0f + .5f);
  if (tile < 1 || tile > 1 + ((index >> OVR_UDIM_COUNT_SHIFT) & 63)) return missing;
  uv = st - float2(cell);
  uv.y = 1.0f - uv.y;
  float2 halfTexel = .5f / float2(textures[table + tile].get_width(), textures[table + tile].get_height());
  uv = clamp(uv, halfTexel, 1.0f - halfTexel);
  return textures[table + tile].sample(samp, uv, gradient2d(dx, dy));
}

static float materialAlpha(float3 params, int2 map, float2 uv,
                           array<texture2d<float>, OVR_MAX_TEXTURES> textures,
                           sampler samp) {
  if (!evaluateOpacity)
    return 1.0;
  // params: x = scalar opacity, y = binary cutoff (0 blends), z = tint alpha.
  float sampled = map.x >= 0 ? materialImage(textures, samp, map.x, uv, float4(0))[map.y] : 1.0;
  float coverage = params.x * sampled;
  if (params.z <= 0.0 || coverage <= 0.0 ||
      (params.y > 0.0 && coverage < params.y))
    discard_fragment();
  return clamp(params.z * coverage, 0.0, 1.0);
}

struct VertexIn {
  float3 position [[attribute(0)]];
  float3 color [[attribute(1)]];
  float4 col0 [[attribute(2)]];
  float4 col1 [[attribute(3)]];
  float4 col2 [[attribute(4)]];
  float4 col3 [[attribute(5)]];
  float4 tint [[attribute(6)]];
  float3 normal [[attribute(7)]];
  float4 surface [[attribute(8)]];
  float4 emission [[attribute(9)]];
  float2 uv [[attribute(10)]];
  int4 textureIndices [[attribute(11)]];  // base, roughness, metallic, normal
  float4 pbr [[attribute(15)]];
  float4 textureParams [[attribute(12)]]; // roughnessChan, metallicChan, roughScale, roughBias
  float4 factors [[attribute(13)]];       // x = authored occlusion
  int4 extraTextures [[attribute(14)]];   // occlusion, emissive, opacity, opacityChannel
};

struct VertexOut {
  float4 position [[position]];
  float3 vertexColor;
  float3 worldPosition;
  float3 derivativePosition;
  float3 worldNormal;
  float4 surface [[flat]];
  float4 emission [[flat]];
  float materialOcclusion [[flat]];
  float2 texcoord;
  int4 textureIndices [[flat]];
  float4 pbr [[flat]];
  float normalMipVariance [[flat]];
  float4 textureParams [[flat]];
  int occlusionTexture [[flat]];
  int emissiveTexture [[flat]];
  float3 opacityParams [[flat]];
  int2 opacityMap [[flat]];
  uint rasterReflection [[flat]];
};

struct Camera {
  float4x4 viewProjection;
};

// Matches ovr::Lighting field-for-field.
struct Lighting {
  float4 eye;
  float4 keyDirection;
  float4 keyRadiance;
  float4 fillDirection;
  float4 fillRadiance;
  float4 display;
  float4 background;
  float4x4 shadowMatrix;
  float4 shadowParams;
  float4 ambient;
  float4 ssao;
  float4 environmentControl;
  float4 environmentTint;
  float4 environmentRotation[3];
  float4 environmentSH[9];
  float4 environmentLobes;
  float4 environmentDiffuseControl;
  float4 environmentDiffuseRadiance;
  float4 renderControl;
  float4 displayControl; // x: 1 = no tone curve
};

// Matches the CPU FrameLighting: Lighting plus the camera matrices the SSAO
// kernels use to reconstruct world position and reproject samples.
struct FrameLighting {
  Lighting lighting;
  float4x4 viewProjection;
  float4x4 inverseViewProjection;
};

vertex VertexOut mesh_vertex(VertexIn in [[stage_in]],
                             constant Camera &camera [[buffer(2)]],
                             constant uint &rasterControl [[buffer(3)]]) {
  float4x4 model(in.col0, in.col1, in.col2, in.col3);
  float4 world = model * float4(in.position, 1.0);
  VertexOut out;
  out.position = camera.viewProjection * world;
  out.vertexColor = in.color * in.tint.rgb;
  out.worldPosition = world.xyz;
  float3 c0 = in.col0.xyz, c1 = in.col1.xyz, c2 = in.col2.xyz;
  // Preserve derivative precision independently of the instance origin.
  out.derivativePosition = c0 * in.position.x + c1 * in.position.y + c2 * in.position.z;
  float det = dot(c0, cross(c1, c2));
  out.rasterReflection =
      (rasterControl & OVR_RASTER_CORRECT_REFLECTION_BIT) != 0 && det < 0
          ? 1u : 0u;
  out.worldNormal = abs(det) > 1e-12
      ? (in.normal.x * cross(c1, c2) + in.normal.y * cross(c2, c0) +
         in.normal.z * cross(c0, c1)) / det
      : float3(0.0);
  out.surface = in.surface;
  out.emission = in.emission;
  out.materialOcclusion = in.factors.x;
  out.texcoord = in.uv;
  out.textureIndices = in.textureIndices;
  out.textureParams = in.textureParams;
  out.pbr = in.pbr;
  out.normalMipVariance = in.factors.w;
  out.occlusionTexture = in.extraTextures.x;
  out.emissiveTexture = in.extraTextures.y;
  out.opacityParams = float3(in.factors.y, in.factors.z, in.tint.w);
  out.opacityMap = int2(in.extraTextures.z, in.extraTextures.w);
  return out;
}

// Depth-only shadow pass: transform by the light's view-projection (bound as
// Camera at buffer 2, holding lighting.shadowMatrix). Reuses VertexIn/the main
// vertex descriptor; only position and the transform columns are read.
struct ShadowCamera { float4x4 viewProjection; float4 depth; };

vertex float4 shadow_vertex(VertexIn in [[stage_in]],
                            constant ShadowCamera &light [[buffer(2)]]) {
  float4x4 model(in.col0, in.col1, in.col2, in.col3);
  float4 clip=light.viewProjection*model*float4(in.position,1);
  if(light.depth.y>0) clip.z=light.depth.x*clip.w+light.depth.y;
  return clip;
}

// Cutout-capable shadow variant: carries the opacity parameters so the fragment
// can discard the same texels that vanish from the camera image.
struct ShadowOpacityOut {
  float4 position [[position]];
  float2 texcoord;
  float3 opacityParams [[flat]];
  int2 opacityMap [[flat]];
};

// Camera depth retains mesh_vertex's position arithmetic without lighting.
vertex ShadowOpacityOut camera_depth_vertex(VertexIn in [[stage_in]],
                                             constant Camera &camera [[buffer(2)]]) {
  float4x4 model(in.col0, in.col1, in.col2, in.col3);
  float4 world = model * float4(in.position, 1);
  ShadowOpacityOut out;
  out.position = camera.viewProjection * world;
  out.texcoord = in.uv;
  out.opacityParams = float3(in.factors.y, in.factors.z, in.tint.w);
  out.opacityMap = int2(in.extraTextures.z, in.extraTextures.w);
  return out;
}

vertex ShadowOpacityOut shadow_opacity_vertex(VertexIn in [[stage_in]],
                                              constant ShadowCamera &light [[buffer(2)]]) {
  float4x4 model(in.col0, in.col1, in.col2, in.col3);
  ShadowOpacityOut out;
  out.position=light.viewProjection*model*float4(in.position,1);
  if(light.depth.y>0) out.position.z=light.depth.x*out.position.w+light.depth.y;
  out.texcoord = in.uv;
  out.opacityParams = float3(in.factors.y, in.factors.z, in.tint.w);
  out.opacityMap = int2(in.extraTextures.z, in.extraTextures.w);
  return out;
}

fragment void
shadow_opacity_fragment(ShadowOpacityOut in [[stage_in]],
                        array<texture2d<float>, OVR_MAX_TEXTURES> textures [[texture(0)]],
                        sampler samp [[sampler(0)]]) {
  materialAlpha(in.opacityParams, in.opacityMap, in.texcoord, textures, samp);
}

static float3 safeNormalize(float3 value, float3 fallback) {
  float magnitude = dot(value, value);
  return magnitude > 1e-20 ? value * rsqrt(magnitude) : fallback;
}

#include "../../../shaders/pbr.h"
#define OVR_CLUSTER_SHADING
#include "../../../shaders/cluster.h"
#include "../../../shaders/lighting_lut.h"
#include "../../../shaders/area_light.h"
#include "../../../shaders/diffuse_light.h"
static float3 direct(float3 L, float3 radiance, float3 N, float3 V, float3 base,
                     float roughness, float metallic, float3 materialPbr, float3 energy) {
  return pbrDirect(L,N,V,base,roughness,metallic,materialPbr,energy)*radiance;
}

#include "../../../shaders/environment.h"
// Display tone curve (ovr::ToneCurve): fitted ACES, or a clamp for None.
static float3 toneCurve(float3 linear,constant Lighting& lighting) {
  if(lighting.displayControl.x>.5)return clamp(linear,float3(0),float3(1));
  return clamp((linear*(2.51*linear+.03))/(linear*(2.43*linear+.59)+.14),float3(0),float3(1));
}
static float3 environmentDirection(float3 d,constant Lighting& lighting) {
  return float3(dot(lighting.environmentRotation[0].xyz,d),dot(lighting.environmentRotation[1].xyz,d),dot(lighting.environmentRotation[2].xyz,d));
}
static float3 environmentSample(float3 d,float roughness,constant Lighting& lighting,
    array<texture2d<float>,OVR_MAX_TEXTURES> textures,sampler samp) {
  int index=int(lighting.environmentControl.x);
  float lod=min(environmentSpecularLod(roughness,lighting.environmentControl.z),float(textures[index].get_num_mip_levels()-1));
  float height=float(textures[index].get_height(uint(ceil(lod))));
  float2 uv=float2(atan2(d.z,d.x)/(2*PI)+.5,acos(clamp(d.y,-1.0,1.0))/PI);
  uv.y=clamp(uv.y,.5/height,1-.5/height);
  return textures[index].sample(samp,uv,level(lod)).rgb;
}
static float4 environmentDfg(float nv,float roughness,constant Lighting& lighting,
    array<texture2d<float>,OVR_MAX_TEXTURES> textures,sampler samp,
    device const float4* lightingData) {
  int index=int(lighting.environmentControl.y);
  float2 halfTexel=.5/float2(textures[index].get_width(),textures[index].get_height());
  float4 value=textures[index].sample(samp,clamp(float2(nv,roughness),halfTexel,1-halfTexel),level(0.0));
  // Correct only the unsampled grazing footprint of prepared GGX tables,
  // preserving their first sample and the authored response of legacy tables.
  if(value.z<=-1.0 && nv<halfTexel.x) {
    float2 energy=max(value.xy+lightingBrdf(nv,roughness,lightingData).xy
        -lightingBrdf(halfTexel.x,roughness,lightingData).xy,float2(0));
    value.xy=energy/max(1.0,energy.x+energy.y);
  }
  return value;
}
#include "../../../shaders/environment_lobes.h"
static float3 environmentDiffuseIrradiance(float3 d,float coat,constant Lighting& lighting,
    array<texture2d<float>,OVR_MAX_TEXTURES> textures,sampler samp) {
  if(lighting.environmentDiffuseControl.x>=0) {
    int index=int(lighting.environmentDiffuseControl.x);
    float2 size=float2(textures[index].get_width(),textures[index].get_height());
    float2 angular=float2(atan2(d.z,d.x)/(2*PI)+.5,acos(clamp(d.y,-1.0,1.0))/PI);
    float2 texel=angular*float2(size.x,size.y-1);
    // Use the correction's full-precision weights, not quantized sampler weights.
    uint2 lower=uint2(floor(texel)),extent=uint2(size);
    uint x0=lower.x%extent.x,x1=(x0+1)%extent.x;
    uint y0=min(lower.y,extent.y-1),y1=min(y0+1,extent.y-1);
    float2 f=fract(texel);
    float3 value=mix(
        mix(textures[index].read(uint2(x0,y0)).rgb,
            textures[index].read(uint2(x1,y0)).rgb,f.x),
        mix(textures[index].read(uint2(x0,y1)).rgb,
            textures[index].read(uint2(x1,y1)).rgb,f.x),f.y);
    value=max(value+environmentIrradianceInterpolation(d,fract(texel),
        float2(2*PI/size.x,PI/(size.y-1)),lighting.environmentSH),float3(0));
    if(coat>0) {
      int coated=int(lighting.environmentDiffuseControl.y);
      float2 coatedSize=float2(textures[coated].get_width(),textures[coated].get_height());
      float2 coatedUv=(angular*float2(coatedSize.x,coatedSize.y-1)+.5)/coatedSize;
      value=mix(value,value*clamp(textures[coated].sample(samp,coatedUv,level(0.0)).rgb,float3(0),float3(.96)),coat);
    }
    return max(value,float3(0));
  }
  return coat>0?environmentCoatedIrradiance(d,lighting.environmentSH,coat)
               :environmentIrradiance(d,lighting.environmentSH);
}
static float3 imageBasedLight(float3 N,float3 V,float3 base,float roughness,float metallic,float3 material,float ao,float4 materialDfg,device const float4* lightingData,
    constant Lighting& lighting,array<texture2d<float>,OVR_MAX_TEXTURES> textures,sampler samp) {
  float nv=pbrViewCosine(dot(N,V));
  float3 f0=mix(float3(.08*material.x),base,metallic);
  float4 dfg=environmentDfg(nv,roughness,lighting,textures,samp,lightingData);
  float3 reflectance=environmentReflectance(f0,dfg.x,dfg.y);
  float3 diffuse=float3(0);
  if(metallic<1 && lighting.environmentLobes.x>0)
    diffuse=environmentDiffuseIrradiance(environmentDirection(N,lighting),material.y,lighting,textures,samp)
      *base*(1-metallic)*(1-reflectance)*ao*lighting.environmentLobes.x;
  float3 specular=float3(0);
  if(lighting.environmentLobes.y>0 && any(reflectance>float3(0)))
    specular=environmentRadiance(N,V,roughness,dfg,environmentFresnelWeight(f0,dfg.x,dfg.y),environmentFresnelWeights(f0,dfg.x,dfg.y),lighting,textures,samp,lightingData)*reflectance
        *environmentSpecularOcclusion(nv,ao,roughness)*lighting.environmentLobes.y;
  float3 result=diffuse+specular;
  if(material.y>0) {
    float attenuation=1-material.y*pbrCoatFresnel(nv);
    specular*=environmentCoatTransmission(f0,material.y,materialDfg.x,materialDfg.y,materialDfg.z,materialDfg.w);
    result=(diffuse+specular)*attenuation;
    if(lighting.environmentLobes.y>0) {
      float4 coatDfg=environmentDfg(nv,material.z,lighting,textures,samp,lightingData);
      float coatWeight=environmentFresnelWeight(float3(.04),coatDfg.x,coatDfg.y);
      result+=environmentRadiance(N,V,material.z,coatDfg,coatWeight,float3(coatWeight),lighting,textures,samp,lightingData)*material.y*(.04*coatDfg.x+coatDfg.y)
          *environmentSpecularOcclusion(nv,ao,material.z)*lighting.environmentLobes.y;
    }
  }
  return result*lighting.environmentTint.rgb;
}

static float3 srgb(float3 value) {
  return select(12.92 * value, 1.055 * pow(value, float3(1.0 / 2.4)) - 0.055,
                value > float3(0.0031308));
}

static float keyVisibility(float3 worldPosition, float3 N, float3 L,
                           constant Lighting &lighting, depth2d<float> shadowMap,
                           sampler shadowSampler) {
  if (lighting.shadowParams.z < 0.5)
    return 1.0;
  float4 lp = lighting.shadowMatrix * float4(worldPosition, 1.0);
  lp += lighting.shadowMatrix * float4(N * lighting.shadowParams.y * abs(lp.w), 0.0);
  if (abs(lp.w) < 1e-6)
    return 1.0;
  float3 ndc = lp.xyz / lp.w;
  if (any(ndc < float3(-1.0, -1.0, 0.0)) || any(ndc > float3(1.0)))
    return 1.0;
  // Shadow map is rendered with a normal Metal viewport (+ndc.y -> top row),
  // so v is flipped relative to the Vulkan positive-height shadow pass.
  float2 uv = float2(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
  float b = lighting.shadowParams.x;
  float bias = max(b * (1.0 - max(dot(N, L), 0.0)), b * 0.35);
  float2 step = 1.0 / float2(shadowMap.get_width(), shadowMap.get_height());
  float lit = 0.0;
  for (int y = -1; y <= 1; ++y)
    for (int x = -1; x <= 1; ++x) {
      float2 tap = uv + float2(x, y) * 1.2 * step;
      float weight = (x == 0 ? 6.0 : 5.0) * (y == 0 ? 6.0 : 5.0);
      bool inside=all(tap>=float2(0)) && all(tap<=float2(1));
      lit += weight * (inside?shadowMap.sample_compare(shadowSampler, tap, ndc.z - bias):1.0);
    }
  return mix(1.0 - lighting.shadowParams.w, 1.0, lit / 256.0);
}

#include "../../../shaders/light_shadow.h"
static float perspectiveShadowTap(uint view,float2 samplePosition,float2 uv,float2 gradient,
                                  float z,float resolution,float bias,depth2d_array<float> atlas) {
  int2 start=int2(floor(samplePosition));
  float2 f=fract(samplePosition),wx=float2(1-f.x,f.x),wy=float2(1-f.y,f.y);
  float sum=0;
  for(int y=0;y<2;++y)for(int x=0;x<2;++x) {
    int2 pixel=clamp(start+int2(x,y),int2(0),int2(int(resolution)-1));
    float2 center=(float2(pixel)+.5)/resolution;
    // Empty far-depth texels cannot occlude an extrapolated receiver.
    float depth=clamp(z+dot(gradient,(center-uv)*float2(2,-2))+bias,0.0,1.0);
    sum+=wx[x]*wy[y]*(depth>=atlas.read(uint2(pixel),view)?1:0);
  }
  return sum;
}
static float lightShadowPcf(uint view,float3 ndc,float3 N,float resolution,float3 depthParameters,float3 worldPosition,bool reversed,
                            constant float4x4* matrices,depth2d_array<float> atlas,sampler comparison,float3 receiverDx,float3 receiverDy) {
  if(any(abs(ndc.xy)>float2(1)) || ndc.z<0 || ndc.z>1)return 1;
  // Metal's shadow image has the opposite Y convention to Vulkan.
  float2 uv=float2(ndc.x,-ndc.y)*.5+.5;
  float2 gradient=lightShadowGradient(matrices[view],ndc,N,depthParameters,reversed);
  float bias=lightShadowDepthBias(matrices[view],worldPosition,ndc,depthParameters,gradient,resolution,reversed);
  float direction=reversed?-1:1;
  float2 position=uv*resolution-.5,fraction=fract(position);
  if(reversed) {
    float2 variance=lightShadowVariance(matrices[view],worldPosition,ndc,receiverDx,receiverDy,resolution);
    if(all(variance<=float2(0)))
      return perspectiveShadowTap(view,position,uv,gradient,ndc.z,resolution,bias,atlas);
    // Match Vulkan's four strata, flipping Y for Metal's atlas convention.
    float2 radius=min(float2(3),sqrt(max(float2(0),variance)))*.4472135955;
    float a=perspectiveShadowTap(view,position+radius*float2(-3,1),uv,gradient,ndc.z,resolution,bias,atlas);
    float b=perspectiveShadowTap(view,position+radius*float2(-1,-3),uv,gradient,ndc.z,resolution,bias,atlas);
    float c=perspectiveShadowTap(view,position+radius*float2(1,3),uv,gradient,ndc.z,resolution,bias,atlas);
    float d=perspectiveShadowTap(view,position+radius*float2(3,-1),uv,gradient,ndc.z,resolution,bias,atlas);
    return (a+b+c+d)*.25;
  }
  int2 start=int2(floor(position))-1;
  float4 wx=float4(1-fraction.x,1,1,fraction.x),wy=float4(1-fraction.y,1,1,fraction.y);
  float sum=0;
  for(int y=0;y<4;++y)for(int x=0;x<4;++x) {
    int2 pixel=clamp(start+int2(x,y),int2(0),int2(int(resolution)-1));
    float2 center=(float2(pixel)+.5)/resolution;
    float depth=clamp(ndc.z+dot(gradient,(center-uv)*float2(2,-2))-bias*direction,0.0,1.0)*direction;
    sum+=wx[x]*wy[y]*(depth<=atlas.read(uint2(pixel),view)*direction?1:0);
  }
  return sum/9;
}
#include "../../../shaders/area_shadow.h"
// prepareLights partitions directional lights before clustered local lights.
// Literal call-site flags let the compiler remove perspective work from suns.
static float lightVisibility(LightRecord light,float3 position,float3 N,float depth,bool directional,
                             constant float4x4* matrices,depth2d_array<float> atlas,sampler comparison,float3 receiverDx,float3 receiverDy) {
  if(!evaluateLightShadows || light.axisU.w<=0)return 1;
  uint first=uint(light.axisU.w)-1,count=uint(light.axisV.w)&OVR_SHADOW_VIEW_MASK;
  float resolution=float(uint(light.axisV.w)>>OVR_SHADOW_VIEW_BITS);
  if(!directional && evaluateAreaLights && light.intensityType.w>2.5)
    return areaShadowVisibility(light,position,N,resolution,atlas,comparison);
  uint cascade=directional?lightShadowCascade(light,depth):0u;
  uint view=first+(directional?cascade:count==6u?lightShadowFace(light,position):0u);
  float3 depthParameters=directional?float3(0):light.axisU.xyz;
  float3 ndc=lightShadowCoord(matrices[view],position,N,resolution,depthParameters,!directional);
  float visibility=lightShadowPcf(view,ndc,N,resolution,depthParameters,position,!directional,matrices,atlas,comparison,receiverDx,receiverDy);
  float blend=directional?lightShadowBlend(light,depth,cascade):0;
  if(blend>0) {
    float3 next=lightShadowCoord(matrices[view+1],position,N,resolution,depthParameters,!directional);
    visibility=mix(visibility,lightShadowPcf(view+1,next,N,resolution,depthParameters,position,!directional,matrices,atlas,comparison,receiverDx,receiverDy),blend);
  }
  return visibility;
}

fragment float4
mesh_fragment(VertexOut in [[stage_in]],
              bool frontFacing [[front_facing]],
              constant Lighting &lighting [[buffer(0)]],
              array<texture2d<float>, OVR_MAX_TEXTURES> textures [[texture(0)]],
              sampler samp [[sampler(0)]],
              depth2d<float> shadowMap [[texture(OVR_MAX_TEXTURES)]],
              sampler shadowSampler [[sampler(1)]],
              texture2d<float> screenOcclusion [[texture(OVR_MAX_TEXTURES + 1)]],
              sampler aoSampler [[sampler(2)]],
              constant float2 &targetSize [[buffer(1)]],
              constant ClusterParams &clusters [[buffer(2)]],
              device const LightRecord *lights [[buffer(3)]],
              device const uint *counts [[buffer(4)]],
              device const uint *indices [[buffer(5)]],
              device const float4 *lightingData [[buffer(6)]],
              constant float4x4 *shadowMatrices [[buffer(7)]],
              depth2d_array<float> lightAtlas [[texture(OVR_MAX_TEXTURES+2)]]) {
  int4 ti = in.textureIndices;
  float2 uv = in.texcoord;
  // Cutout discards below coverage; opaque variants return 1 (no discard).
  float alpha = materialAlpha(in.opacityParams, in.opacityMap, uv, textures, samp);

  float3 albedo = in.vertexColor;
  if (ti.x >= 0)
    albedo *= materialImage(textures, samp, ti.x, uv, float4(0)).rgb;
  if (lighting.renderControl.x > 1.5) {
    float3 geometric=safeNormalize(cross(dfdx(in.derivativePosition),dfdy(in.derivativePosition)),float3(0,0,1));
    float3 N=lighting.renderControl.x>2.5
        ? geometric : safeNormalize(in.worldNormal,geometric);
    if(dot(N,lighting.eye.xyz-in.worldPosition)<0)N=-N;
    // Match Vulkan's tint-only dome approximation at authored radiance.
    // Alpha 2 marks a textured dome's SH (Vulkan lighting.glsl); keep the tint here.
    float3 linear=albedo*lighting.environmentTint.rgb*min(lighting.environmentTint.a,1.0f);
    linear+=albedo*(lighting.keyRadiance.rgb*max(dot(N,safeNormalize(lighting.keyDirection.xyz,N)),0.0)
                    +lighting.fillRadiance.rgb*max(dot(N,safeNormalize(lighting.fillDirection.xyz,N)),0.0))/3.141592653589793;
    for(uint i=0;i<clusters.counts.y;++i)linear+=fastDiffuseSceneLight(lights[i],in.worldPosition,N,albedo);
    if(clusters.counts.x>clusters.counts.y) {
      uint cell=clusterIndex(in.worldPosition,in.position.xy,clusters),count=counts[cell];
      uint n=clusters.grid.x*clusters.grid.y*clusters.grid.z;
      uint offset=counts[n+cell]+counts[2*n+cell/256],capacity=n*clusters.grid.w;
      bool overflow=count>0 && (offset>=capacity || count>capacity-offset);
      uint end=overflow?clusters.counts.x-clusters.counts.y:count;
      for(uint i=0;i<end;++i) {
        uint index=overflow?i+clusters.counts.y:indices[offset+i];
        linear+=fastDiffuseSceneLight(lights[index],in.worldPosition,N,albedo);
      }
    }
    linear=max(linear,float3(0))*lighting.display.x;
    float3 mapped=toneCurve(linear,lighting);
    return float4(lighting.display.z>0?pow(mapped,float3(lighting.display.z)):srgb(mapped),alpha);
  }
  if (in.surface.z < 0.5 || lighting.renderControl.x > 0.5) {
    if(lighting.renderControl.x>.5)albedo=lighting.display.z>0?pow(max(albedo,float3(0)),float3(lighting.display.z)):srgb(max(albedo,float3(0)));
    return float4(albedo, alpha);
  }

  // Evaluate once before any divergent clustered-light loop.
  float3 receiverDx=dfdx(in.derivativePosition),receiverDy=dfdy(in.derivativePosition);
  float3 geometric = cross(receiverDx,receiverDy);
  float3 N = safeNormalize(in.worldNormal, safeNormalize(geometric, float3(0, 0, 1)));
  float3 V = safeNormalize(lighting.eye.xyz - in.worldPosition, N);
  float3 receiverNormal=safeNormalize(geometric,N);
  if(dot(receiverNormal,V)<0) receiverNormal=-receiverNormal;

  // Imported normals and UV tangents describe the authored front side. Use
  // raster facing for the complete frame before normal mapping, never the
  // perturbed normal's view cosine. Missing/singular normals retain the
  // geometric receiver fallback on either side, matching Vulkan's Lit path.
  float side=(frontFacing!=(in.rasterReflection!=0))?1.0:-1.0;
  float3 frontNormal=dot(in.worldNormal,in.worldNormal)>1e-20
      ? N : receiverNormal*side;
  N=frontNormal*side;

  float mipVariance = 0;
  if (ti.w >= 0) {
    float3 dx = dfdx(in.derivativePosition), dy = dfdy(in.derivativePosition);
    float2 ux = dfdx(uv), uy = dfdy(uv);
    float det = ux.x * uy.y - ux.y * uy.x;
    // Match Vulkan's relative singular-frame guard. Preserve the authored
    // normal instead of normalizing roundoff from an orthogonal UV plane.
    float3 frameGeometric = cross(dx, dy);
    float planeVolume = dot(frameGeometric, frontNormal);
    if (abs(det) > 1e-20 &&
        planeVolume * planeVolume > dot(frameGeometric, frameGeometric) * 1e-8) {
      int reflection = int(in.emission.w);
      float3 T = (dx * uy.y - dy * ux.y) / det;
      float3 B = (dy * ux.x - dx * uy.x) / det;
      if ((reflection & 1) != 0) T = -T;
      if ((reflection & 2) != 0) B = -B;
      T -= frontNormal * dot(T, frontNormal);
      if (dot(T, T) > 1e-20) {
        T = normalize(T);
        float handedness = dot(cross(frontNormal, T), B) < 0.0 ? -1.0 : 1.0;
        B = cross(frontNormal, T) * handedness;
        float4 normalSample = materialImage(textures, samp, ti.w, uv, float4(.5,.5,1,0));
        float3 mapN = normalSample.xyz * 2.0 - 1.0;
        if (in.normalMipVariance > 0)
          mipVariance = max(normalSample.w, 0.0) * in.surface.w * in.surface.w;
        mapN.xy *= in.surface.w;
        N = safeNormalize(float3x3(T*side, B*side, frontNormal*side) * mapN, N);
      }
    }
  }
  float3 base = max(albedo, float3(0.0));
  float roughness = in.surface.x, metallic = in.surface.y;
  if (ti.y >= 0) {
    float4 s = materialImage(textures, samp, ti.y, uv, float4(0));
    roughness = s[int(in.textureParams.x)] * in.textureParams.z + in.textureParams.w;
  }
  if (ti.z >= 0) {
    float4 s = materialImage(textures, samp, ti.z, uv, float4(0));
    // Channel, plus 4 * thousandths of a constant blend's scale; surface.y the bias.
    int code = int(in.textureParams.y);
    metallic = s[code & 3];
    if (code >= 4) metallic = in.surface.y + metallic * float(code >> 2) * 0.001;
  }
  roughness = clamp(roughness, 0.04, 1.0);
  metallic = clamp(metallic, 0.0, 1.0);

  float3 materialPbr=in.pbr.xyz;
  if(in.pbr.w>=0) materialPbr=materialImage(textures, samp, int(in.pbr.w), in.texcoord, float4(0)).rgb;
  materialPbr=clamp(materialPbr,float3(0,0,.04),float3(12.5,1,1));
  float3 normalDx=dfdx(N), normalDy=dfdy(N);
  float normalVariance=mipVariance+.5*(dot(normalDx,normalDx)+dot(normalDy,normalDy));
  roughness=pbrFilteredRoughness(roughness,normalVariance);
  materialPbr.z=pbrFilteredRoughness(materialPbr.z,normalVariance);
  float4 materialDfg=lightingBrdf(pbrViewCosine(dot(N,V)),roughness,lightingData);
  float3 energy=pbrCompensation(mix(float3(.08*materialPbr.x),base,metallic),materialDfg.x+materialDfg.y);
  float3 linear = float3(0);
  if(any(lighting.fillRadiance.rgb != float3(0))) {
    float3 fillL = safeNormalize(lighting.fillDirection.xyz, N);
    linear = lighting.display.w > 0.5
        ? pbrDiffuse(fillL,N,V,base,metallic,materialPbr)*lighting.fillRadiance.rgb
        : direct(fillL, lighting.fillRadiance.rgb, N, V, base, roughness, metallic, materialPbr,energy);
  }
  if(any(lighting.keyRadiance.rgb != float3(0))) {
    float3 keyL = safeNormalize(lighting.keyDirection.xyz, N);
    float keyVis = keyVisibility(in.worldPosition, receiverNormal, keyL, lighting, shadowMap,
                                 shadowSampler);
    linear += direct(keyL, lighting.keyRadiance.rgb, N, V, base, roughness,
                     metallic, materialPbr, energy) * keyVis;
  }
  AreaReceiver areaReceiver=prepareAreaReceiver(N,V,base,roughness,metallic,materialPbr,energy,lightingData);
  for(uint i=0;i<clusters.counts.y;++i)
    {
      float3 contribution=sceneLight(lights[i],in.worldPosition,N,V,base,roughness,metallic,materialPbr,energy,areaReceiver);
      if(evaluateLightShadows && max(max(contribution.x,contribution.y),contribution.z)>0)
        contribution*=lightVisibility(lights[i],in.worldPosition,receiverNormal,dot(clusters.depthRow,float4(in.worldPosition,1)),true,shadowMatrices,lightAtlas,shadowSampler,receiverDx,receiverDy);
      linear+=contribution;
    }
  if(clusters.counts.x>clusters.counts.y) {
    uint cell=clusterIndex(in.worldPosition,in.position.xy,clusters),count=counts[cell];
    uint n=clusters.grid.x*clusters.grid.y*clusters.grid.z;
    uint offset=counts[n+cell]+counts[2*n+cell/256],capacity=n*clusters.grid.w;
    bool overflow=count>0 && (offset>=capacity || count>capacity-offset);
    uint end=overflow?clusters.counts.x-clusters.counts.y:count;
    for(uint i=0;i<end;++i) {
      uint index=overflow?i+clusters.counts.y:indices[offset+i];
      {
        float3 contribution=sceneLight(lights[index],in.worldPosition,N,V,base,roughness,metallic,materialPbr,energy,areaReceiver);
        if(evaluateLightShadows && max(max(contribution.x,contribution.y),contribution.z)>0)
          contribution*=lightVisibility(lights[index],in.worldPosition,receiverNormal,dot(clusters.depthRow,float4(in.worldPosition,1)),false,shadowMatrices,lightAtlas,shadowSampler,receiverDx,receiverDy);
        linear+=contribution;
      }
    }
  }

  float3 F0 = mix(float3(.08 * materialPbr.x), base, metallic);
  float3 F = F0 + (1.0 - F0) * pow(clamp(1.0 - pbrViewCosine(dot(N, V)), 0.0, 1.0), 5.0);
  float3 diffuse = (1.0 - F) * (1.0 - metallic);
  float hemisphere = clamp(N.z * 0.5 + 0.5, 0.0, 1.0);
  float ao = in.materialOcclusion;
  if (in.occlusionTexture >= 0)
    ao *= materialImage(textures, samp, in.occlusionTexture, uv, float4(0)).r;
  if (lighting.ssao.x > 0.0)
    ao *= mix(1.0,
              screenOcclusion.sample(aoSampler, in.position.xy / targetSize).r,
              lighting.ssao.w);
  if(lighting.environmentControl.w>.5)
    linear += imageBasedLight(N,V,base,roughness,metallic,materialPbr,ao,materialDfg,lightingData,lighting,textures,samp);
  else
  linear += (diffuse * base * mix(1.4, 2.5, hemisphere) + F * 0.4) *
            lighting.fillRadiance.rgb * lighting.ambient.x * ao;

  float3 emitted = max(in.emission.rgb, float3(0.0));
  if (in.emissiveTexture >= 0)
    emitted *= materialImage(textures, samp, in.emissiveTexture, uv, float4(0)).rgb;
  linear += emitted;
  linear *= lighting.display.x;

  float3 mapped = toneCurve(linear, lighting);
  float3 displayColor = lighting.display.z > 0.0
      ? pow(mapped, float3(lighting.display.z))
      : srgb(mapped);
  if (lighting.display.y > 0.0) {
    float hazeDistance = length(lighting.eye.xyz - in.worldPosition) / lighting.display.y;
    float haze = clamp((hazeDistance - 1.125) / 5.0, 0.0, 1.0) * 0.55;
    displayColor = mix(displayColor, lighting.background.rgb, haze);
  }
  return float4(displayColor, alpha);
}

// ---- Screen-space ambient occlusion (M3) ----------------------------------
// Depth/normal prepass, then a half-resolution compute pass and a depth-aware
// blur. Ports ao.vert/ao.frag/ssao.comp/ao_blur.comp. The uv->ndc reconstruction
// keeps the GLSL `1 - uv.y*2` form: Metal's normal viewport puts +ndc.y at the
// top row (uv.y=0), the same layout the Vulkan negative-height pass produced.

struct AoVertexOut {
  float4 position [[position]];
  float3 worldNormal;
  float2 texcoord;
  float3 opacityParams [[flat]];
  int2 opacityMap [[flat]];
};

vertex AoVertexOut ao_vertex(VertexIn in [[stage_in]],
                             constant Camera &camera [[buffer(2)]]) {
  float4x4 model(in.col0, in.col1, in.col2, in.col3);
  AoVertexOut out;
  out.position = camera.viewProjection * model * float4(in.position, 1.0);
  float3 c0 = in.col0.xyz, c1 = in.col1.xyz, c2 = in.col2.xyz;
  float det = dot(c0, cross(c1, c2));
  out.worldNormal = abs(det) > 1e-12
      ? (in.normal.x * cross(c1, c2) + in.normal.y * cross(c2, c0) +
         in.normal.z * cross(c0, c1)) / det
      : float3(0.0);
  out.texcoord = in.uv;
  out.opacityParams = float3(in.factors.y, in.factors.z, in.tint.w);
  out.opacityMap = int2(in.extraTextures.z, in.extraTextures.w);
  return out;
}

fragment float4
ao_fragment(AoVertexOut in [[stage_in]],
            array<texture2d<float>, OVR_MAX_TEXTURES> textures [[texture(0)]],
            sampler samp [[sampler(0)]]) {
  materialAlpha(in.opacityParams, in.opacityMap, in.texcoord, textures, samp);
  float3 n = in.worldNormal;
  return float4(dot(n, n) > 1e-20 ? normalize(n) : float3(0.0), 1.0);
}

static float3 aoRelativePosition(float2 uv, float depth, constant FrameLighting &L) {
  float4 p = L.inverseViewProjection *
             float4(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, depth, 1.0);
  return p.xyz / p.w;
}

// Nearest depth belongs to the fetched texel center.
static float3 aoDepthPosition(float2 uv, float depth, uint2 depthSize,
                              constant FrameLighting &L) {
  float2 size = float2(depthSize);
  float2 pixel = clamp(floor(uv * size), float2(0), size - 1);
  return aoRelativePosition((pixel + .5) / size, depth, L);
}

static float3 aoCameraForward(constant FrameLighting &L) {
  return normalize(aoRelativePosition(float2(0.5), 0.25, L) -
                   aoRelativePosition(float2(0.5), 0.75, L));
}

kernel void ssao(uint2 gid [[thread_position_in_grid]],
                 depth2d<float> cameraDepth [[texture(0)]],
                 texture2d<float> cameraNormal [[texture(1)]],
                 texture2d<float, access::write> outputAO [[texture(2)]],
                 constant FrameLighting &L [[buffer(0)]],
                 sampler samp [[sampler(0)]]) {
  uint2 size = uint2(outputAO.get_width(), outputAO.get_height());
  if (gid.x >= size.x || gid.y >= size.y)
    return;
  float2 uv = (float2(gid) + 0.5) / float2(size);
  const uint2 depthSize(cameraDepth.get_width(), cameraDepth.get_height());
  float z = cameraDepth.sample(samp, uv);
  float ao = 1.0;
  float3 N = cameraNormal.sample(samp, uv).xyz;
  if (L.lighting.ssao.x > 0.0 && z > 0.0 && dot(N, N) > 1e-8) {
    N = normalize(N);
    float3 P = aoDepthPosition(uv, z, depthSize, L);
    float3 right = normalize(aoRelativePosition(float2(0.75, 0.5), 0.5, L) -
                             aoRelativePosition(float2(0.25, 0.5), 0.5, L));
    float3 up = normalize(cross(right, aoCameraForward(L)));
    uint2 tile = gid & uint2(3u);
    float angle = float(tile.x + tile.y * 4u) * (6.28318530718 / 16.0);
    float3 rv = right * cos(angle) + up * sin(angle);
    float3 T = rv - N * dot(rv, N);
    if (dot(T, T) < 1e-8)
      T = abs(N.z) < 0.9 ? float3(0, 0, 1) : float3(1, 0, 0);
    T = normalize(T - N * dot(T, N));
    float3x3 basis(T, cross(N, T), N);
    float occ = 0.0;
    for (int i = 0; i < 16; ++i) {
      float u1 = fract(float(i) * 0.7548776662 + 0.5);
      float u2 = fract(float(i) * 0.5698402909 + 0.5);
      float phi = 6.28318530718 * u2;
      float t = (float(i) + 0.5) / 16.0;
      float3 k = float3(cos(phi) * sqrt(u1), sin(phi) * sqrt(u1),
                        sqrt(1.0 - u1)) * (0.3 + 0.7 * t * t);
      float3 samplePosition = P + (basis * k) * L.lighting.ssao.x;
      float4 clip = L.viewProjection * float4(samplePosition, 1.0);
      if (clip.w <= 0.0)
        continue;
      float2 suv = clip.xy / clip.w * float2(0.5, -0.5) + 0.5;
      if (any(suv < float2(0.0)) || any(suv > float2(1.0)))
        continue;
      float sz = cameraDepth.sample(samp, suv);
      if (sz <= 0.0)
        continue;
      float3 d = aoDepthPosition(suv, sz, depthSize, L) - P;
      float len = length(d);
      if (len < 1e-5)
        continue;
      float cosine = dot(N, d / len);
      if (cosine <= L.lighting.ssao.y)
        continue;
      occ += cosine * clamp(1.0 - len * len / (L.lighting.ssao.x * L.lighting.ssao.x),
                            0.0, 1.0);
    }
    ao = clamp(1.0 - occ / 16.0 * L.lighting.ssao.z, 0.0, 1.0);
  }
  outputAO.write(float4(ao), gid);
}

kernel void ao_blur(uint2 gid [[thread_position_in_grid]],
                    texture2d<float> rawAO [[texture(0)]],
                    depth2d<float> cameraDepth [[texture(1)]],
                    texture2d<float, access::write> outputAO [[texture(2)]],
                    texture2d<float> cameraNormal [[texture(3)]],
                    constant FrameLighting &L [[buffer(0)]],
                    sampler samp [[sampler(0)]]) {
  uint2 size = uint2(outputAO.get_width(), outputAO.get_height());
  if (gid.x >= size.x || gid.y >= size.y)
    return;
  float2 uv = (float2(gid) + 0.5) / float2(size);
  const uint2 depthSize(cameraDepth.get_width(), cameraDepth.get_height());
  float z = cameraDepth.sample(samp, uv);
  float sum = 0.0, weight = 0.0;
  if (L.lighting.ssao.x > 0.0 && z < 1.0) {
    float3 forward = aoCameraForward(L);
    float center = dot(aoDepthPosition(uv, z, depthSize, L), forward);
    float3 normal=cameraNormal.sample(samp,uv).xyz;
    float depthScale=max(L.lighting.ssao.x*.1,abs(center)*.001);
    for (int y = -2; y <= 2; ++y)
      for (int x = -2; x <= 2; ++x) {
        if(abs(x)+abs(y)>2) continue;
        float2 tap = clamp(uv + float2(x, y) / float2(size),
                           0.5 / float2(size), 1.0 - 0.5 / float2(size));
        float depth = cameraDepth.sample(samp, tap);
        if (depth >= 1.0)
          continue;
        float other = dot(aoDepthPosition(tap, depth, depthSize, L), forward);
        float agreement=max(dot(normal,cameraNormal.sample(samp,tap).xyz),0.0);
        float delta=(other-center)/depthScale;
        float spatial=(x==0 && y==0)?4:((abs(x)+abs(y)==1)?2:1);
        float w=spatial*exp2(-delta*delta)*pow(agreement,8.0);
        sum += rawAO.sample(samp, tap).r*w;
        weight += w;
      }
  }
  outputAO.write(float4(weight > 0.0 ? sum / weight : 1.0), gid);
}

// One threadgroup per local light. Metal's tracked resources order the count
// clear, atomic assignment and subsequent fragment reads across encoders.
static void build_cluster_list(constant ClusterParams &clusters,
                               device const LightRecord *lights,
                               device atomic_uint *counts,device uint *indices,
                               uint group,uint lane,bool writeIndices) {
  uint light=group+clusters.counts.y;
  if(light>=clusters.counts.x) return;
  ClusterBounds b=clusterBounds(lights[light],clusters);
  if(!b.intersects) return;
  uint3 extent=b.hi-b.lo+uint3(1);
  uint volume=extent.x*extent.y*extent.z;
  for(uint i=lane;i<volume;i+=64) {
    uint3 cell=b.lo+uint3(i%extent.x,(i/extent.x)%extent.y,i/(extent.x*extent.y));
    uint cluster=(cell.z*clusters.grid.y+cell.y)*clusters.grid.x+cell.x;
    uint offset=atomic_fetch_add_explicit(&counts[cluster],1,memory_order_relaxed);
    if(writeIndices) {
      uint n=clusters.grid.x*clusters.grid.y*clusters.grid.z;
      uint base=atomic_load_explicit(&counts[n+cluster],memory_order_relaxed)+
                atomic_load_explicit(&counts[2*n+cluster/256],memory_order_relaxed);
      uint capacity=n*clusters.grid.w;
      if(base<capacity && offset<capacity-base) indices[base+offset]=light;
    }
  }
}
kernel void assign_clusters(constant ClusterParams &clusters [[buffer(0)]],
                            device const LightRecord *lights [[buffer(1)]],
                            device atomic_uint *counts [[buffer(2)]],
                            device uint *indices [[buffer(3)]],
                            uint3 group [[threadgroup_position_in_grid]],
                            uint lane [[thread_index_in_threadgroup]]) {
  build_cluster_list(clusters,lights,counts,indices,group.x,lane,true);
}
kernel void count_clusters(constant ClusterParams &clusters [[buffer(0)]],
                           device const LightRecord *lights [[buffer(1)]],
                           device atomic_uint *counts [[buffer(2)]],
                           device uint *indices [[buffer(3)]],
                           uint3 group [[threadgroup_position_in_grid]],
                           uint lane [[thread_index_in_threadgroup]]) {
  build_cluster_list(clusters,lights,counts,indices,group.x,lane,false);
}
kernel void prefix_clusters(constant ClusterParams &clusters [[buffer(0)]],
                            device uint *counts [[buffer(2)]],
                            uint3 group [[threadgroup_position_in_grid]],
                            uint lane [[thread_index_in_threadgroup]]) {
  threadgroup uint scan[256];
  uint i=group.x*256+lane;
  uint n=clusters.grid.x*clusters.grid.y*clusters.grid.z,cap=n*clusters.grid.w+1;
  scan[lane]=i<n?counts[i]:0;
  threadgroup_barrier(mem_flags::mem_threadgroup);
  for(uint stride=1;stride<256;stride*=2) {
    uint value=lane>=stride?scan[lane-stride]:0;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    scan[lane]=min(scan[lane]+value,cap);
    threadgroup_barrier(mem_flags::mem_threadgroup);
  }
  if(i<n) counts[n+i]=lane==0?0:scan[lane-1];
  if(lane==255) counts[2*n+group.x]=scan[255];
}
kernel void prefix_cluster_groups(constant ClusterParams &clusters [[buffer(0)]],
                                  device uint *counts [[buffer(2)]]) {
  uint n=clusters.grid.x*clusters.grid.y*clusters.grid.z,cap=n*clusters.grid.w+1;
  uint sum=0;
  for(uint group=0;group<(n+255)/256;++group) {
    uint value=counts[2*n+group]; counts[2*n+group]=sum;
    sum=min(sum+value,cap);
  }
}
