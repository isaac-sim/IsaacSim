// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Backend binding contract for assembled material programs. The image array
// shares the ordinary texture set; sRGB views require unit resource gamma.
// Instance indices refer to the submitted frame's instance array, not compact
// work indices or persistent scene IDs. All offsets are validated before upload.
#define OVR_MATERIAL_INSTANCE_BINDINGS 1
#define OVR_MATERIAL_TEXTURES_DECLARED 1
layout(set=1,binding=0,std430) readonly buffer MaterialArguments {uint materialWords[];};
layout(set=1,binding=1,std430) readonly buffer MaterialResources {uint materialResources[];};
struct MaterialInstanceRecord {uvec2 mapping;vec2 uvScale;vec2 uvOffset;};
layout(set=1,binding=2,std430) readonly buffer MaterialInstances {MaterialInstanceRecord instanceMaterialRecords[];};
layout(set=1,binding=3) uniform sampler2D textures[];
#extension GL_GOOGLE_include_directive : require
#include "material_image_sample.glsl"
uint ovrMaterialInstance();
vec2 ovrMaterialUvScale() {return instanceMaterialRecords[ovrMaterialInstance()].uvScale;}
uint ovrMdlArgumentWord(uint i) {return materialWords[i];}
uint ovrMdlResourceWord(uint i) {return materialResources[i];}
vec4 ovrMdlImageTexel(uint i,ivec2 p) {return texelFetch(textures[nonuniformEXT(i)],p,0);}
uint ovrMaterialArgumentBase() {return instanceMaterialRecords[ovrMaterialInstance()].mapping.x;}
uint ovrMaterialClass() {return instanceMaterialRecords[ovrMaterialInstance()].mapping.y;}
vec2 ovrMaterialUv(vec2 uv) {
    MaterialInstanceRecord record=instanceMaterialRecords[ovrMaterialInstance()];
    return uv*record.uvScale+record.uvOffset;
}
