// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Fixed common-material model. Include material_record_layout.h and
// texture_filter.glsl first. The consumer owns storage and image access.
// Offsets are words, except the root/property offsets explicitly stored in bytes.
// Resource bases are explicit: evaluating another material cannot mutate the
// caller's texture context (important for nested source/receiver evaluations).
#ifndef OVR_COMMON_MATERIAL_RECORD_SOURCE
#define OVR_COMMON_MATERIAL_RECORD_SOURCE
uint ovrCommonWord(uint at);
uint ovrCommonResourceWord(uint at);
vec4 ovrCommonImageTexel(uint image,ivec2 position);

// Footprints are explicit: compute/source queries may supply a point, while
// raster callers supply derivatives before divergent material selection.
// The lookup decoder selects policy once. Specialized legacy expressions carry
// a constant false tag so their shaders cannot retain native filtering code.
struct OvrCommonCoordinates { vec2 value; vec2 dx; vec2 dy; bool nativeFilter; };
OvrCommonCoordinates ovrCommonCoordinates(vec2 uv,vec2 dx,vec2 dy) {
    return OvrCommonCoordinates(uv,dx,dy,false);
}
OvrCommonCoordinates ovrCommonCoordinates(vec2 uv) {
    return ovrCommonCoordinates(uv,vec2(0),vec2(0));
}
#ifdef OVR_COMMON_COORDINATES
OvrCommonCoordinates OVR_COMMON_COORDINATES(vec2 uv);
#else
#define OVR_COMMON_COORDINATES ovrCommonCoordinates
#endif
#ifdef OVR_COMMON_NATIVE_SAMPLE
vec4 OVR_COMMON_NATIVE_SAMPLE(uint image,uint samplerBase,ivec2 wrap,
                             vec2 uv,vec2 dx,vec2 dy);
#endif

vec4 ovrCommonFloats(uint at) {
    return uintBitsToFloat(uvec4(ovrCommonWord(at),ovrCommonWord(at+1u),
                                ovrCommonWord(at+2u),ovrCommonWord(at+3u)));
}
float ovrCommonUvMultiply(float value,float parameter){return value*parameter;}
float ovrCommonUvAdd(float value,float parameter){return value+parameter;}
float ovrCommonUvSubtract(float value,float parameter){return value-parameter;}
float ovrCommonUvReverseSubtract(float value,float parameter){return parameter-value;}
float ovrCommonUvDivide(float value,float parameter){return value/parameter;}
float ovrCommonUvStep(float value,float parameter,uint operation) {
    if(operation==OVR_COMMON_UV_MULTIPLY)return ovrCommonUvMultiply(value,parameter);
    if(operation==OVR_COMMON_UV_ADD)return ovrCommonUvAdd(value,parameter);
    if(operation==OVR_COMMON_UV_SUBTRACT)return ovrCommonUvSubtract(value,parameter);
    if(operation==OVR_COMMON_UV_REVERSE_SUBTRACT)return ovrCommonUvReverseSubtract(value,parameter);
    return ovrCommonUvDivide(value,parameter);
}
float ovrCommonAxis(vec2 uv,uint at) {
    uint header=ovrCommonWord(at),coordinate=header&3u;
    float value=coordinate<2u ? uv[coordinate] : uintBitsToFloat(ovrCommonWord(at+1u));
    uint count=(header>>2u)&7u;
    for(uint i=0u;i<min(count,OVR_COMMON_UV_STEPS);++i)
        value=ovrCommonUvStep(value,uintBitsToFloat(ovrCommonWord(at+2u+i)),
                              (header>>(5u+3u*i))&7u);
    return value;
}
vec2 ovrCommonAffineUv(vec2 uv,uint at) {
    vec3 point=vec3(uv,1);
    return vec2(dot(ovrCommonFloats(at+OVR_COMMON_LOOKUP_AFFINE_ROWS).xyz,point),
                dot(ovrCommonFloats(at+OVR_COMMON_LOOKUP_AFFINE_ROWS+4u).xyz,point));
}
vec2 ovrCommonUv(vec2 uv,uint at) {
    if((ovrCommonWord(at+3u)&OVR_COMMON_LOOKUP_AFFINE)!=0u)
        uv=ovrCommonAffineUv(uv,at);
    return vec2(ovrCommonAxis(uv,at+OVR_COMMON_LOOKUP_U),
                ovrCommonAxis(uv,at+OVR_COMMON_LOOKUP_V));
}
// All supported coordinate operations are affine. Decode each ordered axis
// once for its value and both derivatives; do not traverse its record three times.
vec3 ovrCommonAxisFootprint(OvrCommonCoordinates uv,uint at) {
    uint header=ovrCommonWord(at),coordinate=header&3u;
    vec3 value=coordinate<2u ? vec3(uv.value[coordinate],uv.dx[coordinate],uv.dy[coordinate])
                            : vec3(uintBitsToFloat(ovrCommonWord(at+1u)),0,0);
    for(uint i=0u;i<min((header>>2u)&7u,OVR_COMMON_UV_STEPS);++i) {
        uint operation=(header>>(5u+3u*i))&7u;
        float parameter=uintBitsToFloat(ovrCommonWord(at+2u+i));
        if(operation==OVR_COMMON_UV_MULTIPLY)value*=parameter;
        else if(operation==OVR_COMMON_UV_ADD)value.x+=parameter;
        else if(operation==OVR_COMMON_UV_SUBTRACT)value.x-=parameter;
        else if(operation==OVR_COMMON_UV_REVERSE_SUBTRACT) {
            value.x=parameter-value.x;value.yz=-value.yz;
        } else value/=parameter;
    }
    return value;
}
OvrCommonCoordinates ovrCommonUv(OvrCommonCoordinates uv,uint at) {
    if((ovrCommonWord(at+3u)&OVR_COMMON_LOOKUP_NATIVE)==0u)
        return ovrCommonCoordinates(ovrCommonUv(uv.value,at));
    if((ovrCommonWord(at+3u)&OVR_COMMON_LOOKUP_AFFINE)!=0u) {
        // Preserve the original value's dot-product evaluation order.
        uv.value=ovrCommonAffineUv(uv.value,at);
        vec2 row0=ovrCommonFloats(at+OVR_COMMON_LOOKUP_AFFINE_ROWS).xy;
        vec2 row1=ovrCommonFloats(at+OVR_COMMON_LOOKUP_AFFINE_ROWS+4u).xy;
        uv.dx=vec2(dot(row0,uv.dx),dot(row1,uv.dx));
        uv.dy=vec2(dot(row0,uv.dy),dot(row1,uv.dy));
    }
    vec3 u=ovrCommonAxisFootprint(uv,at+OVR_COMMON_LOOKUP_U);
    vec3 v=ovrCommonAxisFootprint(uv,at+OVR_COMMON_LOOKUP_V);
    return OvrCommonCoordinates(vec2(u.x,v.x),vec2(u.y,v.y),vec2(u.z,v.z),true);
}
#ifndef OVR_COMMON_NATIVE_SAMPLE
// Point evaluation for standalone consumers without a mip/gradient callback.
// Match native linear addressing, including border taps and negative repeats.
int ovrCommonAddress(int p,int size,int wrap) {
    if(wrap==0)return clamp(p,0,size-1);
    if(wrap==3)return p;
    int period=wrap==2 ? size*2 : size;
    int t=((p%period)+period)%period;
    return wrap==2 && t>=size ? period-1-t : t;
}
vec4 ovrCommonNativeTexel(uint image,ivec2 p,ivec2 size,ivec2 wrap) {
    p=ivec2(ovrCommonAddress(p.x,size.x,wrap.x),ovrCommonAddress(p.y,size.y,wrap.y));
    if(any(lessThan(p,ivec2(0))) || any(greaterThanEqual(p,size)))return vec4(0);
    return ovrCommonImageTexel(image,p);
}
vec4 ovrCommonNativePoint(uint image,vec2 uv,ivec2 size,ivec2 wrap) {
    vec2 p=uv*vec2(size)-.5,weight=fract(p);
    ivec2 lo=ivec2(floor(p));
    return mix(mix(ovrCommonNativeTexel(image,lo,size,wrap),
                   ovrCommonNativeTexel(image,lo+ivec2(1,0),size,wrap),weight.x),
               mix(ovrCommonNativeTexel(image,lo+ivec2(0,1),size,wrap),
                   ovrCommonNativeTexel(image,lo+ivec2(1,1),size,wrap),weight.x),weight.y);
}
#endif
vec4 ovrCommonLookup(OvrCommonCoordinates coordinates,uint at,uint resourceBase) {
    uint textureIndex=ovrCommonWord(at);
    ivec2 wrap=ivec2(ovrCommonWord(at+1u),ovrCommonWord(at+2u));
    uint flags=ovrCommonWord(at+3u);
    vec2 uv=coordinates.value;
    if((flags&OVR_COMMON_LOOKUP_TILED)!=0u) {
        // Comparisons also reject NaN, before integer conversion.
        if(!all(greaterThanEqual(uv,vec2(0))) || !all(lessThan(uv,vec2(65536))))return vec4(0);
        uvec2 tile=uvec2(floor(uv));
        uint key=(tile.y<<16u)|tile.x;
        uint table=at+OVR_COMMON_LOOKUP_WORDS+
            ((flags&OVR_COMMON_LOOKUP_AFFINE)!=0u ? OVR_COMMON_LOOKUP_AFFINE_WORDS : 0u);
        uint count=ovrCommonWord(table),lo=0u,hi=count;
        while(lo<hi) {
            uint mid=lo+(hi-lo)/2u;
            if(ovrCommonWord(table+1u+2u*mid)<key)lo=mid+1u;else hi=mid;
        }
        if(lo==count || ovrCommonWord(table+1u+2u*lo)!=key)return vec4(0);
        textureIndex=ovrCommonWord(table+2u+2u*lo);
        uv=fract(uv); wrap=ivec2(0);
        if((flags&OVR_COMMON_LOOKUP_TILE_FLIP_V)!=0u) {
            uv.y=1-uv.y; coordinates.dx.y=-coordinates.dx.y; coordinates.dy.y=-coordinates.dy.y;
        }
    }
    if(textureIndex==0u)return vec4(0);
    uint entry=(resourceBase+textureIndex)*OVR_MATERIAL_RESOURCE_WORDS;
    uint image=ovrCommonResourceWord(entry);
    uvec2 full=uvec2(ovrCommonResourceWord(entry+1u),ovrCommonResourceWord(entry+2u));
    if(image==OVR_MATERIAL_INVALID_IMAGE || any(equal(full,uvec2(0))))return vec4(0);
    if(coordinates.nativeFilter) {
#ifdef OVR_COMMON_NATIVE_SAMPLE
        uint samplerBase=ovrCommonResourceWord(resourceBase*OVR_MATERIAL_RESOURCE_WORDS+
                                               OVR_MATERIAL_NATIVE_SAMPLER_BASE);
        return OVR_COMMON_NATIVE_SAMPLE(image,samplerBase,wrap,uv,coordinates.dx,coordinates.dy);
#else
        return ovrCommonNativePoint(image,uv,ivec2(full),wrap);
#endif
    }
    if(ovrTextureClipped(uv,wrap))return vec4(0);
    float gamma=uintBitsToFloat(ovrCommonResourceWord(entry+3u));
    OvrTextureFootprint p=ovrTextureFootprint(uv,full,wrap,ovrCommonFloats(at+4u));
    vec4 a=ovrTextureDecode(ovrCommonImageTexel(image,p.lo),gamma);
    vec4 b=ovrTextureDecode(ovrCommonImageTexel(image,ivec2(p.hi.x,p.lo.y)),gamma);
    vec4 c=ovrTextureDecode(ovrCommonImageTexel(image,ivec2(p.lo.x,p.hi.y)),gamma);
    vec4 d=ovrTextureDecode(ovrCommonImageTexel(image,p.hi),gamma);
    return ovrTextureFilter(a,b,c,d,p.weight);
}

// Specialized wrappers call feature bodies directly. The generic dispatcher
// reads the same headers from records and calls those bodies. This keeps
// unrelated feature branches out of the specialized modules' driver input.
vec3 ovrCommonColorFinish(vec3 value,uint flags) {
    return (flags&OVR_COMMON_COLOR_CLAMP)!=0u ? clamp(value,0,1) : value;
}
vec3 ovrCommonColorConstant(uint at,uint flags,uint colorsOffset) {
    return ovrCommonColorFinish(ovrCommonFloats(at+colorsOffset).rgb,flags);
}
vec3 ovrCommonColorTint(OvrCommonCoordinates textureUv,uint at,uint resourceBase,
                       uint flags,uint textureOffset,uint colorsOffset) {
    vec3 value=ovrCommonFloats(at+colorsOffset).rgb;
    if(textureOffset!=0u) {
        vec3 sampled=ovrCommonLookup(textureUv,at+textureOffset,resourceBase).rgb;
        vec4 desaturation=ovrCommonFloats(at+(flags>>1u));
        if(desaturation.w!=0) {
            float luminance=sampled.x*desaturation.x;
            luminance+=sampled.y*desaturation.y;
            luminance+=sampled.z*desaturation.z;
            sampled=sampled*(1-desaturation.w)+vec3(luminance)*desaturation.w;
        }
        value*=sampled;
    }
    return ovrCommonColorFinish(value,flags);
}
vec3 ovrCommonColorScaleBias(OvrCommonCoordinates textureUv,uint at,uint resourceBase,
                            uint flags,uint textureOffset,uint colorsOffset) {
    vec3 value=ovrCommonColorTint(textureUv,at,resourceBase,
                                flags&~OVR_COMMON_COLOR_CLAMP,textureOffset,colorsOffset);
    return ovrCommonColorFinish(value+ovrCommonFloats(at+colorsOffset+4u).rgb,flags);
}
vec3 ovrCommonColorMask(OvrCommonCoordinates textureUv,OvrCommonCoordinates maskUv,uint at,uint resourceBase,
                       uint flags,uint textureOffset,uint maskOffset,uint colorsOffset) {
    vec3 value=ovrCommonFloats(at+colorsOffset).rgb;
    vec3 sampled=ovrCommonLookup(textureUv,at+textureOffset,resourceBase).rgb;
    vec3 mask=ovrCommonLookup(maskUv,at+maskOffset,resourceBase).rgb;
    return ovrCommonColorFinish(value*(1-mask)+sampled*mask,flags);
}
vec3 ovrCommonPaletteLayer(vec3 value,vec4 mask,OvrCommonCoordinates textureUv,uint at,uint resourceBase,
                           uint textureOffset,uint colorsOffset,uint layer,
                           uint textureLayer,uint maskChannel) {
    vec3 color=layer==textureLayer ? ovrCommonLookup(textureUv,at+textureOffset,resourceBase).rgb
                                  : ovrCommonFloats(at+colorsOffset+4u*(layer+1u)).rgb;
    float weight=mask[maskChannel];
    return value*(1-weight)+color*weight;
}
vec3 ovrCommonColorPalette(OvrCommonCoordinates textureUv,OvrCommonCoordinates maskUv,uint at,uint resourceBase,
                           uint flags,uint textureOffset,uint maskOffset,uint colorsOffset,
                           uint layerCount,uint textureLayer,uint maskChannels) {
    vec3 value=ovrCommonFloats(at+colorsOffset).rgb;
    vec4 mask=ovrCommonLookup(maskUv,at+maskOffset,resourceBase);
    for(uint i=0u;i<min(layerCount,4u);++i)
        value=ovrCommonPaletteLayer(value,mask,textureUv,at,resourceBase,
            textureOffset,colorsOffset,i,textureLayer,(maskChannels>>(2u*i))&3u);
    return ovrCommonColorFinish(value,flags);
}
float ovrCommonScalarInput(OvrCommonCoordinates uv,uint at,uint resourceBase,uint flags,uint channel) {
    vec4 parameters=ovrCommonFloats(at+4u);
    float value=ovrCommonLookup(uv,at+8u,resourceBase)[channel];
    if((flags&OVR_COMMON_SUBTRACT_INPUT)!=0u)value-=parameters.w;
    if((flags&OVR_COMMON_CLAMP_INPUT)!=0u)value=clamp(value,0,1);
    return value;
}
float ovrCommonScalarFinish(float value,uint flags) {
    if((flags&OVR_COMMON_CLAMP_OUTPUT)!=0u)value=clamp(value,0,1);
    if((flags&OVR_COMMON_SQUARE)!=0u)value*=value;
    return value;
}
float ovrCommonScalarConstant(uint at){return uintBitsToFloat(ovrCommonWord(at+4u));}
float ovrCommonScalarTexture(OvrCommonCoordinates uv,uint at,uint resourceBase,uint flags,uint channel) {
    return ovrCommonScalarFinish(ovrCommonScalarInput(uv,at,resourceBase,flags,channel),flags);
}
float ovrCommonScalarRange(OvrCommonCoordinates uv,uint at,uint resourceBase,uint flags,uint channel) {
    vec4 parameters=ovrCommonFloats(at+4u);
    float value=ovrCommonScalarInput(uv,at,resourceBase,flags,channel);
    return ovrCommonScalarFinish(parameters.x*(1-value)+parameters.y*value,flags);
}
float ovrCommonScalarPredicate(OvrCommonCoordinates uv,uint at,uint resourceBase,uint flags,uint channel,uint comparison) {
    vec4 parameters=ovrCommonFloats(at+4u);
    float value=ovrCommonScalarInput(uv,at,resourceBase,flags,channel);
    bool predicate;
    if(comparison==OVR_COMMON_LESS)predicate=value<parameters.z;
    else if(comparison==OVR_COMMON_LESS_EQUAL)predicate=value<=parameters.z;
    else if(comparison==OVR_COMMON_GREATER)predicate=value>parameters.z;
    else if(comparison==OVR_COMMON_GREATER_EQUAL)predicate=value>=parameters.z;
    else if(comparison==OVR_COMMON_EQUAL)predicate=value==parameters.z;
    else predicate=value!=parameters.z;
    return ovrCommonScalarFinish(predicate ? parameters.x : parameters.y,flags);
}
vec4 ovrCommonNormalMomentsValue(OvrCommonCoordinates uv,uint at,uint resourceBase,uint mode) {
    if(mode==OVR_COMMON_NORMAL_CONSTANT)return vec4(ovrCommonFloats(at+4u).xyz,0);
    if(mode==OVR_COMMON_NORMAL_MOMENTS) {
        vec4 sampleValue=ovrCommonLookup(uv,at+8u,resourceBase);
        vec3 value=sampleValue.rgb*2+ovrCommonFloats(at+4u).xyz;
        return vec4(value.x,-value.y,value.z,max(sampleValue.a,0));
    }
    if(mode==OVR_COMMON_NORMAL_RGB) {
        vec3 value=ovrCommonLookup(uv,at+8u,resourceBase).rgb*
            ovrCommonFloats(at+4u).xyz+ovrCommonFloats(at+1u).xyz;
        return vec4(value.x,-value.y,value.z,0);
    }
    vec2 xy=ovrCommonLookup(uv,at+8u,resourceBase).rg*2-1;
    float z=sqrt(clamp(1-dot(xy,xy),0,1));
    return vec4(normalize(vec3(xy.x,-xy.y,z)),0);
}
vec3 ovrCommonNormalValue(OvrCommonCoordinates uv,uint at,uint resourceBase,uint mode) {
    return ovrCommonNormalMomentsValue(uv,at,resourceBase,mode).xyz;
}
vec3 ovrCommonColorRecord(OvrCommonCoordinates uv,uint at,uint resourceBase) {
    uint mode=ovrCommonWord(at),flags=ovrCommonWord(at+1u),colorsOffset=ovrCommonWord(at+4u);
    uint textureOffset=ovrCommonWord(at+2u),maskOffset=ovrCommonWord(at+3u);
    OvrCommonCoordinates textureUv=textureOffset!=0u ? ovrCommonUv(uv,at+textureOffset) : uv;
    OvrCommonCoordinates maskUv=maskOffset!=0u ? ovrCommonUv(uv,at+maskOffset) : uv;
    if(mode==OVR_COMMON_COLOR_TINT)
        return ovrCommonColorTint(textureUv,at,resourceBase,flags,textureOffset,colorsOffset);
    if(mode==OVR_COMMON_COLOR_SCALE_BIAS)
        return ovrCommonColorScaleBias(textureUv,at,resourceBase,flags,textureOffset,colorsOffset);
    if(mode==OVR_COMMON_COLOR_MASK)
        return ovrCommonColorMask(textureUv,maskUv,at,resourceBase,flags,textureOffset,maskOffset,colorsOffset);
    if(mode==OVR_COMMON_COLOR_PALETTE)
        return ovrCommonColorPalette(textureUv,maskUv,at,resourceBase,flags,textureOffset,maskOffset,
            colorsOffset,ovrCommonWord(at+5u),ovrCommonWord(at+6u),ovrCommonWord(at+7u));
    return ovrCommonColorConstant(at,flags,colorsOffset);
}
float ovrCommonScalarRecord(OvrCommonCoordinates uv,uint at,uint resourceBase) {
    uint mode=ovrCommonWord(at);
    if(mode!=OVR_COMMON_SCALAR_CONSTANT)uv=ovrCommonUv(uv,at+8u);
    uint flags=ovrCommonWord(at+1u),channel=ovrCommonWord(at+2u);
    if(mode==OVR_COMMON_SCALAR_TEXTURE)return ovrCommonScalarTexture(uv,at,resourceBase,flags,channel);
    if(mode==OVR_COMMON_SCALAR_RANGE)return ovrCommonScalarRange(uv,at,resourceBase,flags,channel);
    if(mode==OVR_COMMON_SCALAR_PREDICATE)
        return ovrCommonScalarPredicate(uv,at,resourceBase,flags,channel,ovrCommonWord(at+3u));
    return ovrCommonScalarConstant(at);
}
vec3 ovrCommonNormalRecord(OvrCommonCoordinates uv,uint at,uint resourceBase) {
    uint mode=ovrCommonWord(at);
    if(mode!=OVR_COMMON_NORMAL_CONSTANT)uv=ovrCommonUv(uv,at+8u);
    return ovrCommonNormalValue(uv,at,resourceBase,mode);
}

// Root records preserve the existing diffuse/raster packet layout. A zero
// byte offset denotes a constant. The caller must supply a complete raster
// table before requesting its additional surface properties.
vec4 ovrCommonDiffuseRecord(OvrCommonCoordinates uv,uint base) {
    vec4 value=ovrCommonFloats(base);
    uint resources=ovrCommonWord(base+OVR_MATERIAL_RESOURCE_BASE);
    uint color=ovrCommonWord(base+OVR_MATERIAL_COLOR_OFFSET);
    uint opacity=ovrCommonWord(base+OVR_MATERIAL_OPACITY_OFFSET);
    if(color!=0u)value.rgb=ovrCommonColorRecord(uv,base+color/4u,resources);
    if(opacity!=0u)value.a=ovrCommonScalarRecord(uv,base+opacity/4u,resources);
    return value;
}
uint ovrCommonProperty(uint base,uint channel) {
    return base+ovrCommonWord(base+OVR_MATERIAL_SURFACE_OFFSET)/4u+
        channel*OVR_MATERIAL_PROPERTY_WORDS;
}
float ovrCommonScalarProperty(OvrCommonCoordinates uv,uint base,uint channel) {
    uint entry=ovrCommonProperty(base,channel);
    uint offset=ovrCommonWord(entry+OVR_MATERIAL_PROPERTY_OFFSET);
    return offset==0u ? uintBitsToFloat(ovrCommonWord(entry)) :
        ovrCommonScalarRecord(uv,base+offset/4u,ovrCommonWord(base+OVR_MATERIAL_RESOURCE_BASE));
}
vec3 ovrCommonEmissionProperty(OvrCommonCoordinates uv,uint base) {
    uint entry=ovrCommonProperty(base,OVR_MATERIAL_EMISSION);
    uint offset=ovrCommonWord(entry+OVR_MATERIAL_PROPERTY_OFFSET);
    return offset==0u ? ovrCommonFloats(entry).rgb :
        ovrCommonColorRecord(uv,base+offset/4u,ovrCommonWord(base+OVR_MATERIAL_RESOURCE_BASE));
}
vec3 ovrCommonNormalProperty(OvrCommonCoordinates uv,uint base) {
    uint entry=ovrCommonProperty(base,OVR_MATERIAL_NORMAL);
    uint offset=ovrCommonWord(entry+OVR_MATERIAL_PROPERTY_OFFSET);
    return offset==0u ? ovrCommonFloats(entry).xyz :
        ovrCommonNormalRecord(uv,base+offset/4u,ovrCommonWord(base+OVR_MATERIAL_RESOURCE_BASE));
}
vec4 ovrCommonNormalMomentsProperty(OvrCommonCoordinates uv,uint base) {
    uint entry=ovrCommonProperty(base,OVR_MATERIAL_NORMAL);
    uint offset=ovrCommonWord(entry+OVR_MATERIAL_PROPERTY_OFFSET);
    if(offset==0u)return vec4(ovrCommonFloats(entry).xyz,0);
    uint at=base+offset/4u,mode=ovrCommonWord(at);
    if(mode!=OVR_COMMON_NORMAL_CONSTANT)uv=ovrCommonUv(uv,at+8u);
    return ovrCommonNormalMomentsValue(uv,at,ovrCommonWord(base+OVR_MATERIAL_RESOURCE_BASE),mode);
}

vec3 ovrCommonColorRecord(vec2 uv,uint at,uint resourceBase) {return ovrCommonColorRecord(ovrCommonCoordinates(uv),at,resourceBase);}
float ovrCommonScalarRecord(vec2 uv,uint at,uint resourceBase) {return ovrCommonScalarRecord(ovrCommonCoordinates(uv),at,resourceBase);}
vec3 ovrCommonNormalRecord(vec2 uv,uint at,uint resourceBase) {return ovrCommonNormalRecord(ovrCommonCoordinates(uv),at,resourceBase);}
vec4 ovrCommonDiffuseRecord(vec2 uv,uint base) {return ovrCommonDiffuseRecord(ovrCommonCoordinates(uv),base);}
float ovrCommonScalarProperty(vec2 uv,uint base,uint channel) {return ovrCommonScalarProperty(ovrCommonCoordinates(uv),base,channel);}
vec3 ovrCommonEmissionProperty(vec2 uv,uint base) {return ovrCommonEmissionProperty(ovrCommonCoordinates(uv),base);}
vec3 ovrCommonNormalProperty(vec2 uv,uint base) {return ovrCommonNormalProperty(ovrCommonCoordinates(uv),base);}
#endif
