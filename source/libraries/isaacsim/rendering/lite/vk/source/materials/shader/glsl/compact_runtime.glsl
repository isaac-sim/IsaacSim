// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Shared bounded material evaluator. Records follow ovr::mdl::packCompact.
// Consumers bind validated graph words and the existing MDL texture runtime.
uint ovrMdlArgumentWord(uint wordIndex);
vec4 tex_lookup_float4_2d(int tex,vec2 coord,int wu,int wv,vec2 cu,vec2 cv,float frame);
uvec4 ovrCompactWords(uint at) {
    return uvec4(ovrMdlArgumentWord(at),ovrMdlArgumentWord(at+1),
                 ovrMdlArgumentWord(at+2),ovrMdlArgumentWord(at+3));
}
vec4 ovrCompactEvaluate(vec2 uv,uint base) {
    uvec4 header=ovrCompactWords(base);
    vec4 values[128];
    for(uint i=0;i<header.x;++i) {
        uint at=base+4+12*i;
        uvec4 meta=ovrCompactWords(at),inputs=ovrCompactWords(at+4);
        vec4 result=uintBitsToFloat(ovrCompactWords(at+8));
        // Read only operands required by the operation; constant nodes need
        // no prior values and must not touch uninitialized local storage.
        switch(meta.x) {
        case 0u: break;
        case 1u: result=vec4(uv,0,0);break;
        case 2u:
            result=values[inputs.x];
            if(meta.z>1) {
                result.x=values[inputs.x].x;result.y=values[inputs.y].x;
                if(meta.z>2)result.z=values[inputs.z].x;
                if(meta.z>3)result.w=values[inputs.w].x;
            }
            break;
        case 3u: result=vec4(values[inputs.x][meta.z]);break;
        case 4u: result=values[inputs.x]+values[inputs.y];break;
        case 5u: result=values[inputs.x]-values[inputs.y];break;
        case 6u: result=values[inputs.x]*values[inputs.y];break;
        case 7u: result=values[inputs.x]*(1-values[inputs.z])+values[inputs.y]*values[inputs.z];break;
        case 8u: result=clamp(values[inputs.x],0,1);break;
        case 9u: {
            uint sampleAt=base+header.z+8*meta.z;
            uvec4 sampleData=ovrCompactWords(sampleAt);
            vec4 crop=uintBitsToFloat(ovrCompactWords(sampleAt+4));
            result=tex_lookup_float4_2d(int(sampleData.x),values[inputs.x].xy,
                int(sampleData.y),int(sampleData.z),crop.xy,crop.zw,0);
            break;
        }
        case 10u: {
            float a=clamp(values[inputs.x].x,0,1),b=clamp(values[inputs.z].x,0,1);
            result=a+b>0.00001 ? (a*values[inputs.y]+b*values[inputs.w])/(a+b) : vec4(0);
            break;
        }
        case 11u: {
            uint width=ovrMdlArgumentWord(base+4+12*inputs.x+1);
            float sum=0;
            for(uint c=0;c<width;++c)sum+=values[inputs.x][c]*values[inputs.y][c];
            result=vec4(sum);break;
        }
        case 12u: result=min(values[inputs.x],values[inputs.y]);break;
        case 13u: result=max(values[inputs.x],values[inputs.y]);break;
        case 14u: result=vec4(normalize(values[inputs.x].xyz),0);break;
        case 15u: result=values[inputs.x]/values[inputs.y];break;
        case 16u: result=sqrt(values[inputs.x]);break;
        case 17u: result=vec4(values[inputs.x].x<values[inputs.y].x ? 1.0 : 0.0);break;
        case 18u: result=vec4(values[inputs.x].x<=values[inputs.y].x ? 1.0 : 0.0);break;
        case 19u: result=vec4(values[inputs.x].x>values[inputs.y].x ? 1.0 : 0.0);break;
        case 20u: result=vec4(values[inputs.x].x>=values[inputs.y].x ? 1.0 : 0.0);break;
        case 21u: result=vec4(values[inputs.x].x==values[inputs.y].x ? 1.0 : 0.0);break;
        case 22u: result=vec4(values[inputs.x].x!=values[inputs.y].x ? 1.0 : 0.0);break;
        case 23u: result=values[inputs.x].x!=0.0 ? values[inputs.y] : values[inputs.z];break;
        }
        if(meta.y==1)result=vec4(result.x);
        values[i]=result;
    }
    return values[header.y];
}
