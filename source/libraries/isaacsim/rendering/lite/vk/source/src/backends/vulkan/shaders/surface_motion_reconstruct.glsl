// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Motion needs a point on the winning triangle. At MSAA edges its identity can
// cover a sample without covering the pixel center. Extrapolating that center
// across a nearly edge-on plane can put the reconstructed point at infinity.
// Keep an interior center, otherwise choose the closest projected triangle edge.
// No device-specific sample pattern or per-sample motion attachment is needed.
bool motionSurfacePoint(uvec2 id, vec2 pixel, mat4 camera,
                        out vec4 local, out vec4 current) {
    uint instanceIndex=surfaceInstanceIndex(id);
    mat4 world=surfaceInstance(instanceIndex).transform;
    vec3 positions[3];vec4 clips[3];vec3 centered[3];
    vec2 extent=vec2(textureSize(surfaceIds,0));
    vec2 ndc=pixel*vec2(2,-2)/extent+vec2(-1,1);
    for(uint i=0u;i<3u;++i) {
#ifdef OVR_REGIONAL_GEOMETRY
        if((id.x&0x80000000u)!=0u) {
            RegionalAddress address=regionalTriangleAddress(id.x,i,instanceIndex);
            positions[i]=regionalPosition(address,surfaceCamera.splitVertices!=0u);
        } else
#endif
        {
            uint v=indexWords[id.x+i];
            positions[i]=surfaceRead3(surfaceCamera.splitVertices!=0u?v*3u:v*11u);
        }
        clips[i]=camera*(world*vec4(positions[i],1));
        centered[i]=vec3(clips[i].xy-ndc*clips[i].w,clips[i].w);
        if(any(isnan(clips[i])) || any(isinf(clips[i])))return false;
    }
    vec3 weights=vec3(cross(centered[1],centered[2]).z,
                      cross(centered[2],centered[0]).z,
                      cross(centered[0],centered[1]).z);
    vec3 bary;
    if(all(greaterThanEqual(weights,vec3(0))) || all(lessThanEqual(weights,vec3(0)))) {
        float sum=weights.x+weights.y+weights.z;
        if(sum==0 || isnan(sum) || isinf(sum))return false;
        bary=weights/sum;
    } else {
        // A center inside a clipped triangle still has nonnegative projective
        // weights. Outside centers with vertices behind the eye cannot use this
        // unclipped edge projection; report unavailable correspondence instead.
        if(clips[0].w<=0 || clips[1].w<=0 || clips[2].w<=0)return false;
        vec2 screen[3];
        for(uint i=0u;i<3u;++i)screen[i]=centered[i].xy/clips[i].w*extent*vec2(.5,-.5);
        float best=3.402823e38;bary=vec3(0);
        for(uint i=0u;i<3u;++i) {
            uint j=(i+1u)%3u;vec2 edge=screen[j]-screen[i];
            float squared=dot(edge,edge);
            float t=squared>0?clamp(-dot(screen[i],edge)/squared,0,1):0;
            vec2 point=screen[i]+t*edge;float distance=dot(point,point);
            if(distance<best) {
                vec2 w=vec2(1-t,t)/vec2(clips[i].w,clips[j].w);
                float sum=w.x+w.y;
                if(sum<=0 || isinf(sum))continue;
                best=distance;bary=vec3(0);bary[i]=w.x/sum;bary[j]=w.y/sum;
            }
        }
        if(best==3.402823e38)return false;
    }
    local=vec4(positions[0]+(positions[1]-positions[0])*bary.y+
               (positions[2]-positions[0])*bary.z,1);
    current=camera*(world*local);
    return !any(isnan(current)) && !any(isinf(current)) && current.w>0 &&
           current.z>=0 && current.z<=current.w;
}
