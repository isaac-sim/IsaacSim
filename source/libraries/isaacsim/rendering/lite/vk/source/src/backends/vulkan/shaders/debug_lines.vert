#version 460
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

struct Line { vec4 startWidth; vec4 endBias; vec4 color; uvec4 control; };
#ifdef OVR_WIREFRAME
layout(set=0,binding=0,std430) readonly buffer Vertices { float vertices[]; };
layout(set=0,binding=2,std430) readonly buffer Indices { uint indices[]; };
layout(set=0,binding=3,std430) readonly buffer Instances { float instances[]; };
layout(push_constant) uniform Push { mat4 camera; vec4 extent; vec4 style; uvec4 control; vec4 edges; } pc;
vec3 position(uint index) {
    uint base=index*pc.control.y;
    return vec3(vertices[base],vertices[base+1],vertices[base+2]);
}
vec4 instanceColumn(uint column) {
    uint base=uint(gl_InstanceIndex)*pc.control.z+column*4;
    return vec4(instances[base],instances[base+1],instances[base+2],instances[base+3]);
}
#else
layout(set=0,binding=0,std430) readonly buffer Lines { Line lines[]; };
layout(push_constant) uniform Push { mat4 camera; vec4 extent; } pc;
#endif
layout(location=0) flat out vec4 color;
layout(location=1) flat out float bias;
layout(location=2) flat out uint testDepth;
layout(location=3) noperspective out float acrossLine;
layout(location=4) flat out float halfWidth;
layout(location=5) flat out vec2 inverseExtent;
bool clipPlane(vec4 plane, vec4 a, vec4 b, inout float lo, inout float hi) {
    float da=dot(plane,a), db=dot(plane,b);
    if(da<0 && db<0)return false;
    if(da<0)lo=max(lo,da/(da-db));
    if(db<0)hi=min(hi,da/(da-db));
    return lo<=hi;
}
void main() {
#ifdef OVR_WIREFRAME
    uint edge=uint(gl_VertexIndex)/6, side=edge%3;
    uint triangle=pc.control.x+(edge/3)*3;
    uint aIndex,bIndex;
    gl_Position=vec4(0,0,-1,1);
    if(pc.edges.x>0) {
        uint at=(pc.control.x+edge)*(pc.edges.x==3?2u:4u);
        if(pc.edges.x==2 && indices[at+3u]==0u && uintBitsToFloat(indices[at+2u])>pc.edges.y)return;
        aIndex=indices[at];bIndex=indices[at+1u];
    } else {
        aIndex=indices[triangle+side];bIndex=indices[triangle+(side+1)%3];
    }
    mat4 world=mat4(instanceColumn(0),instanceColumn(1),instanceColumn(2),instanceColumn(3));
    vec4 start=world*vec4(position(aIndex),1);
    vec4 end=world*vec4(position(bIndex),1);
    Line line=Line(vec4(start.xyz,pc.extent.z),vec4(end.xyz,pc.extent.w),pc.style,uvec4(pc.control.w,0,0,0));
#else
    Line line=lines[gl_InstanceIndex];
#endif
    color=clamp(line.color,0,1);bias=line.endBias.w;testDepth=line.control.x;
    halfWidth=line.startWidth.w*.5;
    inverseExtent=1/pc.extent.xy;
    acrossLine=0;
    // Clipped or degenerate lines emit degenerate triangles outside the frustum.
    gl_Position=vec4(0,0,-1,1);
#ifdef OVR_WIREFRAME
    vec4 a=pc.camera*start, b=pc.camera*end;
#else
    vec4 a=pc.camera*vec4(line.startWidth.xyz,1);
    vec4 b=pc.camera*vec4(line.endBias.xyz,1);
#endif
    if(any(isnan(a)) || any(isinf(a)) || any(isnan(b)) || any(isinf(b)))return;
    float lo=0,hi=1;
    // Expand side planes by the pixel radius so thick lines just outside the
    // viewport still contribute. Clip before division, including the eye plane.
    // Cover the half-pixel reconstruction fringe on each side as well.
    float rasterWidth=line.startWidth.w+1;
    vec2 margin=rasterWidth/pc.extent.xy;
    if(!clipPlane(vec4(0,0,1,0),a,b,lo,hi) ||
       !clipPlane(vec4(0,0,-1,1),a,b,lo,hi) ||
       !clipPlane(vec4(1,0,0,1+margin.x),a,b,lo,hi) ||
       !clipPlane(vec4(-1,0,0,1+margin.x),a,b,lo,hi) ||
       !clipPlane(vec4(0,1,0,1+margin.y),a,b,lo,hi) ||
       !clipPlane(vec4(0,-1,0,1+margin.y),a,b,lo,hi))return;
    vec4 ca=mix(a,b,lo), cb=mix(a,b,hi);
    if(ca.w<=1e-7 || cb.w<=1e-7)return;
    vec2 delta=(cb.xy/cb.w-ca.xy/ca.w)*pc.extent.xy;
    float lengthSquared=dot(delta,delta);
    if(lengthSquared<1e-12 || isinf(lengthSquared))return;
    vec2 offset=vec2(-delta.y,delta.x)*inversesqrt(lengthSquared)*rasterWidth/pc.extent.xy;
    const ivec2 corners[6]=ivec2[6](ivec2(0,-1),ivec2(1,-1),ivec2(0,1),ivec2(0,1),ivec2(1,-1),ivec2(1,1));
    ivec2 corner=corners[gl_VertexIndex%6];
    acrossLine=float(corner.y)*rasterWidth*.5;
    vec4 endpoint=corner.x==0?ca:cb;
    endpoint.xy+=float(corner.y)*offset*endpoint.w;
    gl_Position=endpoint;
}
