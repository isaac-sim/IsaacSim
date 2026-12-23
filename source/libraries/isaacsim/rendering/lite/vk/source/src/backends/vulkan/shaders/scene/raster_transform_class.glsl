// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Shared by relaxed transform construction and ordinary-prefix camera work.
// Matches PackedPoseTransforms::Class. Uncertain winding requires no hardware
// culling; never infer a sign from an ill-conditioned determinant.
const uint rasterValid=1u,rasterCollapsed=2u,rasterReversed=4u,rasterUncertain=8u;
uint rasterTransformClass(mat4 world) {
    for(uint i=0u;i<4u;++i) if(any(isnan(world[i])) || any(isinf(world[i]))) return 0u;
    if(all(equal(floatBitsToUint(world[0])&uvec4(0x7fffffffu),uvec4(0))) &&
       all(equal(floatBitsToUint(world[1])&uvec4(0x7fffffffu),uvec4(0))) &&
       all(equal(floatBitsToUint(world[2])&uvec4(0x7fffffffu),uvec4(0))) &&
       floatBitsToUint(world[3].w)==0x3f800000u) return rasterValid|rasterCollapsed;
    vec3 a=world[0].xyz,b=world[1].xyz,c=world[2].xyz;
    vec3 maximum=vec3(max(max(abs(a.x),abs(a.y)),abs(a.z)),
                       max(max(abs(b.x),abs(b.y)),abs(b.z)),max(max(abs(c.x),abs(c.y)),abs(c.z)));
    if(any(equal(maximum,vec3(0)))) return rasterValid|rasterUncertain;
    precise vec3 x=a/maximum.x,y=b/maximum.y,z=c/maximum.z;
    precise vec3 positive=vec3(x.x*y.y*z.z,x.y*y.z*z.x,x.z*y.x*z.y);
    precise vec3 negative=vec3(x.z*y.y*z.x,x.y*y.x*z.z,x.x*y.z*z.y);
    precise float determinant=(positive.x+positive.y+positive.z)-(negative.x+negative.y+negative.z);
    float magnitude=dot(abs(positive)+abs(negative),vec3(1));
    float guard=0.000244140625*magnitude+3.1e-36;
    if(abs(determinant)<=guard || isnan(determinant) || isinf(determinant)) return rasterValid|rasterUncertain;
    return rasterValid|(determinant<0.0?rasterReversed:0u);
}
