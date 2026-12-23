// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#ifndef OVR_SOFTWARE_SURFACE_GLSL
#define OVR_SOFTWARE_SURFACE_GLSL
// Cached opaque surface/mesh queries shared by GI receivers and producers.
#define OVR_SOFTWARE_OPAQUE_COVERAGE
#include "software_visibility.glsl"
bool swSurfaceTriangle(vec3 a,vec3 b,vec3 c,uvec3 triangle,
                       SoftwareInputInstance instance,uint flags,
                       vec3 origin,vec3 direction,float maximum,out vec3 hit) {
    return swTriangleIntersection(a,b,c,origin,direction,maximum,flags,hit);
}

bool swSurfaceCovered(uvec3 triangle,SoftwareInputInstance instance,vec3 bary,
                      uint originalInstance,uint flags) {
    float coverage=instance.factors.y;
#ifdef OVR_COMMON_MATERIAL_BINDINGS
    if((flags&4u)!=0u) {
        vec2 uv=swUv(triangle.x)*bary.x+swUv(triangle.y)*bary.y+swUv(triangle.z)*bary.z;
        coverage*=ovrCommonOpacity(uv,ovrCommonMaterialAt(originalInstance));
    } else
#endif
    if(instance.extraTextures.z>=0) {
        vec2 uv=swUv(triangle.x)*bary.x+swUv(triangle.y)*bary.y+swUv(triangle.z)*bary.z;
        coverage*=ovrSampleLod0(instance.extraTextures.z,uv)[instance.extraTextures.w];
    }
    if(!(instance.tint.a>0 && coverage>0 &&
         (instance.factors.z<=0 || coverage>=instance.factors.z)))return false;
    // Cutout survivors are blockers. A blend-mode witness can only prove
    // occlusion where its actual sampled alpha saturates to opaque coverage.
    return instance.factors.z>0 || instance.tint.a*coverage>=1;
}
// A retained finite triangle can prove a connection blocked without traversing
// the complete hierarchy. Unknown/expired support cannot prove visibility.
bool swCachedSurface(uvec4 key,vec3 origin,vec3 direction,float maximum) {
    if(key.x>=swGeometry[11] || swGeometry[11]-key.x<3u || key.y>=swScene[7])return false;
    uvec3 triangle=uvec3(swIndices[key.x],swIndices[key.x+1u],swIndices[key.x+2u]);
    if(any(greaterThanEqual(triangle,uvec3(swGeometry[10]))))return false;
    SoftwareInputInstance instance=swInstance(key.y);
    if(instance.factors.z<=0 && instance.extraTextures.z<0 && instance.tint.a*instance.factors.y<1)return false;
    mat4 m=instance.transform;
    vec4 a=m*vec4(swPosition(triangle.x),1),b=m*vec4(swPosition(triangle.y),1),c=m*vec4(swPosition(triangle.z),1);
    if(a.w==0 || b.w==0 || c.w==0)return false;
    uint flags=key.z;if(determinant(mat3(m))<0)flags^=2u;
    vec3 hit;
    if(!swSurfaceTriangle(a.xyz/a.w-swOrigin(),b.xyz/b.w-swOrigin(),c.xyz/c.w-swOrigin(),
                          triangle,instance,flags,origin,direction,maximum,hit))return false;
    vec3 bary=vec3(1-hit.y-hit.z,hit.y,hit.z)/vec3(a.w,b.w,c.w);
    bary/=bary.x+bary.y+bary.z;
    return !any(isnan(bary)) && !any(isinf(bary)) && swSurfaceCovered(triangle,instance,bary,key.y,key.z);
}
// A captured triangle identifies a resident blocker mesh. Search only that
// mesh, including adjacent primitives absent from the angular witness set.
// This can prove occlusion but cannot certify visibility against other objects.
bool swCachedObjectQuery(uvec4 key,vec3 origin,vec3 direction,float maximum,
                         bool worldSpace) {
    if(key.w>=swScene[0] || key.y>=swScene[7] || !(maximum>0))return false;
    uvec4 object=swObject(key.w);
    if(object.y!=key.y || object.z!=key.z || object.x>=swGeometry[0])return false;
    SoftwareMesh mesh=swMesh(object.x);
    if(key.x<mesh.first || key.x-mesh.first>=mesh.count)return false;
    SoftwareInputInstance instance=swInstance(object.y);
    mat4 inv=swInverse(key.w);
    if(inv[3][3]==0) {
        mat4 m=instance.transform;uint flags=object.z;
        if(determinant(mat3(m))<0)flags^=2u;
        vec3 geometryOrigin=worldSpace?vec3(0):swOrigin();
        for(uint i=0u;i<mesh.count/3u;++i) {
            uvec3 triangle=swTriangle(mesh,i);
            vec4 a=m*vec4(swPosition(triangle.x),1),b=m*vec4(swPosition(triangle.y),1),c=m*vec4(swPosition(triangle.z),1);
            if(a.w==0 || b.w==0 || c.w==0)continue;
            // Form the ray-relative vertices once, preserving subtraction
            // precision without carrying a second origin through intersection.
            precise vec3 pa=(a.xyz/a.w-geometryOrigin)-origin;
            precise vec3 pb=(b.xyz/b.w-geometryOrigin)-origin;
            precise vec3 pc=(c.xyz/c.w-geometryOrigin)-origin;
            vec3 hit;
            if(swSurfaceTriangle(pa,pb,pc,
                                 triangle,instance,flags,vec3(0),direction,maximum,hit)) {
                vec3 bary=vec3(1-hit.y-hit.z,hit.y,hit.z)/vec3(a.w,b.w,c.w);
                bary/=bary.x+bary.y+bary.z;
                if(!any(isnan(bary)) && !any(isinf(bary)) && swSurfaceCovered(triangle,instance,bary,object.y,object.z))return true;
            }
        }
        return false;
    }
    vec3 localOrigin=worldSpace?mat3(inv)*(origin-instance.transform[3].xyz):
                               (inv*vec4(origin,1)).xyz;
    vec3 localDirection=(inv*vec4(direction,0)).xyz;
    uint part=0u;
    while(part!=0xffffffffu) {
        SoftwareNode local=swGeometryNode(mesh.node+part);
        if(!swBox(local,localOrigin,localDirection,maximum)){part=swNext(part);continue;}
        if(part<mesh.leaf){part=2u*part+1u;continue;}
        uvec3 triangle=swTriangle(mesh,local.index);vec3 hit;
        if(swSurfaceTriangle(swPosition(triangle.x),swPosition(triangle.y),swPosition(triangle.z),
                             triangle,instance,object.z,localOrigin,localDirection,maximum,hit) &&
           swSurfaceCovered(triangle,instance,vec3(1-hit.y-hit.z,hit.y,hit.z),object.y,object.z))return true;
        part=swNext(part);
    }
    return false;
}
bool swCachedObject(uvec4 key,vec3 origin,vec3 direction,float maximum) {
    return swCachedObjectQuery(key,origin,direction,maximum,false);
}
bool swCachedObjectWorld(uvec4 key,vec3 origin,vec3 direction,float maximum) {
    return swCachedObjectQuery(key,origin,direction,maximum,true);
}
#endif
