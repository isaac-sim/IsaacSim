// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "sparse_udim.glsl"
#include "software_scene.glsl"
#include "software_intersection.glsl"
#ifdef OVR_COMMON_MATERIAL_RECORDS
#include "common_material.glsl"
#endif
bool swBox(SoftwareNode box,vec3 origin,vec3 direction,float maximum) {
    return box.valid!=0u && swBoundsIntersection(box.low,box.high,origin,direction,maximum);
}
vec2 swUv(uint vertex) {
    uint p=swGeometry[8]+vertex*swGeometry[9];return vec2(swVertices[p],swVertices[p+1u]);
}
#ifdef OVR_SOFTWARE_TRANSMITTANCE
// OVR_SOFTWARE_TRANSMITTANCE (with OVR_SOFTWARE_OPAQUE_COVERAGE): partially
// covering blended surfaces attenuate a segment instead of being ignored.
// The product of (1 - opacity) over those the traversals since the last reset
// tested, and the nearest one's distance (-1: none). swSegmentVisibility
// resets them and returns the product when no opaque surface blocks;
// swNearestBlockerWorld callers reset them and read them only when it found
// no blocker (it also tests candidates beyond its final nearest one). Each
// triangle is tested at most once per traversal.
float swTransmittance=1,swBlendedHit=-1;
#endif
bool swHitAt(vec3 a,vec3 b,vec3 c,uvec3 triangle,SoftwareInputInstance instance,uint originalInstance,uint flags,
             vec3 origin,vec3 direction,float maximum,out float distance) {
#ifdef OVR_PROFILE_AREA_SHADOWS
    shadowSampleEvent(8u);
#endif
    vec3 hit;distance=maximum;
    if(!swTriangleIntersection(a,b,c,origin,direction,maximum,flags,hit))return false;
    distance=hit.x;
    float u=hit.y,v=hit.z;
    float coverage=instance.factors.y;
#ifdef OVR_COMMON_MATERIAL_BINDINGS
    if((flags&4u)!=0u) {
        vec2 uv=swUv(triangle.x)*(1-u-v)+swUv(triangle.y)*u+swUv(triangle.z)*v;
        coverage*=ovrCommonOpacity(uv,ovrCommonMaterialAt(originalInstance));
    } else
#endif
    if(instance.extraTextures.z>=0) {
#ifdef OVR_PROFILE_AREA_SHADOWS
        shadowSampleEvent(10u);
#endif
        vec2 uv=swUv(triangle.x)*(1-u-v)+swUv(triangle.y)*u+swUv(triangle.z)*v;
        coverage*=ovrSampleLod0(instance.extraTextures.z,uv)[instance.extraTextures.w];
    }
#ifdef OVR_SOFTWARE_OPAQUE_COVERAGE
    if(instance.factors.z<=0 && !(instance.tint.a*coverage>=1)) {
#ifdef OVR_SOFTWARE_TRANSMITTANCE
        if(instance.tint.a>0 && coverage>0) {
            swTransmittance*=1-instance.tint.a*coverage;
            swBlendedHit=swBlendedHit<0?distance:min(swBlendedHit,distance);
        }
#endif
        return false;
    }
#endif
    return instance.tint.a>0 && coverage>0 && (instance.factors.z<=0 || coverage>=instance.factors.z);
}
bool swHit(vec3 a,vec3 b,vec3 c,uvec3 triangle,SoftwareInputInstance instance,uint originalInstance,uint flags,
           vec3 origin,vec3 direction,float maximum) {
    float distance;
    return swHitAt(a,b,c,triangle,instance,originalInstance,flags,origin,direction,maximum,distance);
}
// Objects whose bounds are below this extent on every axis are ignored
// (0: none). Set only around GI connectivity fallbacks (H34).
float swSkipSmallerThan=0.0;
float swSegmentVisibility(vec3 origin,vec3 direction,float maximum,
                          bool worldSpace,out uint witness) {
    witness=0u;
#ifdef OVR_SOFTWARE_TRANSMITTANCE
    swTransmittance=1;swBlendedHit=-1;
#endif
    if(swScene[0]==0u)return 1;
    vec3 traversalOrigin=worldSpace?origin-swOrigin():origin;
    uint node=0u;
    while(node!=0xffffffffu) {
#ifdef OVR_PROFILE_AREA_SHADOWS
        shadowSampleEvent(4u);
#endif
        SoftwareNode box=swSceneNode(node);
        if(!swBox(box,traversalOrigin,direction,maximum)){node=swNext(node);continue;}
        if(node<swScene[1]){node=2u*node+1u;continue;}
        if(swSkipSmallerThan>0 && all(lessThan(box.high-box.low,vec3(swSkipSmallerThan)))) {
            node=swNext(node);continue;
        }
        uvec4 object=swObject(box.index);SoftwareMesh mesh=swMesh(object.x);
        SoftwareInputInstance instance=swInstance(object.y);mat4 inv=swInverse(box.index);
        if(inv[3][3]==0) {
            mat4 m=instance.transform;
            uint flags=object.z;
            if(determinant(mat3(m))<0)flags^=2u;
            vec3 geometryOrigin=worldSpace?vec3(0):swOrigin();
            for(uint i=0u;i<mesh.count/3u;++i) {
#ifdef OVR_PROFILE_AREA_SHADOWS
                shadowSampleEvent(9u);
#endif
                uvec3 triangle=swTriangle(mesh,i);
                vec4 a=m*vec4(swPosition(triangle.x),1),b=m*vec4(swPosition(triangle.y),1),c=m*vec4(swPosition(triangle.z),1);
                if(a.w==0 || b.w==0 || c.w==0)continue;
                precise vec3 pa=(a.xyz/a.w-geometryOrigin)-origin;
                precise vec3 pb=(b.xyz/b.w-geometryOrigin)-origin;
                precise vec3 pc=(c.xyz/c.w-geometryOrigin)-origin;
                if(swHit(pa,pb,pc,triangle,instance,object.y,flags,vec3(0),direction,maximum)) {
#ifdef OVR_SOFTWARE_OCCLUSION_WITNESS
                    witness=object.y+1u;
#endif
                    return 0;
                }
            }
        } else {
            vec3 localOrigin=worldSpace?mat3(inv)*(origin-instance.transform[3].xyz):
                                       (inv*vec4(origin,1)).xyz;
            vec3 localDirection=(inv*vec4(direction,0)).xyz;
            uint part=0u;
            while(part!=0xffffffffu) {
#ifdef OVR_PROFILE_AREA_SHADOWS
                shadowSampleEvent(5u);
#endif
                SoftwareNode local=swGeometryNode(mesh.node+part);
                if(!swBox(local,localOrigin,localDirection,maximum)){part=swNext(part);continue;}
                if(part<mesh.leaf){part=2u*part+1u;continue;}
                uvec3 triangle=swTriangle(mesh,local.index);
                if(swHit(swPosition(triangle.x),swPosition(triangle.y),swPosition(triangle.z),triangle,instance,object.y,object.z,localOrigin,localDirection,maximum)) {
#ifdef OVR_SOFTWARE_OCCLUSION_WITNESS
                    witness=object.y+1u;
#endif
                    return 0;
                }
                part=swNext(part);
            }
        }
        node=swNext(node);
    }
#ifdef OVR_SOFTWARE_TRANSMITTANCE
    return swTransmittance;
#else
    return 1;
#endif
}
#ifdef OVR_SOFTWARE_OCCLUSION_WITNESS
float raySegmentVisibility(vec3 origin,vec3 direction,float maximum,out uint witness) {
    return swSegmentVisibility(origin,direction,maximum,false,witness);
}
#else
float raySegmentVisibility(vec3 origin,vec3 direction,float maximum) {
    uint witness;
    return swSegmentVisibility(origin,direction,maximum,false,witness);
}
#endif
// Preserve an authored world-space endpoint until the mesh-local transform.
// Subtracting a capture origin and then adding it back inside the inverse can
// lose enough precision to make a grazing segment hit its own receiver.
float raySegmentVisibilityWorld(vec3 origin,vec3 direction,float maximum) {
    uint witness;
    return swSegmentVisibility(origin,direction,maximum,true,witness);
}
// Nearest blocking surface along a world-space segment under the any-hit
// query's coverage rules and swSkipSmallerThan; maximum when none. Feeds the
// GI connectivity maps (diffuse_connectivity_map.glsl), which must agree
// with raySegmentVisibilityWorld on what blocks a probe connection.
float swNearestBlockerWorld(vec3 origin,vec3 direction,float maximum) {
    float nearest=maximum;
    if(swScene[0]==0u)return nearest;
    vec3 traversalOrigin=origin-swOrigin();
    uint node=0u;
    while(node!=0xffffffffu) {
        SoftwareNode box=swSceneNode(node);
        if(!swBox(box,traversalOrigin,direction,nearest)){node=swNext(node);continue;}
        if(node<swScene[1]){node=2u*node+1u;continue;}
        if(swSkipSmallerThan>0 && all(lessThan(box.high-box.low,vec3(swSkipSmallerThan)))) {
            node=swNext(node);continue;
        }
        uvec4 object=swObject(box.index);SoftwareMesh mesh=swMesh(object.x);
        SoftwareInputInstance instance=swInstance(object.y);mat4 inv=swInverse(box.index);
        float distance;
        if(inv[3][3]==0) {
            mat4 m=instance.transform;
            uint flags=object.z;
            if(determinant(mat3(m))<0)flags^=2u;
            for(uint i=0u;i<mesh.count/3u;++i) {
                uvec3 triangle=swTriangle(mesh,i);
                vec4 a=m*vec4(swPosition(triangle.x),1),b=m*vec4(swPosition(triangle.y),1),c=m*vec4(swPosition(triangle.z),1);
                if(a.w==0 || b.w==0 || c.w==0)continue;
                precise vec3 pa=a.xyz/a.w-origin;
                precise vec3 pb=b.xyz/b.w-origin;
                precise vec3 pc=c.xyz/c.w-origin;
                if(swHitAt(pa,pb,pc,triangle,instance,object.y,flags,vec3(0),direction,nearest,distance))
                    nearest=distance;
            }
        } else {
            vec3 localOrigin=mat3(inv)*(origin-instance.transform[3].xyz);
            vec3 localDirection=(inv*vec4(direction,0)).xyz;
            uint part=0u;
            while(part!=0xffffffffu) {
                SoftwareNode local=swGeometryNode(mesh.node+part);
                if(!swBox(local,localOrigin,localDirection,nearest)){part=swNext(part);continue;}
                if(part<mesh.leaf){part=2u*part+1u;continue;}
                uvec3 triangle=swTriangle(mesh,local.index);
                if(swHitAt(swPosition(triangle.x),swPosition(triangle.y),swPosition(triangle.z),triangle,instance,object.y,object.z,
                           localOrigin,localDirection,nearest,distance))
                    nearest=distance;
                part=swNext(part);
            }
        }
        node=swNext(node);
    }
    return nearest;
}
