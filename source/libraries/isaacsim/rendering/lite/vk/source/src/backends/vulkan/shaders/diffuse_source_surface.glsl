// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#ifndef OVR_DIFFUSE_SOURCE_SURFACE_GLSL
#define OVR_DIFFUSE_SOURCE_SURFACE_GLSL
// GI-only nearest-hit queries and source-material reconstruction.
#include "software_surface.glsl"
struct SoftwareSurfaceHit {
    float distance;
    uint instance,firstIndex;
    vec2 barycentric;
    uint flags;
    uint object;
};
SoftwareSurfaceHit swNearestSurfaceWorld(vec3 worldOrigin,vec3 direction,float maximum) {
    vec3 origin=worldOrigin-swOrigin();
    SoftwareSurfaceHit result=SoftwareSurfaceHit(maximum,0xffffffffu,0xffffffffu,vec2(0),0u,0xffffffffu);
    if(swScene[0]==0u || !(maximum>0) || any(isnan(origin)) || any(isinf(origin)) ||
       any(isnan(direction)) || any(isinf(direction)) || dot(direction,direction)==0)return result;
    uint node=0u;
    while(node!=0xffffffffu) {
        SoftwareNode box=swSceneNode(node);
        if(!swBox(box,origin,direction,result.distance)){node=swNext(node);continue;}
        if(node<swScene[1]){node=2u*node+1u;continue;}
        uvec4 object=swObject(box.index);
        SoftwareMesh mesh=swMesh(object.x);
        SoftwareInputInstance instance=swInstance(object.y);
        mat4 inv=swInverse(box.index);
        if(inv[3][3]==0) {
            mat4 m=instance.transform;
            uint flags=object.z;
            if(determinant(mat3(m))<0)flags^=2u;
            for(uint i=0u;i<mesh.count/3u;++i) {
                uvec3 triangle=swTriangle(mesh,i);
                vec4 a=m*vec4(swPosition(triangle.x),1),b=m*vec4(swPosition(triangle.y),1),c=m*vec4(swPosition(triangle.z),1);
                if(a.w==0 || b.w==0 || c.w==0)continue;
                vec3 hit;
                if(swSurfaceTriangle(a.xyz/a.w,b.xyz/b.w,c.xyz/c.w,
                                     triangle,instance,flags,worldOrigin,direction,result.distance,hit)) {
                    // Projective world barycentrics need perspective correction
                    // before interpolating local material attributes.
                    vec3 bary=vec3(1-hit.y-hit.z,hit.y,hit.z)/vec3(a.w,b.w,c.w);
                    bary/=bary.x+bary.y+bary.z;
                    if(!any(isnan(bary)) && !any(isinf(bary)) && swSurfaceCovered(triangle,instance,bary,object.y,object.z))
                        result=SoftwareSurfaceHit(hit.x,object.y,mesh.first+i*3u,bary.yz,object.z,box.index);
                }
            }
        } else {
            // Preserve the authored ray origin until the mesh-local transform,
            // just as world-space any-hit queries do. Camera-origin subtraction
            // followed by inverse translation otherwise perturbs barycentrics.
            vec3 localOrigin=mat3(inv)*(worldOrigin-instance.transform[3].xyz);
            vec3 localDirection=(inv*vec4(direction,0)).xyz;
            uint part=0u;
            while(part!=0xffffffffu) {
                SoftwareNode local=swGeometryNode(mesh.node+part);
                if(!swBox(local,localOrigin,localDirection,result.distance)){part=swNext(part);continue;}
                if(part<mesh.leaf){part=2u*part+1u;continue;}
                uvec3 triangle=swTriangle(mesh,local.index);
                vec3 hit;
                if(swSurfaceTriangle(swPosition(triangle.x),swPosition(triangle.y),swPosition(triangle.z),
                                     triangle,instance,object.z,localOrigin,localDirection,result.distance,hit) &&
                   swSurfaceCovered(triangle,instance,vec3(1-hit.y-hit.z,hit.y,hit.z),object.y,object.z))
                    result=SoftwareSurfaceHit(hit.x,object.y,mesh.first+local.index*3u,hit.yz,object.z,box.index);
                part=swNext(part);
            }
        }
        node=swNext(node);
    }
    return result;
}
vec3 swColor(uint vertex) {
    uint p=swGeometry[7]==3u?swGeometry[10]*6u+vertex*5u:vertex*11u+3u;
    return vec3(swVertices[p],swVertices[p+1u],swVertices[p+2u]);
}
vec3 swNormal(uint vertex) {
    uint p=swGeometry[7]==3u?swGeometry[10]*3u+vertex*3u:vertex*11u+6u;
    return vec3(swVertices[p],swVertices[p+1u],swVertices[p+2u]);
}
struct SoftwareSurface {
    vec3 worldPosition,geometric,normal,base,emission;
    vec2 uv;
    // Perceptual roughness, the specular weight (F0 = .08 * specular), coat
    // weight and layering rule (instance surface.z; 2 for MDL and raster
    // programs) as the colour pass reads them (mesh.frag), for swSurfaceResponse.
    float metallic,roughness,specular,coat,layering;
    uint instance;
    bool backface;
};
SoftwareSurface swSurface(SoftwareSurfaceHit hit,vec3 direction) {
    uvec3 triangle=uvec3(swIndices[hit.firstIndex],swIndices[hit.firstIndex+1u],swIndices[hit.firstIndex+2u]);
    vec3 bary=vec3(1-hit.barycentric.x-hit.barycentric.y,hit.barycentric);
    SoftwareInputInstance instance=swInstance(hit.instance);
    mat4 m=instance.transform;
    vec3 localA=swPosition(triangle.x),localB=swPosition(triangle.y),localC=swPosition(triangle.z);
    vec4 a=m*vec4(localA,1),b=m*vec4(localB,1),c=m*vec4(localC,1);
    vec3 geometric=normalize(cross(b.xyz/b.w-a.xyz/a.w,c.xyz/c.w-a.xyz/a.w));
    bool backface=dot(geometric,direction)>0;
    if(backface)geometric=-geometric;
    vec3 normal=swNormal(triangle.x)*bary.x+swNormal(triangle.y)*bary.y+swNormal(triangle.z)*bary.z;
    float det=determinant(mat3(m));
    normal=det!=0?transpose(inverse(mat3(m)))*normal:geometric;
    normal=dot(normal,normal)>0 && !any(isnan(normal)) && !any(isinf(normal))?normalize(normal):geometric;
    if(dot(normal,direction)>0)normal=-normal;
    vec2 uv=swUv(triangle.x)*bary.x+swUv(triangle.y)*bary.y+swUv(triangle.z)*bary.z;
    vec3 base=(swColor(triangle.x)*bary.x+swColor(triangle.y)*bary.y+swColor(triangle.z)*bary.z)*instance.tint.rgb;
    float metallic=instance.surface.y,roughness=instance.surface.x,specular=instance.pbr.x,coat=instance.pbr.y;
    float layering=instance.surface.z;
    vec3 emission=max(instance.emission.rgb,vec3(0));
#ifdef OVR_COMMON_MATERIAL_BINDINGS
    if((hit.flags&4u)!=0u) {
        OvrCommonMaterial material=ovrCommonMaterialAt(hit.instance);
        base*=ovrCommonBaseColor(uv,material);
        if(material.kind==OVR_MATERIAL_INSTANCE_RASTER) {
            vec2 authoredUv=ovrCommonMaterialUv(uv,material);
            metallic=ovrCommonScalarProperty(authoredUv,material.argumentBase,OVR_MATERIAL_METALLIC);
            roughness=sqrt(clamp(ovrCommonScalarProperty(authoredUv,material.argumentBase,OVR_MATERIAL_ROUGHNESS),0,1));
            specular=ovrCommonScalarProperty(authoredUv,material.argumentBase,OVR_MATERIAL_SPECULAR);
            coat=ovrCommonScalarProperty(authoredUv,material.argumentBase,OVR_MATERIAL_COAT);
            layering=2;
            emission=max(ovrCommonEmissionProperty(authoredUv,material.argumentBase),vec3(0))*0.3183098861837907;
            // Probe transport uses the same interpolated source normals as
            // ordinary materials; camera shading evaluates normal-map detail.
        }
    } else
#endif
    {
        if(instance.textures.x>=0)base*=ovrSampleLod0(instance.textures.x,uv).rgb;
        if(instance.textures.y>=0)
            roughness=ovrSampleLod0(instance.textures.y,uv)[int(instance.textureParams.x)&3]*
                      instance.textureParams.z+instance.textureParams.w;
        if(instance.pbr.w>=0) {
            vec2 layer=ovrSampleLod0(int(instance.pbr.w),uv).rg;
            specular=layer.x;coat=layer.y;
        }
        if(instance.textures.z>=0) {
            // Channel, plus 4 * thousandths of a constant blend's scale; surface.y (metallic here) its bias.
            int code=int(instance.textureParams.y);
            float map=ovrSampleLod0(instance.textures.z,uv)[code&3];
            metallic=code>=4?metallic+map*float(code>>2)*.001:metallic*map;
        }
        if(instance.extraTextures.y>=0)emission*=ovrSampleLod0(instance.extraTextures.y,uv).rgb;
    }
    // Reconstruct on the captured triangle rather than along the rounded
    // camera-relative ray. Adding its origin back can move a source behind
    // its own surface and change the retained secondary visibility stencil.
    // Hit barycentrics are object-space, including the projective case.
    vec3 local=localA+(localB-localA)*hit.barycentric.x+(localC-localA)*hit.barycentric.y;
    vec4 world=m*vec4(local,1);
    return SoftwareSurface(world.xyz/world.w,geometric,normal,max(base,vec3(0)),emission,uv,clamp(metallic,0,1),
                           clamp(roughness,.04,1),clamp(specular,0,12.5),clamp(coat,0,1),layering,hit.instance,backface);
}
// A probe ray's hit reflects toward the probe (V = -direction) with the colour
// pass's split (mesh.frag): the diffuse base under the dielectric layer, and a
// GGX lobe with the same F0, F90 and multiple-scattering rules
// (environmentReflectance). Dropping the lobe left metal shelving with no
// bounce at all: the robot demo's upper warehouse walls got 45% of RTX's
// one-bounce light from its 55 m ceiling panel.
struct SoftwareReflection {
    vec3 diffuse;      // Diffuse reflectance (multiplies irradiance / pi).
    vec3 albedo;       // The lobe's directional albedo toward V.
    vec3 f0,f90;
    float alpha;       // GGX alpha (perceptual roughness squared).
    vec3 compensation; // Multiple scattering (pbrCompensation), with the coat's loss.
};
SoftwareReflection swSurfaceReflection(SoftwareSurface surface,vec3 direction) {
    SoftwareReflection result;
    float nv=clamp(dot(surface.normal,-direction),1e-3,1);
    float level=.08*surface.specular;
    result.f0=mix(vec3(level),surface.base,surface.metallic);
    // MDL layering without a coat: F90 is the specular level. A
    // UsdPreviewSurface metal reflects its colour at grazing angles.
    bool mdl=surface.layering>1.5 && surface.coat<=0;
    float layerF90=mdl?min(surface.specular,1.0):clamp(50*level,0,1);
    result.f90=mdl?mix(vec3(layerF90),vec3(1),surface.metallic):
               surface.layering>.5 && surface.metallic>0?mix(vec3(1),surface.base,surface.metallic):
               clamp(50*result.f0,vec3(0),vec3(1));
    float m=1-nv;
    float weight=1-(level+(layerF90-level)*m*m*m*m*m);
    float coat=1-surface.coat*.04;
    result.diffuse=surface.base*(1-surface.metallic)*weight*coat;
    result.alpha=surface.roughness*surface.roughness;
    // The GGX albedo is Karis's analytic fit (Real Shading in Unreal Engine 4,
    // mobile EnvBRDF), within a few percent of the integrated table this pass
    // does not bind.
    vec4 r=surface.roughness*vec4(-1,-.0275,-.572,.022)+vec4(1,.0425,1.04,-.04);
    float a004=min(r.x*r.x,exp2(-9.28*nv))*r.x+r.y;
    vec2 ab=vec2(-1.04,1.04)*a004+r.zw;
    result.compensation=(1+result.f0*(1/max(ab.x+ab.y,.001)-1))*coat;
    result.albedo=clamp((result.f0*ab.x+result.f90*ab.y)*result.compensation,vec3(0),vec3(1));
    return result;
}
// Reflectance under isotropic incident light, where the lobe's albedo is
// exact: the field's irradiance at a hit (higher transport orders).
vec3 swSurfaceResponse(SoftwareSurface surface,vec3 direction) {
    SoftwareReflection reflection=swSurfaceReflection(surface,direction);
    return reflection.diffuse+reflection.albedo;
}
vec3 swSchlick(SoftwareReflection reflection,float cosine) {
    float m=1-clamp(cosine,0,1);
    return reflection.f0+(reflection.f90-reflection.f0)*(m*m*m*m*m);
}
float swSmithLambda(float cosine,float a2) {
    return sqrt(a2+(1-a2)*cosine*cosine);
}
// pi * GGX BRDF toward V from a light along L, without the receiver cosine:
// times a source's irradiance / pi it is the reflected radiance.
vec3 swSpecularDirection(SoftwareReflection reflection,vec3 N,vec3 V,vec3 L) {
    float nl=dot(N,L),nv=clamp(dot(N,V),1e-3,1);
    if(nl<=0)return vec3(0);
    vec3 H=normalize(L+V);
    float nh=clamp(dot(N,H),0,1),a2=max(reflection.alpha*reflection.alpha,1e-7);
    float d=(1-nh*nh)+nh*nh*a2;
    float distribution=a2/max(d*d,1e-20); // pi * D
    float visibility=.5/max(nl*swSmithLambda(nv,a2)+nv*swSmithLambda(nl,a2),1e-20);
    return distribution*visibility*swSchlick(reflection,dot(V,H))*reflection.compensation;
}
// One GGX visible-normal sample (Heitz 2018) of the lobe toward V: L the
// incident direction, and the throughput F * G2 / G1, whose mean over u is the
// lobe's albedo. A source of radiance Le that L reaches reflects
// Le * throughput toward V on average.
vec3 swSpecularSample(SoftwareReflection reflection,vec3 N,vec3 V,vec2 u,out vec3 L) {
    vec3 T=normalize(cross(abs(N.z)<.9?vec3(0,0,1):vec3(0,1,0),N)),B=cross(N,T);
    vec3 local=vec3(dot(V,T),dot(V,B),max(dot(V,N),1e-3));
    float alpha=max(reflection.alpha,1e-3);
    vec3 vh=normalize(vec3(alpha*local.xy,local.z));
    float lensq=dot(vh.xy,vh.xy);
    vec3 t1=lensq>0?vec3(-vh.y,vh.x,0)/sqrt(lensq):vec3(1,0,0),t2=cross(vh,t1);
    float radius=sqrt(u.x),phi=6.283185307179586*u.y;
    float p1=radius*cos(phi),p2=radius*sin(phi),blend=.5*(1+vh.z);
    p2=(1-blend)*sqrt(max(1-p1*p1,0))+blend*p2;
    vec3 nh=p1*t1+p2*t2+sqrt(max(1-p1*p1-p2*p2,0))*vh;
    vec3 ne=normalize(vec3(alpha*nh.xy,max(nh.z,0)));
    vec3 H=normalize(T*ne.x+B*ne.y+N*ne.z);
    L=reflect(-V,H);
    float nl=dot(N,L);
    if(nl<=0)return vec3(0);
    float a2=alpha*alpha,nv=local.z;
    float g1=2*nv/(nv+swSmithLambda(nv,a2));
    float g2=2*nl*nv/max(nl*swSmithLambda(nv,a2)+nv*swSmithLambda(nl,a2),1e-20);
    return swSchlick(reflection,dot(V,H))*reflection.compensation*(g2/max(g1,1e-6));
}
#endif
