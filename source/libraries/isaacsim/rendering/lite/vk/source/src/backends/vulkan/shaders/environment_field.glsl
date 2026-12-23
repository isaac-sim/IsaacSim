// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#ifndef PBR_F90
#define PBR_F90(f0) clamp(50.0 * (f0), 0.0 * (f0), 0.0 * (f0) + 1.0)
#endif

#include "../../../shaders/environment_depth_visibility.h"
#include "mip_extent.glsl"
// Directional raster depth carries visibility of incoming dome radiance.
// Directions use world axes; depth is captured relative to the field origin.
layout(set=2,binding=0) uniform sampler2DArray fieldDepth;
layout(set=2,binding=1) uniform usampler2DArray fieldDepthBounds;
layout(set=2,binding=2) uniform sampler2DArray fieldSourceDepth;
layout(set=2,binding=3,std140) uniform FieldParameters {
    vec4 origin;
    vec4 spacing;
    vec4 clips; // directions per cube edge, view count, depth size, experimental cosine sample count
    vec4 captureMinimum;
    vec4 captureMaximum;
    mat4 matrices[96];
    vec4 directions[96];
    uvec4 probeCounts;
    uvec4 captureRegions[96]; // Half-open framebuffer dirty rectangles.
} field;

vec3 fieldForward(int face) {
    vec3 v=vec3(0); v[face/2]=(face%2==0)?1:-1; return v;
}
vec3 fieldRight(vec3 forward) {
    return normalize(cross(abs(forward.y)<.9?vec3(0,1,0):vec3(0,0,1),forward));
}
vec3 fieldRay(int face,vec2 uv) {
    vec3 f=fieldForward(face),r=fieldRight(f),u=cross(f,r);
    return normalize(f+(2*uv.x-1)*r+(1-2*uv.y)*u);
}
vec3 fieldCoordinates(vec3 v) {
    vec3 a=abs(v); int axis=a.x>=a.y && a.x>=a.z?0:(a.y>=a.z?1:2);
    int face=axis*2+(v[axis]<0?1:0);
    vec3 f=fieldForward(face),r=fieldRight(f),u=cross(f,r);
    float z=max(dot(f,v),1e-20);
    return vec3(vec2(dot(r,v),-dot(u,v))/z*.5+.5,float(face));
}
#ifndef OVR_FIELD_COMPUTE
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
#include "environment_traversal_profile.glsl"
#endif
#include "environment_sampling.glsl"
#ifdef OVR_FIELD_RAY_QUERY
#include "environment_ray_query.glsl"
#endif

float fieldShadowMap(sampler2DArray depths,int view,mat4 m,vec3 point,vec3 normal) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
    ++environmentTraversal[4];
#endif
    vec3 q=(m*vec4(point-field.origin.xyz,1)).xyz;
    if(environmentCaptureOutside(q)) return 1;
    vec3 rx=vec3(m[0][0],m[1][0],m[2][0]),ry=vec3(m[0][1],m[1][1],m[2][1]),rz=vec3(m[0][2],m[1][2],m[2][2]);
    float nz=dot(normal,rz);
    vec2 slope=abs(nz)>1e-12?-vec2(dot(normal,rx)/dot(rx,rx),dot(normal,ry)/dot(ry,ry))*dot(rz,rz)/nz:vec2(0);
    ivec2 size=textureSize(depths,0).xy;
    vec2 uv=q.xy*vec2(.5,-.5)+.5,texel=uv*vec2(size)-.5;
    ivec2 lower=ivec2(floor(texel));vec2 f=fract(texel);float sum=0;
    for(int y=0;y<2;++y) for(int x=0;x<2;++x) {
        ivec2 p=clamp(lower+ivec2(x,y),ivec2(0),size-1);
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
        ++environmentTraversal[13];
#endif
        float depth=texelFetch(depths,ivec3(p,view),0).r;
        vec2 offset=vec2(2,-2)*((vec2(p)+.5)/vec2(size)-uv);
        float visible=environmentCaptureVisible(q.z+dot(slope,offset),depth);
        sum+=visible*(x==0?1-f.x:f.x)*(y==0?1-f.y:f.y);
    }
    return sum;
}
float fieldShadow(int view,vec3 point,vec3 normal) {
#ifdef OVR_FIELD_RAY_QUERY
    return rayVisibility(point,normal,field.directions[view].xyz);
#else
    return fieldShadowMap(fieldDepth,view,field.matrices[view],point,normal);
#endif
}
float fieldSourceShadow(uint lobe,uint sampleIndex,vec3 point,vec3 normal,vec3 direction) {
#ifdef OVR_FIELD_RAY_QUERY
    return rayVisibility(point,normal,direction);
#else
    if(dot(normal,direction)<=0) return 0;
    if(environmentSource(0u)==environmentSource(1u)) lobe=0u;
    uint layer=lobe*OVR_ENVIRONMENT_IMPORTANCE_SAMPLES+sampleIndex;
    return fieldShadowMap(fieldSourceDepth,int(layer),environmentSourceMatrix(layer),point,normal);
#endif
}
// Preserve the prepared irradiance. Coarse visibility quadrature estimates
// attenuation only; it must not replace an accurately filtered HDR source.
// Shading normals weight radiance; only the rasterized surface normal can
// describe its depth plane. Normal maps must not tilt the shadow receiver.
vec3 fieldDiffuseVisibility(vec3 worldPoint,vec3 normal,vec3 geometric,float coat,float sourceVisibility[OVR_ENVIRONMENT_IMPORTANCE_SAMPLES]) {
#ifdef OVR_FIELD_RAY_QUERY
    if(field.clips.w>0)
        return rayDiffuseVisibility(worldPoint,normal,geometric,coat,sourceVisibility);
#endif
    vec3 visible=vec3(0),incident=vec3(0);float total=0,visibleWeight=0;
    int source=int(lighting.environmentControl.x);
    if(lighting.environmentDiffuseRadiance.x>=0)
        source=int(lighting.environmentDiffuseRadiance.x);
    bool importance=environmentImportance && any(notEqual(textureSize(textures[nonuniformEXT(source)],0),ivec2(1)));
    for(int i=0;i<int(field.clips.y);++i) {
        vec3 d=field.directions[i].xyz;
        float cosine=max(dot(normal,d),0),weight=cosine*field.directions[i].w;
        if(weight<=0) continue;
        weight*=mix(1,.96*(1-pow(1-cosine,5)),coat);
        float visibility=dot(geometric,d)>0?fieldShadow(i,worldPoint,geometric):0;
        total+=weight;visibleWeight+=weight*visibility;
        // A constant source cancels from each channel's visibility ratio.
        // Keep the geometric weights, including incoming coat transmission.
        if(!importance) continue;
        vec4 incoming=environmentSamples[OVR_ENVIRONMENT_QUADRATURE_OFFSET+uint(i)];
        const float quadraturePdf=96/(4*samplingPi);
        weight*=quadraturePdf/(quadraturePdf+float(OVR_ENVIRONMENT_IMPORTANCE_SAMPLES)*incoming.a);
        incident+=incoming.rgb*weight;visible+=incoming.rgb*(weight*visibility);
    }
    if(importance) {
        for(uint i=0u;i<OVR_ENVIRONMENT_IMPORTANCE_SAMPLES;++i) {
            vec4 selected=environmentDirectionSample(0u,i);
            float cosine=max(dot(normal,selected.xyz),0);
            if(cosine<=0 || selected.w<=0) continue;
            float weight=cosine*mix(1,.96*(1-pow(1-cosine,5)),coat)
                /(96/(4*samplingPi)+float(OVR_ENVIRONMENT_IMPORTANCE_SAMPLES)*selected.w);
            vec3 incoming=environmentRadianceSample(0u,i)*weight;
            incident+=incoming;
            visible+=incoming*sourceVisibility[i];
        }
    }
    float fallback=total>0?visibleWeight/total:0;
    return vec3(incident.x>1e-20?visible.x/incident.x:fallback,
                incident.y>1e-20?visible.y/incident.y:fallback,
                incident.z>1e-20?visible.z/incident.z:fallback);
}
// Fit the nearest depth sample using one-sided derivatives. Interpolating
// roof and floor depths across a silhouette invents a sloping occluder.
float fieldDepthSlope(float before,float center,float after) {
    float a=center-before,b=after-center;
    if(a*b<=0) return 0;
    return abs(a)<abs(b)?a:b;
}
vec3 fieldDepthSample(int view,ivec2 p,vec2 uv,vec4 receiverPlane) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
    ++environmentTraversal[13];
#endif
    ivec2 size=textureSize(fieldDepth,0).xy;
    float center=texelFetch(fieldDepth,ivec3(p,view),0).r;
    if(center==1) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
        ++environmentTraversal[18];
#endif
        return vec3(1,0,0);
    }
    vec2 centerNdc=((vec2(p)+.5)/vec2(size)-.5)*vec2(2,-2);
    if(receiverPlane.w>0 && abs(center-receiverPlane.z-dot(receiverPlane.xy,centerNdc))<2e-5) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
        ++environmentTraversal[19];
#endif
        return vec3(receiverPlane.z+dot(receiverPlane.xy,(uv-.5)*vec2(2,-2)),receiverPlane.xy);
    }
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
    environmentTraversal[13]+=4u;
#endif
    float left=texelFetch(fieldDepth,ivec3(max(p-ivec2(1,0),ivec2(0)),view),0).r;
    float right=texelFetch(fieldDepth,ivec3(min(p+ivec2(1,0),size-1),view),0).r;
    float above=texelFetch(fieldDepth,ivec3(max(p-ivec2(0,1),ivec2(0)),view),0).r;
    float below=texelFetch(fieldDepth,ivec3(min(p+ivec2(0,1),size-1),view),0).r;
    vec2 slope=vec2(fieldDepthSlope(left,center,right),fieldDepthSlope(above,center,below));
    float depth=center+dot(slope,uv*vec2(size)-(vec2(p)+.5));
    return vec3(depth,slope*vec2(size)*vec2(.5,-.5));
}
int fieldRayView(vec3 direction) {
    vec3 uv=fieldCoordinates(direction);int size=int(field.clips.x);
    ivec2 p=clamp(ivec2(uv.xy*size),ivec2(0),ivec2(size-1));
    return int(uv.z)*size*size+p.y*size+p.x;
}

// A planar test can resolve a ray immediately or defer the exact hierarchy walk.
// Keep a separate single-call path for sharp reflections and hardware ray queries.
const int fieldFullRay=0,fieldPlanarTest=1,fieldWalk=2;
const float fieldNeedsWalk=-1.0,fieldNeedsShadow=-2.0;
float fieldRayVisibility(vec3 point,vec3 normal,vec3 direction,int phase) {
#ifdef OVR_FIELD_RAY_QUERY
    return rayVisibility(point,normal,direction);
#else
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
    if(phase!=fieldWalk) ++environmentTraversal[5];
#endif
    if(dot(normal,direction)<=0) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
        ++environmentTraversal[6];
#endif
        return 0;
    }
    int view=fieldRayView(direction);
    mat4 m=field.matrices[view];
    vec3 rx=vec3(m[0][0],m[1][0],m[2][0]),ry=vec3(m[0][1],m[1][1],m[2][1]),rz=vec3(m[0][2],m[1][2],m[2][2]);
    float nz=dot(normal,rz);
    vec2 slope=abs(nz)>1e-12?-vec2(dot(normal,rx)/dot(rx,rx),dot(normal,ry)/dot(ry,ry))*dot(rz,rz)/nz:vec2(0);
    vec3 receiver=(m*vec4(point-field.origin.xyz,1)).xyz;
    vec4 receiverPlane=vec4(slope,receiver.z-dot(slope,receiver.xy),abs(nz)>1e-12?1:0);
    float bias=1e-4*max(field.spacing.x,max(field.spacing.y,field.spacing.z));
    vec3 origin=(m*vec4(point-field.origin.xyz+normal*bias,1)).xyz;
    vec3 delta=(m*vec4(direction,0)).xyz;
    if(delta.z>=-1e-10) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
        ++environmentTraversal[7];
#endif
        return phase==fieldPlanarTest?fieldNeedsShadow:fieldShadow(view,point,normal);
    }
    if(any(greaterThan(abs(origin.xy),vec2(1))) || origin.z<0) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
        ++environmentTraversal[8];
#endif
        return 1;
    }
    vec2 start=origin.xy*vec2(.5,-.5)+.5;
    vec2 velocity=delta.xy*vec2(.5,-.5);
    float end=max(0,-origin.z/delta.z);
    for(int axis=0;axis<2;++axis)
        if(abs(velocity[axis])>1e-12)
            end=min(end,((velocity[axis]>0?1:0)-start[axis])/velocity[axis]);
    // Resolve broad planar occluders directly before walking individual cells.
    // A predicted intersection is accepted only after sampling its actual cell.
    if(phase!=fieldWalk) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
        ++environmentTraversal[9];
#endif
        ivec2 extent=textureSize(fieldDepth,0).xy;
        vec3 q=origin;
        vec3 sampled=fieldDepthSample(view,clamp(ivec2(start*vec2(extent)),ivec2(0),extent-1),start,receiverPlane);
        float candidate=0;
        for(int refine=0;refine<2 && sampled.x<1;++refine) {
            float derivative=delta.z-dot(sampled.yz,delta.xy);
            if(abs(derivative)<1e-12) break;
            candidate+=(sampled.x-q.z)/derivative;
            if(candidate<=0 || candidate>=end) break;
            q=origin+delta*candidate;
            vec2 position=q.xy*vec2(.5,-.5)+.5;
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
            ++environmentTraversal[9];
#endif
            sampled=fieldDepthSample(view,clamp(ivec2(position*vec2(extent)),ivec2(0),extent-1),position,receiverPlane);
            if(sampled.x<1 && abs(q.z-sampled.x)<2e-5) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
                ++environmentTraversal[10];
#endif
                return 0;
            }
        }
    }
    if(phase==fieldPlanarTest) return fieldNeedsWalk;
    int highest=textureQueryLevels(fieldDepthBounds)-1,level=highest;
    // Query a constant LOD, then derive each lane's mip size. Traversal levels
    // diverge within a fragment quad; variable-LOD size queries can otherwise
    // produce invalid dimensions on software Vulkan. Clamp the shift because
    // the leaf level is -1, even when its bounds-size expression is unused.
    ivec2 depthExtent=textureSize(fieldDepth,0).xy;
    ivec2 boundsExtent=textureSize(fieldDepthBounds,0).xy;
    float t=0;
    const float margin=2e-5;
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
    uint profileSteps=0u;
#endif
    for(int iteration=0;iteration<2048 && t<end;++iteration) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
        ++profileSteps;
        ++environmentTraversal[11];
#endif
        vec3 q=origin+delta*t;
        vec2 position=start+velocity*t;
        // Choose the cell ahead of a boundary, but evaluate the surface at the
        // unperturbed ray position. This also handles negative traversal.
        ivec2 extent=level<0?depthExtent:mipExtent(boundsExtent,level);
        ivec2 cell=clamp(ivec2((position+sign(velocity)*2e-7)*vec2(extent)),ivec2(0),extent-1);
        vec2 edge=(vec2(cell)+vec2(greaterThan(velocity,vec2(0))))/vec2(extent);
        float cellEnd=end;
        for(int axis=0;axis<2;++axis)
            if(abs(velocity[axis])>1e-12)
                cellEnd=min(cellEnd,(edge[axis]-start[axis])/velocity[axis]);
        if(level>=0) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
            ++environmentTraversal[14];
#endif
            vec2 bounds=unpackUnorm2x16(texelFetch(fieldDepthBounds,ivec3(cell,view),level).r);
            float farDepth=origin.z+delta.z*cellEnd;
            bool empty=bounds.x>bounds.y || q.z<bounds.x-margin || farDepth>bounds.y+margin;
            if(!empty) {--level;continue;}
        } else {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
            ++environmentTraversal[12];
#endif
            vec3 sampled=fieldDepthSample(view,cell,position,receiverPlane);
            float derivative=delta.z-dot(sampled.yz,delta.xy);
            if(sampled.x<1 && abs(derivative)>1e-12) {
                float candidate=t+(sampled.x-q.z)/derivative;
                if(candidate>0 && candidate>=t && candidate<=cellEnd) {
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
                    environmentTraversalWalk(profileSteps,true);
#endif
                    return 0;
                }
            }
        }
        t=max(cellEnd,uintBitsToFloat(floatBitsToUint(t)+1u));
        level=min(level+1,highest);
    }
#ifdef OVR_ENVIRONMENT_TRAVERSAL_PROFILE
    environmentTraversal[15]+=uint(profileSteps==2048u && t<end);
    environmentTraversalWalk(profileSteps,false);
#endif
    return 1;
#endif
}
// Source visibility depends on geometry and direction, not the material lobe.
// Share it between base/coat, and diffuse when both use the same source.
void fieldSourceVisibility(vec3 point,vec3 N,vec3 geometric,bool diffuseNeeded,bool specularNeeded,
    out float diffuse[OVR_ENVIRONMENT_IMPORTANCE_SAMPLES],out float specular[OVR_ENVIRONMENT_IMPORTANCE_SAMPLES]) {
    for(uint i=0u;i<OVR_ENVIRONMENT_IMPORTANCE_SAMPLES;++i) {diffuse[i]=1;specular[i]=1;}
    if(!environmentVisibility || !environmentImportance) return;
    int dSource=environmentSource(0u),sSource=environmentSource(1u);
    diffuseNeeded=diffuseNeeded && any(notEqual(textureSize(textures[nonuniformEXT(dSource)],0),ivec2(1)));
    specularNeeded=specularNeeded && any(notEqual(textureSize(textures[nonuniformEXT(sSource)],0),ivec2(1)));
    for(uint i=0u;i<OVR_ENVIRONMENT_IMPORTANCE_SAMPLES;++i) {
        if(diffuseNeeded) {
            vec4 selected=environmentDirectionSample(0u,i);
            diffuse[i]=selected.w>0 && dot(N,selected.xyz)>0?fieldSourceShadow(0u,i,point,geometric,selected.xyz):0;
        }
        if(specularNeeded) {
            if(diffuseNeeded && dSource==sSource) specular[i]=diffuse[i];
            else {
                vec4 selected=environmentDirectionSample(1u,i);
                specular[i]=selected.w>0 && dot(N,selected.xyz)>0?fieldSourceShadow(1u,i,point,geometric,selected.xyz):0;
            }
        }
    }
}
vec3 fieldIncoming(vec3 direction) {
    int source=int(lighting.environmentControl.x);
    vec3 e=vec3(dot(lighting.environmentRotation[0].xyz,direction),dot(lighting.environmentRotation[1].xyz,direction),dot(lighting.environmentRotation[2].xyz,direction));
    vec2 uv=vec2(atan(e.z,e.x)/(2*3.141592653589793)+.5,acos(clamp(e.y,-1,1))/3.141592653589793);
    vec2 extent=vec2(textureSize(textures[nonuniformEXT(source)],0));
    uv.y=clamp(uv.y,.5/extent.y,1-.5/extent.y);
    return textureLod(textures[nonuniformEXT(source)],uv,0).rgb;
}
vec3 fieldGgxDirection(uint j,float count,vec2 rotation,float blend,vec3 stretched,float alpha,
                       vec3 tangent,vec3 bitangent,vec3 N,vec3 V,out vec3 H) {
    vec2 sampleUv=fract(vec2((float(j)+.5)/count,float(bitfieldReverse(j))*2.3283064365386963e-10)+rotation);
#ifdef OVR_SURFACE_TEMPORAL
    if(temporalSamplingValid[temporalLobe]) sampleUv=fract(sampleUv+temporalRotation());
#endif
    float radius=sqrt(sampleUv.x),phi=6.283185307179586*sampleUv.y;
    float t1=radius*cos(phi),t2=radius*sin(phi);
    t2=(1-blend)*sqrt(max(0,1-t1*t1))+blend*t2;
    float z=sqrt(max(0,1-t1*t1-t2*t2));
    vec3 h=normalize(vec3(alpha*(-stretched.z*t2+stretched.x*z),alpha*t1,max(0,stretched.x*t2+stretched.z*z)));
    H=tangent*h.x+bitangent*h.y+N*h.z;
    return 2*clamp(dot(V,H),0,1)*H-V;
}
vec3 fieldGgxVisibility(vec3 point,vec3 N,vec3 V,vec3 geometric,float roughness,vec3 f0,float coat,float sourceVisibility[OVR_ENVIRONMENT_IMPORTANCE_SAMPLES]) {
    if(roughness<=.05) return vec3(fieldRayVisibility(point,geometric,reflect(-V,N),fieldFullRay));
    float nv=max(dot(N,V),1e-5),alpha=roughness*roughness,a2=alpha*alpha;
    vec3 tangent=V-N*dot(N,V);
    if(dot(tangent,tangent)<1e-12) tangent=fieldRight(N);
    tangent=normalize(tangent);vec3 bitangent=cross(N,tangent);
    vec3 stretched=normalize(vec3(alpha*sqrt(max(0,1-nv*nv)),0,nv));
    float blend=.5*(1+stretched.z),lambdaV=.5*(sqrt(1+a2*(1/(nv*nv)-1))-1);
    vec3 f90=PBR_F90(f0),incident=vec3(0),visible=vec3(0);
    float total=0,visibleWeight=0;
    int source=environmentSource(1u);
    bool importance=environmentImportance && any(notEqual(textureSize(textures[nonuniformEXT(source)],0),ivec2(1)));
    // Textured sources mix importance and BRDF samples. A constant
    // source uses only BRDF directions.
    uint sampleCount=importance?20u:16u;
    vec2 rotation=vec2(0);
#ifdef OVR_PIXEL_COORD
    // One pattern for every pixel made each direction's visibility edge a hard line on the receiver: a floor of
    // roughness .38 drew the windows its lobe crosses as sharp, blocky mirror images ("wet" concrete; RTX shows a
    // smooth sheen). Interleaved gradient noise, shifted by the frame serial, gives neighbouring pixels and frames
    // complementary directions, so jittered or accumulated frames average the lobe instead.
    {
        vec2 cell=floor(OVR_PIXEL_COORD.xy)+5.588238*float(uint(lighting.displayControl.y)&63u);
        rotation=fract(52.9829189*fract(vec2(dot(cell,vec2(.06711056,.00583715)),
                                             dot(cell.yx+vec2(47,17),vec2(.06711056,.00583715)))));
    }
#endif
    uint firstBrdf=importance?OVR_ENVIRONMENT_IMPORTANCE_SAMPLES:0u;
    float brdfCount=float(sampleCount-firstBrdf);
#ifndef OVR_FIELD_RAY_QUERY
    // The 16 or 20 samples fit in one mask. Compact unresolved rays locally so
    // neighbouring pixels walk together even when different samples missed the
    // planar test. Regenerate directions instead of spilling a per-pixel array.
    uint pending=0u,blocked=0u,shadow=0u;
    for(uint i=firstBrdf;i<sampleCount;++i) {
        vec3 H;
        vec3 d=fieldGgxDirection(i-firstBrdf,brdfCount,rotation,blend,stretched,alpha,tangent,bitangent,N,V,H);
        if(dot(N,d)<=0) continue;
        float result=fieldRayVisibility(point,geometric,d,fieldPlanarTest);
        if(result==fieldNeedsWalk) pending|=1u<<i;
        if(result==fieldNeedsShadow) shadow|=1u<<i;
        if(result==0) blocked|=1u<<i;
    }
    while(pending!=0u) {
        uint i=uint(findLSB(pending));
        pending&=pending-1u;
        vec3 H;
        vec3 d=fieldGgxDirection(i-firstBrdf,brdfCount,rotation,blend,stretched,alpha,tangent,bitangent,N,V,H);
        if(fieldRayVisibility(point,geometric,d,fieldWalk)==0) blocked|=1u<<i;
    }
#endif
    // Keep the original sample order for all floating-point accumulations.
    for(uint i=0u;i<sampleCount;++i) {
        bool lightSample=importance && i<OVR_ENVIRONMENT_IMPORTANCE_SAMPLES;
        vec4 sampled=vec4(0);vec3 d,H;
        if(lightSample) {
            sampled=environmentDirectionSample(1u,i);
            if(sampled.w<=0) continue;
            d=sampled.xyz;
        } else {
            d=fieldGgxDirection(i-firstBrdf,brdfCount,rotation,blend,stretched,alpha,tangent,bitangent,N,V,H);
        }
        float nl=dot(N,d);
        if(nl<=0) continue;
        // A retained shading normal can face away from V while admitting an
        // incoming direction opposite V. Keep the same finite half-vector
        // convention as direct lighting instead of normalizing zero here.
        if(lightSample) H=pbrHalfVector(V,d);
        float vh=clamp(dot(V,H),0,1);
        float lambdaL=.5*(sqrt(1+a2*(1/(nl*nl)-1))-1);
        float weight=(1+lambdaV)/(1+lambdaV+lambdaL);
        weight*=1-coat*(.04+.96*pow(1-nl,5));
        vec3 fresnel=f0+(f90-f0)*pow(1-vh,5);
        vec3 incoming=lightSample?environmentRadianceSample(1u,i):fieldIncoming(d);
        if(importance) {
            float nh=clamp(dot(N,H),0,1),denominator=1+(a2-1)*nh*nh;
            float distribution=a2/(samplingPi*denominator*denominator);
            float brdfPdf=distribution/(4*nv*(1+lambdaV));
            float lightPdf=lightSample?sampled.w:environmentSourcePdf(1u,source,environmentSourceUv(d));
            weight*=brdfPdf/(float(sampleCount-OVR_ENVIRONMENT_IMPORTANCE_SAMPLES)*brdfPdf
                +float(OVR_ENVIRONMENT_IMPORTANCE_SAMPLES)*lightPdf);
        }
        vec3 radiance=incoming*fresnel*weight;
        float visibility;
        if(lightSample) visibility=sourceVisibility[i];
#ifdef OVR_FIELD_RAY_QUERY
        else visibility=fieldRayVisibility(point,geometric,d,fieldFullRay);
#else
        // The grazing fallback is filtered and can have fractional visibility.
        else if((shadow&(1u<<i))!=0u) visibility=fieldShadow(fieldRayView(d),point,geometric);
        else visibility=float((blocked&(1u<<i))==0u);
#endif
        incident+=radiance;visible+=radiance*visibility;
        total+=weight;visibleWeight+=weight*visibility;
    }
    float fallback=total>0?visibleWeight/total:0;
    return vec3(incident.x>1e-20?visible.x/incident.x:fallback,
                incident.y>1e-20?visible.y/incident.y:fallback,
                incident.z>1e-20?visible.z/incident.z:fallback);
}
#endif
