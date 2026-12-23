// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Enter together to share traversal order. Each lane retains its own finite
// segment and witness. Votes only add traversal when another lane needs it;
// correctness does not depend on subgroup reconvergence or uniform node IDs.
// Empty/finished lanes vote false and never manufacture an occlusion.
float packetSegmentVisibility(vec3 origin,vec3 direction,float maximum,
                              bool enabled,out uint witness) {
    witness=0u;
    if(swScene[0]==0u)return 1;
    bool pending=enabled;
    uint node=0u;
    while(node!=0xffffffffu && subgroupAny(pending)) {
        SoftwareNode box=swSceneNode(node);
        bool hit=pending && swBox(box,origin,direction,maximum);
        if(!subgroupAny(hit)){node=swNext(node);continue;}
        // Padding has no object/triangle metadata. Reject it locally too, even
        // if opportunistic subgroup execution combines different node IDs.
        if(box.valid==0u){node=swNext(node);continue;}
        if(node<swScene[1]){node=2u*node+1u;continue;}
        uvec4 object=swObject(box.index);SoftwareMesh mesh=swMesh(object.x);
        SoftwareInputInstance instance=swInstance(object.y);mat4 inv=swInverse(box.index);
        bool meshPending=hit;
        if(inv[3][3]==0) {
            mat4 m=instance.transform;
            uint flags=object.z;
            if(determinant(mat3(m))<0)flags^=2u;
            for(uint i=0u;i<mesh.count/3u && subgroupAny(meshPending);++i) {
                uvec3 triangle=swTriangle(mesh,i);
                vec4 a=m*vec4(swPosition(triangle.x),1),b=m*vec4(swPosition(triangle.y),1),c=m*vec4(swPosition(triangle.z),1);
                if(a.w==0 || b.w==0 || c.w==0)continue;
                bool blocked=meshPending && swHit(a.xyz/a.w-swOrigin(),b.xyz/b.w-swOrigin(),c.xyz/c.w-swOrigin(),
                                                  triangle,instance,object.y,flags,origin,direction,maximum);
                if(blocked){witness=object.y+1u;pending=false;meshPending=false;}
            }
        } else {
            vec3 localOrigin=(inv*vec4(origin,1)).xyz,localDirection=(inv*vec4(direction,0)).xyz;
            uint part=0u;
            while(part!=0xffffffffu && subgroupAny(meshPending)) {
                SoftwareNode local=swGeometryNode(mesh.node+part);
                bool localHit=meshPending && swBox(local,localOrigin,localDirection,maximum);
                if(!subgroupAny(localHit)){part=swNext(part);continue;}
                if(local.valid==0u){part=swNext(part);continue;}
                if(part<mesh.leaf){part=2u*part+1u;continue;}
                uvec3 triangle=swTriangle(mesh,local.index);
                bool blocked=localHit && swHit(swPosition(triangle.x),swPosition(triangle.y),swPosition(triangle.z),
                                               triangle,instance,object.y,object.z,localOrigin,localDirection,maximum);
                if(blocked){witness=object.y+1u;pending=false;meshPending=false;}
                part=swNext(part);
            }
        }
        node=swNext(node);
    }
    return witness==0u?1:0;
}
