// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "ovgl_udim.h"
#include <ovr/detail/udim.h>
#include "gl_core/image_layout.h"
#include "core/wall_profile.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>

namespace ovgl::detail {
namespace {
float linear(float x) { return x<=.04045f ? x/12.92f : std::pow((x+.055f)/1.055f,2.4f); }
float encoded(float x) { return x<=.0031308f ? 12.92f*x : 1.055f*std::pow(x,1.f/2.4f)-.055f; }
std::vector<uint8_t> downsample(const uint8_t* pixels, int w, int h, UdimRole role, bool srgb) {
    const int nw=std::max(1,w/2), nh=std::max(1,h/2);
    std::vector<uint8_t> out(size_t(nw)*nh*4);
    for (int y=0;y<nh;++y) for (int x=0;x<nw;++x) {
        float sum[4]{}; int count=0;
        // Integer coverage also includes odd final rows/columns. The products
        // must be wide even when the total image byte count is small (for
        // example, a 65536-by-1 image needs only 256 KiB of RGBA storage).
        const int begin_y=int(int64_t(y)*h/nh),end_y=int(int64_t(y+1)*h/nh);
        const int begin_x=int(int64_t(x)*w/nw),end_x=int(int64_t(x+1)*w/nw);
        for(int iy=begin_y;iy<end_y;++iy) for(int ix=begin_x;ix<end_x;++ix) {
            for(int c=0;c<4;++c) {
                float value=pixels[(size_t(iy)*w+ix)*4+c]/255.f;
                if(c<3 && srgb) value=linear(value);
                if(c<3 && role==UdimRole::Normal) value=value*2.f-1.f;
                sum[c]+=value;
            }
            ++count;
        }
        for(float& value:sum) value/=count;
        if(role==UdimRole::Normal) {
            const float length=std::sqrt(sum[0]*sum[0]+sum[1]*sum[1]+sum[2]*sum[2]);
            if(length>1e-12f) for(int c=0;c<3;++c) sum[c]/=length;
            else { sum[0]=sum[1]=0; sum[2]=1; }
            for(int c=0;c<3;++c) sum[c]=sum[c]*.5f+.5f;
        }
        for(int c=0;c<4;++c) {
            if(c<3 && srgb) sum[c]=encoded(sum[c]);
            out[(size_t(y)*nw+x)*4+c]=uint8_t(std::lround(std::clamp(sum[c],0.f,1.f)*255.f));
        }
    }
    return out;
}
} // namespace

std::vector<uint8_t> udim_downsample(const std::vector<uint8_t>& pixels,int w,int h,UdimRole role,bool srgb) {
    if(w<=0 || h<=0 || size_t(w)>std::numeric_limits<size_t>::max()/size_t(h)/4 || pixels.size()!=size_t(w)*h*4) return {};
    return downsample(pixels.data(),w,h,role,srgb);
}

bool load_udim(const std::string& pattern,const UdimCoverage& coverage,UdimRole role,bool srgb,
               int max_edge,const UdimRead& read,size_t scene_reserved,UdimClock::time_point scene_deadline,
               UdimTexture& out,std::string& error,size_t scene_budget,size_t set_budget,bool sparse) {
    out={};
    if(!valid_texture_scene_budget(scene_budget) || !valid_udim_set_budget(set_budget)) { error="invalid UDIM scene memory budget"; return false; }
    const auto deadline=std::min(scene_deadline,UdimClock::now()+std::chrono::milliseconds(kUdimSetTimeoutMs));
    UdimTexture next;
    const size_t directory=sparse ? OVR_UDIM_COLUMNS*OVR_UDIM_ROWS*4u : 0;
    if(sparse) {
        if(coverage.tiles.empty() || coverage.tiles.size()>64) {
            error="Sparse UDIM requires 1 to 64 resident tiles"; return false;
        }
        next.layers=int(coverage.tiles.size());
    } else {
        if(!coverage.layout(next.layout,error)) return false;
        next.layers=next.layout.bounds[2]*next.layout.bounds[3];
    }
    // A bounded USDZ cache lives beside, not inside, the copied member bytes.
    const size_t archive_bytes=pattern.find('[')==std::string::npos ? 0 : kUdimTileBytes;
    if(archive_bytes>=set_budget) { error="UDIM archive set budget exceeded"; return false; }
    const size_t set_limit=set_budget-archive_bytes;
    if(archive_bytes>scene_budget || scene_reserved>scene_budget-archive_bytes) { error="UDIM archive scene budget exceeded"; return false; }
    scene_reserved+=archive_bytes;
    size_t encoded_total=0,retained=0;
    try {
        int packed=0;
        for(int tile:coverage.tiles) {
            ovr::detail::WallProfile profile("udim-tile", uint64_t(tile));
            const auto remaining=std::chrono::duration_cast<std::chrono::milliseconds>(deadline-UdimClock::now()).count();
            if(remaining<=0) { error="UDIM set/scene deadline exceeded"; return false; }
            std::string path;
            std::vector<uint8_t> bytes;
            if(retained>=set_limit) { error="UDIM transfer budget exhausted"; return false; }
            const size_t read_limit=std::min({kUdimTileBytes,set_limit-retained,
                scene_budget-scene_reserved-retained});
            if(!expand_udim(pattern,tile,path,error) || !read(path,bytes,error,read_limit,uint32_t(remaining))) {
                error="UDIM tile "+std::to_string(tile)+": "+error; return false;
            }
            if(bytes.size()>read_limit || bytes.size()>kUdimEncodedSetBytes-encoded_total) {
                error="UDIM encoded byte budget exceeded"; return false;
            }
            encoded_total+=bytes.size();
            profile.mark("source-read");
            int w=0,h=0;
            if(!ovgl_image_layout(bytes.data(),bytes.size(),4,&w,&h)) { error="invalid or oversized UDIM image header"; return false; }
            const size_t source_bytes=size_t(w)*h*4;
            int cw=w,ch=h;
            while(max_edge>0 && (cw>max_edge || ch>max_edge)) { cw=std::max(1,cw/2); ch=std::max(1,ch/2); }
            if(!next.width) {
                next.width=cw; next.height=ch; next.mip_levels=1;
                if(size_t(cw)*ch*4>set_limit/size_t(next.layers)) {
                    error="UDIM array base exceeds set budget"; return false;
                }
                size_t mip_bytes=0;
                for(int mw=cw,mh=ch;!sparse && (mw>1 || mh>1);) {
                    mw=std::max(1,mw/2); mh=std::max(1,mh/2); ++next.mip_levels;
                    mip_bytes+=size_t(mw)*mh*4*next.layers;
                }
                const size_t base_bytes=size_t(cw)*ch*4*next.layers;
                retained=base_bytes+mip_bytes+directory;
                if(retained>set_limit || scene_reserved>scene_budget || retained>scene_budget-scene_reserved) {
                    error="UDIM retained set/scene byte budget exceeded"; return false;
                }
            } else if(cw!=next.width || ch!=next.height) {
                error="UDIM tiles have unequal post-cap dimensions"; return false;
            }
            // Include stb allocation, encoded input and the largest simultaneous
            // downsample destination. Renderer snapshots share the retained storage.
            const size_t temporary=bytes.size()+source_bytes+source_bytes/2;
            if(temporary>set_limit-retained || temporary>scene_budget-scene_reserved-retained) {
                error="UDIM simultaneous decode memory budget exceeded"; return false;
            }
            const size_t decode_limit=std::min(set_limit-retained-bytes.size(),
                scene_budget-scene_reserved-retained-bytes.size());
            const size_t base_bytes=size_t(cw)*ch*4*next.layers;
            next.pixels.resize(base_bytes+directory);
            next.mips.resize(retained-base_bytes-directory);
            profile.mark("layout-and-allocation");
            std::vector<uint8_t> decoded;
            if(!decode_udim_image(bytes,w,h,decode_limit,decoded)) { error="UDIM image body decode or allocation budget failed"; return false; }
            profile.mark("decode");
            const uint8_t* source=decoded.data();
            std::vector<uint8_t> scaled;
            while(w!=cw || h!=ch) {
                auto smaller=downsample(source,w,h,role,srgb);
                std::vector<uint8_t>().swap(decoded); scaled=std::move(smaller); source=scaled.data();
                w=std::max(1,w/2); h=std::max(1,h/2);
                if(UdimClock::now()>=deadline) { error="UDIM decode deadline exceeded"; return false; }
            }
            const int layer=sparse ? packed++ :
                ((tile-1001)/10-next.layout.bounds[1])*next.layout.bounds[2]+(tile-1001)%10-next.layout.bounds[0];
            // GPU mip generation (or independent normal filtering) operates
            // on each image. Never average neighboring UDIM tiles.
            if(sparse) next.pixels[base_bytes+4*size_t(tile-1001)]=uint8_t(layer+1);
            std::memcpy(next.pixels.data()+size_t(layer)*w*h*4,source,size_t(w)*h*4);
            profile.mark("resize-and-base-copy");
            size_t offset=0;
            while(!sparse && (w>1 || h>1)) {
                auto smaller=downsample(source,w,h,role,srgb);
                std::vector<uint8_t>().swap(decoded); scaled=std::move(smaller); source=scaled.data();
                w=std::max(1,w/2); h=std::max(1,h/2);
                const size_t level_bytes=size_t(w)*h*4;
                std::memcpy(next.mips.data()+offset+size_t(layer)*level_bytes,source,level_bytes);
                offset+=level_bytes*next.layers;
                if(UdimClock::now()>=deadline) { error="UDIM mip deadline exceeded"; return false; }
            }
            if(UdimClock::now()>=deadline) { error="UDIM acquisition deadline exceeded"; return false; }
            profile.mark("mips-and-copy");
            if(profile.enabled()) {
                // logging: allow fprintf - opt-in load accounting, not frame telemetry.
                std::fprintf(stderr,"OVR udim-tile tile=%d encoded-bytes=%zu source-rgba-bytes=%zu set-retained-bytes=%zu path=%s\n",
                    tile,bytes.size(),source_bytes,retained,path.c_str());
            }
        }
    } catch(const std::bad_alloc&) { error="UDIM allocation failed"; return false; }
    out=std::move(next); return true;
}
} // namespace ovgl::detail
