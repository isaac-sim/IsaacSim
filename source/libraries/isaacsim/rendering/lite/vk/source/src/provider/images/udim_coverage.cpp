// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "compat/ovgl/ovgl_udim.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
namespace ovgl::detail {
namespace {
using Point = std::array<double, 2>;
bool intersect(const float uv[6], int u, int v) {
    std::vector<Point> polygon{{uv[0],uv[1]}, {uv[2],uv[3]}, {uv[4],uv[5]}};
    for (int plane=0; plane<4 && !polygon.empty(); ++plane) {
        const int axis=plane/2;
        const double edge=(axis ? v : u)+(plane%2);
        const auto inside=[&](const Point& p) { return plane%2 ? p[axis]<=edge : p[axis]>=edge; };
        std::vector<Point> clipped;
        Point previous=polygon.back();
        for (const Point& p : polygon) {
            if (inside(p)!=inside(previous)) {
                const double t=(edge-previous[axis])/(p[axis]-previous[axis]);
                clipped.push_back({previous[0]+t*(p[0]-previous[0]), previous[1]+t*(p[1]-previous[1])});
            }
            if (inside(p)) clipped.push_back(p);
            previous=p;
        }
        polygon=std::move(clipped);
    }
    if (polygon.empty()) return false;
    double area=0;
    for (size_t i=0; i<polygon.size(); ++i) {
        const auto& a=polygon[i]; const auto& b=polygon[(i+1)%polygon.size()];
        area+=a[0]*b[1]-a[1]*b[0];
    }
    if (area!=0) return true;
    // Constant or line UVs are valid. A boundary-only contact on a nondegenerate
    // triangle is not coverage; degenerate UVs use the same floor as the shader.
    const double original=(uv[2]-uv[0])*(uv[5]-uv[1])-(uv[4]-uv[0])*(uv[3]-uv[1]);
    if (original!=0) return false;
    Point mean{};
    for (const auto& p : polygon) { mean[0]+=p[0]; mean[1]+=p[1]; }
    return std::floor(mean[0]/polygon.size())==u && std::floor(mean[1]/polygon.size())==v;
}
}
bool expand_udim(const std::string& pattern,int tile,std::string& out,std::string& error) {
    out.clear();
    const size_t token=pattern.find("<UDIM>"), query=pattern.find('?'), open=pattern.find('['), close=pattern.rfind(']');
    const size_t end=query==std::string::npos ? pattern.size() : query;
    const size_t slash=pattern.rfind('/',end);
    if(tile<1001 || tile>1320 || token==std::string::npos || pattern.find("<UDIM>",token+6)!=std::string::npos ||
       token>=end || (slash!=std::string::npos && token<slash) ||
       (open!=std::string::npos && (close!=pattern.size()-1 || token<open || token>close))) {
        error="unsupported UDIM filename pattern or tile number"; return false;
    }
    out=pattern.substr(0,token)+std::to_string(tile)+pattern.substr(token+6);
    return true;
}

bool UdimCoverage::layout(GpuUdimLayout& out,std::string& error) const {
    out={};
    if(tiles.empty()) { error="UDIM has no bound triangle UV coverage"; return false; }
    int min_u=10,min_v=32,max_u=0,max_v=0;
    for(int tile:tiles) {
        if(tile<1001 || tile>1320) { error="UDIM tile outside numbering domain"; return false; }
        const int u=(tile-1001)%10,v=(tile-1001)/10;
        min_u=std::min(min_u,u); min_v=std::min(min_v,v); max_u=std::max(max_u,u); max_v=std::max(max_v,v);
    }
    const int columns=max_u-min_u+1,rows=max_v-min_v+1;
    if(columns*rows>64) { error="UDIM rectangle exceeds 64 cells"; return false; }
    out.bounds[0]=min_u; out.bounds[1]=min_v; out.bounds[2]=columns; out.bounds[3]=rows;
    for(int tile:tiles) {
        const int layer=((tile-1001)/10-min_v)*columns+(tile-1001)%10-min_u;
        out.valid[layer/32]|=uint32_t{1}<<(layer%32);
    }
    return true;
}

bool UdimCoverage::add_triangle(const float uv[6],std::string& error,bool sparse) {
    double low[2]={uv[0],uv[1]},high[2]={uv[0],uv[1]};
    for(int i=0;i<6;++i) {
        if(!std::isfinite(uv[i]) || uv[i]>(i%2 ? 32 : 10)) {
            error="UDIM UV is nonfinite or outside the supported numbering domain"; return false;
        }
        low[i%2]=std::min(low[i%2],double(uv[i])); high[i%2]=std::max(high[i%2],double(uv[i]));
    }
    int lo[2],hi[2];
    // Negative UDIM coordinates address missing tiles. Only enumerate the
    // part intersecting the nonnegative numbering domain; never wrap it.
    // Clip before integer conversion, including very large finite negatives.
    if (high[0] < 0 || high[1] < 0) return true;
    for(int a=0;a<2;++a) {
        lo[a]=int(std::floor(std::max(0.0,low[a])));
        hi[a]=int(std::floor(high[a]>low[a] ? std::nextafter(high[a],low[a]) : high[a]));
    }
    if (hi[0]<lo[0] || hi[1]<lo[1]) return true;
    if(hi[0]>=10 || hi[1]>=32 || (!sparse && (hi[0]-lo[0]+1)*(hi[1]-lo[1]+1)>64)) {
        error="UDIM triangle exceeds supported 64-cell coverage"; return false;
    }
    // Almost every triangle lands only on tiles already covered: the set is
    // then unchanged and its layout was validated when it was formed. Copying
    // and revalidating the set per triangle cost 82 s on DSX's load.
    int touched[10*32]; int count=0;
    for(int v=lo[1];v<=hi[1];++v) for(int u=lo[0];u<=hi[0];++u)
        if(intersect(uv,u,v)) touched[count++]=1001+u+10*v;
    if(std::all_of(touched,touched+count,[&](int tile){return tiles.count(tile)!=0;})) return true;
    // The sparse directory covers the whole numbering domain. Only actual
    // files consume descriptors, so a large gap is legal.
    if(sparse) { tiles.insert(touched,touched+count); return true; }
    UdimCoverage candidate=*this;
    candidate.tiles.insert(touched,touched+count);
    if(candidate.tiles.empty()) return true;
    GpuUdimLayout checked{};
    if(!candidate.layout(checked,error)) return false;
    tiles=std::move(candidate.tiles); return true;
}

bool udim_sample(const GpuUdimLayout& layout,float u,float packed_v,int flip,int& layer,float uv[2]) {
    const float v=1.f-packed_v;
    if(!std::isfinite(u) || !std::isfinite(v) || u<0 || u>=10 || v<0 || v>=32) return false;
    const int x=int(std::floor(u))-layout.bounds[0], y=int(std::floor(v))-layout.bounds[1];
    if(x<0 || y<0 || x>=layout.bounds[2] || y>=layout.bounds[3]) return false;
    layer=y*layout.bounds[2]+x;
    if(layer>=64 || !(layout.valid[layer/32]&(uint32_t{1}<<(layer%32)))) return false;
    uv[0]=u-std::floor(u); uv[1]=1.f-(v-std::floor(v));
    if(flip) uv[1]=1.f-uv[1];
    return true;
}

}
