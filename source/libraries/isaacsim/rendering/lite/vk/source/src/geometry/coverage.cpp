// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <ovr/geometry_coverage.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace ovr::geometry {
namespace {
struct Triangle {uint32_t source;std::array<float,3> centroid;};
static_assert(sizeof(Triangle)==16);
struct Cancelled {};
// Interior balanced partitions have at most two sizes. At the terminal split,
// fewer children avoid unnecessarily small leaves and can create four sizes.
// Count levels without visiting potentially millions of individual nodes.
size_t nodeCount(uint32_t triangles,const CoverageHierarchyOptions& options) {
  struct Level {uint32_t size;uint64_t multiplicity;};
  std::array<Level,4> level{{{triangles,1}}};
  uint64_t total=0;
  for(uint32_t depth=0;depth<=options.maxDepth;++depth) {
    std::array<Level,4> next{};
    const auto add=[&](uint32_t size,uint64_t count) {
      if(!count)return;
      for(auto& group:next)if(!group.multiplicity || group.size==size) {
        group.size=size;group.multiplicity+=count;return;
      }
      throw std::logic_error("Unbalanced coverage hierarchy count");
    };
    for(const auto& group:level)if(group.multiplicity) {
      total+=group.multiplicity;
      if(total>UINT32_MAX || total>options.outputBytes/sizeof(HierarchyNode))
        throw std::length_error("Coverage hierarchy node budget exceeded");
      if(group.size<=options.leafTriangles || depth==options.maxDepth)continue;
      const uint32_t children=std::min(options.branching,1+(group.size-1)/options.leafTriangles);
      add(group.size/children,group.multiplicity*(children-group.size%children));
      add(group.size/children+1,group.multiplicity*(group.size%children));
    }
    level=next;
    if(!level[0].multiplicity)break;
  }
  return size_t(total);
}
struct Builder {
  std::span<const Vertex> vertices;
  std::span<const uint32_t> indices;
  CoverageHierarchyOptions options;
  std::stop_token stop;
  CoverageHierarchy result;
  std::vector<Triangle> triangles;
  void cancelled() const {if(stop.stop_requested())throw Cancelled{};}
  uint32_t build(size_t first,size_t count,uint32_t depth) {
    cancelled();
    const uint32_t at=uint32_t(result.nodes.size());result.nodes.emplace_back();
    HierarchyNode node;
    node.lower={INFINITY,INFINITY,INFINITY,0};node.upper={-INFINITY,-INFINITY,-INFINITY,0};
    node.range={uint32_t(result.indices.size()),uint32_t(count*3),0,0};
    const auto merge=[&](const auto& lower,const auto& upper) {
      for(unsigned a=0;a<3;++a){node.lower[a]=std::min(node.lower[a],lower[a]);node.upper[a]=std::max(node.upper[a],upper[a]);}
    };
    auto begin=triangles.begin()+first,end=begin+count;
    if(count<=options.leafTriangles || depth==options.maxDepth) {
      node.range[3]=1;
      std::sort(begin,end,[](const Triangle& a,const Triangle& b){return a.source<b.source;});
      for(auto it=begin;it!=end;++it) {
        if(((it-begin)&4095)==0)cancelled();
        result.sourceTriangles.push_back(it->source);
        for(unsigned k=0;k<3;++k) {
          const uint32_t index=indices[size_t(it->source)*3+k];result.indices.push_back(index);
          merge(vertices[index].position,vertices[index].position);
        }
      }
    } else {
      std::array<float,3> lo{INFINITY,INFINITY,INFINITY},hi{-INFINITY,-INFINITY,-INFINITY};
      for(auto it=begin;it!=end;++it) {
        if(((it-begin)&4095)==0)cancelled();
        for(unsigned a=0;a<3;++a){lo[a]=std::min(lo[a],it->centroid[a]);hi[a]=std::max(hi[a],it->centroid[a]);}
      }
      unsigned axis=0;
      for(unsigned a=1;a<3;++a)if(double(hi[a])-lo[a]>double(hi[axis])-lo[axis])axis=a;
      const auto less=[axis](const Triangle& a,const Triangle& b) {
        return a.centroid[axis]<b.centroid[axis] ||
          (a.centroid[axis]==b.centroid[axis] && a.source<b.source);
      };
      const size_t children=std::min<size_t>(options.branching,1+(count-1)/options.leafTriangles);
      size_t offset=0;
      for(size_t child=0;child<children;++child) {
        const size_t childCount=count/children+(child<count%children);
        if(child+1<children)std::nth_element(begin+offset,begin+offset+childCount,end,less);
        const auto id=build(first+offset,childCount,depth+1);
        merge(result.nodes[id].lower,result.nodes[id].upper);offset+=childCount;
      }
    }
    node.range[2]=uint32_t(result.nodes.size());result.nodes[at]=node;return at;
  }
};
} // namespace
size_t CoverageHierarchy::reservedBytes() const {
  return indices.capacity()*sizeof(uint32_t)+sourceTriangles.capacity()*sizeof(uint32_t)+nodes.capacity()*sizeof(HierarchyNode);
}
std::optional<CoverageHierarchy> prepareCoverageHierarchy(std::span<const Vertex> vertices,
    std::span<const uint32_t> indices,CoverageHierarchyOptions options,std::stop_token stop) {
  if(!options.leafTriangles || (options.branching!=2 && options.branching!=4 && options.branching!=8) ||
     options.maxDepth>32 || !options.inputBytes || !options.outputBytes || !options.scratchBytes ||
     vertices.size()>UINT32_MAX || indices.size()>UINT32_MAX || indices.size()%3)
    throw std::invalid_argument("Invalid coverage hierarchy input/options");
  if(stop.stop_requested() || indices.empty())return {};
  if(vertices.size()>options.inputBytes/sizeof(Vertex) ||
     indices.size()>(options.inputBytes-vertices.size()*sizeof(Vertex))/sizeof(uint32_t))
    throw std::length_error("Coverage hierarchy input budget exceeded");
  const size_t count=indices.size()/3,nodes=nodeCount(uint32_t(count),options);
  if(count>options.scratchBytes/sizeof(Triangle))
    throw std::length_error("Coverage hierarchy scratch budget exceeded");
  const size_t nodeBytes=nodes*sizeof(HierarchyNode);
  if(count>(options.outputBytes-nodeBytes)/(4*sizeof(uint32_t)))
    throw std::length_error("Coverage hierarchy output budget exceeded");
  Builder b{vertices,indices,options,stop};
  b.triangles.resize(count);b.result.indices.reserve(indices.size());
  b.result.sourceTriangles.reserve(count);b.result.nodes.reserve(nodes);
  if(b.triangles.capacity()>options.scratchBytes/sizeof(Triangle) || b.result.reservedBytes()>options.outputBytes)
    throw std::length_error("Coverage hierarchy allocator exceeds budget");
  try {
    for(size_t t=0;t<count;++t) {
      if((t&4095)==0)b.cancelled();
      std::array<double,3> centroid{};
      for(unsigned k=0;k<3;++k) {
        const uint32_t index=indices[3*t+k];
        if(index>=vertices.size())throw std::invalid_argument("Coverage index outside vertices");
        for(unsigned a=0;a<3;++a) {
          const float value=vertices[index].position[a];
          if(!std::isfinite(value))throw std::invalid_argument("Nonfinite coverage position");
          centroid[a]+=double(value);
        }
      }
      auto& ref=b.triangles[t];ref.source=uint32_t(t);
      for(unsigned a=0;a<3;++a)ref.centroid[a]=float(centroid[a]/3.0);
    }
    b.build(0,count,0);b.cancelled();
  } catch(const Cancelled&) {return {};}
  if(b.result.nodes.size()!=nodes)throw std::logic_error("Coverage hierarchy capacity mismatch");
  return std::move(b.result);
}
} // namespace ovr::geometry
