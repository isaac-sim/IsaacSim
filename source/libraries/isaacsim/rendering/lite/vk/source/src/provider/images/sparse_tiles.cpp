// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "sparse_tiles.h"
#include <algorithm>
#include <charconv>
#include <chrono>
#include <filesystem>
#include <set>

namespace ovr::images {
std::vector<TileSource> discoverLocalUdimTiles(const std::string& pattern) {
    namespace fs = std::filesystem;
    if (pattern.find("://") != std::string::npos || pattern.find('[') != std::string::npos)
        throw std::invalid_argument("UDIM directory discovery requires a local resolved path");
    const fs::path path(pattern);
    const std::string name=path.filename().string();
    const size_t token=name.find("<UDIM>");
    if(token==std::string::npos || name.find("<UDIM>",token+6)!=std::string::npos ||
       path.parent_path().string().find("<UDIM>")!=std::string::npos)
        throw std::invalid_argument("Expected one UDIM token in the filename");
    const auto prefix=name.substr(0,token), suffix=name.substr(token+6);
    std::vector<TileSource> result;
    for(const auto& entry:fs::directory_iterator(path.has_parent_path()?path.parent_path():fs::path("."))) {
        const std::string candidate=entry.path().filename().string();
        if(!candidate.starts_with(prefix) || !candidate.ends_with(suffix) ||
           candidate.size()<prefix.size()+suffix.size()+4) continue;
        const auto number=std::string_view(candidate).substr(prefix.size(),candidate.size()-prefix.size()-suffix.size());
        uint32_t tile=0;
        const auto parsed=std::from_chars(number.data(),number.data()+number.size(),tile);
        if(parsed.ec!=std::errc{} || parsed.ptr!=number.data()+number.size() ||
           tile<1001 || number!=std::to_string(tile)) continue;
        if((tile-1001)/10>=65536)
            throw std::invalid_argument("UDIM tile exceeds material coordinate range");
        if(!entry.is_regular_file())
            throw std::runtime_error("UDIM tile is not a regular file: "+entry.path().string());
        result.push_back({(tile-1001)%10,(tile-1001)/10,entry.path().string()});
    }
    std::sort(result.begin(),result.end(),[](const auto& a,const auto& b) {
        return a.v<b.v || (a.v==b.v && a.u<b.u);
    });
    return result;
}
std::vector<SparseTile> acquireSparseTiles(std::span<const TileSource> sources,
    const TileReader& read,int cap,size_t encodedTileLimit,size_t retainedLimit,
    TileAcquisitionMetrics* metrics) {
    using Clock=std::chrono::steady_clock;
    const auto milliseconds=[](Clock::duration d) {
        return std::chrono::duration<double,std::milli>(d).count();
    };
    if(cap<0 || !read || !encodedTileLimit)
        throw std::invalid_argument("Invalid sparse texture acquisition policy");
    // Validate the complete list before performing any source I/O.
    std::set<std::pair<uint32_t,uint32_t>> keys;
    for(const auto& source:sources)
        if(source.u>=65536 || source.v>=65536 || source.asset.empty() ||
           !keys.emplace(source.v,source.u).second)
            throw std::invalid_argument("Invalid or duplicate sparse texture source");
    TileAcquisitionMetrics totals;
    std::vector<SparseTile> result;
    result.reserve(sources.size());
    for(const auto& source:sources) {
        const auto began=metrics?Clock::now():Clock::time_point{};
        auto bytes=read(source.asset,encodedTileLimit);
        const auto acquired=metrics?Clock::now():Clock::time_point{};
        if(bytes.empty() || bytes.size()>encodedTileLimit)
            throw std::runtime_error("Invalid sparse texture transfer: "+source.asset);
        int w=0,h=0;
        if(!ovgl_image_layout(bytes.data(),bytes.size(),4,&w,&h))
            throw std::runtime_error("Invalid sparse texture header: "+source.asset);
        while(cap>0 && (w>cap || h>cap)) { w=(w+1)/2; h=(h+1)/2; }
        const size_t retained=size_t(w)*size_t(h)*4;
        if(retained>retainedLimit-totals.retainedBytes)
            throw std::runtime_error("Sparse texture retained-byte budget exceeded: "+source.asset);
        std::shared_ptr<const Rgba8Image> image;
        try { image=std::make_shared<const Rgba8Image>(decodeCached(bytes,cap)); }
        catch(const std::runtime_error& error) {
            throw std::runtime_error("Cannot decode sparse tile "+source.asset+": "+error.what());
        }
        if(image->pixels.size()!=retained)
            throw std::runtime_error("Sparse texture decoded dimensions changed: "+source.asset);
        ++totals.tiles;
        totals.encodedBytes+=bytes.size(); totals.retainedBytes+=retained;
        if(metrics) {
            totals.readMs+=milliseconds(acquired-began);
            totals.decodeMs+=milliseconds(Clock::now()-acquired);
        }
        result.push_back({source.u,source.v,std::move(image)});
    }
    if(metrics)*metrics=totals;
    return result;
}
} // namespace ovr::images
