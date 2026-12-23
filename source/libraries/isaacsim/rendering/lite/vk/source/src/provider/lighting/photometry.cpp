// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "photometry.h"
#include "lighting/ies_profile.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <stdexcept>
namespace ovr::lighting {
PhotometricLookupPtr PhotometryLoader::load(const std::string& path,float scale,bool normalize) {
    if (!std::isfinite(scale)) throw std::invalid_argument("Non-finite IES angle scale");
    // A scale this close to zero is zero written imprecisely (Houdini writes 4.4e-16), not a
    // request to compress the profile into a vanishing cone, which would leave the light dark.
    if (std::abs(scale) < 1e-6f) scale = 0;
    // RTX scales every profile, whatever shaping:ies:normalize says, by the
    // inverse of its unweighted latitude-longitude mean: (1/pi) times the
    // integral of I(theta) d(theta), averaged over azimuth, with no sin(theta)
    // solid-angle weight. Measured on 2026-11-13 with one downlight and four
    // luxtest profiles (bega_84693k4, 50988, 84659K4, omni002): the RTX floor
    // energy predicted by this divisor is within 1% (ratios 1.000, 0.994,
    // 0.998, 0.991); the solid-angle mean UsdLux describes is off by
    // 1.1-7.9x. Lite follows RTX by default.
    // OVR_IES_NORMALIZE=0 follows the UsdLux text instead: raw candela, or the
    // solid-angle mean when normalize is authored.
    static const bool rtx=[] {
        const char* value=std::getenv("OVR_IES_NORMALIZE");
        return !(value && *value=='0');
    }();
    if(rtx) normalize=true;
    const auto key=std::tuple{path,scale,normalize};
    if (const auto found=profiles_.find(key);found!=profiles_.end()) return found->second;
    const bool profile=std::getenv("OVR_PROFILE_LOAD")!=nullptr;
    using Clock=std::chrono::steady_clock;
    const auto start=profile?Clock::now():Clock::time_point{};
    std::ifstream input(path,std::ios::binary|std::ios::ate);
    if (!input) throw std::runtime_error("Cannot open IES asset: "+path);
    const auto length=input.tellg();
    if (length<=0 || length>8*1024*1024) throw std::runtime_error("Invalid IES asset size: "+path);
    std::string text(size_t(length),'\0');
    input.seekg(0);
    if (!input.read(text.data(),std::streamsize(text.size()))) throw std::runtime_error("Cannot read IES asset: "+path);
    const auto readDone=profile?Clock::now():Clock::time_point{};
    const auto measured=IesProfile::parse(text);
    // RTX's divisor comes from the profile as authored (it ignores angleScale).
    double rtxMean=0;
    if(rtx) {
        constexpr uint32_t rows=1440,columns=72;
        const bool axial=measured.horizontalAngles().size()==1;
        double sum=0;
        for(uint32_t y=0;y<rows;++y)
            for(uint32_t x=0;x<(axial?1u:columns);++x)
                sum+=measured.sample(180.*(y+.5)/rows,360.*(x+.5)/columns);
        rtxMean=sum/(double(rows)*(axial?1u:columns));
        if(!(rtxMean>0)) throw std::runtime_error("IES profile has no emission to normalize: "+path);
    }
    const auto parsed=profile?Clock::now():Clock::time_point{};
    constexpr uint32_t side=129;
    std::vector<float> values;
    values.reserve(side*side);
    for (uint32_t y=0;y<side;++y) {
        double theta=180.*y/(side-1);
        if(scale>0)theta/=scale;
        else if(scale<0)theta=(theta-180.)/(-double(scale))+180.;
        for(uint32_t x=0;x<side;++x) {
            const double value=theta<0 || theta>180 ? 0 : measured.sample(theta,360.*x/(side-1));
            if(value>std::numeric_limits<float>::max()) throw std::runtime_error("IES value exceeds float range: "+path);
            values.push_back(float(value));
        }
    }
    if(rtx) {
        for(auto& v:values) v=float(v/rtxMean);
    } else if(normalize) {
        // Solid-angle mean over the sphere: rows are polar angle theta, so a
        // row's weight is sin(theta); columns (azimuth) weigh equally.
        double sum=0,weight=0;
        for(uint32_t y=0;y<side;++y) {
            const double w=std::sin(3.141592653589793*y/(side-1));
            for(uint32_t x=0;x+1<side;++x) {sum+=w*values[y*side+x];weight+=w;}
        }
        const double mean=weight>0?sum/weight:0;
        if(!(mean>0)) throw std::runtime_error("IES profile has no emission to normalize: "+path);
        for(auto& v:values) v=float(v/mean);
    }
    auto result=std::make_shared<const PhotometricLookup>(side,side,std::move(values));
    profiles_.emplace(key,result);
    if(profile) {
        const auto ms=[](auto a,auto b){return std::chrono::duration<double,std::milli>(b-a).count();};
        std::fprintf(stderr,"OVR photometry-load asset=%s encoded-bytes=%zu sample-bytes=%zu read=%.3f parse=%.3f lookup=%.3f total=%.3f ms\n",
            path.c_str(),text.size(),result->samples().size_bytes(),ms(start,readDone),ms(readDone,parsed),ms(parsed,Clock::now()),ms(start,Clock::now()));
    }
    return result;
}
}
