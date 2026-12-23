// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "ies_profile.h"
#include <algorithm>
#include <cmath>
#include <locale>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
namespace ovr::lighting {
namespace {
[[noreturn]] void invalid(const char* reason) { throw std::invalid_argument(std::string("IES: ")+reason); }
double number(std::istream& input) {
    double value;
    if (!(input>>value) || !std::isfinite(value)) invalid("invalid or truncated numeric data");
    return value;
}
size_t count(std::istream& input, size_t maximum) {
    const double value=number(input);
    if (value<1 || value>double(maximum) || std::floor(value)!=value) invalid("invalid count");
    return size_t(value);
}
void angles(std::istream& input, std::vector<double>& output, size_t n, double maximum) {
    output.reserve(n);
    for(size_t i=0;i<n;++i) {
        const auto value=number(input);
        if(value<0 || value>maximum || (i && value<=output.back())) invalid("angles must increase within range");
        output.push_back(value);
    }
}
std::pair<size_t,double> interval(const std::vector<double>& angles, double value) {
    if(angles.size()<2)return {0,0};
    const size_t upper=std::clamp<size_t>(std::upper_bound(angles.begin(),angles.end(),value)-angles.begin(),1,angles.size()-1);
    return {upper-1,(value-angles[upper-1])/(angles[upper]-angles[upper-1])};
}
}
IesProfile IesProfile::parse(std::string_view input) {
    // Some exporters include the C-string terminator in the text asset.
    if(!input.empty() && input.back()=='\0')input.remove_suffix(1);
    if(input.empty() || input.size()>8u*1024u*1024u || input.find('\0')!=input.npos) invalid("invalid file size or embedded NUL");
    // Accept the documented LM-63 versions with the same Type-C numeric body.
    size_t begin=0, data=input.npos;
    bool first=true;
    while(begin<input.size()) {
        const size_t end=input.find('\n',begin);
        auto line=input.substr(begin,end==input.npos?input.size()-begin:end-begin);
        if(!line.empty() && line.back()=='\r')line.remove_suffix(1);
        if(first) {
            if(line!="IESNA:LM-63-2002" && line!="IESNA:LM-63-1995" && line!="IESNA91") invalid("unsupported LM-63 version");
            first=false;
        }
        if(line.starts_with("TILT=")) {
            if(line!="TILT=NONE")invalid("tilt correction is unsupported");
            if(end!=input.npos)data=end+1;
            break;
        }
        if(end==input.npos)break;
        begin=end+1;
    }
    if(data==input.npos)invalid("missing numeric body");
    std::string body(input.substr(data));
    std::replace(body.begin(),body.end(),',',' ');
    std::istringstream stream(body);stream.imbue(std::locale::classic());
    count(stream,1000000); // lamp count; absolute photometry may use -1 lumens.
    const double lumens=number(stream);
    if(lumens<0 && lumens!=-1)invalid("invalid lamp lumens");
    const double multiplier=number(stream);
    const size_t nv=count(stream,65536),nh=count(stream,65536);
    if(nv<2 || nh>1048576/nv)invalid("photometry table exceeds limit");
    if(number(stream)!=1)invalid("only Type-C photometry is supported");
    const double units=number(stream);
    if(units!=1 && units!=2)invalid("invalid dimensional units");
    for(int i=0;i<3;++i)number(stream); // dimensions may encode nonrectangular shapes.
    const double ballast=number(stream), ballastLamp=number(stream), watts=number(stream);
    const double factor=multiplier*ballast*ballastLamp;
    if(multiplier<0 || ballast<0 || ballastLamp<0 || watts<0 || !std::isfinite(factor))invalid("invalid photometric scale");
    IesProfile result;
    angles(stream,result.vertical_,nv,180);
    angles(stream,result.horizontal_,nh,360);
    // LM-63 Type C horizontal ranges: 0 (axial), 0-90 (quadrant), 0-180
    // (bilateral about the 0-180 plane), 90-270 (bilateral about the 90-270
    // plane; luxtest bega_84659K4) and 0-360 (none).
    const double hFirst=result.horizontal_.front(),hLast=result.horizontal_.back();
    if(!((hFirst==0 && (nh==1 || hLast==90 || hLast==180 || hLast==360)) ||
         (hFirst==90 && nh>1 && hLast==270)))invalid("unsupported horizontal symmetry");
    result.values_.reserve(nh*nv);
    for(size_t i=0;i<nh*nv;++i) {
        const double raw=number(stream), value=raw*factor;
        if(raw<0 || !std::isfinite(value))invalid("invalid candela value");
        result.values_.push_back(value);
    }
    stream>>std::ws;
    if(!stream.eof())invalid("unexpected trailing data");
    return result;
}
double IesProfile::sample(double vertical, double horizontal) const {
    if(!std::isfinite(vertical) || !std::isfinite(horizontal))invalid("non-finite sample direction");
    if(vertical_.empty() || vertical<vertical_.front() || vertical>vertical_.back())return 0;
    horizontal=std::fmod(horizontal,360.);if(horizontal<0)horizontal+=360;
    if(horizontal_.back()==90) {if(horizontal>180)horizontal=360-horizontal;if(horizontal>90)horizontal=180-horizontal;}
    else if(horizontal_.back()==180 && horizontal>180)horizontal=360-horizontal;
    else if(horizontal_.front()==90) {
        // Mirror about the 90-270 plane: phi -> 180 - phi lands in [90, 270].
        if(horizontal<90)horizontal=180-horizontal;
        else if(horizontal>270)horizontal=540-horizontal;
    }
    auto [v,t]=interval(vertical_,vertical);
    auto [h,s]=interval(horizontal_,horizontal);
    const size_t n=vertical_.size(), next=std::min(h+1,horizontal_.size()-1);
    const double a=std::lerp(values_[h*n+v],values_[h*n+v+1],t);
    const double b=std::lerp(values_[next*n+v],values_[next*n+v+1],t);
    return std::lerp(a,b,s);
}
std::vector<float> IesProfile::lookup(uint32_t width, uint32_t height) const {
    if(width<2 || height<2 || width>1048576u/height)invalid("invalid lookup dimensions");
    std::vector<float> result(size_t(width)*height);
    for(uint32_t y=0;y<height;++y)for(uint32_t x=0;x<width;++x) {
        const double value=sample(180.*y/(height-1),360.*x/(width-1));
        if(value>std::numeric_limits<float>::max())invalid("lookup exceeds float range");
        const float packed=float(value);
        if(!std::isfinite(packed))invalid("lookup exceeds float range");
        result[size_t(y)*width+x]=packed;
    }
    return result;
}
}
