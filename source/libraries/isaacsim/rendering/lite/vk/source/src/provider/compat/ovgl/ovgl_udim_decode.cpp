// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "ovgl_udim.h"
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace {
struct alignas(std::max_align_t) Allocation { size_t size; };
thread_local size_t udim_live_bytes=0, udim_limit=0;
void* udim_allocate(size_t bytes) {
    if(bytes>std::numeric_limits<size_t>::max()-sizeof(Allocation)) return nullptr;
    const size_t size=bytes+sizeof(Allocation);
    if(size>udim_limit-udim_live_bytes) return nullptr;
    auto* p=static_cast<Allocation*>(std::malloc(size));
    if(!p) return nullptr;
    p->size=size; udim_live_bytes+=size; return p+1;
}
void udim_free(void* memory) {
    if(!memory) return;
    auto* p=static_cast<Allocation*>(memory)-1;
    udim_live_bytes-=p->size; std::free(p);
}
void* udim_reallocate(void* memory,size_t bytes) {
    if(!memory) return udim_allocate(bytes);
    const auto* old=static_cast<Allocation*>(memory)-1;
    void* next=udim_allocate(bytes); // Charge simultaneous old + new storage.
    if(!next) return nullptr;
    std::memcpy(next,memory,std::min(bytes,old->size-sizeof(Allocation)));
    udim_free(memory); return next;
}
} // namespace
#define STBI_MALLOC(n) udim_allocate(n)
#define STBI_REALLOC(p,n) udim_reallocate(p,n)
#define STBI_FREE(p) udim_free(p)
#define STB_IMAGE_IMPLEMENTATION
#define STB_IMAGE_STATIC
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "gl_core/stb_image.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace ovgl::detail {
bool decode_udim_image(const std::vector<uint8_t>& bytes,int width,int height,
                       size_t working_limit,std::vector<uint8_t>& pixels) {
    pixels.clear();
    if(udim_live_bytes || width<=0 || height<=0 || bytes.size()>size_t(std::numeric_limits<int>::max()) ||
       size_t(width)>std::numeric_limits<size_t>::max()/size_t(height)/4) return false;
    const size_t output_bytes=size_t(width)*height*4;
    // stb's BMP byte accessor returns zero at EOF. Validate the stored raster
    // extent first so a truncated BMP cannot become a successful black image.
    if(bytes.size()>=2 && bytes[0]=='B' && bytes[1]=='M') {
        if(bytes.size()<54) return false;
        const auto word=[&](size_t offset) { return uint32_t(bytes[offset]) | (uint32_t(bytes[offset+1])<<8) |
            (uint32_t(bytes[offset+2])<<16) | (uint32_t(bytes[offset+3])<<24); };
        const uint32_t bits=uint32_t(bytes[28])|(uint32_t(bytes[29])<<8);
        if(!bits || bits>32 || (word(30)!=0 && word(30)!=3)) return false;
        const uint64_t stride=((uint64_t(width)*bits+31)/32)*4;
        const uint64_t end=word(10)+stride*uint64_t(height);
        if(end>bytes.size() || word(2)<end || word(2)>bytes.size()) return false;
    }
    // TGA's raw/RLE accessors also synthesize zero at EOF. Validate the
    // complete stored raster (including each RLE packet) before stb sees it.
    if(bytes.size()>=3 && bytes[1]<=1 &&
       (bytes[2]==1 || bytes[2]==2 || bytes[2]==3 || bytes[2]==9 || bytes[2]==10 || bytes[2]==11)) {
        if(bytes.size()<18) return false;
        const size_t pixel_bytes=(size_t(bytes[16])+7)/8;
        if(!pixel_bytes || pixel_bytes>4) return false;
        size_t offset=18+bytes[0];
        if(bytes[1]) offset+=(size_t(bytes[5])+(size_t(bytes[6])<<8))*((size_t(bytes[7])+7)/8);
        if(offset>bytes.size()) return false;
        size_t remaining=size_t(width)*height;
        while(remaining) {
            size_t count=remaining,stored=count;
            if(bytes[2]>=9) {
                if(offset>=bytes.size()) return false;
                const uint8_t packet=bytes[offset++];
                count=(packet&127)+1;
                stored=(packet&128) ? 1 : count;
            }
            if(count>remaining || stored>(bytes.size()-offset)/pixel_bytes) return false;
            offset+=stored*pixel_bytes;
            remaining-=count;
        }
    }
    // The vector copy overlaps stb's output. Reserve it before stb can allocate.
    if(output_bytes>=working_limit) return false;
    udim_limit=working_limit-output_bytes;
    int w=0,h=0,channels=0;
    auto* decoded=stbi_load_from_memory(bytes.data(),int(bytes.size()),&w,&h,&channels,4);
    bool ok=decoded && w==width && h==height;
    if(ok) {
        try { pixels.assign(decoded,decoded+output_bytes); }
        catch(const std::bad_alloc&) { ok=false; }
    }
    stbi_image_free(decoded);
    if(udim_live_bytes) ok=false;
    udim_limit=0;
    if(!ok) pixels.clear();
    return ok;
}
} // namespace ovgl::detail
