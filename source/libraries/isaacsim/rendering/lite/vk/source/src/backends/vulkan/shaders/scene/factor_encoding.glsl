// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// StrictRte high/low encoding of IEEE binary64 words (low word first).
// Integer rounding reproduces float(value), float(value-double(high)) before
// dropping terms below 2^-40. No shaderFloat64, int64, or denormal support.
bool encodeFactorWords(uvec2 words, out vec2 encoded) {
    uint sign=words.y&0x80000000u;
    uint exponent=(words.y>>20u)&0x7ffu;
    encoded=vec2(0.0);
    // Values this small cannot round up to the minimum retained high term.
    if(exponent<982u) return true;
    if(exponent>1063u) return false; // Includes infinities and NaNs.
    uint high=((exponent-896u)<<23u)|((words.y&0xfffffu)<<3u)|(words.x>>29u);
    uint tail=words.x&0x1fffffffu;
    bool roundUp=tail>0x10000000u || (tail==0x10000000u && (high&1u)!=0u);
    if(roundUp) ++high;
    if(high>0x53800000u) return false;
    uint residual=roundUp?0x20000000u-tail:tail;
    uint low=0u;
    if(residual!=0u) {
        // The residual is an exact integer times 2^(exponent-1023-52).
        // It has at most 29 significant bits. Its float is always normal in
        // this exponent domain, even when it will subsequently be dropped.
        uint rest=residual;
        int leading=0;
        if(rest>=65536u) {rest>>=16u;leading+=16;}
        if(rest>=256u) {rest>>=8u;leading+=8;}
        if(rest>=16u) {rest>>=4u;leading+=4;}
        if(rest>=4u) {rest>>=2u;leading+=2;}
        if(rest>=2u) ++leading;
        uint significand;
        if(leading<=23) significand=residual<<uint(23-leading);
        else {
            uint shift=uint(leading-23);
            significand=residual>>shift;
            uint remainder=residual&((1u<<shift)-1u),midpoint=1u<<(shift-1u);
            if(remainder>midpoint || (remainder==midpoint && (significand&1u)!=0u)) ++significand;
        }
        // Adding the implicit bit also handles significand carry on rounding.
        low=(uint(int(exponent)-1023-52+leading+126)<<23u)+significand;
    }
    if(high>=0x2b800000u) encoded.x=uintBitsToFloat(high|sign);
    if(low>=0x2b800000u) encoded.y=uintBitsToFloat(low|(sign^(roundUp?0x80000000u:0u)));
    return true;
}
