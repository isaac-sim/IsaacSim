// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Ogita--Rump--Oishi TwoSum/TwoProduct, shared by strict world composition and
// pair-valued Dot2 preparation. Full TwoSum has no operand-order precondition.
// Pair-valued Dot2 operations for reusable factor coefficients. Every operand
// component is zero or in [2^-40,2^40], hence on a 2^-63 grid. Preparation dots
// have at most 12 scalar products (world dots have 14), on a 2^-126 grid:
// no nonzero arithmetic intermediate is
// subnormal. Each reusable result is renormalized, range-checked and pruned
// again. Its pruning/construction error requires separate numerical admission.
vec2 factorTwoSum(float a,float b) {
    precise float sum=a+b;
    precise float v=sum-a;
    precise float w=sum-v;
    precise float left=a-w;
    precise float right=b-v;
    precise float error=left+right;
    return vec2(sum,error);
}
vec2 factorSplit(float value) {
    precise float c=4097.0*value;
    precise float q=c-value;
    precise float high=c-q;
    precise float low=value-high;
    return vec2(high,low);
}
vec2 factorTwoProduct(float a,float b) {
    precise float product=a*b;
    vec2 aa=factorSplit(a),bb=factorSplit(b);
    precise float hh=aa.x*bb.x;
    precise float lh=aa.y*bb.x;
    precise float hl=aa.x*bb.y;
    precise float ll=aa.y*bb.y;
    precise float e1=product-hh;
    precise float e2=e1-lh;
    precise float e3=e2-hl;
    precise float error=ll-e3;
    return vec2(product,error);
}
float factorRetainScalar(float value,inout bool valid) {
    uint magnitude=floatBitsToUint(value)&0x7fffffffu;
    if(magnitude>0x53800000u) {valid=false;return 0.0;}
    return magnitude<0x2b800000u?0.0:value;
}
struct FactorAccumulator {float sum;float correction;};
FactorAccumulator factorBegin(float a,float b) {
    vec2 product=factorTwoProduct(a,b);
    return FactorAccumulator(product.x,product.y);
}
void factorAccumulate(inout FactorAccumulator accumulator,float a,float b) {
    vec2 product=factorTwoProduct(a,b);
    vec2 sum=factorTwoSum(accumulator.sum,product.x);
    precise float correction=sum.y+product.y;
    precise float remainder=accumulator.correction+correction;
    accumulator.sum=sum.x;accumulator.correction=remainder;
}
// Expanded pair-product order: high*high, high*low, low*high, low*low.
void factorAccumulatePair(inout FactorAccumulator accumulator,vec2 a,vec2 b) {
    factorAccumulate(accumulator,a.x,b.x);factorAccumulate(accumulator,a.x,b.y);
    factorAccumulate(accumulator,a.y,b.x);factorAccumulate(accumulator,a.y,b.y);
}
FactorAccumulator factorBeginPair(vec2 a,vec2 b) {
    FactorAccumulator accumulator=factorBegin(a.x,b.x);
    factorAccumulate(accumulator,a.x,b.y);factorAccumulate(accumulator,a.y,b.x);
    factorAccumulate(accumulator,a.y,b.y);
    return accumulator;
}
vec2 factorFinish(FactorAccumulator accumulator,inout bool valid) {
    vec2 result=factorTwoSum(accumulator.sum,accumulator.correction);
    result.x=factorRetainScalar(result.x,valid);
    result.y=factorRetainScalar(result.y,valid);
    return result;
}
vec2 factorMultiplyPair(vec2 a,vec2 b,inout bool valid) {
    return factorFinish(factorBeginPair(a,b),valid);
}
vec2 factorAddPair(vec2 a,vec2 b,inout bool valid) {
    FactorAccumulator accumulator=factorBegin(a.x,1.0);
    factorAccumulate(accumulator,a.y,1.0);factorAccumulate(accumulator,b.x,1.0);
    factorAccumulate(accumulator,b.y,1.0);
    return factorFinish(accumulator,valid);
}
