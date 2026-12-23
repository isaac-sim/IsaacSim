// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/instance_pose_analysis.h>
#include <algorithm>
#include <bit>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <stdexcept>
#if defined(__x86_64__) && defined(__SSE2__)
#include <xmmintrin.h>
#endif

namespace ovr {
namespace {
bool integerClassificationSupported() noexcept {
#if FLT_EVAL_METHOD != 0 || defined(__FAST_MATH__)
  return false;
#elif (defined(__GNUC__) || defined(__clang__)) && defined(__x86_64__) && defined(__SSE2__)
  // Known native binary32 evaluation; preserve the original loop whenever
  // exceptions can trap. x87/excess-precision and unknown targets fall back.
  return (_mm_getcsr()&0x1f80u)==0x1f80u;
#elif (defined(__GNUC__) || defined(__clang__)) && defined(__aarch64__)
  uint64_t fpcr;asm volatile("mrs %0, fpcr" : "=r"(fpcr));
  // IOE, DZE, OFE, UFE, IXE and IDE. Rounding/flush modes cannot affect
  // classification of normal/zero operands; subnormal operands are replayed.
  return (fpcr&UINT64_C(0x9f00))==0;
#else
  return false;
#endif
}
}
PosePropertyAnalysis PosePropertyAnalysis::analyzeFloats(Bytes owner) {
  if(!owner || owner->size()%sizeof(float))
    throw std::invalid_argument("Incomplete point float property");
  PosePropertyAnalysis result;
  const auto* bytes=owner->data();
  const auto count=owner->size()/sizeof(float);
  uint32_t maximum=0;
  if(integerClassificationSupported()) {
    uint32_t subnormal=0;
    // Both integer reductions permit vectorization without relaxing FP rules.
    // memcpy supports the byte owner's alignment without an aliasing cast.
    for(size_t i=0;i<count;++i) {
      uint32_t bits;std::memcpy(&bits,bytes+i*sizeof(bits),sizeof(bits));
      const auto magnitude=bits&0x7fffffffu;
      maximum=std::max(maximum,magnitude);
      subnormal|=uint32_t((magnitude-1u)<0x007fffffu);
    }
    // Normal/zero finite classification raises no FP flags. Exceptional
    // arrays replay the exact original ordered checks, including denormal
    // flags and an early quiet NaN before a later signaling component.
    if(subnormal || maximum>=0x7f800000u) for(size_t i=0;i<count;++i) {
      float value;std::memcpy(&value,bytes+i*sizeof(value),sizeof(value));
      if(!std::isfinite(value)) throw std::invalid_argument("Non-finite point float property");
    }
  } else {
    for(size_t i=0;i<count;++i) {
      float value;std::memcpy(&value,bytes+i*sizeof(value),sizeof(value));
      if(!std::isfinite(value)) throw std::invalid_argument("Non-finite point float property");
      maximum=std::max(maximum,std::bit_cast<uint32_t>(value)&0x7fffffffu);
    }
  }
  result.maximum_=maximum;
  result.owner_=std::move(owner);result.kind_=Kind::Floats;
  return result;
}

PosePropertyAnalysis PosePropertyAnalysis::inspectOrientations(Bytes owner,
    PoseOrientationView::Storage storage) {
  const bool half=storage==PoseOrientationView::Storage::Half;
  if(!owner || (!half && storage!=PoseOrientationView::Storage::Float) ||
     owner->size()%(half?8u:16u))
    throw std::invalid_argument("Invalid native point orientation property");
  PosePropertyAnalysis result;
  result.owner_=std::move(owner);
  result.kind_=half?Kind::HalfOrientations:Kind::FloatOrientations;
  result.nativeOrientation_=result.gpuOrientations_=true;
  const auto* bytes=result.owner_->data();
  if(half) {
    uint16_t exceptional=0;
    for(size_t i=0;i<result.owner_->size()/sizeof(uint16_t);++i) {
      uint16_t bits;std::memcpy(&bits,bytes+i*sizeof(bits),sizeof(bits));
      exceptional|=uint16_t((bits&0x7c00u)==0x7c00u);
    }
    // An integer reduction permits vectorization while preserving the source
    // conversion boundary: even signaling NaNs are only inspected here.
    result.nativeOrientation_=result.gpuOrientations_=!exceptional;
    // Nonzero finite half components are >=2^-24, so the maximum of a row
    // cannot lie in the double decoder's [4e-16,2e-15] ambiguity interval.
  } else {
    // Exact inclusive bounds for binary32 values inside the original double
    // comparison interval. Constant evaluation performs no caller FP work.
    constexpr float low=4e-16f, high=2e-15f;
    constexpr uint32_t first=std::bit_cast<uint32_t>(low)+(double(low)<4e-16);
    constexpr uint32_t last=std::bit_cast<uint32_t>(high)-(double(high)>2e-15);
    for(size_t row=0;row<result.owner_->size()/16;++row) {
      uint32_t q[4];std::memcpy(q,bytes+row*sizeof(q),sizeof(q));
      uint32_t maximum=0;
      for(auto bits:q) {
        const auto magnitude=bits&0x7fffffffu;
        if(magnitude>=0x7f800000u || (magnitude && magnitude<0x00800000u)) {
          result.nativeOrientation_=result.gpuOrientations_=false;return result;
        }
        maximum=std::max(maximum,magnitude);
      }
      if(maximum>=first && maximum<=last) result.gpuOrientations_=false;
    }
  }
  return result;
}

bool PosePropertyAnalysis::floatMaximum(const Bytes& owner,uint32_t& magnitudeBits) const noexcept {
  if(kind_!=Kind::Floats || !owner_ || owner_!=owner) return false;
  magnitudeBits=maximum_;return true;
}
bool PosePropertyAnalysis::certifiesOrientations(const Bytes& owner,
    PoseOrientationView::Storage storage) const noexcept {
  return owner_ && owner_==owner && gpuOrientations_ &&
      ((kind_==Kind::HalfOrientations && storage==PoseOrientationView::Storage::Half) ||
       (kind_==Kind::FloatOrientations && storage==PoseOrientationView::Storage::Float));
}
} // namespace ovr
