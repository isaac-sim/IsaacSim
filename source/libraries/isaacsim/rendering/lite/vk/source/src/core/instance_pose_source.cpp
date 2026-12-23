// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/detail/instance_pose_source.h>
#include <algorithm>
#include <array>
#include <bit>
#include <cfenv>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <limits>
#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86)
#include <xmmintrin.h>
#endif

namespace ovr::detail {
namespace {
using Matrix=std::array<double,16>;
constexpr Matrix identity{1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1};
bool finite(double value) {return ((std::bit_cast<uint64_t>(value)>>52)&0x7ffu)!=0x7ffu;}
void normalizeQuaternion(std::array<double,4>& q) {
  const double length=std::sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
  if(length>1e-15) for(auto& value:q) value/=length;
}
Matrix multiply(const Matrix& a,const Matrix& b) {
  Matrix result{};
  for(unsigned row=0;row<4;++row) for(unsigned column=0;column<4;++column)
    for(unsigned k=0;k<4;++k) result[row*4+column]+=a[row*4+k]*b[k*4+column];
  return result;
}
unsigned floatExponent(float value) {
  const auto exponent=(std::bit_cast<uint32_t>(value)>>23)&0xffu;
  return exponent==0xffu?2047u:exponent?exponent+896u:897u;
}
struct SourceEnvironment {
  std::fenv_t previous{};
#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86)
  unsigned control{_mm_getcsr()};
#endif
  bool held{std::feholdexcept(&previous)==0};
  bool ready{held && std::fesetround(FE_TONEAREST)==0};
  SourceEnvironment() {
    if(!ready) return;
#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86)
    _mm_setcsr(_mm_getcsr()&~((1u<<15)|(1u<<6)));
#elif defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
    uint64_t fpcr;asm volatile("mrs %0, fpcr" : "=r"(fpcr));
    fpcr&=~((UINT64_C(1)<<24)|UINT64_C(3));
    asm volatile("msr fpcr, %0" : : "r"(fpcr));
#endif
    ready=instancePoseSourceSupported();
  }
  ~SourceEnvironment() {
    if(held) std::fesetenv(&previous);
#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86)
    _mm_setcsr(control);
#endif
  }
};
} // namespace
bool instancePoseSourceSupported() noexcept {
#if FLT_EVAL_METHOD != 0 || defined(__FAST_MATH__)
  return false;
#else
  if(std::fegetround()!=FE_TONEAREST) return false;
#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86)
  return (_mm_getcsr()&((3u<<13)|(1u<<15)|(1u<<6)))==0;
#elif defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
  uint64_t fpcr;asm volatile("mrs %0, fpcr" : "=r"(fpcr));
  return (fpcr&((UINT64_C(3)<<22)|(UINT64_C(1)<<24)|UINT64_C(3)))==0;
#else
  return false;
#endif
#endif
}
bool normalizeInstancePose(InstancePose& pose) noexcept {
  if(pose.flags&~InstancePose::HasOrientation) return false;
  if(!(pose.flags&InstancePose::HasOrientation)) return true;
  auto& q=pose.normalizedQuaternion;
  normalizeQuaternion(q);
  return std::all_of(q.begin(),q.end(),finite);
}
bool normalizeBoundedInstancePose(InstancePose& pose) noexcept {
  if(pose.flags&~InstancePose::HasOrientation) return false;
  if(!(pose.flags&InstancePose::HasOrientation)) return true;
  auto& q=pose.normalizedQuaternion;
  normalizeQuaternion(q);
  return std::all_of(q.begin(),q.end(),[](double value) {
    return (std::bit_cast<uint64_t>(value)&UINT64_C(0x7fffffffffffffff))<=UINT64_C(0x4000000000000000);
  });
}
bool normalizeSealedInstancePose(InstancePose& pose) noexcept {
  const SourceEnvironment source;
  if(!source.ready) return false;
  auto candidate=pose;
  if(!normalizeBoundedInstancePose(candidate)) return false;
  pose=candidate;return true;
}
bool composeInstancePose(std::span<const double,16> prototype,const InstancePose& pose,
                         std::span<double,16> output) noexcept {
  if(pose.flags&~InstancePose::HasOrientation) return false;
  Matrix p;std::copy(prototype.begin(),prototype.end(),p.begin());
  Matrix s=identity,r=identity,t=identity;
  for(unsigned i=0;i<3;++i){s[i*5]=pose.scale[i];t[12+i]=pose.position[i];}
  if(pose.flags&InstancePose::HasOrientation) {
    const auto& q=pose.normalizedQuaternion;
    const double xx=q[0]*q[0],yy=q[1]*q[1],zz=q[2]*q[2];
    const double xy=q[0]*q[1],xz=q[0]*q[2],yz=q[1]*q[2];
    const double wx=q[3]*q[0],wy=q[3]*q[1],wz=q[3]*q[2];
    r[0]=1-2*(yy+zz);r[1]=2*(xy+wz);r[2]=2*(xz-wy);
    r[4]=2*(xy-wz);r[5]=1-2*(xx+zz);r[6]=2*(yz+wx);
    r[8]=2*(xz+wy);r[9]=2*(yz-wx);r[10]=1-2*(xx+yy);
  }
  const auto result=multiply(multiply(multiply(p,s),r),t);
  if(!std::all_of(result.begin(),result.end(),finite)) return false;
  std::copy(result.begin(),result.end(),output.begin());return true;
}
bool composeSealedInstancePose(std::span<const double,16> prototype,const InstancePose& pose,
                               std::span<double,16> output) noexcept {
  const SourceEnvironment source;
  return source.ready && composeInstancePose(prototype,pose,output);
}
unsigned instancePosePrototypeExponent(std::span<const double,16> matrix) noexcept {
  unsigned exponent=0;
  for(double value:matrix) exponent=std::max(exponent,unsigned((std::bit_cast<uint64_t>(value)>>52)&0x7ffu));
  return exponent;
}
bool instancePoseLocalExponent(unsigned prototypeExponent,const InstancePose& pose,
                               unsigned& localExponent) noexcept {
  if(prototypeExponent>=2047 || (pose.flags&~InstancePose::HasOrientation)) return false;
  unsigned scale=1023,position=1023,q=0;
  for(unsigned i=0;i<3;++i) {
    scale=std::max(scale,floatExponent(pose.scale[i]));
    position=std::max(position,floatExponent(pose.position[i]));
  }
  if(scale>=2047 || position>=2047) return false;
  int rotation=1;
  if(pose.flags&InstancePose::HasOrientation) {
    for(double value:pose.normalizedQuaternion)
      q=std::max(q,unsigned((std::bit_cast<uint64_t>(value)>>52)&0x7ffu));
    if(q>=2047) return false;
    // Bounds 1+4*Q^2, with extra rounding headroom for the polynomial.
    rotation=std::max(1,2*(int(q)-1022)+3)+1;
  }
  // Four-term products add two magnitude bits and one bit of rounding
  // headroom. These intentionally loose bounds cover all intermediate full
  // products, including projective prototypes. Exact composition handles the
  // exceptional cases excluded by this sufficient finite-double proof.
  int exponent=int(prototypeExponent)-1022;
  for(int factor:{int(scale)-1022,rotation,int(position)-1022}) {
    exponent+=factor+3;
    if(exponent>1023 || factor>1023) return false;
  }
  localExponent=unsigned(std::max(0,exponent+1022));return true;
}
bool instancePoseFloatEnvelopeExponent(unsigned prototypeExponent,
                                       unsigned& localExponent) noexcept {
  InstancePose envelope;
  envelope.scale.fill(std::numeric_limits<float>::max());
  envelope.position.fill(std::numeric_limits<float>::max());
  envelope.normalizedQuaternion.fill(2);
  return instancePoseLocalExponent(prototypeExponent,envelope,localExponent);
}
} // namespace ovr::detail
