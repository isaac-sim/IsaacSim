// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/detail/instance_pose_bounds.h>
#include "factor_arithmetic.h"
#include <algorithm>
#include <cfloat>
#include <cfenv>
#include <cmath>
#include <limits>
#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86)
#include <xmmintrin.h>
#endif

namespace ovr::detail {
namespace {
constexpr double u=0x1p-24, tau=0x1p-40, cap=0x1p40;
constexpr double eta=std::numeric_limits<double>::min();
using factor_arithmetic::nextUp;
using factor_arithmetic::nextDown;
double add(double a,double b) { return a==0 && b==0 ? 0 : nextUp(a+b); }
double mul(double a,double b) { return a==0 || b==0 ? 0 : nextUp(a*b); }
double divide(double a,double b) { return a==0 ? 0 : nextUp(a/b); }
double dotError(unsigned n,double products) {
  // n<=12, hence 1/(1-n*u)<1+2^-19. These binary constants and their
  // squares are exact binary64 values; avoid repeated per-pose divisions.
  constexpr double g4=4*u*(1+0x1p-19),g9=9*u*(1+0x1p-19),g12=12*u*(1+0x1p-19);
  constexpr double e4=g4*g4,e9=g9*g9,e12=g12*g12;
  return mul(n==4 ? e4 : n==9 ? e9 : e12,products);
}
bool ordinaryRte() {
#if FLT_EVAL_METHOD != 0 || defined(__FAST_MATH__)
  return false;
#else
  if (std::fegetround()!=FE_TONEAREST) return false;
#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86)
  // fegetround may describe x87 while SSE has independent rounding/FTZ/DAZ.
  return (_mm_getcsr() & ((3u<<13)|(1u<<15)|(1u<<6)))==0;
#elif defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
  uint64_t fpcr{};
  asm volatile("mrs %0, fpcr" : "=r"(fpcr));
  // Also reject alternate handling/input flushing on newer ARM revisions.
  return (fpcr & ((uint64_t(3)<<22)|(uint64_t(1)<<24)|3))==0;
#else
  // Do not infer source provenance from a later private proof environment.
  return false;
#endif
#endif
}

// An envelope for any coefficient in a group. magnitude bounds the ideal
// exact-real value, error the represented pair's deviation from that value.
// high/low bound the actual retained components separately.
struct PairBound { double magnitude{},error{},high{},low{}; };
double absolute(const PairBound& p) { return add(p.high,p.low); }
PairBound finish(double magnitude,double beforeError,bool& safe) {
  const double value=add(magnitude,beforeError);
  const double high=mul(add(1,u),value), low=mul(u,value);
  // Dot2 yields p,s before its final rounding. Full TwoSum(p,s) is exact on
  // the 2^-126 grid. It gives |high| <= (1+u)|p+s|, |low| <= u|p+s|.
  // Pruning each component loses at most tau, restoring the input grid for
  // the next operation. This is not the CPU high/low encoding error formula.
  if (!std::isfinite(high) || high>cap || !std::isfinite(low) || low>cap) safe=false;
  return {magnitude,add(beforeError,2*tau),high,low};
}
PairBound product(const PairBound& a,const PairBound& b,bool& safe) {
  const double e=add(add(mul(a.magnitude,b.error),mul(b.magnitude,a.error)),
                     mul(a.error,b.error));
  return finish(mul(a.magnitude,b.magnitude),
                add(e,dotError(4,mul(absolute(a),absolute(b)))),safe);
}
PairBound sum(const PairBound& a,const PairBound& b,bool& safe) {
  return finish(add(a.magnitude,b.magnitude),
                add(add(a.error,b.error),dotError(4,add(absolute(a),absolute(b)))),safe);
}
PairBound sourceFloat(double magnitude) {
  if (magnitude<tau) return {magnitude,magnitude,0,0};
  return {magnitude,0,magnitude,0};
}
// Three pair products, followed by one pair finish. This uniform max envelope
// intentionally avoids materializing or scanning a local matrix on the CPU.
PairBound dot3(const PairBound& a,const PairBound& b,bool& safe) {
  const double e=mul(3,add(add(mul(a.magnitude,b.error),mul(b.magnitude,a.error)),
                         mul(a.error,b.error)));
  return finish(mul(3,mul(a.magnitude,b.magnitude)),
                add(e,dotError(12,mul(3,mul(absolute(a),absolute(b))))),safe);
}

struct PoseEnvelope {
  FactorBounds prototype{};
  size_t count{};
  double scaleMax{},scaleMin{cap},qMax{},delta{};
  bool hasOrientation{};
  int orientation{};
};
struct TranslationEnvelope {
  FactorTranslationBounds prototype{};
  double positionMax{},positionError{};
};
// More conservative than gamma_8 for unit 2^-52, shared by the unchanged
// ordered-double linear and translation construction recurrences.
constexpr double cpuGamma=0x1p-49*(1+0x1p-48);

void evaluateLinear(const PoseEnvelope& input,FactorBounds& local,InstancePoseTranslationState& retained) {
  local={};retained={};
  local.count=input.count;
  local.mode=FactorArithmetic::StrictRte;
  local.arithmeticSafe=true;
  const auto& p=input.prototype;
  const double scaleMax=input.scaleMax,scaleMin=input.scaleMin;
  const double delta=input.delta,qMax=input.qMax;
  const bool hasOrientation=input.hasOrientation;
  bool safe=true;
  PairBound rotation{1,0,1,0};
  if (hasOrientation) {
    // Raw binary64 -> two RTE floats: at most u^2*|q| residual loss plus
    // two pruned components. This remains valid for subnormal authored q.
    const double qError=add(mul(mul(u,u),qMax),2*tau);
    const double qAbsolute=mul(mul(add(1,u),add(1,u)),qMax);
    // Each rotation coefficient has at most two doubled quadratic terms.
    // Source error <= 8*Q*eq+4*eq^2. Diagonals contain nine scalar products
    // (including 1); off-diagonals contain eight, so use gamma_9 for both.
    const double sourceError=add(mul(8,mul(qMax,qError)),mul(4,mul(qError,qError)));
    rotation=finish(add(1,mul(2,delta)),
        add(sourceError,dotError(9,add(1,mul(4,mul(qAbsolute,qAbsolute))))),safe);
  }
  // For n=||q||^2 near 1, exact R(q) has positive determinant and both its
  // infinity and column norms <= 2(1+2|n-1|); inverse norms <=2/(1-2|n-1|).
  // This follows from the transverse singular value squared
  // 1+4*||q.xyz||^2*(n-1), or perturbation from the normalized rotation.
  const double rNorm=hasOrientation ? mul(2,add(1,mul(2,delta))) : 1;
  const double rInverse=hasOrientation ? divide(2,nextDown(1-mul(2,delta))) : 1;

  const PairBound scales{scaleMax,0,scaleMax,0};
  const PairBound pl{p.linearMagnitude,p.linearEncoding.error,p.linearEncoding.high,p.linearEncoding.low};
  const auto firstLinear=product(pl,scales,safe);
  const auto gpuLinear=dot3(firstLinear,rotation,safe);
  if (!safe) return;

  // Reference is the existing ordinary double construction, not ideal TRS.
  // With |q_i|<=2 its polynomial's per-entry roundoff is below 192*u64;
  // 2^-40 bounds both row/column norms by a wide margin. gamma_8 uses the
  // more conservative 2^-52 unit and also covers contracted CPU products.
  constexpr double g=cpuGamma;
  const double cpuRotationError=hasOrientation ? 0x1p-40 : 0;
  const double prototypeNorm=std::max(p.linearNorm,p.linearColumnNorm);
  const double scaledNorm=mul(prototypeNorm,scaleMax);
  const double firstError=add(mul(g,scaledNorm),16*eta);
  const double firstNorm=add(scaledNorm,firstError);
  const double cpuLinearError=add(add(mul(firstError,rNorm),mul(firstNorm,cpuRotationError)),
      add(mul(g,mul(firstNorm,add(rNorm,cpuRotationError))),16*eta));
  const double idealInverse=mul(mul(p.inverseNorm,divide(1,scaleMin)),rInverse);
  const double perturbation=mul(idealInverse,cpuLinearError);
  if (!(perturbation<1)) return;
  const double inverse=divide(idealInverse,nextDown(1-perturbation));

  local.linearMagnitude=add(mul(mul(p.linearNorm,scaleMax),rotation.magnitude),cpuLinearError);
  local.linearNorm=add(mul(mul(p.linearNorm,scaleMax),rNorm),cpuLinearError);
  local.linearColumnNorm=add(mul(mul(p.linearColumnNorm,scaleMax),rNorm),cpuLinearError);
  local.inverseNorm=inverse;
  local.orientation=input.orientation;
  local.linearEncoding={gpuLinear.high,gpuLinear.low,add(gpuLinear.error,cpuLinearError)};
  local.linearEncodedNorm=mul(3,absolute(gpuLinear));
  local.linearEncodedColumnNorm=local.linearEncodedNorm;
  local.fullNorm=std::max(local.linearNorm,1.);
  local.maxAbs=std::max(1.,local.linearMagnitude);
  const double constructionError=add(mul(3,gpuLinear.error),cpuLinearError);
  if (!std::isfinite(local.fullNorm) || !std::isfinite(local.inverseNorm) ||
      !std::isfinite(constructionError)) return;
  local.finite=local.affine=local.encoded=local.invertible=true;
  retained.linearSafe=true;
  retained.linearConstructionError=constructionError;
  retained.rotationEncoding={rotation.high,rotation.low,rotation.error};
  retained.rotationMagnitude=rotation.magnitude;retained.rotationNorm=rNorm;
  retained.scaleMax=scaleMax;retained.cpuRotationError=cpuRotationError;
}

InstancePoseBounds evaluateTranslation(const FactorBounds& linear,
    const InstancePoseTranslationState& retained,const TranslationEnvelope& input) {
  InstancePoseBounds result;
  result.local.count=linear.count;result.local.mode=FactorArithmetic::StrictRte;
  result.local.arithmeticSafe=linear.arithmeticSafe;
  if (!retained.linearSafe) return result;
  const auto& p=input.prototype;
  const double scaleMax=retained.scaleMax,rNorm=retained.rotationNorm;
  const double cpuRotationError=retained.cpuRotationError;
  const PairBound rotation{retained.rotationMagnitude,retained.rotationEncoding.error,
                           retained.rotationEncoding.high,retained.rotationEncoding.low};
  const PairBound scales{scaleMax,0,scaleMax,0};
  const PairBound pt{p.magnitude,p.encoding.error,p.encoding.high,p.encoding.low};
  bool safe=true;
  const auto firstTranslation=product(pt,scales,safe);
  const auto secondTranslation=dot3(firstTranslation,rotation,safe);
  auto position=sourceFloat(input.positionMax);
  // Large positions do not hide pruning loss from another sub-floor component.
  position.error=std::max(position.error,input.positionError);
  const auto gpuTranslation=sum(secondTranslation,position,safe);
  if (!safe) return result;

  constexpr double g=cpuGamma;
  const double scaledTranslation=mul(p.magnitude,scaleMax);
  const double firstTranslationError=add(mul(g,scaledTranslation),8*eta);
  const double firstTranslationNorm=add(scaledTranslation,firstTranslationError);
  const double secondTranslationError=add(
      add(mul(firstTranslationError,rNorm),mul(firstTranslationNorm,cpuRotationError)),
      add(mul(g,mul(firstTranslationNorm,add(rNorm,cpuRotationError))),8*eta));
  const double translationMagnitude=add(mul(scaledTranslation,rNorm),input.positionMax);
  const double cpuTranslationError=add(secondTranslationError,
      add(mul(g,add(translationMagnitude,secondTranslationError)),8*eta));
  auto local=linear;
  local.translationMagnitude=add(translationMagnitude,cpuTranslationError);
  local.translationEncoding={gpuTranslation.high,gpuTranslation.low,
                            add(gpuTranslation.error,cpuTranslationError)};
  local.fullNorm=std::max(local.linearNorm,add(mul(3,local.translationMagnitude),1));
  local.maxAbs=std::max({1.,local.linearMagnitude,local.translationMagnitude});
  if (!std::isfinite(local.fullNorm) || !std::isfinite(local.translationEncoding.error)) return result;
  result.local=local;
  result.linearConstructionError=retained.linearConstructionError;
  result.translationConstructionError=local.translationEncoding.error;
  result.constructionSafe=true;
  return result;
}

void mergePrototype(FactorBounds& a,const FactorBounds& b) {
  // All members were individually qualified. These are the only prototype
  // fields consumed by evaluateLinear(); no new floating-point scope or matrix
  // analysis is involved in a componentwise maximum.
  a.linearMagnitude=std::max(a.linearMagnitude,b.linearMagnitude);
  a.linearNorm=std::max(a.linearNorm,b.linearNorm);
  a.linearColumnNorm=std::max(a.linearColumnNorm,b.linearColumnNorm);
  a.inverseNorm=std::max(a.inverseNorm,b.inverseNorm);
  a.linearEncoding.high=std::max(a.linearEncoding.high,b.linearEncoding.high);
  a.linearEncoding.low=std::max(a.linearEncoding.low,b.linearEncoding.low);
  a.linearEncoding.error=std::max(a.linearEncoding.error,b.linearEncoding.error);
}

bool scanLinearPose(const InstancePose& pose,const FactorBounds& p,PoseEnvelope& envelope,
              int8_t& sign,bool compactNorm,bool merge) {
  if (!p.arithmeticSafe || !p.finite || !p.affine || !p.encoded || !p.invertible ||
      p.mode!=FactorArithmetic::StrictRte || (p.orientation!=1 && p.orientation!=-1) ||
      (pose.flags & ~InstancePose::HasOrientation)) return false;
  int orientation=p.orientation;
  for (size_t i=0;i<3;++i) {
    const double scale=std::abs(double(pose.scale[i]));
    // A retained nonzero CPU scale must not become zero at the GPU boundary.
    if (!std::isfinite(scale) || scale<tau || scale>cap) return false;
    envelope.scaleMax=std::max(envelope.scaleMax,scale);
    envelope.scaleMin=std::min(envelope.scaleMin,scale);
    if (pose.scale[i]<0) orientation=-orientation;
  }
  if (pose.flags & InstancePose::HasOrientation) {
    double norm=0,normLow=0,normHigh=0,qMax=0;
    for (double q:pose.normalizedQuaternion) {
      if (!std::isfinite(q) || std::abs(q)>2) return false;
      qMax=std::max(qMax,std::abs(q));
      const double square=q*q;
      if (compactNorm) {
        norm+=square;
      } else {
        normLow=std::max(0.,nextDown(normLow+std::max(0.,nextDown(square))));
        normHigh=add(normHigh,nextUp(square));
      }
    }
    // Four |q_i|<=2 squares/sums have absolute roundoff below
    // gamma_8(2^-53)*16; subtraction of 1 and gradual underflow still leave
    // the total below 2^-44. This cheaper scan retains a rigorous enclosure
    // without running the complete interval recurrence for every row.
    const double delta=compactNorm ? nextUp(std::abs(norm-1)+0x1p-44) :
        std::max(nextUp(1-normLow),nextUp(normHigh-1));
    if (!(delta<=0x1p-20)) return false;
    envelope.qMax=std::max(envelope.qMax,qMax);
    envelope.delta=std::max(envelope.delta,delta);
    envelope.hasOrientation=true;
  }
  if (!envelope.count) {
    envelope.prototype=p;
    envelope.orientation=orientation;
  } else {
    if (merge) mergePrototype(envelope.prototype,p);
    if (envelope.orientation!=orientation) envelope.orientation=0;
  }
  ++envelope.count;
  sign=int8_t(orientation);
  return true;
}

bool scanTranslationPose(const InstancePose& pose,const FactorTranslationBounds& p,
                         TranslationEnvelope& envelope,bool merge) {
  if (!p.arithmeticSafe || !p.finite || !p.encoded || p.mode!=FactorArithmetic::StrictRte)
    return false;
  for (float value:pose.position) {
    const double position=std::abs(double(value));
    if (!std::isfinite(position) || position>cap) return false;
    envelope.positionMax=std::max(envelope.positionMax,position);
    if (position<tau) envelope.positionError=std::max(envelope.positionError,position);
  }
  if (!envelope.prototype.count) envelope.prototype=p;
  else if (merge) {
    auto& out=envelope.prototype;
    out.magnitude=std::max(out.magnitude,p.magnitude);
    out.encoding.high=std::max(out.encoding.high,p.encoding.high);
    out.encoding.low=std::max(out.encoding.low,p.encoding.low);
    out.encoding.error=std::max(out.encoding.error,p.encoding.error);
  }
  return true;
}

bool validSelection(std::span<const InstancePose> poses,std::span<const uint32_t> selected,
                    std::span<const InstancePosePrototypeBounds> prototypes) {
  for (uint32_t index:selected)
    if (index>=poses.size() || poses[index].prototype>=prototypes.size()) return false;
  return true;
}

InstancePoseBounds prepared(const InstancePose& pose,const InstancePosePrototypeBounds& prototype,
                            bool arithmeticSafe) {
  InstancePoseBounds result;
  result.local.count=1;
  result.local.mode=FactorArithmetic::StrictRte;
  result.local.arithmeticSafe=arithmeticSafe;
  if (!arithmeticSafe) return result;
  PoseEnvelope envelope;
  int8_t sign{};
  if (!scanLinearPose(pose,prototype.linear,envelope,sign,false,true)) return result;
  FactorBounds linear;
  InstancePoseTranslationState retained;
  evaluateLinear(envelope,linear,retained);
  TranslationEnvelope translation;
  if (!retained.linearSafe || !scanTranslationPose(pose,prototype.translation,translation,true)) return result;
  return evaluateTranslation(linear,retained,translation);
}
} // namespace

InstancePosePrototypeBounds analyzeInstancePosePrototype(std::span<const double,16> matrix) {
  std::array<std::array<double,16>,1> values;
  std::copy(matrix.begin(),matrix.end(),values[0].begin());
  constexpr std::array<uint32_t,1> selected{0};
  InstancePosePrototypeBounds result;
  analyzeFactorSplitBatch(values,selected,std::span(&result.linear,1),std::span(&result.translation,1),
                          FactorArithmetic::StrictRte);
  return result;
}
InstancePoseBounds analyzeInstancePose(const InstancePose& pose,const InstancePosePrototypeBounds& prototype) {
  const bool sourceSafe=ordinaryRte();
  const factor_arithmetic::Environment environment;
  const bool safe=sourceSafe && environment.ready && factor_arithmetic::gradualDouble();
  return prepared(pose,prototype,safe);
}
bool analyzeInstancePoseBatch(std::span<const InstancePose> poses,
                             std::span<const InstancePosePrototypeBounds> prototypes,
                             std::span<InstancePoseBounds> output) noexcept {
  if (poses.size()!=output.size()) return false;
  for (const auto& pose:poses) if (pose.prototype>=prototypes.size()) return false;
  const bool sourceSafe=ordinaryRte();
  const factor_arithmetic::Environment environment;
  const bool safe=sourceSafe && environment.ready && factor_arithmetic::gradualDouble();
  for (size_t i=0;i<poses.size();++i) output[i]=prepared(poses[i],prototypes[poses[i].prototype],safe);
  return true;
}
bool analyzeInstancePoseGroup(std::span<const InstancePose> poses,std::span<const uint32_t> selected,
                             std::span<const InstancePosePrototypeBounds> prototypes,
                             InstancePoseBounds& output,std::span<int8_t> orientations) noexcept {
  FactorBounds linear;
  InstancePoseTranslationState retained;
  return analyzeInstancePoseGroupSplit(poses,selected,prototypes,linear,retained,output,orientations);
}
bool analyzeInstancePoseGroupSplit(std::span<const InstancePose> poses,std::span<const uint32_t> selected,
    std::span<const InstancePosePrototypeBounds> prototypes,FactorBounds& linear,
    InstancePoseTranslationState& retained,InstancePoseBounds& output,std::span<int8_t> orientations) noexcept {
  if (selected.size()!=orientations.size() || !validSelection(poses,selected,prototypes)) return false;
  const bool sourceSafe=ordinaryRte();
  const factor_arithmetic::Environment environment;
  const bool safe=sourceSafe && environment.ready && factor_arithmetic::gradualDouble();
  linear={};retained={};
  linear.count=selected.size();linear.mode=FactorArithmetic::StrictRte;linear.arithmeticSafe=safe;
  output={};
  output.local.count=selected.size();
  output.local.mode=FactorArithmetic::StrictRte;
  output.local.arithmeticSafe=safe;
  if (!safe || selected.empty()) return true;
  PoseEnvelope envelope;
  TranslationEnvelope translation;
  bool translationSafe=true;
  uint32_t previousPrototype=poses[selected.front()].prototype;
  for (size_t i=0;i<selected.size();++i) {
    const auto& pose=poses[selected[i]];
    const auto& prototype=prototypes[pose.prototype];
    const bool merge=pose.prototype!=previousPrototype;
    if (!scanLinearPose(pose,prototype.linear,envelope,orientations[i],true,merge)) return true;
    // Keep scanning linear evidence and signs after a translation exclusion.
    // A later position-only repair can then recover without rereading q/scale.
    if (translationSafe && !scanTranslationPose(pose,prototype.translation,translation,merge))
      translationSafe=false;
    previousPrototype=pose.prototype;
  }
  evaluateLinear(envelope,linear,retained);
  if (translationSafe && retained.linearSafe) output=evaluateTranslation(linear,retained,translation);
  output.local.count=selected.size();
  output.local.mode=FactorArithmetic::StrictRte;
  output.local.arithmeticSafe=safe;
  return true;
}
bool analyzeInstancePoseTranslationGroup(std::span<const InstancePose> poses,std::span<const uint32_t> selected,
    std::span<const InstancePosePrototypeBounds> prototypes,const FactorBounds& linear,
    const InstancePoseTranslationState& retained,InstancePoseBounds& output) noexcept {
  if (selected.size()!=linear.count || !validSelection(poses,selected,prototypes)) return false;
  const bool sourceSafe=ordinaryRte();
  const factor_arithmetic::Environment environment;
  const bool safe=sourceSafe && environment.ready && factor_arithmetic::gradualDouble();
  output={};output.local.count=selected.size();output.local.mode=FactorArithmetic::StrictRte;
  output.local.arithmeticSafe=safe && linear.arithmeticSafe;
  if (!output.local.arithmeticSafe || selected.empty() || !retained.linearSafe ||
      linear.mode!=FactorArithmetic::StrictRte || !linear.finite || !linear.affine ||
      !linear.encoded || !linear.invertible) return true;
  TranslationEnvelope translation;
  uint32_t previousPrototype=poses[selected.front()].prototype;
  for (uint32_t index:selected) {
    const auto& pose=poses[index];
    if (!scanTranslationPose(pose,prototypes[pose.prototype].translation,translation,
                            pose.prototype!=previousPrototype)) return true;
    previousPrototype=pose.prototype;
  }
  output=evaluateTranslation(linear,retained,translation);
  return true;
}
} // namespace ovr::detail
