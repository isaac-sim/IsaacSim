// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/detail/factor_admission.h>
#include "factor_arithmetic.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace ovr::detail {
namespace {
constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr double floatMaximum = std::numeric_limits<float>::max();
constexpr double flushMagnitude = std::numeric_limits<float>::min();
// Baseline Vulkan permits either adjacent result, not necessarily ties-to-even.
constexpr double floatRelative = 0x1p-23;
constexpr double doubleRelative = 0x1p-52;
constexpr double strictMinimum = 0x1p-40, strictMaximum = 0x1p40;
constexpr double strictRelative = 0x1p-24;
using ArithmeticEnvironment = factor_arithmetic::Environment;
using factor_arithmetic::gradualDouble;
double up(double x) { return factor_arithmetic::nextUp(x); }
double down(double x) { return factor_arithmetic::nextDown(x); }
double addUp(double a, double b) { return a == 0 && b == 0 ? 0 : up(a + b); }
double mulUp(double a, double b) { return a == 0 || b == 0 ? 0 : up(a * b); }
double gamma(unsigned n) {
  return up(double(n) * doubleRelative / down(1 - double(n) * doubleRelative));
}
struct Interval { double low{}, high{}; };
Interval add(Interval a, Interval b) {
  const double lo = a.low + b.low, hi = a.high + b.high;
  if (std::isnan(lo) || std::isnan(hi)) return {-infinity, infinity};
  return {down(lo), up(hi)};
}
Interval negate(Interval a) { return {-a.high, -a.low}; }
Interval subtract(Interval a, Interval b) { return add(a, negate(b)); }
Interval multiply(Interval a, Interval b) {
  // Matrix coefficients enter as exact singleton intervals. Evaluating all
  // four endpoint products repeats identical arithmetic in the cofactor path.
  // Preserve the outward rounding and non-finite fallback of the general case.
  if (a.low == a.high && b.low == b.high) {
    const double product = a.low * b.low;
    if (std::isnan(product)) return {-infinity, infinity};
    return {down(product), up(product)};
  }
  if (a.low == a.high || b.low == b.high) {
    if (b.low == b.high) std::swap(a, b);
    const double low = a.low * b.low, high = a.low * b.high;
    if (std::isnan(low) || std::isnan(high)) return {-infinity, infinity};
    return {down(std::min(low, high)), up(std::max(low, high))};
  }
  const std::array<double, 4> products{
      a.low*b.low, a.low*b.high, a.high*b.low, a.high*b.high};
  if (std::any_of(products.begin(), products.end(), [](double x) { return std::isnan(x); }))
    return {-infinity, infinity};
  return {down(*std::min_element(products.begin(), products.end())),
          up(*std::max_element(products.begin(), products.end()))};
}
double magnitude(Interval a) { return std::max(std::abs(a.low), std::abs(a.high)); }
bool validMode(FactorArithmetic mode) {
  return mode==FactorArithmetic::Baseline || mode==FactorArithmetic::StrictRte;
}
bool encodeScalar(double value, FactorArithmetic mode, float& high, float& low) {
  if (!std::isfinite(value) || std::abs(value)>floatMaximum) return false;
  high=float(value);
  low=float(value-double(high));
  if (mode==FactorArithmetic::StrictRte) {
    if (std::abs(double(high))>strictMaximum || std::abs(double(low))>strictMaximum) return false;
    if (std::abs(double(high))<strictMinimum) high=0;
    if (std::abs(double(low))<strictMinimum) low=0;
  }
  return std::isfinite(high) && std::isfinite(low);
}
// Called only inside a qualified private arithmetic scope. No allocations,
// callbacks, driver calls or ordinary world evaluation occur in these helpers.
bool encodePrepared(std::span<const double,16> matrix, EncodedFactorMatrix& next,
                    FactorArithmetic mode) {
  for (size_t i=0;i<matrix.size();++i)
    if (!encodeScalar(matrix[i],mode,next.high[i],next.low[i])) return false;
  return true;
}
FactorEncodingBounds strictEncoded(double value, float high, float low) {
  FactorEncodingBounds result{std::abs(double(high)),std::abs(double(low)),0};
  // encodeScalar's RTE high is either zero or within a factor of two of value,
  // so value-high is exact by Sterbenz (gradual binary64 is already required).
  // If high was dropped, its residual low is also below strictMinimum and is
  // dropped. Otherwise low is zero or the RTE float of that exact residual;
  // the second subtraction is therefore exact for the same reason. This is
  // specific to encodeScalar's payload, not arbitrary high/low decompositions.
  // https://flocq.gitlabpages.inria.fr/flocq/html/Flocq.Prop.Sterbenz.html
  result.error=std::abs((value-double(high))-double(low));
  return result;
}
FactorEncodingBounds encoded(double value) {
  // Cover either adjacent float conversion result, so cached bounds remain
  // valid if encoding uses a different ordinary caller rounding mode.
  const float nearest = float(value);
  const float below = double(nearest) > value ? std::nextafter(nearest, -std::numeric_limits<float>::infinity()) : nearest;
  const float above = double(nearest) < value ? std::nextafter(nearest, std::numeric_limits<float>::infinity()) : nearest;
  FactorEncodingBounds result;
  for (float high : {below, above}) {
    result.high = std::max(result.high, std::abs(double(high)));
    if (double(high) == value) continue;
    // The interval also encloses either adjacent binary64 subtraction result.
    const auto residual = subtract({value, value}, {high, high});
    float lowMin = float(residual.low), lowMax = float(residual.high);
    if (double(lowMin) > residual.low) lowMin = std::nextafter(lowMin, -std::numeric_limits<float>::infinity());
    if (double(lowMax) < residual.high) lowMax = std::nextafter(lowMax, std::numeric_limits<float>::infinity());
    result.low = std::max(result.low, std::max(std::abs(double(lowMin)), std::abs(double(lowMax))));
    result.error = std::max(result.error, magnitude(subtract(residual, {lowMin, lowMax})));
  }
  return result;
}
FactorEncodingBounds envelope(FactorEncodingBounds a, FactorEncodingBounds b) {
  return {std::max(a.high, b.high), std::max(a.low, b.low), std::max(a.error, b.error)};
}

// A scalar's exact-real evaluation has |value| <= magnitude. Its actual shader
// evaluation differs by at most error. All bound arithmetic rounds outwards.
// The interpreter below follows the current shader's fixed operation graph;
// it does not assume TwoSum or GLSL Fma are error-free on a Vulkan device.
struct Scalar { double magnitude{}, error{}; };
struct Pair { Scalar high, low; };
struct Arithmetic {
  bool finite{true};
  Scalar flush(Scalar a) {
    a.error = addUp(a.error, std::min(flushMagnitude, addUp(a.magnitude, a.error)));
    return a;
  }
  Scalar round(double m, double e) {
    const double before = addUp(m, e);
    if (!(before < floatMaximum)) finite = false;
    if (!before) return {};
    e = addUp(e, addUp(mulUp(floatRelative, before), flushMagnitude));
    if (!(addUp(m, e) < floatMaximum)) finite = false;
    return {m, e};
  }
  // Signs do not affect the absolute error rule. knownMagnitude records exact
  // algebraic cancellation in the ideal-real graph, never in rounded values.
  Scalar sum(Scalar a, Scalar b, double knownMagnitude = -1) {
    a = flush(a); b = flush(b);
    return round(knownMagnitude >= 0 ? knownMagnitude : addUp(a.magnitude, b.magnitude),
                 addUp(a.error, b.error));
  }
  Scalar product(Scalar a, Scalar b) {
    a = flush(a); b = flush(b);
    return round(mulUp(a.magnitude, b.magnitude),
                 addUp(addUp(mulUp(a.magnitude, b.error), mulUp(b.magnitude, a.error)),
                       mulUp(a.error, b.error)));
  }
  Pair productPair(Pair a, Pair b) {
    const auto p = product(a.high, b.high);
    // GLSL.std.450 Fma inherits the error of multiplication followed by add.
    // Its possible unfused intermediate must also be finite, even if a fused
    // implementation would cancel an overflowing product successfully.
    const auto e = sum(product(a.high, b.high), p, 0);
    const auto q = sum(e, sum(product(a.high, b.low), product(a.low, b.high)));
    const auto t = sum(q, product(a.low, b.low));
    const auto h = sum(p, t);
    const auto l = sum(t, sum(h, p, t.magnitude), 0);
    return {h, l};
  }
  Pair sumPair(Pair a, Pair b) {
    const auto s = sum(a.high, b.high);
    const auto v = sum(s, a.high, b.high.magnitude);
    const auto e = sum(sum(a.high, sum(s, v, a.high.magnitude), 0),
                       sum(b.high, v, 0), 0);
    const auto t = sum(e, sum(a.low, b.low));
    const auto h = sum(s, t);
    const auto l = sum(t, sum(h, s, t.magnitude), 0);
    return {h, l};
  }
  Scalar dot(Pair a, Pair b, Pair lastA, Pair lastB) {
    Pair value;
    for (unsigned i = 0; i < 3; ++i) value = sumPair(value, productPair(a, b));
    value = sumPair(value, productPair(lastA, lastB));
    return sum(value.high, value.low);
  }
};
Pair pair(FactorEncodingBounds value) { return {{value.high, 0}, {value.low, 0}}; }
double cpuError(double magnitudeBound, unsigned components) {
  // Four double products/sums, then conversion to float. gamma_8 deliberately
  // covers separate operations as well as contraction. Include gradual
  // underflow/FTZ allowances rather than assuming every result is normal.
  const double relative = addUp(floatRelative, mulUp(addUp(1, floatRelative), gamma(8)));
  return addUp(mulUp(relative, magnitudeBound), mulUp(double(components), flushMagnitude));
}
double strictGamma(unsigned n) {
  return up(mulUp(double(n),strictRelative)/down(1-double(n)*strictRelative));
}
double strictDotError(unsigned terms, double resultMagnitude, double absoluteProducts) {
  // Ogita/Rump/Oishi, SIAM JSC26(6), Algorithm5.3/Proposition5.5:
  // |Dot2-dot| <= u*|dot| + gamma_n^2*sum|x_i*y_i|, u=2^-24.
  // https://ogilab.w.waseda.jp/ogita/math/doc/2005_OgRuOi.pdf
  // This explicitly includes the final FP32 rounding, independently of the
  // much smaller compensated accumulation error. No GLSL Fma claim is used.
  const double g=strictGamma(terms);
  return addUp(mulUp(strictRelative,resultMagnitude),mulUp(mulUp(g,g),absoluteProducts));
}
double strictAccumulationError(unsigned terms,double absoluteProducts) {
  // The same paper's Eq.(5.4) explicitly bounds BEFORE final rounding:
  // |(dot-p)-s| <= gamma_n * n*u/(1-(n-1)*u) * sumabs.
  // Since 1-(n-1)*u >= 1-n*u, gamma_n^2*sumabs is an upper bound.
  // This is a separate pre-round proof, not removal of u*|dot| from Prop5.5.
  const double g=strictGamma(terms);
  return mulUp(mulUp(g,g),absoluteProducts);
}
} // namespace

bool encodeFactorMatrix(std::span<const double,16> matrix, EncodedFactorMatrix& output,
                        FactorArithmetic mode) noexcept {
  const ArithmeticEnvironment environment;
  if (!environment.ready || !gradualDouble() || !validMode(mode)) return false;
  EncodedFactorMatrix next;
  if (!encodePrepared(matrix,next,mode)) return false;
  output=next;
  return true;
}

bool encodeFactorBatch(std::span<const std::array<double,16>> values,
                       std::span<const uint32_t> indices, std::span<std::byte> output,
                       FactorArithmetic mode) noexcept {
  if (indices.size()>std::numeric_limits<size_t>::max()/sizeof(EncodedFactorMatrix) ||
      output.size()!=indices.size()*sizeof(EncodedFactorMatrix)) return false;
  for (auto index:indices) if (index>=values.size()) return false;
  const ArithmeticEnvironment environment;
  if (!environment.ready || !gradualDouble() || !validMode(mode)) return false;
  for (size_t i=0;i<indices.size();++i) {
    EncodedFactorMatrix next;
    if (!encodePrepared(values[indices[i]],next,mode)) return false;
    std::memcpy(output.data()+i*sizeof(next),&next,sizeof(next));
  }
  return true;
}

bool encodeFactorRows(std::span<const std::array<double,16>> values,
                      std::span<const uint32_t> indices,unsigned firstRow,unsigned rowCount,
                      std::span<std::byte> output,FactorArithmetic mode) noexcept {
  if (!rowCount || firstRow>=4 || rowCount>4-firstRow) return false;
  const size_t components=rowCount*4, stride=components*2*sizeof(float);
  if (indices.size()>std::numeric_limits<size_t>::max()/stride ||
      output.size()!=indices.size()*stride) return false;
  for (auto index:indices) if (index>=values.size()) return false;
  const ArithmeticEnvironment environment;
  if (!environment.ready || !gradualDouble() || !validMode(mode)) return false;
  for (size_t i=0;i<indices.size();++i) {
    std::array<float,32> next;
    for (size_t c=0;c<components;++c)
      if (!encodeScalar(values[indices[i]][firstRow*4+c],mode,next[c],next[components+c]))
        return false;
    std::memcpy(output.data()+i*stride,next.data(),stride);
  }
  return true;
}

namespace {
FactorBounds analyzePrepared(std::span<const double, 16> matrix, FactorArithmetic mode,
                             bool arithmeticSafe) {
  FactorBounds result;
  result.count = 1;
  result.mode = mode;
  result.arithmeticSafe = arithmeticSafe;
  if (!result.arithmeticSafe) return result;
  result.finite = std::all_of(matrix.begin(), matrix.end(), [](double v) { return std::isfinite(v); });
  if (!result.finite) return result;
  result.affine = matrix[3] == 0 && matrix[7] == 0 && matrix[11] == 0 && matrix[15] == 1;
  for (unsigned row = 0; row < 4; ++row) {
    double norm = 0;
    for (unsigned column = 0; column < 4; ++column) {
      const double v = std::abs(matrix[row*4+column]);
      result.maxAbs = std::max(result.maxAbs, v);
      norm = addUp(norm, v);
    }
    result.fullNorm = std::max(result.fullNorm, norm);
  }
  result.encoded = result.maxAbs <= floatMaximum;
  EncodedFactorMatrix payload;
  if (mode==FactorArithmetic::StrictRte)
    result.encoded=encodePrepared(matrix,payload,mode);
  if (!result.affine) return result;
  std::array<std::array<Interval, 3>, 3> linear, cofactors;
  for (unsigned row = 0; row < 3; ++row) {
    double norm = 0, encodedNorm = 0;
    for (unsigned column = 0; column < 3; ++column) {
      const double v = matrix[row*4+column];
      linear[row][column] = {v, v};
      result.linearMagnitude = std::max(result.linearMagnitude, std::abs(v));
      norm = addUp(norm, std::abs(v));
      if (result.encoded) {
        const auto component=mode==FactorArithmetic::StrictRte
            ? strictEncoded(v,payload.high[row*4+column],payload.low[row*4+column]):encoded(v);
        result.linearEncoding = envelope(result.linearEncoding, component);
        encodedNorm=addUp(encodedNorm,addUp(component.high,component.low));
      }
    }
    result.linearNorm = std::max(result.linearNorm, norm);
    result.linearEncodedNorm=std::max(result.linearEncodedNorm,encodedNorm);
    const double t = matrix[12+row];
    result.translationMagnitude = std::max(result.translationMagnitude, std::abs(t));
    if (result.encoded) result.translationEncoding = envelope(result.translationEncoding,
        mode==FactorArithmetic::StrictRte?strictEncoded(t,payload.high[12+row],payload.low[12+row]):encoded(t));
  }
  for (unsigned column=0;column<3;++column) {
    double norm=0,encodedNorm=0;
    for (unsigned row=0;row<3;++row) {
      norm=addUp(norm,std::abs(matrix[row*4+column]));
      if (mode==FactorArithmetic::StrictRte && result.encoded)
        encodedNorm=addUp(encodedNorm,addUp(std::abs(double(payload.high[row*4+column])),
                                          std::abs(double(payload.low[row*4+column]))));
    }
    result.linearColumnNorm=std::max(result.linearColumnNorm,norm);
    result.linearEncodedColumnNorm=std::max(result.linearEncodedColumnNorm,encodedNorm);
  }
  for (unsigned row = 0; row < 3; ++row)
    for (unsigned column = 0; column < 3; ++column) {
      const unsigned r0 = (row+1)%3, r1 = (row+2)%3;
      const unsigned c0 = (column+1)%3, c1 = (column+2)%3;
      cofactors[row][column] = subtract(multiply(linear[r0][c0], linear[r1][c1]),
                                       multiply(linear[r0][c1], linear[r1][c0]));
    }
  const auto determinant = add(add(multiply(linear[0][0], cofactors[0][0]),
                                   multiply(linear[0][1], cofactors[0][1])),
                               multiply(linear[0][2], cofactors[0][2]));
  if (!std::isfinite(determinant.low) || !std::isfinite(determinant.high) ||
      !(determinant.low > 0 || determinant.high < 0)) return result;
  result.orientation = determinant.low > 0 ? 1 : -1;
  const double determinantMinimum = std::min(std::abs(determinant.low), std::abs(determinant.high));
  for (unsigned row = 0; row < 3; ++row) {
    double norm = 0;
    for (unsigned column = 0; column < 3; ++column)
      norm = addUp(norm, up(magnitude(cofactors[column][row]) / determinantMinimum));
    result.inverseNorm = std::max(result.inverseNorm, norm);
  }
  result.invertible = std::isfinite(result.inverseNorm) && result.inverseNorm > 0;
  return result;
}
FactorBounds analyzeLinearPrepared(std::span<const double,16> matrix, FactorArithmetic mode,
                                   bool arithmeticSafe) {
  std::array<double,16> linear;
  std::copy(matrix.begin(),matrix.end(),linear.begin());
  linear[12]=linear[13]=linear[14]=0;
  return analyzePrepared(linear,mode,arithmeticSafe);
}
FactorTranslationBounds analyzeTranslationPrepared(std::span<const double,16> matrix,
                                                   FactorArithmetic mode,bool arithmeticSafe) {
  FactorTranslationBounds result;
  result.count=1;result.mode=mode;result.arithmeticSafe=arithmeticSafe;
  if (!arithmeticSafe) return result;
  result.finite=std::all_of(matrix.begin()+12,matrix.end(),[](double value){return std::isfinite(value);});
  if (!result.finite) return result;
  result.encoded=true;
  for (size_t i=12;i<16;++i) {
    const double value=matrix[i];
    result.rowNorm=addUp(result.rowNorm,std::abs(value));
    if (i==15) continue; // Shape and homogeneous encoding belong to the linear proof.
    result.magnitude=std::max(result.magnitude,std::abs(value));
    FactorEncodingBounds component;
    if (mode==FactorArithmetic::StrictRte) {
      float high{},low{};
      if (!encodeScalar(value,mode,high,low)) {result.encoded=false;continue;}
      component=strictEncoded(value,high,low);
    } else {
      if (std::abs(value)>floatMaximum) {result.encoded=false;continue;}
      component=encoded(value);
    }
    result.encoding=envelope(result.encoding,component);
  }
  return result;
}
void validateAnalysisSelection(std::span<const std::array<double,16>> values,
                               std::span<const uint32_t> indices,size_t outputSize) {
  if (outputSize!=indices.size())
    throw std::invalid_argument("Factor analysis output count differs from selection");
  for (auto index:indices) if (index>=values.size())
    throw std::out_of_range("Factor analysis index outside source");
}
// Proof magnitudes are nonnegative IEEE binary64 values (including infinity).
// Integer ordering avoids touching the caller's exception/denormal controls
// while aggregating results outside the private analysis scope.
double maximumMagnitude(double a,double b) {
  return std::bit_cast<double>(std::max(std::bit_cast<uint64_t>(a),std::bit_cast<uint64_t>(b)));
}
FactorEncodingBounds combineEncoding(FactorEncodingBounds a,FactorEncodingBounds b) {
  return {maximumMagnitude(a.high,b.high),maximumMagnitude(a.low,b.low),maximumMagnitude(a.error,b.error)};
}
} // namespace

FactorBounds analyzeFactor(std::span<const double,16> matrix, FactorArithmetic mode) {
  const ArithmeticEnvironment environment;
  return analyzePrepared(matrix,mode,environment.ready && gradualDouble() && validMode(mode));
}

void analyzeFactorBatch(std::span<const std::array<double,16>> values,
                        std::span<const uint32_t> indices, std::span<FactorBounds> output,
                        FactorArithmetic mode) {
  if (output.size()!=indices.size())
    throw std::invalid_argument("Factor analysis output count differs from selection");
  for (auto index:indices) if (index>=values.size())
    throw std::out_of_range("Factor analysis index outside source");
  const ArithmeticEnvironment environment;
  const bool safe=environment.ready && gradualDouble() && validMode(mode);
  for (size_t i=0;i<indices.size();++i) output[i]=analyzePrepared(values[indices[i]],mode,safe);
}

FactorBounds analyzeFactorLinear(std::span<const double,16> matrix,FactorArithmetic mode) {
  const ArithmeticEnvironment environment;
  return analyzeLinearPrepared(matrix,mode,environment.ready && gradualDouble() && validMode(mode));
}
FactorTranslationBounds analyzeFactorTranslation(std::span<const double,16> matrix,FactorArithmetic mode) {
  const ArithmeticEnvironment environment;
  return analyzeTranslationPrepared(matrix,mode,environment.ready && gradualDouble() && validMode(mode));
}
void analyzeFactorLinearBatch(std::span<const std::array<double,16>> values,
    std::span<const uint32_t> indices,std::span<FactorBounds> output,FactorArithmetic mode) {
  validateAnalysisSelection(values,indices,output.size());
  const ArithmeticEnvironment environment;
  const bool safe=environment.ready && gradualDouble() && validMode(mode);
  for (size_t i=0;i<indices.size();++i) output[i]=analyzeLinearPrepared(values[indices[i]],mode,safe);
}
void analyzeFactorTranslationBatch(std::span<const std::array<double,16>> values,
    std::span<const uint32_t> indices,std::span<FactorTranslationBounds> output,FactorArithmetic mode) {
  validateAnalysisSelection(values,indices,output.size());
  const ArithmeticEnvironment environment;
  const bool safe=environment.ready && gradualDouble() && validMode(mode);
  for (size_t i=0;i<indices.size();++i) output[i]=analyzeTranslationPrepared(values[indices[i]],mode,safe);
}
void analyzeFactorSplitBatch(std::span<const std::array<double,16>> values,
    std::span<const uint32_t> indices,std::span<FactorBounds> linear,
    std::span<FactorTranslationBounds> translation,FactorArithmetic mode) {
  validateAnalysisSelection(values,indices,linear.size());
  if (translation.size()!=indices.size())
    throw std::invalid_argument("Factor translation output count differs from selection");
  const ArithmeticEnvironment environment;
  const bool safe=environment.ready && gradualDouble() && validMode(mode);
  for (size_t i=0;i<indices.size();++i) {
    linear[i]=analyzeLinearPrepared(values[indices[i]],mode,safe);
    translation[i]=analyzeTranslationPrepared(values[indices[i]],mode,safe);
  }
}
FactorTranslationBounds combineFactorTranslationBounds(const FactorTranslationBounds& a,
                                                       const FactorTranslationBounds& b) {
  if (!a.count) return b;
  if (!b.count) return a;
  FactorTranslationBounds result;
  result.mode=a.mode;
  constexpr size_t maximumCount=std::numeric_limits<size_t>::max();
  result.count=a.count>maximumCount-b.count?maximumCount:a.count+b.count;
  result.arithmeticSafe=a.arithmeticSafe && b.arithmeticSafe && a.mode==b.mode;
  result.finite=a.finite && b.finite;result.encoded=a.encoded && b.encoded;
  result.magnitude=maximumMagnitude(a.magnitude,b.magnitude);
  result.rowNorm=maximumMagnitude(a.rowNorm,b.rowNorm);
  result.encoding=combineEncoding(a.encoding,b.encoding);
  return result;
}
FactorBounds combineLinearTranslationBounds(const FactorBounds& linear,
                                           const FactorTranslationBounds& translation) {
  FactorBounds result;
  result.count=linear.count;result.mode=linear.mode;
  result.arithmeticSafe=linear.arithmeticSafe && translation.arithmeticSafe &&
      linear.count==translation.count && linear.mode==translation.mode;
  if (!result.arithmeticSafe) return result;
  result.finite=linear.finite && translation.finite;
  if (!result.finite) return result;
  result=linear;
  result.maxAbs=maximumMagnitude(linear.maxAbs,translation.magnitude);
  result.fullNorm=maximumMagnitude(linear.fullNorm,translation.rowNorm);
  result.encoded=linear.encoded && translation.encoded;
  if (linear.affine) {
    result.translationMagnitude=translation.magnitude;
    result.translationEncoding=translation.encoding;
  }
  return result;
}

FactorBounds combineFactorBounds(const FactorBounds& a, const FactorBounds& b) {
  if (!a.count) return b;
  if (!b.count) return a;
  FactorBounds result;
  result.mode=a.mode;
  constexpr size_t maximumCount = std::numeric_limits<size_t>::max();
  result.count = a.count > maximumCount-b.count ? maximumCount : a.count+b.count;
  result.arithmeticSafe = a.arithmeticSafe && b.arithmeticSafe && a.mode==b.mode;
  result.finite = a.finite && b.finite;
  result.affine = a.affine && b.affine;
  result.encoded = a.encoded && b.encoded;
  result.invertible = a.invertible && b.invertible;
  result.orientation = a.orientation == b.orientation ? a.orientation : 0;
  result.maxAbs = maximumMagnitude(a.maxAbs, b.maxAbs);
  result.fullNorm = maximumMagnitude(a.fullNorm, b.fullNorm);
  result.linearMagnitude = maximumMagnitude(a.linearMagnitude, b.linearMagnitude);
  result.translationMagnitude = maximumMagnitude(a.translationMagnitude, b.translationMagnitude);
  result.linearNorm = maximumMagnitude(a.linearNorm, b.linearNorm);
  result.inverseNorm = maximumMagnitude(a.inverseNorm, b.inverseNorm);
  result.linearColumnNorm=maximumMagnitude(a.linearColumnNorm,b.linearColumnNorm);
  result.linearEncodedNorm=maximumMagnitude(a.linearEncodedNorm,b.linearEncodedNorm);
  result.linearEncodedColumnNorm=maximumMagnitude(a.linearEncodedColumnNorm,b.linearEncodedColumnNorm);
  result.linearEncoding = combineEncoding(a.linearEncoding, b.linearEncoding);
  result.translationEncoding = combineEncoding(a.translationEncoding, b.translationEncoding);
  return result;
}

FactorAdmission admitFactorProduct(const FactorBounds& parent, const FactorBounds& locals) {
  FactorAdmission result;
  const ArithmeticEnvironment environment;
  result.arithmeticSafe = environment.ready && gradualDouble() && parent.arithmeticSafe && locals.arithmeticSafe &&
      parent.mode==locals.mode && validMode(parent.mode);
  if (!result.arithmeticSafe) return result;
  if (!parent.count || !locals.count || !parent.finite || !locals.finite) return result;
  const double doubleMagnitude = mulUp(parent.fullNorm, locals.fullNorm);
  result.finiteDouble = addUp(mulUp(addUp(1, gamma(8)), doubleMagnitude),
                              16*std::numeric_limits<double>::min()) < std::numeric_limits<double>::max();
  if (!result.finiteDouble || !parent.affine || !locals.affine || !parent.encoded || !locals.encoded)
    return result;
  const double norm = mulUp(parent.linearNorm, locals.linearNorm);
  const double dp = mulUp(3, parent.linearEncoding.error), dl = mulUp(3, locals.linearEncoding.error);
  const double splitLinear = addUp(addUp(mulUp(dp, locals.linearNorm), mulUp(parent.linearNorm, dl)), mulUp(dp, dl));
  double splitTranslation = addUp(
      mulUp(3, addUp(addUp(mulUp(locals.translationMagnitude, parent.linearEncoding.error),
                           mulUp(parent.linearMagnitude, locals.translationEncoding.error)),
                     mulUp(parent.linearEncoding.error, locals.translationEncoding.error))),
      parent.translationEncoding.error);
  double translationMagnitude = addUp(mulUp(3, mulUp(parent.linearMagnitude, locals.translationMagnitude)),
                                      parent.translationMagnitude);
  double gpuLinear{},gpuTranslation{},gpuLinearAccumulation{},gpuTranslationAccumulation{};
  bool shaderFinite=true;
  if (parent.mode==FactorArithmetic::StrictRte) {
    // Every nonzero encoded operand is in [2^-40,2^40], on the 2^-63
    // binary32 grid. Dekker's integer4097 splitter preserves this grid;
    // products and all subsequent +/- operations stay on the 2^-126 grid.
    // Thus no nonzero intermediate is subnormal, even when cancellation is
    // complete; FTZ cannot disturb the error-free transformations. Split high
    // and low parts are bounded by 2*|operand|; products/residuals and <=14
    // accumulation steps stay far below 2^96, excluding FP32 overflow.
    // The shader must use RTE basic operations, full TwoSum, Dekker TwoProduct
    // and NoContraction; ordinary GLSL Fma is NOT sufficient for this mode.
    translationMagnitude=addUp(mulUp(parent.linearColumnNorm,locals.translationMagnitude),parent.translationMagnitude);
    splitTranslation=addUp(addUp(mulUp(dp,locals.translationMagnitude),
                                 mulUp(parent.linearColumnNorm,locals.translationEncoding.error)),
        addUp(mulUp(dp,locals.translationEncoding.error),parent.translationEncoding.error));
    const double linearProducts=mulUp(parent.linearEncodedNorm,locals.linearEncodedNorm);
    const double translationProducts=addUp(mulUp(parent.linearEncodedColumnNorm,
        addUp(locals.translationEncoding.high,locals.translationEncoding.low)),
        addUp(parent.translationEncoding.high,parent.translationEncoding.low));
    gpuLinear=addUp(splitLinear,strictDotError(12,addUp(norm,splitLinear),linearProducts));
    gpuTranslation=addUp(splitTranslation,
        strictDotError(14,addUp(translationMagnitude,splitTranslation),translationProducts));
    gpuLinearAccumulation=addUp(splitLinear,strictAccumulationError(12,linearProducts));
    gpuTranslationAccumulation=addUp(splitTranslation,strictAccumulationError(14,translationProducts));
  } else {
    Arithmetic shader;
    const Pair zero{}, one{{1, 0}, {0, 0}};
    const auto p = pair(parent.linearEncoding), l = pair(locals.linearEncoding);
    const auto pt = pair(parent.translationEncoding), lt = pair(locals.translationEncoding);
    const auto linear = shader.dot(p, l, pt, zero);
    const auto translation = shader.dot(p, lt, pt, one);
    (void)shader.dot(zero, l, one, zero);
    (void)shader.dot(zero, lt, one, one);
    shaderFinite=shader.finite;
    gpuLinear=addUp(mulUp(3,linear.error),splitLinear);
    gpuTranslation=addUp(translation.error,splitTranslation);
  }
  const double cpuLinear = cpuError(norm, 3), cpuTranslation = cpuError(translationMagnitude, 1);
  result.linearError = std::max(cpuLinear, gpuLinear);
  result.translationError = std::max(cpuTranslation, gpuTranslation);
  if (parent.mode==FactorArithmetic::StrictRte) {
    const double cpuLinearAccumulation=addUp(mulUp(gamma(8),norm),24*std::numeric_limits<double>::min());
    const double cpuTranslationAccumulation=addUp(mulUp(gamma(8),translationMagnitude),8*std::numeric_limits<double>::min());
    result.linearAccumulationError=std::max(cpuLinearAccumulation,gpuLinearAccumulation);
    result.translationAccumulationError=std::max(cpuTranslationAccumulation,gpuTranslationAccumulation);
  } else {
    result.linearAccumulationError=result.linearError;
    result.translationAccumulationError=result.translationError;
  }
  result.finiteFloat = shaderFinite && addUp(norm, cpuLinear) < floatMaximum &&
                      addUp(translationMagnitude, cpuTranslation) < floatMaximum;
  if (!result.finiteFloat || !parent.invertible || !locals.invertible) return result;
  const double inverse = mulUp(parent.inverseNorm, locals.inverseNorm);
  const double q = mulUp(inverse, result.linearError);
  if (!(q < 1)) return result;
  // ||W^-1 E|| < 1 keeps W+tE nonsingular for t in [0,1], preserving the
  // exact product's orientation in both float matrices. Also protect the CPU
  // classifier's double determinant expression: |det(C)| >= (1-q)^3/K^3,
  // whereas its six triple products incur <= 6*gamma_5*||C||_inf^3 error.
  const double denominator = mulUp(inverse, addUp(norm, cpuLinear));
  if (!(denominator > 0) || !std::isfinite(denominator)) return result;
  const double margin = std::max(0., down(down(1-q) / denominator));
  const double cube = std::max(0., down(down(margin*margin)*margin));
  result.orientationSafe = cube > mulUp(6, gamma(5));
  return result;
}
} // namespace ovr::detail
