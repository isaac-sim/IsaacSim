// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace ovr::detail {
enum class FactorArithmetic { Baseline, StrictRte };
// GPU buffer layout: two column-major GLSL matrices with the same bytes as
// the source's row-major arrays. No admission/status fields enter the payload.
struct EncodedFactorMatrix {
  std::array<float,16> high{}, low{};
};
static_assert(sizeof(EncodedFactorMatrix)==32*sizeof(float));
// Private RTE encoding preserves the caller's FP environment. StrictRte keeps
// zero or components in [2^-40,2^40], dropping smaller values with loss included
// by analyzeFactor. Failure leaves output unchanged. This is encoding only;
// affine shape, invertibility and product safety require admission separately.
bool encodeFactorMatrix(std::span<const double,16>, EncodedFactorMatrix& output,
                        FactorArithmetic = FactorArithmetic::Baseline) noexcept;
// Encode selected records in one private FP scope, directly into unpublished
// staging bytes. Output must contain exactly indices.size()*sizeof(matrix)
// bytes and must not overlap the input arrays. A failed record may leave an
// encoded prefix; publish the batch only on success. Size/index errors do not
// write output. Unlike a long-lived arithmetic context, this scope cannot
// change the numerical semantics of the caller's ordinary CPU world reads.
bool encodeFactorBatch(std::span<const std::array<double,16>> values,
                       std::span<const uint32_t> indices, std::span<std::byte> output,
                       FactorArithmetic = FactorArithmetic::Baseline) noexcept;
// Encode a contiguous set of source rows without evaluating the other rows.
// Per selected record, output holds rowCount*4 high floats followed by the same
// number of low floats. Rows [0,3) are the linear/projective portion; row 3 is
// translation/homogeneous. This permits independent resident GPU streams.
// rowCount must be 1..4 and firstRow+rowCount<=4. Other batch guarantees above
// apply. Unselected rows are not validated: consumers must establish their own
// complete-factor provenance before combining separately encoded streams.
bool encodeFactorRows(std::span<const std::array<double,16>> values,
                      std::span<const uint32_t> indices, unsigned firstRow, unsigned rowCount,
                      std::span<std::byte> output,
                      FactorArithmetic = FactorArithmetic::Baseline) noexcept;
// Bounds on one encoded scalar, or on every scalar in a collection. Error is
// against the original double, before any shader arithmetic or denormal flush.
struct FactorEncodingBounds {
  double high{}, low{}, error{};
};
struct FactorBounds {
  size_t count{};
  FactorArithmetic mode{FactorArithmetic::Baseline};
  // False means no numerical certificate was produced. Analysis requires host
  // binary64 gradual underflow; it preserves the caller's FP environment.
  bool arithmeticSafe{}, finite{}, affine{}, encoded{}, invertible{};
  // A mixed-orientation envelope has orientation 0 but may remain invertible.
  // Keep each local's orientation separately when generating winding flags.
  int orientation{};
  double maxAbs{}, fullNorm{}, linearMagnitude{}, translationMagnitude{};
  double linearNorm{}, inverseNorm{};
  // Strict Dot2 bounds sum magnitudes of expanded high/low terms. Column norm
  // also bounds the row-vector translation product without an unnecessary 3x.
  double linearColumnNorm{}, linearEncodedNorm{}, linearEncodedColumnNorm{};
  FactorEncodingBounds linearEncoding{}, translationEncoding{};
};
struct FactorAdmission {
  bool arithmeticSafe{}, finiteDouble{}, finiteFloat{}, orientationSafe{};
  // Upper bounds against the exact real product: max(CPU float composition,
  // GPU high/low composition). Linear uses the 3x3 infinity norm; translation
  // uses maximum component error. These do not promise identical pixels.
  double linearError{}, translationError{};
  // StrictRte: max error of CPU ordered-double accumulation before its float
  // cast, and the exact-real sum p+s before Dot2's final float rounding. GPU
  // source encoding/quantization loss is included. Baseline conservatively
  // retains its full bound. Final float coefficient quantization is excluded
  // here only; these bounds never promise bit-identical final matrices.
  double linearAccumulationError{}, translationAccumulationError{};
};

FactorBounds analyzeFactor(std::span<const double, 16>,
                           FactorArithmetic = FactorArithmetic::Baseline);
// One result per selected record, equivalent to separate analyzeFactor calls.
// Output must not overlap inputs. Invalid output size or indices throw before
// writing; unsupported arithmetic produces uncertified bounds for every row.
void analyzeFactorBatch(std::span<const std::array<double,16>> values,
                        std::span<const uint32_t> indices, std::span<FactorBounds> output,
                        FactorArithmetic = FactorArithmetic::Baseline);
// Separate the proof that survives edits confined to [12..14] from the current
// translation. Linear bounds analyze the same matrix with those three values
// replaced by zero; they retain the original homogeneous/projective entries.
// Translation rowNorm includes the actual [15], preserving the full 4x4 norm.
// Keep the linear proof independently: unsupported translations must not erase
// otherwise valid linear encoding/orientation information needed on recovery.
struct FactorTranslationBounds {
  size_t count{};
  FactorArithmetic mode{FactorArithmetic::Baseline};
  bool arithmeticSafe{}, finite{}, encoded{};
  double magnitude{}, rowNorm{};
  FactorEncodingBounds encoding{};
};
FactorBounds analyzeFactorLinear(std::span<const double,16>,
                                FactorArithmetic = FactorArithmetic::Baseline);
FactorTranslationBounds analyzeFactorTranslation(std::span<const double,16>,
                                FactorArithmetic = FactorArithmetic::Baseline);
void analyzeFactorLinearBatch(std::span<const std::array<double,16>> values,
                             std::span<const uint32_t> indices, std::span<FactorBounds> output,
                             FactorArithmetic = FactorArithmetic::Baseline);
void analyzeFactorTranslationBatch(std::span<const std::array<double,16>> values,
                             std::span<const uint32_t> indices, std::span<FactorTranslationBounds> output,
                             FactorArithmetic = FactorArithmetic::Baseline);
// Cold preparation shares one protected FP scope for both outputs. All batch
// shapes/indices are validated before either output is written; outputs must
// not overlap each other or the inputs.
void analyzeFactorSplitBatch(std::span<const std::array<double,16>> values,
                            std::span<const uint32_t> indices,
                            std::span<FactorBounds> linear,
                            std::span<FactorTranslationBounds> translation,
                            FactorArithmetic = FactorArithmetic::Baseline);
FactorTranslationBounds combineFactorTranslationBounds(const FactorTranslationBounds&,
                                                       const FactorTranslationBounds&);
// Join equally sized envelopes from the same records and arithmetic mode.
// For supported finite affine factors this is identical to aggregating full
// analysis. Invalid translations can leave independent linear fields populated,
// but the combined finite/encoded flags still prevent admission. Different
// counts/modes produce an uncertified result. No FP operations occur in joins.
FactorBounds combineLinearTranslationBounds(const FactorBounds&,
                                           const FactorTranslationBounds&);
// Componentwise envelope, not matrix composition. Empty bounds are the identity
// for aggregation. Changing a local requires updating its group's envelope.
FactorBounds combineFactorBounds(const FactorBounds&, const FactorBounds&);
// Input layout matches InstanceFactors: row-major local * parent, translation
// at [12..14]. finiteDouble also supports non-affine inputs; GPU admission and
// orientation certification require affine inputs. Singular matrices can have
// finiteFloat=true but never orientationSafe=true.
FactorAdmission admitFactorProduct(const FactorBounds& parent,
                                   const FactorBounds& locals);
} // namespace ovr::detail
