// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../compute/program.h"
#include <ovr/detail/factor_admission.h>
#include <array>
#include <span>

namespace ovr::detail {
// Sparse parent/local composition into the renderer's packed float matrix
// stream. No CPU world expansion, CUDA or shaderFloat64 dependency. Scene
// ownership/history and draw classification are separate consumers: this pass
// does not itself make a stale CPU instance snapshot safe to render.
class InstanceTransforms {
public:
  // Column-major GPU matrices (the provider's row-major storage is transposed
  // by interpretation). Low parts preserve small offsets in large translations.
  // This is extended float precision, not an implementation of IEEE float64.
  using Matrix = EncodedFactorMatrix;
  enum class Input { Encoded, Binary64 };
  struct Range { uint32_t first{}, count{}, parent{}; };
  enum Binding { Parents, Locals, LocalIndices, Worlds, Status, BindingCount };
  enum Failure : uint32_t { NonFiniteWorld = 1, InvalidLocalIndex = 2, InvalidFactor = 4 };
  // Returns an error for non-finite/unrepresentable factors. The caller must
  // resolve such inputs using its complete scene path, never reuse stale worlds.
  static Matrix encode(std::span<const double, 16>, FactorArithmetic = FactorArithmetic::Baseline);
  // Pack selected matrices into unpublished staging bytes under one private FP
  // environment. The output must contain exactly indices.size()*sizeof(Matrix)
  // bytes. Failure may leave an encoded prefix; callers must discard the batch.
  static void encodeBatch(std::span<const std::array<double,16>> values,
                          std::span<const uint32_t> indices, std::span<std::byte> output,
                          FactorArithmetic = FactorArithmetic::Baseline);
  // Same validation, but encode selected source rows for the split GPU table.
  static void encodeRows(std::span<const std::array<double,16>> values,
                         std::span<const uint32_t> indices,unsigned firstRow,unsigned rowCount,
                         std::span<std::byte> output,FactorArithmetic = FactorArithmetic::Baseline);
  // StrictRte requires scalar FP32 rounding and signed exceptional-value
  // preservation, but neither denormal preservation nor shaderFloat64.
  static bool supported(VkPhysicalDevice, FactorArithmetic);
  InstanceTransforms(VkPhysicalDevice, VkDevice, FactorArithmetic = FactorArithmetic::Baseline,
                     Input = Input::Encoded, VkPipelineCache = VK_NULL_HANDLE);
  // Parent/local buffers contain N*96 linear bytes followed by N*32 translation
  // bytes, with high components then low components in each record. Descriptor
  // ranges must equal N*sizeof(Matrix).
  // Binary64 (StrictRte only) instead reads twelve original doubles per linear
  // record and four per translation record, with low uint32 word first. Byte
  // sizes are identical. The shader encodes them without float64/int64 support.
  // Caller owns buffers and may prepare only a retired descriptor slot.
  // LocalIndices maps each world destination to an independent local record;
  // locals may be reordered/shared and need not cover ordinary, unscheduled rows.
  // Worlds may name only the matrix prefix of the packed instance table;
  // material tails remain untouched.
  void prepare(unsigned slot,
               const std::array<VkDescriptorBufferInfo, BindingCount>&,
               uint32_t parents, uint32_t locals, uint32_t instances);
  // Sorted, disjoint changed instance ranges. Parent changes submit all ranges
  // that depend on that parent; local edits submit only affected spans. Empty
  // work records no commands. No provenance advances until successful submission.
  // Status is cleared then receives Failure bits for non-finite composition or
  // an out-of-range local index. StrictRte additionally rejects encoded factors
  // outside its affine/exponent domain. That matrix is not published. The owning
  // renderer must handle failure before consuming it. Unscheduled world rows,
  // including ordinary instances without local bindings, remain untouched.
  // clearStatus=false chains a preceding local-preparation pass: retain its
  // status, and suppress all world writes if that preparation failed. The
  // caller must establish shader-write visibility before recording this pass.
  bool record(VkCommandBuffer, unsigned slot, std::span<const Range>,
              bool clearStatus = true) const;
private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Slot {
    VkDescriptorBufferInfo status{};
    uint32_t parents{}, locals{}, instances{};
    bool ready{};
  };
  std::array<Slot, 3> slots_{};
};
static_assert(sizeof(InstanceTransforms::Matrix) == 128);
} // namespace ovr::detail
