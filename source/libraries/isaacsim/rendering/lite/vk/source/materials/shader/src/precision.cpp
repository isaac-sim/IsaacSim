// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "precision.h"
#include <spirv-tools/libspirv.hpp>
#include <spirv/unified1/spirv.hpp>
#include <stdexcept>
#include <string>
#include <unordered_set>
namespace ovr::shader::detail {
namespace {
bool arithmetic(unsigned op) {
  switch (op) {
  case spv::OpFNegate:
  case spv::OpFAdd:
  case spv::OpFSub:
  case spv::OpFMul:
  case spv::OpFDiv:
  case spv::OpFRem:
  case spv::OpFMod:
  case spv::OpVectorTimesScalar:
  case spv::OpMatrixTimesScalar:
  case spv::OpVectorTimesMatrix:
  case spv::OpMatrixTimesVector:
  case spv::OpMatrixTimesMatrix:
  case spv::OpOuterProduct:
  case spv::OpDot:
    return true;
  default:
    return false;
  }
}
} // namespace
std::vector<uint32_t> preserveArithmetic(std::vector<uint32_t> words) {
  spvtools::SpirvTools validator(SPV_ENV_VULKAN_1_1);
  std::string diagnostics;
  validator.SetMessageConsumer(
      [&](spv_message_level_t, const char *, const spv_position_t &,
          const char *message) { diagnostics += std::string(message) + "\n"; });
  if (!validator.Validate(words))
    throw std::runtime_error("Input validation failed: " + diagnostics);
  std::unordered_set<uint32_t> decorated;
  std::vector<uint32_t> candidates;
  size_t insertion = words.size();
  for (size_t i = 5; i < words.size();) {
    const unsigned count = words[i] >> 16, op = words[i] & 65535;
    if (!count || count > words.size() - i)
      throw std::runtime_error("Invalid instruction extent");
    if (op >= spv::OpTypeVoid && op <= spv::OpTypeForwardPointer &&
        insertion == words.size())
      insertion = i;
    if (op == spv::OpDecorate && count >= 3) {
      if (words[i + 2] == spv::DecorationFPFastMathMode)
        throw std::runtime_error("Conflicting fast-math decoration");
      if (words[i + 2] == spv::DecorationNoContraction)
        decorated.insert(words[i + 1]);
    }
    if (arithmetic(op)) {
      if (count < 4)
        throw std::runtime_error("Invalid arithmetic instruction");
      candidates.push_back(words[i + 2]);
    }
    i += count;
  }
  if (insertion == words.size())
    throw std::runtime_error("Missing type section");
  std::vector<uint32_t> annotations;
  for (uint32_t id : candidates)
    if (decorated.insert(id).second)
      annotations.insert(annotations.end(), {(3u << 16) | spv::OpDecorate, id,
                                             spv::DecorationNoContraction});
  words.insert(words.begin() + insertion, annotations.begin(),
               annotations.end());
  if (!validator.Validate(words))
    throw std::runtime_error("Output validation failed: " + diagnostics);
  return words;
}
} // namespace ovr::shader::detail
