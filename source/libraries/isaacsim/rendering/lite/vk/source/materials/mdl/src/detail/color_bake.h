// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <mi/mdl_sdk.h>
#include <string>
#include <vector>

namespace ovr::mdl::detail {
// Structural decisions shared by color evaluation and native batch discovery.
// Sample-dependent decisions (active clamps and zero-weight averages) stay in
// the ordinary evaluator; discovery never evaluates or substitutes a value.
struct ColorBakeStep {
  enum Kind { Value, Factor, Convert, Saturate, Average } kind{Value};
  std::string child;
  std::array<float, 4> factor{1, 1, 1, 1};
  bool complementaryWeights{};
};
ColorBakeStep colorBakeStep(mi::neuraylib::ITransaction *,
                            const mi::neuraylib::ICompiled_material *,
                            const std::string &path);
std::vector<std::string>
colorBakeInputs(mi::neuraylib::ITransaction *,
                const mi::neuraylib::ICompiled_material *,
                const std::string &path);
} // namespace ovr::mdl::detail
