// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/mdl/common.h>

namespace ovr::mdl::detail {
// Internal assembly has already validated and specialized its evaluation
// copy. Do not repeat either traversal for each recognized property.
std::optional<CommonColor> commonColorBound(const CompactExpression &,
                                            const ProgramBindings &);
std::optional<CommonScalar> commonScalarBound(const CompactExpression &,
                                              const ProgramBindings &);
std::optional<CommonNormal> commonNormalBound(const CompactExpression &,
                                              const ProgramBindings &);
} // namespace ovr::mdl::detail
