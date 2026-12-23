// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdint>
#include <vector>
namespace ovr::shader::detail {
std::vector<uint32_t> preserveArithmetic(std::vector<uint32_t> words);
}
