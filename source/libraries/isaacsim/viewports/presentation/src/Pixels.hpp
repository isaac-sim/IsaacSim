// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/array/Array.hpp>

#include <string>

namespace isaacsim
{
namespace viewports
{
namespace presentation
{
/** @brief Describe an image array for an error message, for example "shape (2, 2, 3) uint8 on cpu". */
inline std::string describePixels(const common::array::Array& pixels)
{
    return "shape " + pixels.shape().toString() + " " + pixels.dtype().toString() + " on " + pixels.device().toString();
}
}
}
}
