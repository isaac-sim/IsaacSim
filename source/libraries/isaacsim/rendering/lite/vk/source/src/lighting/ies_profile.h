// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <string_view>
#include <vector>
namespace ovr::lighting {
// Immutable measured Type-C photometry. Values remain in candela; USD light
// scale, angular remapping and optional power normalization belong to shading.
class IesProfile {
public:
    static IesProfile parse(std::string_view);
    double sample(double verticalDegrees, double horizontalDegrees) const;
    // Row-major R32 values: columns cover [0,360], rows [0,180], including
    // endpoints. The last column repeats zero for seam-safe interpolation.
    std::vector<float> lookup(uint32_t width, uint32_t height) const;
    const std::vector<double>& verticalAngles() const { return vertical_; }
    const std::vector<double>& horizontalAngles() const { return horizontal_; }
    const std::vector<double>& candelas() const { return values_; }
private:
    std::vector<double> vertical_, horizontal_, values_;
};
}
