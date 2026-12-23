// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <span>
#include <stdexcept>

namespace ovr::lighting {
// Geometry for a position-local depth cubemap. Face images use the renderer's
// top-down convention. Keep angular samples until material filtering: six
// face-center comparisons cannot represent partial sky coverage.
struct VisibilityProbe {
  using Vector = std::array<double, 3>;
  using Matrix = std::array<float, 16>;
  struct Basis {
    Vector right, up, forward;
  };
  static double dot(Vector a, Vector b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }
  static Vector cross(Vector a, Vector b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]};
  }
  static Vector unit(Vector v) {
    const double length = std::sqrt(dot(v, v));
    if (!std::isfinite(length) || length <= 0)
      throw std::invalid_argument("Invalid probe direction");
    for (auto &c : v)
      c /= length;
    return v;
  }
  static Basis basis(unsigned face) {
    if (face >= 6)
      throw std::invalid_argument("Invalid probe face");
    Vector forward{};
    forward[face / 2] = face % 2 ? -1 : 1;
    const auto right = unit(
        cross(std::abs(forward[1]) < .9 ? Vector{0, 1, 0} : Vector{0, 0, 1},
              forward));
    return {right, cross(forward, right), forward};
  }
  // Geometry is relative to the probe origin. Subtract it from instance
  // translations before projection to avoid cancellation in the depth row.
  static Matrix projection(unsigned face, double near, double far) {
    if (!std::isfinite(near) || !std::isfinite(far) || near <= 0 || far <= near)
      throw std::invalid_argument("Invalid probe clip interval");
    const double scale = 1 / (1 - near / far), offset = -near * scale;
    if (!std::isfinite(scale) || !std::isfinite(offset) ||
        scale > std::numeric_limits<float>::max() ||
        -offset > std::numeric_limits<float>::max() || float(offset) == 0)
      throw std::invalid_argument("Unrepresentable probe projection");
    const auto b = basis(face);
    Matrix m{};
    for (unsigned c = 0; c < 3; ++c) {
      m[c * 4] = float(b.right[c]);
      m[c * 4 + 1] = float(b.up[c]);
      m[c * 4 + 2] = float(b.forward[c] * scale);
      m[c * 4 + 3] = float(b.forward[c]);
    }
    m[14] = float(offset);
    return m;
  }
  static Vector direction(unsigned face, unsigned x, unsigned y,
                          unsigned size) {
    if (!size || x >= size || y >= size)
      throw std::invalid_argument("Invalid probe texel");
    const auto b = basis(face);
    const double u = 2 * (x + .5) / size - 1, v = 1 - 2 * (y + .5) / size;
    Vector ray{};
    for (unsigned c = 0; c < 3; ++c)
      ray[c] = b.forward[c] + u * b.right[c] + v * b.up[c];
    return unit(ray);
  }
  static double solidAngle(unsigned x, unsigned y, unsigned size) {
    if (!size || x >= size || y >= size)
      throw std::invalid_argument("Invalid probe texel");
    auto area = [](double u, double v) {
      return std::atan2(u * v, std::sqrt(1 + u * u + v * v));
    };
    const double u0 = 2. * x / size - 1, u1 = 2. * (x + 1) / size - 1;
    const double v0 = 2. * y / size - 1, v1 = 2. * (y + 1) / size - 1;
    return area(u1, v1) - area(u0, v1) - area(u1, v0) + area(u0, v0);
  }
  // Reference consumer for uniform incident radiance. Production lighting must
  // integrate visibility with incoming radiance, not multiply unrelated means.
  static double diffuse(std::span<const float> depth, unsigned size,
                        Vector normal) {
    if (!size || size_t(size) > std::numeric_limits<size_t>::max() / size / 6 ||
        depth.size() != size_t(6) * size * size)
      throw std::invalid_argument("Invalid probe depth extent");
    normal = unit(normal);
    double visible = 0, total = 0;
    for (unsigned face = 0; face < 6; ++face)
      for (unsigned y = 0; y < size; ++y)
        for (unsigned x = 0; x < size; ++x) {
          const float z = depth[(size_t(face) * size + y) * size + x];
          if (!std::isfinite(z) || z < 0 || z > 1)
            throw std::invalid_argument("Invalid probe depth");
          const double weight =
              std::max(0., dot(normal, direction(face, x, y, size))) *
              solidAngle(x, y, size);
          total += weight;
          if (z == 1)
            visible += weight;
        }
    return visible / total;
  }
};
} // namespace ovr::lighting
