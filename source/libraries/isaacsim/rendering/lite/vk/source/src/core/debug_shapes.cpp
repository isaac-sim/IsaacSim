// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <ovr/debug_shapes.h>
#include <stdexcept>

namespace ovr::debug {
namespace {
using Vec = std::array<double, 3>;
Vec vector(Point p) {
  for (float x : p)
    if (!std::isfinite(x))
      throw std::invalid_argument("Non-finite debug point");
  return {p[0], p[1], p[2]};
}
Vec add(Vec a, Vec b, double scale = 1) {
  for (unsigned c = 0; c < 3; ++c)
    a[c] += b[c] * scale;
  return a;
}
Point point(Vec p) {
  Point result;
  for (unsigned c = 0; c < 3; ++c) {
    if (!std::isfinite(p[c]) ||
        std::abs(p[c]) > std::numeric_limits<float>::max())
      throw std::invalid_argument("Debug shape exceeds float coordinate range");
    result[c] = float(p[c]);
  }
  return result;
}
void validate(const Style &s) {
  for (float v : s.color)
    if (!std::isfinite(v) || v < 0 || v > 1)
      throw std::invalid_argument("Invalid debug shape color");
  if (!std::isfinite(s.width) || s.width <= 0 || s.width > 256 ||
      !std::isfinite(s.depthBias) || s.depthBias < 0 || s.depthBias > 1)
    throw std::invalid_argument("Invalid debug shape width/depth bias");
}
void curves(float radius, unsigned segments, const Style &style) {
  validate(style);
  if (!std::isfinite(radius) || radius <= 0 || segments < 4 || segments > 256 ||
      segments % 4)
    throw std::invalid_argument("Invalid debug shape radius/segments");
}
void line(std::vector<DebugLine> &lines, Vec a, Vec b, const Style &s) {
  lines.push_back(
      {point(a), point(b), s.color, s.width, s.depthBias, s.depthTest});
}
// Append directly into the caller's reusable allocation. Roll back the newly
// appended records if endpoint validation or allocation fails midway through a
// shape. Existing records never change; vector growth remains amortized.
class Append {
public:
  explicit Append(std::vector<DebugLine> &out) : out_(out), size_(out.size()) {}
  Append(const Append &) = delete;
  Append &operator=(const Append &) = delete;
  ~Append() { if (!committed_) out_.resize(size_); }
  void commit() noexcept { committed_ = true; }
private:
  std::vector<DebugLine> &out_;
  size_t size_;
  bool committed_{};
};
Vec cross(Vec a, Vec b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}
double length(Vec a) { return std::hypot(a[0], a[1], a[2]); }
std::array<Vec, 2> basis(Vec axis) {
  unsigned least = 0;
  for (unsigned c = 1; c < 3; ++c)
    if (std::abs(axis[c]) < std::abs(axis[least]))
      least = c;
  Vec seed{};
  seed[least] = 1;
  Vec u = cross(axis, seed);
  double norm = length(u);
  for (double &c : u)
    c /= norm;
  return {u, cross(axis, u)};
}
void arc(std::vector<DebugLine> &lines, Vec center, Vec u, Vec v, double radius,
         unsigned count, bool half, const Style &style) {
  const Vec first = add(center, u, radius);
  Vec previous = first;
  for (unsigned i = 1; i <= count; ++i) {
    const double angle =
        (half ? std::numbers::pi : 2 * std::numbers::pi) * i / count;
    const Vec next = i == count ? (half ? add(center, u, -radius) : first)
                                : add(add(center, u, radius * std::cos(angle)),
                                      v, radius * std::sin(angle));
    line(lines, previous, next, style);
    previous = next;
  }
}
} // namespace
void box(std::vector<DebugLine> &out, Point center,
         const std::array<Point, 3> &halfAxes, const Style &style) {
  validate(style);
  const auto origin = vector(center);
  std::array<Vec, 3> axes;
  for (unsigned c = 0; c < 3; ++c)
    axes[c] = vector(halfAxes[c]);
  std::array<Vec, 8> corners;
  for (unsigned i = 0; i < 8; ++i) {
    corners[i] = origin;
    for (unsigned c = 0; c < 3; ++c)
      corners[i] = add(corners[i], axes[c], (i & (1u << c)) ? 1 : -1);
  }
  Append append(out);
  auto &lines = out;
  for (unsigned i = 0; i < 8; ++i)
    for (unsigned c = 0; c < 3; ++c)
      if (!(i & (1u << c)))
        line(lines, corners[i], corners[i | (1u << c)], style);
  append.commit();
}
void sphere(std::vector<DebugLine> &out, Point center, float radius,
            unsigned segments, const Style &style) {
  curves(radius, segments, style);
  auto origin = vector(center);
  Append append(out);
  auto &lines = out;
  for (unsigned c = 0; c < 3; ++c) {
    Vec u{}, v{};
    u[c] = 1;
    v[(c + 1) % 3] = 1;
    arc(lines, origin, u, v, radius, segments, false, style);
  }
  append.commit();
}
void capsule(std::vector<DebugLine> &out, Point a, Point b, float radius,
             unsigned segments, const Style &style) {
  curves(radius, segments, style);
  const auto start = vector(a), end = vector(b);
  Vec axis = add(end, start, -1);
  const double distance = length(axis);
  if (distance == 0) {
    sphere(out, a, radius, segments, style);
    return;
  }
  for (double &c : axis)
    c /= distance;
  const auto perpendicular = basis(axis);
  Append append(out);
  auto &lines = out;
  arc(lines, start, perpendicular[0], perpendicular[1], radius, segments, false,
      style);
  arc(lines, end, perpendicular[0], perpendicular[1], radius, segments, false,
      style);
  Vec reverse = axis;
  for (double &c : reverse)
    c = -c;
  for (auto u : perpendicular) {
    arc(lines, start, u, reverse, radius, segments / 2, true, style);
    arc(lines, end, u, axis, radius, segments / 2, true, style);
    for (double sign : {-1., 1.})
      line(lines, add(start, u, sign * radius), add(end, u, sign * radius),
           style);
  }
  append.commit();
}
void arrow(std::vector<DebugLine> &out, Point start, Point tip,
           float headLength, float headRadius, const Style &style) {
  validate(style);
  auto a = vector(start), b = vector(tip);
  Vec axis = add(b, a, -1);
  double distance = length(axis);
  if (!std::isfinite(headLength) || !std::isfinite(headRadius) ||
      headLength <= 0 || headRadius <= 0 || distance == 0 ||
      headLength > distance)
    throw std::invalid_argument("Invalid debug arrow dimensions");
  for (double &c : axis)
    c /= distance;
  const auto perpendicular = basis(axis);
  const auto center = add(b, axis, -headLength);
  std::array<Vec, 4> rim{add(center, perpendicular[0], headRadius),
                         add(center, perpendicular[1], headRadius),
                         add(center, perpendicular[0], -headRadius),
                         add(center, perpendicular[1], -headRadius)};
  Append append(out);
  auto &lines = out;
  line(lines, a, b, style);
  for (unsigned i = 0; i < 4; ++i) {
    line(lines, rim[i], b, style);
    line(lines, rim[i], rim[(i + 1) % 4], style);
  }
  append.commit();
}
} // namespace ovr::debug
