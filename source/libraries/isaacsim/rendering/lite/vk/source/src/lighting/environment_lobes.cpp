// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/detail/host_concurrency.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <future>
#include <numbers>
#include <ovr/detail/environment_filter.h>
#include <ovr/detail/lighting_tables.h>
#include <thread>
#include <vector>

namespace ovr::detail {
namespace {
using V = std::array<double, 3>;
double length(V v) {
  return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}
V normalize(V v) {
  const double l = length(v);
  for (auto &x : v)
    x /= l;
  return v;
}
double radicalInverse(uint32_t i) {
  i = (i << 16) | (i >> 16);
  i = ((i & 0x55555555u) << 1) | ((i & 0xaaaaaaaau) >> 1);
  i = ((i & 0x33333333u) << 2) | ((i & 0xccccccccu) >> 2);
  i = ((i & 0x0f0f0f0fu) << 4) | ((i & 0xf0f0f0f0u) >> 4);
  i = ((i & 0x00ff00ffu) << 8) | ((i & 0xff00ff00u) >> 8);
  return double(i) * 0x1p-32;
}
float width(double moment) {
  return float(std::sqrt(std::clamp(3 * (1 - moment), 0., 1.)));
}

struct Ray {
  V direction;
  double unit, schlick, projection;
};
void fit(LightingTables &output, unsigned x, unsigned y,
         const std::vector<std::array<double, 2>> &disk) {
  constexpr unsigned grid = OVR_ENVIRONMENT_LOBE_GRID;
  const double nv = .001 + .999 * x / (grid - 1),
               rough = .04 + .96 * y / (grid - 1);
  const double alpha = rough * rough, a2 = alpha * alpha,
               vx = std::sqrt(1 - nv * nv);
  const V stretched = normalize({alpha * vx, 0, nv});
  const double blend = .5 * (1 + stretched[2]);
  const double lambdaV = .5 * (std::sqrt(1 + a2 * (1 / (nv * nv) - 1)) - 1);
  std::vector<Ray> rays;
  rays.reserve(disk.size());
  for (auto p : disk) {
    const double t1 = p[0],
                 t2 = (1 - blend) * std::sqrt(std::max(0., 1 - t1 * t1)) +
                      blend * p[1];
    const double z = std::sqrt(std::max(0., 1 - t1 * t1 - t2 * t2));
    const V h =
        normalize({alpha * (-stretched[2] * t2 + stretched[0] * z), alpha * t1,
                   std::max(0., stretched[0] * t2 + stretched[2] * z)});
    const double vh = std::clamp(vx * h[0] + nv * h[2], 0., 1.),
                 nl = 2 * vh * h[2] - nv;
    if (nl <= 0)
      continue;
    const double lambdaL = .5 * (std::sqrt(1 + a2 * (1 / (nl * nl) - 1)) - 1);
    const double w = (1 + lambdaV) / (1 + lambdaV + lambdaL);
    // Exact reflection symmetry: pair every ray with its Y reflection.
    rays.push_back({{2 * vh * h[0] - vx, std::abs(2 * vh * h[1]), nl},
                    w,
                    w * std::pow(1 - vh, 5),
                    0});
  }
  double totals[2]{};
  V average[2]{};
  for (const auto &ray : rays) {
    const double weights[]{ray.unit, ray.schlick};
    for (unsigned e = 0; e < 2; ++e) {
      totals[e] += weights[e];
      average[e][0] += weights[e] * ray.direction[0];
      average[e][2] += weights[e] * ray.direction[2];
    }
  }
  for (unsigned e = 0; e < 2; ++e) {
    for (auto &value : average[e])
      value /= totals[e];
    if (x + 1 == grid)
      average[e][0] = 0;
  }
  const V mean = normalize(average[0]);
  for (auto &ray : rays)
    ray.projection = ray.direction[0] * mean[2] - ray.direction[2] * mean[0];
  std::sort(rays.begin(), rays.end(), [](const Ray &a, const Ray &b) {
    return a.projection < b.projection;
  });
  constexpr unsigned bands = OVR_ENVIRONMENT_LOBE_PAIRS;
  using Records = std::array<std::array<float, 4>, 2 * bands>;
  double sideEnergy = 0;
  for (const auto &ray : rays)
    if (ray.direction[0] > 0)
      sideEnergy += ray.unit / totals[0];

  // Equal-energy bands can omit weak radiance from the hemisphere opposite
  // the mirror peak. Gradually reserve one pair for that side when its energy
  // is smaller than one ordinary band. Broad lobes retain the original fit.
  const float partitionBlend =
      std::clamp(1 - float(sideEnergy) * (bands - 1), 0.f, 1.f);
  auto partition = [&](bool reserveSide) {
    Records records{};
    unsigned band = 0;
    double used = 0, energy[2]{};
    V moments[2]{};
    auto accumulate = [&](const Ray &ray, double take, double mass) {
      const double weights[]{ray.unit / totals[0], ray.schlick / totals[1]};
      for (unsigned e = 0; e < 2; ++e) {
        const double weight = weights[e] * take / mass;
        energy[e] += weight;
        for (unsigned c = 0; c < 3; ++c)
          moments[e][c] += weight * ray.direction[c];
      }
    };
    auto emit = [&] {
      for (unsigned endpoint = 0; endpoint < 2; ++endpoint) {
        V moment = moments[endpoint];
        if (energy[endpoint] > 0)
          for (auto &c : moment)
            c /= energy[endpoint];
        else
          moment = average[endpoint];
        // Preserve the existing normal-incidence isotropy and horizon bound.
        const double anisotropy = 1 - nv * nv;
        for (unsigned c = 0; c < 3; ++c)
          moment[c] = average[endpoint][c] +
                      anisotropy * (moment[c] - average[endpoint][c]);
        const double magnitude = length(moment);
        const V d = normalize(moment);
        const double horizontal = std::hypot(d[0], d[1]);
        const float r = std::min(
            width(magnitude), float(std::sqrt(std::max(0., 1 - horizontal))));
        // Keep the original four pairs aligned and use the extra slot for
        // the side pair when blending the two fits by their energy.
        const unsigned slot = reserveSide ? (band + bands - 1) % bands : band;
        records[endpoint * bands + slot] = {float(d[0]), float(-d[1]), r,
                                            float(energy[endpoint] * .5)};
        moments[endpoint] = {};
        energy[endpoint] = 0;
      }
      used = 0;
      ++band;
    };
    const unsigned limit = reserveSide ? bands : bands - 1;
    double quota = 1. / (bands - 1);
    if (reserveSide) {
      double primaryEnergy = 0;
      for (const auto &ray : rays) {
        if (ray.direction[0] <= 0)
          primaryEnergy += ray.unit / totals[0];
        else
          accumulate(ray, 1, 1);
      }
      emit();
      quota = primaryEnergy / (bands - 1);
    }
    for (const auto &ray : rays) {
      if (reserveSide && ray.direction[0] > 0)
        continue;
      const double mass = ray.unit / totals[0];
      double remaining = mass;
      while (remaining > 0 && band < limit) {
        const double take = std::min(remaining, quota - used);
        accumulate(ray, take, mass);
        remaining -= take;
        used += take;
        if (used >= quota - 1e-12)
          emit();
      }
    }
    while (band < bands)
      emit();
    return records;
  };
  const auto original = partition(false);
  const auto side = partitionBlend > 0 ? partition(true) : original;
  const size_t base = (size_t(y) * grid + x) * 2 * bands;
  for (unsigned i = 0; i < 2 * bands; ++i) {
    const auto &a = original[i], &b = side[i];
    const float energy = (1 - partitionBlend) * a[3] + partitionBlend * b[3];
    const float shape = energy > 0 ? partitionBlend * b[3] / energy : 0;
    auto &value = output.environment[base + i];
    for (unsigned c = 0; c < 3; ++c)
      value[c] = (1 - shape) * a[c] + shape * b[c];
    value[3] = energy;
  }
}
} // namespace
void prepareEnvironmentLobes(LightingTables &output) {
  constexpr unsigned samples = 4096;
  std::vector<std::array<double, 2>> disk(samples);
  for (unsigned i = 0; i < samples; ++i) {
    const double r = std::sqrt((i + .5) / samples),
                 p = 2 * std::numbers::pi * radicalInverse(i);
    disk[i] = {r * std::cos(p), r * std::sin(p)};
  }
  forEachIndex(OVR_ENVIRONMENT_LOBE_GRID, std::clamp(hostConcurrency(), 1u, 8u), [&](size_t y) {
    for (unsigned x = 0; x < OVR_ENVIRONMENT_LOBE_GRID; ++x) fit(output, x, unsigned(y), disk);
  });
}
} // namespace ovr::detail
