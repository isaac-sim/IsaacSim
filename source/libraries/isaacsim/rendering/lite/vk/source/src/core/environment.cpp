// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <ovr/detail/host_concurrency.h>
#include "environment_fft.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <deque>
#include <future>
#include <numbers>
#include <ovr/detail/lighting_tables.h>
#include <ovr/environment.h>
#include <stdexcept>
#include <thread>
namespace ovr {
namespace {
constexpr float pi = std::numbers::pi_v<float>;
using V = std::array<float, 3>;
float dot(V a, V b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
V cross(V a, V b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}
V normalized(V v) {
  float d = std::sqrt(dot(v, v));
  for (auto &x : v)
    x /= d;
  return v;
}
V direction(float u, float v) {
  float t = pi * v, p = 2 * pi * (u - .5f);
  return {std::sin(t) * std::cos(p), std::cos(t), std::sin(t) * std::sin(p)};
}
float radicalInverse(uint32_t i) {
  i = (i << 16) | (i >> 16);
  i = ((i & 0x55555555u) << 1) | ((i & 0xaaaaaaaau) >> 1);
  i = ((i & 0x33333333u) << 2) | ((i & 0xccccccccu) >> 2);
  i = ((i & 0x0f0f0f0fu) << 4) | ((i & 0xf0f0f0f0u) >> 4);
  i = ((i & 0x00ff00ffu) << 8) | ((i & 0xff00ff00u) >> 8);
  return float(double(i) * 0x1p-32);
}
V ggx(uint32_t i, uint32_t count, float roughness) {
  float a2 = std::pow(roughness, 4.f), u = radicalInverse(i);
  float c = std::sqrt((1 - u) / (1 + (a2 - 1) * u)),
        s = std::sqrt(std::max(0.f, 1 - c * c));
  float p = 2 * pi * (float(i) + .5f) / count;
  return {std::cos(p) * s, std::sin(p) * s, c};
}
LinearImage blank(uint32_t w, uint32_t h) {
  return {w, h, std::vector<float>(size_t(w) * h * 4, 1.f)};
}
// Exact spherical pixel overlap preserves small bright sources when reducing
// resolution and works for odd and non-power-of-two input dimensions.
LinearImage resizeArea(const LinearImage &source, uint32_t w, uint32_t h) {
  auto result = blank(w, h);
  for (uint32_t y = 0; y < h; ++y)
    for (uint32_t x = 0; x < w; ++x) {
      double x0 = double(x) * source.width / w,
             x1 = double(x + 1) * source.width / w;
      double y0 = double(y) * source.height / h,
             y1 = double(y + 1) * source.height / h;
      double sum[3]{}, weight = 0;
      for (uint32_t sy = uint32_t(y0);
           sy < std::min(source.height, uint32_t(std::ceil(y1))); ++sy) {
        double wy = std::cos(std::numbers::pi * std::max(y0, double(sy)) /
                             source.height) -
                    std::cos(std::numbers::pi * std::min(y1, double(sy + 1)) /
                             source.height);
        for (uint32_t sx = uint32_t(x0);
             sx < std::min(source.width, uint32_t(std::ceil(x1))); ++sx) {
          double wt =
              wy * (std::min(x1, double(sx + 1)) - std::max(x0, double(sx)));
          for (int c = 0; c < 3; ++c)
            sum[c] +=
                wt * source.rgba[(size_t(sy) * source.width + sx) * 4 + c];
          weight += wt;
        }
      }
      for (int c = 0; c < 3; ++c)
        result.rgba[(size_t(y) * w + x) * 4 + c] = float(sum[c] / weight);
    }
  return result;
}
V sample(const LinearImage &image, V d) {
  float u = std::atan2(d[2], d[0]) / (2 * pi) + .5f;
  float v = std::acos(std::clamp(d[1], -1.f, 1.f)) / pi;
  float px = u * image.width - .5f, py = v * image.height - .5f;
  int x = int(std::floor(px)), y = int(std::floor(py));
  float fx = px - x, fy = py - y;
  V value{};
  for (int dy = 0; dy < 2; ++dy)
    for (int dx = 0; dx < 2; ++dx) {
      int sx = ((x + dx) % int(image.width) + image.width) % image.width;
      int sy = std::clamp(y + dy, 0, int(image.height) - 1);
      float weight = (dx ? fx : 1 - fx) * (dy ? fy : 1 - fy);
      for (int c = 0; c < 3; ++c)
        value[c] +=
            weight * image.rgba[(size_t(sy) * image.width + sx) * 4 + c];
    }
  return value;
}
V sample(const std::vector<const LinearImage *> &pyramid, V d, float lod) {
  lod = std::clamp(lod, 0.f, float(pyramid.size() - 1));
  auto level = uint32_t(lod);
  auto a = sample(*pyramid[level], d),
       b = sample(*pyramid[std::min(level + 1, uint32_t(pyramid.size() - 1))], d);
  for (int c = 0; c < 3; ++c)
    a[c] += (b[c] - a[c]) * (lod - level);
  return a;
}
template <class Function>
void rows(uint32_t count, uint32_t workers, Function f) {
  workers = std::min(count, workers ? std::min(workers, 32u)
                                    : std::clamp(detail::hostConcurrency(), 1u, 8u));
  detail::forEachIndex(count, workers, [&](size_t y) { f(uint32_t(y)); });
}
void validateEnvironmentImage(const LinearImage &source) {
  if (!source.width || !source.height || source.width > 16384 ||
      source.height > 16384 ||
      uint64_t(source.width) * source.height * 4 != source.rgba.size())
    throw std::invalid_argument("Invalid environment dimensions/storage");
  for (size_t i = 0; i < source.rgba.size(); ++i)
    if (i % 4 != 3 && (!std::isfinite(source.rgba[i]) || source.rgba[i] < 0))
      throw std::invalid_argument(
          "Environment radiance must be finite and nonnegative");
}
} // namespace
LinearImage resizeEnvironment(const LinearImage &source, uint32_t width, uint32_t height) {
  validateEnvironmentImage(source);
  if (!width || !height || width > source.width || height > source.height)
    throw std::invalid_argument("Invalid environment reduction extent");
  return resizeArea(source, width, height);
}
EnvironmentIrradiance
prepareEnvironmentIrradiance(const LinearImage &source,
                             const EnvironmentIrradianceOptions &options) {
  validateEnvironmentImage(source);
  if (options.width < 8 || options.width > 256 || options.width % 2 ||
      options.integrationWidth < 32 || options.integrationWidth > 1024 ||
      options.integrationWidth % 2)
    throw std::invalid_argument("Invalid irradiance convolution options");
  // Uniform domes have a closed-form response. Avoid a spherical convolution
  // for the common untextured-light and fallback cases (alpha is ignored).
  bool uniform = true;
  for (size_t i = 4; i < source.rgba.size() && uniform; i += 4)
    for (unsigned c = 0; c < 3; ++c)
      uniform = uniform && source.rgba[i + c] == source.rgba[c];
  if (uniform) {
    EnvironmentIrradiance result{blank(options.width, options.width / 2 + 1),
                                 blank(options.width, options.width / 2 + 1)};
    for (size_t i = 0; i < result.diffuse.rgba.size(); i += 4)
      for (unsigned c = 0; c < 3; ++c) {
        result.diffuse.rgba[i + c] = source.rgba[c];
        result.coatTransmission.rgba[i + c] = 32.f / 35;
      }
    return result;
  }
  const uint32_t width = options.integrationWidth, height = width / 2;
  LinearImage reduced;
  const LinearImage *input = &source;
  if (source.width > width || source.height > height) {
    reduced = resizeArea(source, std::min(source.width, width),
                         std::min(source.height, height));
    input = &reduced;
  }
  struct Sample {
    V direction, radiance;
    double solidAngle;
  };
  std::vector<Sample> samples;
  samples.reserve(size_t(width) * height);
  for (uint32_t y = 0; y < height; ++y) {
    const double solidAngle = 2 * std::numbers::pi / width *
                              (std::cos(std::numbers::pi * y / height) -
                               std::cos(std::numbers::pi * (y + 1) / height));
    for (uint32_t x = 0; x < width; ++x) {
      const auto d = direction((x + .5f) / width, (y + .5f) / height);
      samples.push_back({d, sample(*input, d), solidAngle});
    }
  }
  const auto sh = prepareEnvironmentDiffuse(source);
  std::array<double, 3> mean{};
  for (unsigned c = 0; c < 3; ++c)
    mean[c] = .282094791773878143 * sh[0][c];
  // Area reduction treats source pixels as cells, whereas the source SH
  // projection integrates bilinear radiance. Reconcile each channel's energy
  // before combining the reduced even field with exact low-order moments.
  std::array<double, 3> sampledMean{};
  for (const auto &s : samples)
    for (unsigned c = 0; c < 3; ++c)
      sampledMean[c] += s.solidAngle * s.radiance[c] / (4 * std::numbers::pi);
  for (auto &s : samples)
    for (unsigned c = 0; c < 3; ++c) {
      if (sampledMean[c] > 0)
        s.radiance[c] = float(s.radiance[c] * (mean[c] / sampledMean[c]));
      if (!std::isfinite(s.radiance[c]))
        throw std::invalid_argument(
            "Irradiance quadrature exceeds float range");
    }
  // Only the linear odd radiance band contributes to Lambert irradiance.
  // Integrate the residual even field and retain the accurately projected
  // constant/linear terms. This also prevents a coarse angular grid from
  // inventing or erasing light at the dark normal of a bright hemisphere.
  const uint32_t mapHeight = options.width / 2 + 1;
  EnvironmentIrradiance result{blank(options.width, mapHeight),
                               blank(options.width, mapHeight)};
  // A latitude pair's kernel depends only on longitude difference. Circular
  // convolution evaluates the same nonnegative quadrature without repeating
  // all source longitudes for each output longitude. Pack the diffuse and
  // transmitted kernels into one complex transform; source RGB stays separate.
  if (std::has_single_bit(width) && width % options.width == 0) {
    using C = std::complex<double>;
    const detail::LongitudeFft plan(width);
    std::array<std::vector<C>, 3> spectra;
    for (auto &channel : spectra)
      channel.resize(size_t(width) * height);
    rows(height, options.workers, [&](uint32_t y) {
      for (unsigned c = 0; c < 3; ++c) {
        auto row = std::span(spectra[c]).subspan(size_t(y) * width, width);
        for (uint32_t x = 0; x < width; ++x)
          row[x] = samples[size_t(y) * width + x].radiance[c];
        plan.transform(row);
      }
    });
    // Source samples are at j+.5 and output samples at integer longitudes.
    // Reverse the lag for circular convolution, retaining that half-texel phase.
    std::vector<double> longitudeCos(width);
    for (uint32_t x = 0; x < width; ++x)
      longitudeCos[x] =
          std::cos(2 * std::numbers::pi * (.5 - double(x)) / width);
    rows(mapHeight, options.workers, [&](uint32_t y) {
      const double theta = std::numbers::pi * y / (mapHeight - 1),
                   ny = std::cos(theta), ns = std::sin(theta);
      std::array<std::vector<C>, 3> output;
      for (auto &channel : output)
        channel.resize(width);
      std::vector<C> kernel(width);
      double total = 0, coatedTotal = 0;
      for (uint32_t sy = 0; sy < height; ++sy) {
        const double latitude = std::numbers::pi * (sy + .5) / height;
        const double a = ny * std::cos(latitude), b = ns * std::sin(latitude);
        const double weight = samples[size_t(sy) * width].solidAngle;
        for (uint32_t x = 0; x < width; ++x) {
          const double t = std::clamp(a + b * longitudeCos[x], 0., 1.),
                       u = 1 - t;
          kernel[x] = {t, t * .96 * (1 - u * u * u * u * u)};
        }
        plan.transform(kernel);
        total += weight * kernel[0].real();
        coatedTotal += weight * kernel[0].imag();
        for (uint32_t f = 0; f < width; ++f) {
          // Separate the two real kernel spectra from one complex FFT.
          const auto other = std::conj(kernel[(width - f) % width]);
          const auto diffuse = (kernel[f] + other) * .5;
          const auto transmitted = (kernel[f] - other) * C(0, -.5);
          for (unsigned c = 0; c < 3; ++c) {
            const auto value = spectra[c][size_t(sy) * width + f];
            // Antipodal longitude shifts contribute (-1)^f. Pair the opposite
            // latitude and remove only the constant (DC) component.
            auto residual =
                .5 *
                (value + (f % 2 ? -1. : 1.) *
                             spectra[c][size_t(height - 1 - sy) * width + f]);
            if (f == 0)
              residual -= mean[c] * width;
            output[c][f] +=
                weight * (diffuse * residual + C(0, 1) * transmitted * value);
          }
        }
      }
      for (auto &channel : output)
        plan.transform(channel, true);
      for (uint32_t x = 0; x < options.width; ++x) {
        const auto n =
            direction(float(x) / options.width, float(y) / (mapHeight - 1));
        for (unsigned c = 0; c < 3; ++c) {
          const size_t at = (size_t(y) * options.width + x) * 4 + c;
          const auto value = output[c][size_t(x) * width / options.width];
          const double linear = .488602511902919921 * (n[1] * double(sh[1][c]) +
                                                       n[2] * double(sh[2][c]) +
                                                       n[0] * double(sh[3][c]));
          const double diffuse =
              std::max(0., mean[c] + linear + value.real() / total);
          result.diffuse.rgba[at] = float(diffuse);
          result.coatTransmission.rgba[at] =
              float(diffuse > 0 ? std::clamp(value.imag() / coatedTotal *
                                                 (32. / 35) / diffuse,
                                             0., .96)
                                : 0.);
          if (!std::isfinite(result.diffuse.rgba[at]) ||
              !std::isfinite(result.coatTransmission.rgba[at]))
            throw std::invalid_argument(
                "Prepared irradiance exceeds float range");
        }
      }
    });
    return result;
  }
  std::vector<V> even(samples.size());
  for (uint32_t y = 0; y < height; ++y)
    for (uint32_t x = 0; x < width; ++x) {
      const size_t at = size_t(y) * width + x;
      const size_t opposite =
          size_t(height - 1 - y) * width + (x + width / 2) % width;
      for (unsigned c = 0; c < 3; ++c)
        even[at][c] = float(.5 * (double(samples[at].radiance[c]) +
                                  samples[opposite].radiance[c]));
    }
  rows(mapHeight, options.workers, [&](uint32_t y) {
    for (uint32_t x = 0; x < options.width; ++x) {
      const auto n =
          direction(float(x) / options.width, float(y) / (mapHeight - 1));
      double sum[3]{}, coated[3]{}, total = 0, coatedTotal = 0;
      for (size_t i = 0; i < samples.size(); ++i) {
        const auto &sample = samples[i];
        const double cosine =
            std::clamp(double(dot(n, sample.direction)), 0., 1.);
        if (cosine == 0)
          continue;
        const double weight = cosine * sample.solidAngle, t = 1 - cosine,
                     transmission = .96 * (1 - t * t * t * t * t),
                     coatedWeight = weight * transmission;
        total += weight;
        coatedTotal += coatedWeight;
        for (unsigned c = 0; c < 3; ++c) {
          sum[c] += weight * (even[i][c] - mean[c]);
          coated[c] += coatedWeight * sample.radiance[c];
        }
      }
      for (unsigned c = 0; c < 3; ++c) {
        const size_t at = (size_t(y) * options.width + x) * 4 + c;
        const double linear = .488602511902919921 * (n[1] * double(sh[1][c]) +
                                                     n[2] * double(sh[2][c]) +
                                                     n[0] * double(sh[3][c]));
        const double diffuse = std::max(0., mean[c] + linear + sum[c] / total);
        result.diffuse.rgba[at] = float(diffuse);
        // Interpolate incoming transmission separately from irradiance. A
        // transmitted-radiance map would spread light into dark HDR normals;
        // this bounded factor preserves the corrected diffuse map's darkness.
        result.coatTransmission.rgba[at] = float(
            diffuse > 0
                ? std::clamp(coated[c] / coatedTotal * (32. / 35) / diffuse, 0.,
                             .96)
                : 0.);
        if (!std::isfinite(result.diffuse.rgba[at]) ||
            !std::isfinite(result.coatTransmission.rgba[at]))
          throw std::invalid_argument(
              "Prepared irradiance exceeds float range");
      }
    }
  });
  return result;
}
std::array<float, 9> environmentBasis(const std::array<float, 3> &n) {
  float x = n[0], y = n[1], z = n[2];
  return {.282094792f,
          .488602512f * y,
          .488602512f * z,
          .488602512f * x,
          1.092548431f * x * y,
          1.092548431f * y * z,
          .315391565f * (3 * z * z - 1),
          1.092548431f * x * z,
          .546274215f * (x * x - y * y)};
}
EnvironmentSH prepareEnvironmentDiffuse(const LinearImage &source) {
  validateEnvironmentImage(source);
  EnvironmentSH result{};
  double sh[9][3]{};
  // Integrate the same periodic-U, clamped-V bilinear radiance field used by
  // texture sampling. Point samples times pixel area leak even constant light
  // into higher SH bands, especially for small maps. Separability moves all
  // trigonometry out of the pixel loop.
  // A periodic linear texel basis has Fourier response sinc(m * step / 2)^2.
  const double longitudeStep = 2 * std::numbers::pi / source.width;
  const auto sincSquared = [](double x) {
    const double s = std::sin(x) / x;
    return s * s;
  };
  const double first = sincSquared(longitudeStep / 2),
               second = sincSquared(longitudeStep);
  std::vector<std::array<double, 5>> longitude(source.width);
  for (uint32_t x = 0; x < source.width; ++x) {
    const double phi = longitudeStep * (x + .5) - std::numbers::pi;
    longitude[x] = {longitudeStep, longitudeStep * first * std::cos(phi),
                    longitudeStep * first * std::sin(phi),
                    longitudeStep * second * std::cos(2 * phi),
                    longitudeStep * second * std::sin(2 * phi)};
  }
  // Integrals of the latitude interpolation basis times sin(theta),
  // sin(theta)cos(theta), sin^2(theta), sin^2(theta)cos(theta),
  // sin(theta)cos^2(theta), and sin^3(theta). Eight-point Gauss quadrature
  // on each interpolation segment resolves these smooth degree-three trig
  // functions beyond float coefficient precision. Pole segments use
  // constant extrapolation, matching clamp-to-edge texture addressing.
  constexpr std::array<double, 4> nodes{
      .183434642495649805, .525532409916328986, .796666477413626740,
      .960289856497536232};
  constexpr std::array<double, 4> weights{
      .362683783378361983, .313706645877887287, .222381034453374471,
      .101228536290376259};
  std::vector<std::array<double, 6>> latitude(source.height);
  const double latitudeStep = std::numbers::pi / source.height;
  for (uint32_t segment = 0; segment <= source.height; ++segment) {
    const double lo = segment ? (segment - .5) * latitudeStep : 0,
                 hi = segment < source.height ? (segment + .5) * latitudeStep
                                              : std::numbers::pi;
    const uint32_t a = segment ? segment - 1 : 0,
                   b = std::min(segment, source.height - 1);
    const double half = (hi - lo) / 2, middle = (lo + hi) / 2;
    for (unsigned i = 0; i < nodes.size(); ++i)
      for (double sign : {-1., 1.}) {
        const double theta = middle + sign * half * nodes[i],
                     s = std::sin(theta), c = std::cos(theta),
                     t = a == b ? 0 : (theta - lo) / (hi - lo),
                     weight = half * weights[i];
        const std::array<double, 6> values{s,         s * c,     s * s,
                                           s * s * c, s * c * c, s * s * s};
        for (unsigned k = 0; k < values.size(); ++k) {
          latitude[a][k] += weight * (1 - t) * values[k];
          latitude[b][k] += weight * t * values[k];
        }
      }
  }
  for (uint32_t y = 0; y < source.height; ++y) {
    double row[5][3]{};
    for (uint32_t x = 0; x < source.width; ++x) {
      for (int k = 0; k < 5; ++k)
        for (int c = 0; c < 3; ++c)
          row[k][c] += longitude[x][k] *
                       source.rgba[(size_t(y) * source.width + x) * 4 + c];
    }
    const auto &v = latitude[y];
    for (int c = 0; c < 3; ++c) {
      sh[0][c] += .282094791773878143 * v[0] * row[0][c];
      sh[1][c] += .488602511902919921 * v[1] * row[0][c];
      sh[2][c] += .488602511902919921 * v[2] * row[2][c];
      sh[3][c] += .488602511902919921 * v[2] * row[1][c];
      sh[4][c] += 1.09254843059207907 * v[3] * row[1][c];
      sh[5][c] += 1.09254843059207907 * v[3] * row[2][c];
      sh[6][c] += .315391565252520006 *
                  (1.5 * v[5] * (row[0][c] - row[3][c]) - v[0] * row[0][c]);
      sh[7][c] += .546274215296039535 * v[5] * row[4][c];
      sh[8][c] += .546274215296039535 *
                  (.5 * v[5] * (row[0][c] + row[3][c]) - v[4] * row[0][c]);
    }
  }
  for (int k = 0; k < 9; ++k)
    for (int c = 0; c < 3; ++c) {
      result[k][c] = float(sh[k][c] * (k == 0 ? 1.0 : k < 4 ? 2.0 / 3 : .25));
      if (!std::isfinite(result[k][c]))
        throw std::invalid_argument(
            "Diffuse environment coefficients exceed float range");
    }
  return result;
}
Environment prepareEnvironment(const LinearImage &source,
                               const EnvironmentOptions &options) {
  if (options.width < 16 || options.width > 2048 ||
      (options.width & (options.width - 1)) || options.samples < 16 ||
      options.samples > 4096)
    throw std::invalid_argument("Invalid environment filtering options");
  Environment result;
  result.diffuseSH = prepareEnvironmentDiffuse(source);
  // Level 0 is the source itself, which an 8K dome would otherwise copy.
  std::deque<LinearImage> reduced;
  std::vector<const LinearImage *> pyramid{&source};
  while (pyramid.back()->width > 1 || pyramid.back()->height > 1) {
    const auto &previous = *pyramid.back();
    reduced.push_back(
        resizeArea(previous, std::max(1u, previous.width / 2), std::max(1u, previous.height / 2)));
    pyramid.push_back(&reduced.back());
  }
  result.specular.push_back(
      resizeArea(source, options.width, options.width / 2));
  uint32_t levels = 1;
  for (auto w = options.width; w > 1; w /= 2)
    ++levels;
  result.maxSpecularLod = float(std::min(5u, levels - 1));
  for (uint32_t level = 1; level < levels; ++level) {
    auto &previous = result.specular.back();
    uint32_t w = std::max(1u, previous.width / 2),
             h = std::max(1u, previous.height / 2);
    if (level > uint32_t(result.maxSpecularLod)) {
      result.specular.push_back(resizeArea(previous, w, h));
      continue;
    }
    auto output = blank(w, h);
    float r = level / result.maxSpecularLod;
    std::vector<V> kernel;
    // Invert the cosine-cap CDF. Every sample has equal estimator weight;
    // its directional PDF still selects a source mip to control aliasing.
    const float radius2 = r * r, cutoff = 1 - radius2;
    for (uint32_t i = 0; i < options.samples; ++i) {
      const float z = cutoff + radius2 * std::sqrt((i + .5f) / options.samples);
      const float phi = 2 * pi * radicalInverse(i);
      const float sine = std::sqrt(std::max(0.f, 1 - z * z));
      kernel.push_back({sine * std::cos(phi), sine * std::sin(phi), z});
    }
    rows(h, options.workers, [&](uint32_t y) {
      for (uint32_t x = 0; x < w; ++x) {
        V N = direction((x + .5f) / w, (y + .5f) / h);
        V T = normalized(
              cross(std::abs(N[2]) < .99f ? V{0, 0, 1} : V{1, 0, 0}, N)),
          B = cross(N, T);
        double sum[3]{}, weight = 0;
        for (auto local : kernel) {
          V L{};
          for (int c = 0; c < 3; ++c)
            L[c] = T[c] * local[0] + B[c] * local[1] + N[c] * local[2];
          float pdf = (local[2] - cutoff) / (pi * radius2 * radius2);
          float texelAngle =
              2 * pi * pi *
              std::max(.001f, std::sqrt(std::max(0.f, 1 - L[1] * L[1]))) /
              (float(source.width) * source.height);
          float lod = .5f * std::log2(1 / (options.samples *
                                           std::max(pdf, 1e-12f) * texelAngle));
          auto value = sample(pyramid, L, lod);
          for (int c = 0; c < 3; ++c)
            sum[c] += value[c];
          weight += 1;
        }
        for (int c = 0; c < 3; ++c)
          output.rgba[(size_t(y) * w + x) * 4 + c] = float(sum[c] / weight);
      }
    });
    result.specular.push_back(std::move(output));
  }
  return result;
}
namespace {
template <bool Coating>
LinearImage integrateBrdfLut(uint32_t extent, uint32_t samples) {
  if (extent < 16 || extent > 512 || samples < 64 || samples > 4096)
    throw std::invalid_argument("Invalid BRDF integration options");
  auto output = blank(extent, extent);
  // The unit-disk sequence is common to every view/roughness pair.
  std::vector<std::array<float, 2>> disk(samples);
  for (uint32_t i = 0; i < samples; ++i) {
    float radius = std::sqrt((i + .5f) / samples);
    float phi = 2 * pi * radicalInverse(i);
    disk[i] = {radius * std::cos(phi), radius * std::sin(phi)};
  }
  rows(extent, 0, [&](uint32_t y) {
    float rough = (y + .5f) / extent, a2 = std::pow(rough, 4.f);
    float alpha = rough * rough;
    for (uint32_t x = 0; x < extent; ++x) {
      float nv = (x + .5f) / extent;
      // The private lighting table allocates more view samples near grazing.
      // Public environment texture LUTs retain their linear coordinate layout.
      if constexpr (Coating)
        nv *= nv;
      V view{std::sqrt(1 - nv * nv), 0, nv};
      // Visible-normal sampling (Heitz, JCGT 2018): unlike NDF sampling,
      // the integration weights remain bounded at grazing view angles.
      V stretched = normalized({alpha * view[0], 0, nv});
      float blend = .5f * (1 + stretched[2]);
      float lambdaV = .5f * (std::sqrt(1 + a2 * (1 / (nv * nv) - 1)) - 1);
      double A = 0, B = 0, momentX = 0, momentZ = 0, fresnelX = 0, fresnelZ = 0;
      double coatA = 0, coatB = 0;
      for (uint32_t i = 0; i < samples; ++i) {
        float t1 = disk[i][0], t2 = disk[i][1];
        t2 = (1 - blend) * std::sqrt(std::max(0.f, 1 - t1 * t1)) + blend * t2;
        float z = std::sqrt(std::max(0.f, 1 - t1 * t1 - t2 * t2));
        // Tangent basis for stretched view in the XZ plane: (0,1,0),
        // (-Vz,0,Vx), V. Unstretch the sampled microfacet normal.
        V H = normalized({alpha * (-stretched[2] * t2 + stretched[0] * z),
                          alpha * t1,
                          std::max(0.f, stretched[0] * t2 + stretched[2] * z)});
        float vh = std::clamp(dot(view, H), 0.f, 1.f), nl = 2 * vh * H[2] - nv;
        if (nl <= 0)
          continue;
        float lambdaL = .5f * (std::sqrt(1 + a2 * (1 / (nl * nl) - 1)) - 1);
        float weight = (1 + lambdaV) / (1 + lambdaV + lambdaL);
        float fc = std::pow(1 - vh, 5.f);
        A += (1 - fc) * weight;
        B += fc * weight;
        if constexpr (Coating) {
          const float incoming = .04f + .96f * std::pow(1 - nl, 5.f);
          coatA += (1 - fc) * weight * incoming;
          coatB += fc * weight * incoming;
        } else {
          momentX += weight * (2 * vh * H[0] - view[0]);
          momentZ += weight * nl;
          fresnelX += weight * fc * (2 * vh * H[0] - view[0]);
          fresnelZ += weight * fc * nl;
        }
      }
      auto at = (size_t(y) * extent + x) * 4;
      output.rgba[at] = float(A / samples);
      output.rgba[at + 1] = float(B / samples);
      if constexpr (Coating) {
        output.rgba[at + 2] = float(coatA / samples);
        output.rgba[at + 3] = float(coatB / samples);
      } else {
        auto directionWeight = [&](double mx, double mz) {
          const double reflection = std::max(0., -mx / double(view[0]));
          const double normal = mz - reflection * nv;
          return reflection / (reflection + normal);
        };
        // Tag B so existing RG-only tables retain their original
        // interpretation.
        output.rgba[at + 2] = float(-1 - directionWeight(momentX, momentZ));
        output.rgba[at + 3] = float(directionWeight(
            .04 * momentX + .96 * fresnelX, .04 * momentZ + .96 * fresnelZ));
      }
    }
  });
  return output;
}
} // namespace
LinearImage prepareBrdfLut(uint32_t extent, uint32_t samples) {
  return integrateBrdfLut<false>(extent, samples);
}
namespace detail {
LinearImage prepareLightingBrdfLut() {
  return integrateBrdfLut<true>(128, 4096);
}
} // namespace detail
} // namespace ovr
