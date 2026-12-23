// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "environment.h"
#include "fallback_asset.h"

#include <ovr/detail/host_concurrency.h>
#include <algorithm>
#include <bit>
#include <mutex>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <future>
#include <limits>
#include <numbers>
#include <ovr/detail/irradiance_interpolation.h>
#include <ovr/half.h>
#include <stdexcept>
#include <thread>

namespace ovr::lighting {
// Beside its callers rather than in environment_image.cpp, so checks that supply their own
// loadEnvironmentImage (environment_sources_check) link without the EXR decoder.
LinearImage loadDomeImage(const std::string &path) {
  constexpr uint32_t width = 2048, height = 1024;
  auto image = loadEnvironmentImage(path);
  if (image.width <= width && image.height <= height) return image;
  return resizeEnvironment(image, std::min(image.width, width), std::min(image.height, height));
}
namespace {
constexpr float pi = std::numbers::pi_v<float>;
template <class F> void pixelBlocks(size_t count, F &&function) {
  // Uniform maps are too small to amortize worker startup. Bound parallelism
  // for directional maps so a light edit does not occupy the entire machine.
  const size_t workers = count < 32768 ? 1 : std::clamp(ovr::detail::hostConcurrency(), 1u, 4u);
  ovr::detail::forEachIndex(workers, unsigned(workers), [&](size_t block) {
    function(block, count * block / workers, count * (block + 1) / workers);
  });
}
std::vector<uint8_t> pack(const std::vector<float> &pixels) {
  std::vector<uint8_t> result(pixels.size() * 2);
  for (size_t i = 0; i < pixels.size(); ++i) {
    auto value = half(pixels[i]);
    std::memcpy(result.data() + 2 * i, &value, 2);
  }
  return result;
}
// Keep each lobe's HDR signal in range independently. A bright diffuse-only
// dome must not quantize an unrelated dim specular dome down to half-float
// zero.
float normalizeRadiance(LinearImage &image) {
  float maximum = 1;
  for (size_t i = 0; i < image.rgba.size(); ++i)
    if (i % 4 != 3)
      maximum = std::max(maximum, image.rgba[i]);
  const float scale = std::max(1.f, maximum / 60000.f);
  for (size_t i = 0; i < image.rgba.size(); ++i)
    if (i % 4 != 3)
      image.rgba[i] /= scale;
  return scale;
}
std::shared_ptr<const PackedIrradiance>
packIrradiance(const EnvironmentIrradiance &image) {
  auto result = std::make_shared<PackedIrradiance>();
  result->width = image.diffuse.width;
  result->height = image.diffuse.height;
  result->diffuse = pack(image.diffuse.rgba);
  result->coatTransmission = pack(image.coatTransmission.rgba);
  return result;
}
// Pack the final values directly, without materializing two float RGBA images.
// Double accumulation and the final float rounding match the preparation path.
void packIrradiancePixel(PackedIrradiance &output, size_t pixel,
                         const std::array<double, 6> &value, float scale) {
  for (unsigned c = 0; c < 4; ++c) {
    const float diffuse = c == 3 ? 1.f : float(value[c] / scale);
    const float transmission =
        c == 3 ? 1.f
               : value[c] > 0
                     ? float(std::clamp(value[c + 3] / value[c], 0., .96))
                     : 0.f;
    const auto d = half(diffuse), t = half(transmission);
    std::memcpy(output.diffuse.data() + (pixel * 4 + c) * 2, &d, 2);
    std::memcpy(output.coatTransmission.data() + (pixel * 4 + c) * 2, &t, 2);
  }
}
bool uniformRadiance(const LinearImage &image);
std::shared_ptr<const PackedEnvironment> prepare(LinearImage image,
                                                 bool withDiffuse = true,
                                                 uint32_t integrationWidth = 1024) {
  auto result = std::make_shared<PackedEnvironment>();
  result->scale = normalizeRadiance(image);
  if (withDiffuse)
    result->irradiance = packIrradiance(prepareEnvironmentIrradiance(
        image, {uniformRadiance(image) ? 64u : 256u, integrationWidth, 0}));
  if (uniformRadiance(image)) {
    // A constant field is invariant under every specular convolution. Keep
    // its exact source value and existing diffuse moments, avoiding filtering
    // and letting the renderer recognize the constant-source fast path.
    result->sh = prepareEnvironmentDiffuse(image);
    result->width = result->height = 1;
    result->base = pack(std::vector<float>(image.rgba.begin(), image.rgba.begin() + 4));
    return result;
  }
  auto filtered = prepareEnvironment(image);
  result->width = filtered.specular[0].width;
  result->height = filtered.specular[0].height;
  result->base = pack(filtered.specular[0].rgba);
  for (size_t i = 1; i < filtered.specular.size(); ++i) {
    auto level = pack(filtered.specular[i].rgba);
    result->mips.insert(result->mips.end(), level.begin(), level.end());
  }
  result->sh = filtered.diffuseSH;
  result->maxLod = filtered.maxSpecularLod;
  return result;
}
const PackedEnvironment &lut() {
  static const auto value = [] {
    const auto started = std::chrono::steady_clock::now();
    // Embedded data, else the file beside the module, else generate it.
    auto result = loadBrdfLutAsset(embeddedBrdfLutAsset());
    if (!result)
      result = loadBrdfLutAsset(
          brdfLutAssetPath(reinterpret_cast<const void *>(&lut)));
    const bool loaded = bool(result);
    if (!result) result = generateBrdfLut();
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr, "OVR brdf-lut source=%s elapsed=%.3f ms\n",
          loaded ? "asset" : "generated",
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - started)
              .count());
    return result;
  }();
  return *value;
}
LinearImage constant() { return {16, 8, std::vector<float>(16 * 8 * 4, 1)}; }
std::shared_ptr<const PackedEnvironment> fallback() {
  static auto value = [] {
    const auto started = std::chrono::steady_clock::now();
    // Embedded data, else the file beside the module, else generate it.
    auto result = loadFallbackAsset(embeddedFallbackAsset());
    if (!result)
      result = loadFallbackAsset(
          fallbackAssetPath(reinterpret_cast<const void *>(&fallback)));
    const bool loaded = bool(result);
    if (!result) result = generateDefaultEnvironment();
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr, "OVR fallback-environment source=%s elapsed=%.3f ms\n",
          loaded ? "asset" : "generated",
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - started)
              .count());
    return result;
  }();
  return value;
}
std::array<float, 3> sampleUv(const LinearImage &image, float u, float v) {
  float px = u * image.width - .5f, py = v * image.height - .5f;
  int x = int(std::floor(px)), y = int(std::floor(py));
  float fx = px - x, fy = py - y;
  std::array<float, 3> result{};
  for (int dy = 0; dy < 2; ++dy)
    for (int dx = 0; dx < 2; ++dx) {
      int sx = ((x + dx) % int(image.width) + int(image.width)) %
               int(image.width),
          sy = std::clamp(y + dy, 0, int(image.height) - 1);
      float weight = (dx ? fx : 1 - fx) * (dy ? fy : 1 - fy);
      for (int c = 0; c < 3; ++c)
        result[c] +=
            weight * image.rgba[(size_t(sy) * image.width + sx) * 4 + c];
    }
  return result;
}
std::array<float, 3> sample(const LinearImage &image, std::array<float, 3> d) {
  return sampleUv(image, std::atan2(d[2], d[0]) / (2 * pi) + .5f,
                  std::acos(std::clamp(d[1], -1.f, 1.f)) / pi);
}
std::array<float, 3> sampleIrradiance(const LinearImage &image,
                                      std::array<float, 3> d,
                                      const EnvironmentSH *sh = nullptr) {
  const float x = (std::atan2(d[2], d[0]) / (2 * pi) + .5f) * image.width,
              y = std::acos(std::clamp(d[1], -1.f, 1.f)) / pi *
                  (image.height - 1);
  auto value =
      sampleUv(image, (x + .5f) / image.width, (y + .5f) / image.height);
  if (sh) {
    const float fx = x - std::floor(x), fy = y - std::floor(y);
    const float ac = detail::irradianceCircleCosine(fx, 2 * pi / image.width),
                as = detail::irradianceCircleSine(fx, 2 * pi / image.width),
                tc =
                    detail::irradianceCircleCosine(fy, pi / (image.height - 1)),
                ts = detail::irradianceCircleSine(fy, pi / (image.height - 1)),
                sine = std::sqrt(std::max(d[0] * d[0] + d[2] * d[2], 1e-20f));
    const std::array<float, 3> latitude{tc * d[0] + ts * d[1] * d[0] / sine,
                                        tc * d[1] - ts * sine,
                                        tc * d[2] + ts * d[1] * d[2] / sine};
    const std::array<float, 3> delta{
        d[0] - (ac * latitude[0] - as * latitude[2]), d[1] - latitude[1],
        d[2] - (as * latitude[0] + ac * latitude[2])};
    for (unsigned c = 0; c < 3; ++c)
      value[c] =
          std::max(0.f, value[c] + .488602512f * (delta[1] * (*sh)[1][c] +
                                                  delta[2] * (*sh)[2][c] +
                                                  delta[0] * (*sh)[3][c]));
  }
  return value;
}
bool uniformRadiance(const LinearImage &image) {
  if (image.rgba.size() < 4)
    return false;
  for (size_t i = 4; i < image.rgba.size(); ++i)
    if (i % 4 != 3 && image.rgba[i] != image.rgba[i % 4])
      return false;
  return true;
}
// Rotate convolved SH directly. Reprojecting a rotated source image changes
// its low-order moments through resampling, which breaks the map's linear-band
// interpolation correction, especially at the dark normal of an HDR source.
std::array<std::array<double, 3>, 9> rotateDiffuse(const EnvironmentSH &local,
                                                   const Dome &dome) {
  std::array<std::array<double, 3>, 9> result{};
  constexpr double a = .315391565252520006, b = .546274215296039535;
  for (unsigned c = 0; c < 3; ++c) {
    result[0][c] = local[0][c];
    const double vector[3]{local[3][c], local[1][c], local[2][c]};
    constexpr unsigned band[3]{3, 1, 2};
    for (unsigned axis = 0; axis < 3; ++axis)
      for (unsigned k = 0; k < 3; ++k)
        result[band[axis]][c] += dome.rotation[k][axis] * vector[k];
    const double q[3][3]{
        {-a * local[6][c] + b * local[8][c], b * local[4][c], b * local[7][c]},
        {b * local[4][c], -a * local[6][c] - b * local[8][c], b * local[5][c]},
        {b * local[7][c], b * local[5][c], 2 * a * local[6][c]}};
    double world[3][3]{};
    for (unsigned row = 0; row < 3; ++row)
      for (unsigned col = 0; col < 3; ++col)
        for (unsigned i = 0; i < 3; ++i)
          for (unsigned j = 0; j < 3; ++j)
            world[row][col] +=
                dome.rotation[i][row] * q[i][j] * dome.rotation[j][col];
    result[4][c] = world[0][1] / b;
    result[5][c] = world[1][2] / b;
    result[6][c] = world[2][2] / (2 * a);
    result[7][c] = world[0][2] / b;
    result[8][c] = (world[0][0] - world[1][1]) / (2 * b);
    for (unsigned k = 0; k < 9; ++k)
      result[k][c] *= dome.tint[c];
  }
  return result;
}
void appendKey(std::string &key, const std::string &value) {
  key += std::to_string(value.size()) + ":" + value;
}
} // namespace
std::shared_ptr<const PackedEnvironment> generateDefaultEnvironment() {
  auto image = constant();
  // Neutral studio environment: broad upper illumination and a darker floor.
  for (uint32_t y = 0; y < image.height; ++y)
    for (uint32_t x = 0; x < image.width; ++x)
      for (int c = 0; c < 3; ++c)
        image.rgba[(y * image.width + x) * 4 + c] =
            .12f +
            .28f * std::max(0.f, std::cos(pi * (y + .5f) / image.height));
  // The built-in 16x8 studio gradient has no high-frequency radiance to
  // resolve on the 1024-wide grid used for arbitrary authored HDR domes.
  return prepare(std::move(image), true, 256);
}
std::shared_ptr<const PackedEnvironment> generateBrdfLut() {
  auto result = std::make_shared<PackedEnvironment>();
  auto image = prepareBrdfLut();
  result->width = image.width;
  result->height = image.height;
  result->base = pack(image.rgba);
  return result;
}
void EnvironmentResources::prepare(const std::vector<Dome> &domes,
                                   bool checkAssets, int upAxis,
                                   bool incomingRadiance) {
  if (domes.empty()) {
    uniformDiffuse_ = false;
    prepared_ = fallback();
    irradiance_ = prepared_->irradiance;
    diffuseRadiance_.reset();
    diffuseSH_ = prepared_->sh;
    diffuseScale_ = prepared_->scale;
    dome_ = Dome{};
    dome_.rotation = {{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}}};
    if (upAxis == 2)
      dome_.rotation = {{{1, 0, 0, 0}, {0, 0, 1, 0}, {0, -1, 0, 0}}};
    key_.clear();
    diffuseKey_.clear();
    diffuseContributions_.clear();
    diffuseMaps_.clear();
    identities_.clear();
    return;
  }
  std::string key = incomingRadiance ? "incoming:" : "filtered:";
  const bool uniformDiffuse=std::all_of(domes.begin(),domes.end(),
      [](const Dome &dome){return dome.texture.empty();});
  std::unordered_map<std::string, std::string> identities;
  for (const auto &dome : domes) {
    if (!std::isfinite(dome.diffuse) || dome.diffuse < 0 ||
        !std::isfinite(dome.specular) || dome.specular < 0)
      throw std::runtime_error("Invalid dome lobe weight: " + dome.path);
    for (float c : dome.tint)
      if (!std::isfinite(c) || c < 0)
        throw std::runtime_error("Invalid dome radiance: " + dome.path);
    appendKey(key, dome.texture);
    std::string identity;
    auto previous = identities_.find(dome.texture);
    auto current = identities.find(dome.texture);
    if (current != identities.end())
      identity = current->second;
    else if (!checkAssets && previous != identities_.end())
      identity = previous->second;
    else if (!dome.texture.empty()) {
      auto file = dome.texture.substr(0, dome.texture.find('['));
      std::error_code error;
      auto stamp = std::filesystem::last_write_time(file, error);
      if (!error)
        identity = std::to_string(static_cast<long long>(stamp.time_since_epoch().count())) + ":" +
                   std::to_string(std::filesystem::file_size(file));
      else
        identity = "remote:" + std::to_string(++remoteRevision_);
    }
    identities[dome.texture] = identity;
    appendKey(key, identity);
    if (domes.size() > 1) {
      appendKey(key, std::to_string(std::bit_cast<uint32_t>(dome.specular)));
      for (float c : dome.tint)
        appendKey(key, std::to_string(std::bit_cast<uint32_t>(c)));
      for (auto row : dome.rotation)
        for (float c : row)
          appendKey(key, std::to_string(std::bit_cast<uint32_t>(c)));
    }
  }
  std::string diffuseKey = key;
  if (domes.size() > 1)
    for (const auto &dome : domes)
      appendKey(diffuseKey,
                std::to_string(std::bit_cast<uint32_t>(dome.diffuse)));
  Dome combined = domes.front();
  if (domes.size() > 1) {
    combined.tint = {1, 1, 1};
    combined.diffuse = combined.specular = 1;
    combined.rotation = {{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}}};
  }
  const bool prepareSpecular = key != key_ || !prepared_;
  const bool prepareDiffuse = diffuseKey != diffuseKey_ || !prepared_;
  if (prepareSpecular || prepareDiffuse) {
    auto prepared = prepared_;
    auto contributions = diffuseContributions_;
    auto maps = diffuseMaps_;
    if (prepareSpecular) {
      std::vector<LinearImage> images;
      for (const auto &dome : domes)
        images.push_back(dome.texture.empty() ? constant() : loadDomeImage(dome.texture));
      LinearImage image;
      contributions.clear();
      maps.clear();
      if (domes.size() == 1) {
        image = std::move(images[0]);
      } else {
        std::vector<std::shared_ptr<DiffuseMap>> freshMaps;
        // Bake each dome's positive convolution once. Rotate only these small
        // maps for composition; diffuse-weight edits reuse them below.
        struct DiffuseSource {
          EnvironmentIrradiance maps;
          EnvironmentSH sh;
        };
        std::unordered_map<std::string, DiffuseSource> sources;
        // Constant fields have no angular extrema to resolve. Preserve their
        // compact representation through composition and subsequent weight
        // edits.
        const uint32_t composedWidth =
            std::all_of(images.begin(), images.end(), uniformRadiance) ? 64
                                                                       : 512;
        for (size_t i = 0; i < domes.size(); ++i) {
          auto found = sources.find(domes[i].texture);
          if (found == sources.end())
            found = sources
                        .emplace(
                            domes[i].texture,
                            DiffuseSource{prepareEnvironmentIrradiance(
                                              images[i], {256, 1024, 0}),
                                          prepareEnvironmentDiffuse(images[i])})
                        .first;
          const auto &local = found->second.maps;
          const auto &localSH = found->second.sh;
          contributions.push_back(rotateDiffuse(localSH, domes[i]));
          // Rotation moves a transmission minimum between texels. Resolve it
          // on a finer shared grid so composition does not blur dark HDR
          // normals.
          const uint32_t w = composedWidth, h = w / 2 + 1;
          auto world = std::make_shared<DiffuseMap>(DiffuseMap{
              EnvironmentIrradiance{
                  {w, h, std::vector<float>(size_t(w) * h * 4, 1)},
                  {w, h, std::vector<float>(size_t(w) * h * 4, 1)}}});
          const uint32_t rawWidth = composedWidth == 64 ? 1 : 1024,
                         rawHeight = rawWidth == 1 ? 1 : rawWidth / 2;
          if (incomingRadiance) world->radiance = {
              rawWidth, rawHeight,
              std::vector<float>(size_t(rawWidth) * rawHeight * 4, 1)};
          for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) {
              const float theta = pi * y / (h - 1),
                          phi = 2 * pi * (float(x) / w - .5f);
              const std::array<float, 3> normal{
                  std::sin(theta) * std::cos(phi), std::cos(theta),
                  std::sin(theta) * std::sin(phi)};
              std::array<float, 3> direction{};
              for (unsigned r = 0; r < 3; ++r)
                for (unsigned c = 0; c < 3; ++c)
                  direction[r] += domes[i].rotation[r][c] * normal[c];
              auto diffuse =
                       sampleIrradiance(local.diffuse, direction, &localSH),
                   coat = sampleIrradiance(local.coatTransmission, direction);
              for (unsigned c = 0; c < 3; ++c) {
                const size_t at = (size_t(y) * w + x) * 4 + c;
                world->image.diffuse.rgba[at] = diffuse[c] * domes[i].tint[c];
                world->image.coatTransmission.rgba[at] =
                    std::clamp(coat[c], 0.f, .96f);
                if (!std::isfinite(world->image.diffuse.rgba[at]) ||
                    !std::isfinite(world->image.coatTransmission.rgba[at]))
                  throw std::runtime_error(
                      "Composed diffuse radiance exceeds float range");
                world->maximum = std::max(
                    world->maximum, double(world->image.diffuse.rgba[at]));
              }
            }
          maps.push_back(world);
          freshMaps.push_back(std::move(world));
        }
        // Specular filtering still consumes combined world-space radiance.
        // Diffuse maps and their exact rotated moments remain independent.
        constexpr uint32_t width = 1024, height = 512;
        image = {width, height, std::vector<float>(width * height * 4, 1)};
        for (uint32_t y = 0; y < height; ++y) {
          for (uint32_t x = 0; x < width; ++x) {
            float theta = pi * (y + .5f) / height;
            float phi = 2 * pi * ((x + .5f) / width - .5f);
            std::array<float, 3> world{std::sin(theta) * std::cos(phi),
                                       std::cos(theta),
                                       std::sin(theta) * std::sin(phi)},
                sum{};
            for (size_t i = 0; i < domes.size(); ++i) {
              std::array<float, 3> direction{};
              for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                  direction[r] += domes[i].rotation[r][c] * world[c];
              auto color = sample(images[i], direction);
              for (int c = 0; c < 3; ++c) {
                const float radiance = color[c] * domes[i].tint[c];
                if (!std::isfinite(radiance) || radiance < 0)
                  throw std::runtime_error("Invalid composed dome radiance: " +
                                           domes[i].path);
                auto &incoming = freshMaps[i]->radiance;
                if (x < incoming.width && y < incoming.height) {
                  incoming.rgba[(size_t(y) * incoming.width + x) * 4 + c] =
                      radiance;
                  freshMaps[i]->radianceMaximum =
                      std::max(freshMaps[i]->radianceMaximum, double(radiance));
                }
                sum[c] += radiance * domes[i].specular;
              }
            }
            for (int c = 0; c < 3; ++c)
              image.rgba[(size_t(y) * width + x) * 4 + c] = sum[c];
          }
        }
      }
      prepared = lighting::prepare(std::move(image), domes.size() == 1);
    }
    auto diffuseSH = prepared->sh;
    auto irradiance = prepared->irradiance;
    std::shared_ptr<const PackedRadiance> diffuseRadiance;
    float diffuseScale = prepared->scale;
    // Always compose diffuse from the same cached sources. Crossing equal
    // diffuse/specular weights must not switch to a differently sampled field.
    if (domes.size() > 1) {
      DiffuseContribution sum{};
      double maximum = 1;
      for (int k = 0; k < 9; ++k)
        for (int c = 0; c < 3; ++c) {
          for (size_t i = 0; i < domes.size(); ++i)
            sum[k][c] += contributions.at(i)[k][c] * domes[i].diffuse;
          maximum = std::max(maximum, std::abs(sum[k][c]));
        }
      const auto width = maps.at(0)->image.diffuse.width,
                 height = maps.at(0)->image.diffuse.height;
      const size_t count = size_t(width) * height;
      struct Source {
        const float *diffuse, *transmission;
        double weight;
      };
      std::vector<Source> sources;
      double bound = 0;
      for (size_t i = 0; i < domes.size(); ++i) {
        sources.push_back({maps[i]->image.diffuse.rgba.data(),
                           maps[i]->image.coatTransmission.rgba.data(),
                           domes[i].diffuse});
        bound += maps[i]->maximum * domes[i].diffuse;
      }
      const auto accumulate = [&](size_t pixel) {
        std::array<double, 6> value{};
        for (const auto &source : sources)
          for (unsigned c = 0; c < 3; ++c) {
            const double diffuse = source.diffuse[pixel * 4 + c];
            value[c] += diffuse * source.weight;
            value[c + 3] += diffuse * source.transmission[pixel * 4 + c] *
                            source.weight;
          }
        return value;
      };
      auto packed = std::make_shared<PackedIrradiance>();
      packed->width = width;
      packed->height = height;
      packed->diffuse.resize(count * 8);
      packed->coatTransmission.resize(count * 8);
      // Nonnegative source maxima bound every weighted output channel. When
      // normalization cannot be needed, combine and pack in one pass. HDR
      // mixtures retain the exact measured maximum and double scratch so the
      // scale and half-float quantization do not change.
      std::vector<std::array<double, 6>> pixels;
      if (std::max(bound, maximum) > 60000) {
        pixels.resize(count);
        std::array<double, 4> maxima{};
        pixelBlocks(count, [&](size_t worker, size_t begin, size_t end) {
          double value = 0;
          for (size_t pixel = begin; pixel < end; ++pixel) {
            pixels[pixel] = accumulate(pixel);
            for (unsigned c = 0; c < 3; ++c)
              value = std::max(value, pixels[pixel][c]);
          }
          maxima[worker] = value;
        });
        for (auto value : maxima)
          maximum = std::max(maximum, value);
      }
      diffuseScale = float(std::max(1.0, maximum / 60000));
      if (!std::isfinite(diffuseScale))
        throw std::runtime_error(
            "Combined dome diffuse radiance exceeds float range");
      for (int k = 0; k < 9; ++k)
        for (int c = 0; c < 3; ++c)
          diffuseSH[k][c] = float(sum[k][c] / diffuseScale);
      pixelBlocks(count, [&](size_t, size_t begin, size_t end) {
        for (size_t pixel = begin; pixel < end; ++pixel)
          packIrradiancePixel(*packed, pixel,
                              pixels.empty() ? accumulate(pixel) : pixels[pixel],
                              diffuseScale);
      });
      irradiance = std::move(packed);
      // Visibility integrates incoming radiance, not its diffuse convolution.
      // Compose this source with diffuse weights and normalize independently
      // of both specular and irradiance, preserving their HDR precision.
      if (incomingRadiance) {
        const auto rawWidth = maps.front()->radiance.width,
                   rawHeight = maps.front()->radiance.height;
        const size_t rawCount = size_t(rawWidth) * rawHeight;
        auto raw = std::make_shared<PackedRadiance>();
        raw->width = rawWidth;
        raw->height = rawHeight;
        // A nonnegative source bound avoids a full-image maximum/normalize
        // pass. Its conservative scale affects only this incoming map, never
        // the separately normalized diffuse convolution or specular pyramid.
        struct IncomingSource {
          const float *pixels;
          double weight;
        };
        std::vector<IncomingSource> incomingSources;
        double incomingBound = 0;
        for (size_t i = 0; i < domes.size(); ++i) {
          incomingSources.push_back(
              {maps[i]->radiance.rgba.data(), domes[i].diffuse});
          incomingBound += maps[i]->radianceMaximum * domes[i].diffuse;
        }
        raw->scale = float(std::max(1., incomingBound / 60000));
        if (!std::isfinite(raw->scale))
          throw std::runtime_error(
              "Combined dome diffuse radiance exceeds float range");
        raw->pixels.resize(rawCount * 8);
        pixelBlocks(rawCount, [&](size_t, size_t begin, size_t end) {
          for (size_t pixel = begin; pixel < end; ++pixel) {
            std::array<double, 3> value{};
            for (const auto &source : incomingSources)
              for (unsigned c = 0; c < 3; ++c)
                value[c] += double(source.pixels[pixel * 4 + c]) * source.weight;
            for (unsigned c = 0; c < 4; ++c) {
              if (c < 3 && (!std::isfinite(value[c]) ||
                            value[c] > std::numeric_limits<float>::max()))
                throw std::runtime_error(
                    "Combined dome diffuse radiance exceeds float range");
              const auto h = half(c == 3 ? 1.f : float(value[c] / raw->scale));
              std::memcpy(raw->pixels.data() + (pixel * 4 + c) * 2, &h, 2);
            }
          }
        });
        diffuseRadiance = std::move(raw);
      }
    }
    prepared_ = std::move(prepared);
    diffuseSH_ = diffuseSH;
    diffuseScale_ = diffuseScale;
    diffuseContributions_ = std::move(contributions);
    diffuseMaps_ = std::move(maps);
    irradiance_ = std::move(irradiance);
    diffuseRadiance_ = std::move(diffuseRadiance);
    key_ = std::move(key);
    diffuseKey_ = std::move(diffuseKey);
  }
  dome_ = std::move(combined);
  uniformDiffuse_ = uniformDiffuse;
  identities_ = std::move(identities);
}
void EnvironmentResources::append(std::vector<Texture> &textures) {
  if (!prepared_)
    throw std::logic_error("Environment is not prepared");
  reservedTextureIndex_=-1;
  textureIndex_ = int(textures.size());
  textures.push_back(prepared_->texture());
  lutIndex_ = int(textures.size());
  textures.push_back(lut().texture());
  diffuseIndex_ = int(textures.size());
  textures.push_back(irradiance_->diffuseTexture());
  coatIndex_ = int(textures.size());
  textures.push_back(irradiance_->coatTexture());
  diffuseRadianceIndex_ = -1;
  if (diffuseRadiance_) {
    diffuseRadianceIndex_ = int(textures.size());
    textures.push_back(diffuseRadiance_->texture());
  }
  for (auto texture = textures.begin() + textureIndex_; texture != textures.end(); ++texture)
    texture->exactTexels = true;
}
void EnvironmentResources::appendReserved(std::vector<Texture> &textures) {
  if(textures.size()>size_t(INT32_MAX)-5)
    throw std::overflow_error("Environment texture table exceeds index range");
  const auto base=textures.size();
  if(prepared_) append(textures);
  static constexpr std::array<uint8_t,4> black{0,0,0,255};
  while(textures.size()<base+5) textures.push_back({1,1,black,false});
  reservedTextureIndex_=int(base);
}
void EnvironmentResources::replaceReserved(std::vector<Texture> &textures) {
  const int base=reservedTextureIndex_;
  if(base<0 || size_t(base)>textures.size() || textures.size()-size_t(base)<5)
    throw std::logic_error("Environment texture slots are not reserved");
  std::vector<Texture> block;
  appendReserved(block);
  shiftTextureIndices(base);
  std::copy(block.begin(),block.end(),textures.begin()+base);
}
void EnvironmentResources::shiftTextureIndices(int delta) {
  if(delta<0) throw std::invalid_argument("Environment texture shift is negative");
  for(int* index:{&textureIndex_,&lutIndex_,&diffuseIndex_,&coatIndex_,
                  &diffuseRadianceIndex_,&reservedTextureIndex_})
    if(*index>=0) *index+=delta;
}
void EnvironmentResources::apply(Lighting &light) const {
  if (!prepared_ || textureIndex_ < 0)
    throw std::logic_error("Environment is not uploaded");
  light.environmentControl = {float(textureIndex_), float(lutIndex_),
                              prepared_->maxLod, 1};
  light.environmentSH = diffuseSH_;
  light.environmentDiffuseControl = {float(diffuseIndex_), float(coatIndex_), 0,
                                     0};
  light.environmentDiffuseRadiance = {
      float(diffuseRadianceIndex_),
      diffuseRadiance_ ? diffuseRadiance_->scale / diffuseScale_ : 1.f,
      uniformDiffuse_ ? 1.f : 0.f, 0};
  light.environmentRotation = dome_.rotation;
  light.environmentLobes = {dome_.diffuse * (diffuseScale_ / prepared_->scale),
                            dome_.specular, 0, 0};
  for (int c = 0; c < 3; ++c)
    light.environmentTint[c] = dome_.tint[c] * prepared_->scale;
}
std::array<std::array<float, 4>, 9> diffuseDomeSH(const std::vector<Dome> &domes) {
  static std::mutex mutex;
  static std::unordered_map<std::string, EnvironmentSH> cache;
  std::array<std::array<double, 3>, 9> sum{};
  for (const auto &dome : domes) {
    if (!dome.enabled || !(dome.diffuse > 0)) continue;
    EnvironmentSH local;
    {
      std::lock_guard lock(mutex);
      auto found = cache.find(dome.texture);
      if (found == cache.end())
        found = cache
                    .emplace(dome.texture,
                             prepareEnvironmentDiffuse(
                                 dome.texture.empty() ? constant() : loadDomeImage(dome.texture)))
                    .first;
      local = found->second;
    }
    const auto world = rotateDiffuse(local, dome);
    for (unsigned k = 0; k < 9; ++k)
      for (unsigned c = 0; c < 3; ++c) sum[k][c] += world[k][c] * dome.diffuse;
  }
  std::array<std::array<float, 4>, 9> result{};
  for (unsigned k = 0; k < 9; ++k)
    for (unsigned c = 0; c < 3; ++c) {
      if (!std::isfinite(sum[k][c]))
        throw std::runtime_error("Combined diffuse dome radiance is not finite");
      result[k][c] = float(sum[k][c]);
    }
  return result;
}
} // namespace ovr::lighting
