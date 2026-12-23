// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <memory>
#include <ovr/environment.h>
#include <ovr/scene.h>
#include <string>
#include <unordered_map>
#include <vector>

namespace ovr::lighting {
struct Dome {
  std::string path, texture;
  std::array<float, 3> tint{1, 1, 1};
  float diffuse{1}, specular{1};
  // World to the core latlong basis (+X at u=.5, +Z at u=.75).
  std::array<std::array<float, 4>, 3> rotation{
      {{0, 0, 1, 0}, {0, 1, 0, 0}, {-1, 0, 0, 0}}};
  bool enabled{true};
  // inputs:texture:format authored as "latlong" (not "automatic"): RTX maps
  // such a dome with its pole on local +Z (light_transform.h transformDome).
  bool explicitLatlong{false};
};
// Collector scratch: copy while holding the provider scene mutex.
const std::vector<Dome> &sceneDomes();

struct PackedIrradiance {
  uint32_t width{}, height{};
  std::vector<uint8_t> diffuse, coatTransmission;
  Texture diffuseTexture() const {
    return {width, height, diffuse, false, {}, TextureFormat::Rgba16Float};
  }
  Texture coatTexture() const {
    return {width, height, coatTransmission,
            false, {},     TextureFormat::Rgba16Float};
  }
};
struct PackedEnvironment {
  uint32_t width{}, height{};
  std::vector<uint8_t> base, mips;
  std::array<std::array<float, 4>, 9> sh{};
  float maxLod{}, scale{1};
  std::shared_ptr<const PackedIrradiance> irradiance;
  Texture texture() const {
    return {width, height, base, false, mips, TextureFormat::Rgba16Float};
  }
};
struct PackedRadiance {
  uint32_t width{}, height{};
  std::vector<uint8_t> pixels;
  float scale{1};
  Texture texture() const {
    return {width, height, pixels, false, {}, TextureFormat::Rgba16Float};
  }
};
// Preparation owns decoding/filtering. apply() is a uniform-only frame
// operation.
class EnvironmentResources {
public:
  // Incoming diffuse radiance is only needed by directional visibility.
  void prepare(const std::vector<Dome> &domes, bool checkAssets, int upAxis,
               bool incomingRadiance = false);
  size_t textureCount() const { return prepared_ ? (diffuseRadiance_ ? 5 : 4) : 0; }
  void append(std::vector<Texture> &textures);
  // Reserve five stable slots, including when environment lighting is deferred.
  // Later updates replace this block without shifting material image indices.
  void appendReserved(std::vector<Texture> &textures);
  void replaceReserved(std::vector<Texture> &textures);
  void shiftTextureIndices(int delta);
  void apply(Lighting &) const;

private:
  std::string key_;
  std::string diffuseKey_;
  std::shared_ptr<const PackedEnvironment> prepared_;
  std::shared_ptr<const PackedIrradiance> irradiance_;
  std::shared_ptr<const PackedRadiance> diffuseRadiance_;
  EnvironmentSH diffuseSH_{};
  float diffuseScale_{1};
  bool uniformDiffuse_{};
  // Convolved world-space SH irradiance per dome, including color/rotation.
  // Diffuse-only edits combine these and cached maps without
  // decoding/filtering.
  using DiffuseContribution = std::array<std::array<double, 3>, 9>;
  std::vector<DiffuseContribution> diffuseContributions_;
  // Unweighted tinted diffuse maps and transmission factors in world
  // coordinates. Recombination avoids filtering again for diffuse-only
  // parameter edits.
  struct DiffuseMap {
    EnvironmentIrradiance image;
    // Unweighted, tinted incoming radiance in world coordinates. Retained
    // with the convolved maps so lobe edits need no decode or filtering.
    LinearImage radiance;
    double maximum{};
    double radianceMaximum{};
  };
  std::vector<std::shared_ptr<const DiffuseMap>> diffuseMaps_;
  Dome dome_;
  int textureIndex_{-1}, lutIndex_{-1}, diffuseIndex_{-1}, coatIndex_{-1};
  int diffuseRadianceIndex_{-1};
  int reservedTextureIndex_{-1};
  std::unordered_map<std::string, std::string> identities_;
  uint64_t remoteRevision_{};
};
// Rebuild the deterministic, authored-dome-free studio environment. The
// provider normally loads its checked-in packed equivalent to avoid filtering
// it during the first viewport frame; this entry is used by the asset generator
// and its byte-for-byte regression check.
std::shared_ptr<const PackedEnvironment> generateDefaultEnvironment();
// Generate the invariant split-sum BRDF table when its packaged asset is not
// available; the asset generator also uses this for its exact regression check.
std::shared_ptr<const PackedEnvironment> generateBrdfLut();
LinearImage loadEnvironmentImage(const std::string &path);
// A dome's radiance for lighting, reduced to at most 2,048 by 1,024 (resizeEnvironment). The
// lighting it feeds is at most 1,024 texels wide (irradiance integration; the specular pyramid
// starts at 512) and reduces on nested grids, so only the SH projection and the specular filter's
// finest source levels see the reduction: an 8K dome lights Moore Lane within 1/255 of its full
// image, two seconds sooner in the browser.
LinearImage loadDomeImage(const std::string &path);
// Fast Diffuse dome term: world-basis order-2 SH (diffuse irradiance / pi, the
// reflected radiance of a white Lambertian surface) of every enabled dome's
// radiance times its tint and diffuse weight. Each texture is decoded and
// projected once per path; nothing is filtered or uploaded.
std::array<std::array<float, 4>, 9> diffuseDomeSH(const std::vector<Dome> &domes);
} // namespace ovr::lighting
