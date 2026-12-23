// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <utility>
#include <vector>

namespace ovr {
struct Vertex {
  float position[3];
  float color[3];
  float normal[3]{0, 0, 1};
  float uv[2]{};
};
struct GeometryStorage {
  std::vector<Vertex> vertices;
  // Indices retain the upload's concatenated vertex addressing.
  std::vector<uint32_t> indices;
  // CPU preparation provenance only. Unknown owners retain strict borders.
  // Known with an empty mask has no shared material-boundary positions.
  bool boundaryOwnershipKnown{};
  std::vector<uint8_t> boundaryLocks{};
};
struct GeometryChunk {
  std::span<const Vertex> vertices;
  // Indices address the concatenation of all chunks' vertices.
  std::span<const uint32_t> indices;
  // Optional immutable ownership for asynchronous derived geometry. Borrowed
  // chunks remain valid and are consumed before upload returns. When supplied,
  // this owner must keep both spans alive and immutable until its last release.
  std::shared_ptr<const GeometryStorage> owner{};
  std::span<const uint8_t> boundaryLocks{};
  bool boundaryOwnershipKnown{};
  static GeometryChunk retained(std::shared_ptr<const GeometryStorage> storage) {
    if (!storage) return {};
    const auto locks = std::span<const uint8_t>(storage->boundaryLocks);
    const bool known = storage->boundaryOwnershipKnown;
    return {storage->vertices, storage->indices, std::move(storage), locks, known};
  }
};
struct Instance {
  std::array<float, 16> transform{1, 0, 0, 0, 0, 1, 0, 0,
                                  0, 0, 1, 0, 0, 0, 0, 1};
  std::array<float, 4> tint{1, 1, 1, 1};
  // Roughness, metallic, enable lighting, normal-map strength.
  std::array<float, 4> surface{.5f, 0, 0, 1};
  // Linear emitted radiance; w holds UV reflection bits (U=1, V=2), used
  // to recover the authored tangent orientation after material UV transforms.
  std::array<float, 4> emission{};
  // Material image slots (including pbr[3]) accept -1, a resident texture
  // index, or a sparse UDIM table reference encoded by detail/udim.h.
  int32_t baseTexture{-1}, roughnessTexture{-1}, metallicTexture{-1};
  int32_t normalTexture{-1};
  // Roughness channel, metallic channel, roughness scale, roughness bias.
  std::array<float, 4> textureParams{0, 2, 1, 0};
  // Authored AO attenuates indirect ambient only. Texture uses the red channel.
  float occlusion{1};
  // Coverage = opacity * selected texture channel. Positive thresholds discard
  // coverage below the cutoff; zero blends. Tint alpha multiplies survivors.
  float opacity{1}, opacityThreshold{};
  // 1 only for prepareNormalTexture pyramids; ordinary alpha is not variance.
  // Variance broadening is an isotropic approximation, scaled by strength^2.
  float normalMipVariance{};
  int32_t occlusionTexture{-1};
  // Linear emission is multiplied by this RGB texture after lighting/AO.
  int32_t emissiveTexture{-1};
  // Channel 0..3 selects RGBA; -1 texture means constant unit coverage.
  int32_t opacityTexture{-1}, opacityChannel{};
  // Object-space center used to order translucent instances back to front.
  std::array<float, 4> sortCenter{};
  // Specular weight (F0 = .08 * weight, weight in [0,12.5]), clearcoat,
  // coat roughness, packed texture index. The full range represents dielectric
  // IOR without clipping reflectance to .08; the default .5 is IOR=1.5.
  std::array<float, 4> pbr{.5f, 0, .1f, -1};
};
enum class TextureFormat { Rgba8, Rgba16Float, Rgba32Float };
struct Texture {
  uint32_t width, height;
  std::span<const uint8_t> rgba;
  bool srgb{true};
  // Optional complete levels 1..N, tightly packed, floor-halved to 1x1.
  // Empty generates mipmaps on the GPU.
  std::span<const uint8_t> mips{};
  TextureFormat format{TextureFormat::Rgba8};
  // Lookups address exact texels (environment, DFG and irradiance tables): a backend that packs
  // textures of different extents together must not resample this one.
  bool exactTexels{};
  // Independently filtered UDIM tiles clamp at their edges. The shader
  // selects their descriptor after interpolating the mesh UVs.
  bool udimTile{};
  size_t bytesPerPixel() const {
    switch (format) {
    case TextureFormat::Rgba8: return 4;
    case TextureFormat::Rgba16Float: return 8;
    case TextureFormat::Rgba32Float: return 16;
    }
    return 0;
  }
};
struct Lighting {
  std::array<float, 4> eye{0, 0, 5, 0};
  std::array<float, 4> keyDirection{0, 0, 1, 0};
  std::array<float, 4> keyRadiance{1, 1, 1, 0};
  std::array<float, 4> fillDirection{0, 0, 1, 0};
  std::array<float, 4> fillRadiance{0, 0, 0, 0};
  // Exposure, haze scene radius (zero disables), transfer exponent (zero
  // selects sRGB), diffuse-only fill (otherwise use the direct BRDF).
  std::array<float, 4> display{1, 0, 0, 0};
  std::array<float, 4> background{.02f, .03f, .05f, 1};
  // Clip-space light matrix (depth 0..1). Key light only.
  std::array<float, 16> shadowMatrix{};
  // Window-depth bias, world normal offset, enable, strength.
  std::array<float, 4> shadowParams{0, 0, 0, 1};
  // Native viewport hemisphere ambient strength; yzw: camera-visible dome tint
  // in the simplified modes (dome_background.frag), otherwise zero.
  std::array<float, 4> ambient{};
  // Screen-space AO: world radius (zero disables), cosine bias, intensity, strength.
  std::array<float, 4> ssao{0, .02f, 1, 1};
  // Prepared environment texture index, BRDF LUT index, max specular LOD, enable.
  std::array<float,4> environmentControl{-1,-1,0,0};
  // RGB scales full environment lighting; alpha enables RGB as a constant
  // radiance fill in Diffuse/FlatDiffuse (zero by default for direct users).
  std::array<float,4> environmentTint{1,1,1,0};
  // Orthonormal rows mapping world directions into environment coordinates.
  std::array<std::array<float,4>,3> environmentRotation{{{1,0,0,0},{0,1,0,0},{0,0,1,0}}};
  // Diffuse irradiance / pi in the real SH basis defined by environmentBasis.
  std::array<std::array<float,4>,9> environmentSH{};
  // Independent environment diffuse and specular weights. Specular includes
  // clearcoat; these do not scale direct lights, emission, or the background.
  std::array<float,4> environmentLobes{1,1,0,0};
  // Optional diffuse irradiance and incoming clearcoat transmission texture indices.
  // Both -1 retain SH evaluation; remaining components are reserved.
  std::array<float,4> environmentDiffuseControl{-1,-1,0,0};
  // Incoming diffuse radiance: optional latlong texture index and multiplier
  // into the same units as environmentSH/irradiance. Uses environmentRotation.
  // Index -1 uses environmentControl.x. This is the unfiltered source, not an
  // irradiance map; independent dome lobe weights require an independent source.
  // z is 1 when the authored diffuse dome radiance is direction-independent.
  // It permits a scalar solid-angle visibility integral for diffuse lighting.
  // w is 1 when the dome is visible to the camera: background pixels show
  // the environment source (environmentControl.x) times environmentTint.
  std::array<float,4> environmentDiffuseRadiance{-1,1,0,0};
  // Backend-populated GPU controls from FrameRequest::effects. Applications
  // use that typed contract; these values are overwritten on submission.
  std::array<float,4> renderControl{0,1,1,1};
  // Backend-populated display controls from FrameRequest::effects:
  // x is 1 for ToneCurve::None (clamp) and 0 for the ACES curve; y carries the frame serial's low 16 bits,
  // which seed per-frame sample patterns.
  std::array<float,4> displayControl{0,0,0,0};
};
struct Draw {
  uint32_t firstIndex, indexCount, firstInstance, instanceCount;
  // Optional object-space bounds enclosing this draw's indexed geometry.
  // Invalid/non-finite bounds disable culling. Camera and shadow frusta are
  // tested independently with each instance's current transform.
  std::array<float, 3> boundsMin{1, 1, 1}, boundsMax{-1, -1, -1};
  // Authored object-space winding; reflected instance transforms reverse it.
  // Default draws both sides. Applies consistently to color, shadow and AO.
  bool cullBackFaces{}, frontFaceClockwise{};
};
} // namespace ovr
