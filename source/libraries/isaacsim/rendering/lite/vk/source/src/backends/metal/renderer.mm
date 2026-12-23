// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <dispatch/dispatch.h>
#include <ovr/detail/udim.h>
#include <ovr/detail/ao_frame.h>
#include <ovr/detail/cluster.h>
#include <ovr/detail/camera_depth.h>
#include <ovr/detail/depth_capture.h>
#include <ovr/detail/draw_order.h>
#include <ovr/detail/lighting_tables.h>
#include <ovr/detail/lighting_validation.h>
#include <ovr/detail/render_effects.h>
#include <ovr/detail/render_extent.h>
#include <ovr/detail/shadow_atlas.h>
#include <ovr/detail/shadow_view_state.h>
#include <ovr/detail/surface_identity_layout.h>

#include "metallib_data.h"
#include "renderer.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

// Offscreen Metal rendering with lighting, textures, shadows, SSAO, opacity,
// three frame slots, host color/depth readback and retained color capture.
// Rendering currently supports one sample; 4x MSAA is explicitly rejected.
// src/backends/vulkan/renderer.cpp is the reference for exact semantics.

namespace ovr {
namespace {
constexpr uint32_t kFrameCount = 3;
constexpr uint32_t kMaxDimension = 16384;
// Must match OVR_MAX_TEXTURES in mesh.metal. Bounded by the fragment texture
// argument table; argument buffers would raise this if a scene needs more.
constexpr uint32_t kMaxTextures = 96;

id<MTLBuffer> makeShared(id<MTLDevice> device, size_t bytes) {
  id<MTLBuffer> buffer =
      [device newBufferWithLength:std::max<size_t>(bytes, 1)
                          options:MTLResourceStorageModeShared];
  if (!buffer)
    throw std::runtime_error("Metal buffer allocation failed");
  return buffer;
}

bool needsOpacity(const Instance &i) {
  return i.opacity != 1 || i.opacityThreshold > 0 || i.tint[3] != 1 ||
         i.opacityTexture >= 0;
}

// Blended (not cutout): sorted alpha blending, and excluded from the AO prepass
// so translucent geometry does not occlude. Matches the Vulkan classification.
bool isTransparent(const Instance &i) {
  return i.opacityThreshold <= 0 &&
         (i.opacity < 0.999f || i.tint[3] < 0.999f || i.opacityTexture >= 0);
}

// Metal's vertex interface is interleaved. Assemble it directly in the existing
// shared upload buffer; the optional transform stream is authoritative and does
// not require a second CPU-side array of material records.
void copyInstances(void *destination, const InstanceView &instances) {
  const auto records = instances.records();
  std::memcpy(destination, records.data(), records.size_bytes());
  if (instances.separateTransforms()) {
    auto *output = static_cast<Instance *>(destination);
    for (size_t i = 0; i < instances.size(); ++i)
      output[i].transform = instances.transform(i);
  }
}

// 3x3 determinant of the upper-left of the column-major instance transform;
// negative means the transform reflects, which reverses visible winding.
double transformDeterminant(const std::array<float, 16> &m) {
  return double(m[0]) * (double(m[5]) * m[10] - double(m[6]) * m[9]) -
         double(m[1]) * (double(m[4]) * m[10] - double(m[6]) * m[8]) +
         double(m[2]) * (double(m[4]) * m[9] - double(m[5]) * m[8]);
}

// Conservative frustum culling, ported verbatim from the Vulkan backend. The
// math is backend-neutral: it builds planes from the clip matrix and the clip
// volume (-w<=x,y<=w, 0<=z<=w) is identical on Metal, so culling decisions
// match.
bool bounded(const Draw &draw) {
  for (int c = 0; c < 3; ++c)
    if (!std::isfinite(draw.boundsMin[c]) ||
        !std::isfinite(draw.boundsMax[c]) ||
        draw.boundsMin[c] > draw.boundsMax[c])
      return false;
  return true;
}

struct WorldBounds {
  double center[4]{}, radius[4]{};
  bool valid;
  WorldBounds(const Draw &draw, const std::array<float, 16> &transform)
      : valid(bounded(draw)) {
    if (!valid)
      return;
    for (int k = 0; k < 4; ++k) {
      center[k] = transform[12 + k];
      double magnitude = std::abs(center[k]);
      for (int c = 0; c < 3; ++c) {
        const double lo = draw.boundsMin[c], hi = draw.boundsMax[c];
        const double scale = transform[4 * c + k];
        center[k] += scale * ((lo + hi) * .5);
        radius[k] += std::abs(scale) * ((hi - lo) * .5);
        magnitude += std::abs(scale) * std::max(std::abs(lo), std::abs(hi));
      }
      radius[k] += 1e-5 * std::max(1.0, magnitude);
      valid &= std::isfinite(center[k]) && std::isfinite(radius[k]);
    }
  }
};

struct Frustum {
  double planes[6][4]{};
  double absolutePlanes[6][4]{};
  bool finite = true;
  explicit Frustum(const std::array<float, 16> &matrix) {
    for (float value : matrix)
      finite &= std::isfinite(value);
    for (int c = 0; c < 4; ++c) {
      const double w = matrix[4 * c + 3];
      planes[0][c] = w + matrix[4 * c];
      planes[1][c] = w - matrix[4 * c];
      planes[2][c] = w + matrix[4 * c + 1];
      planes[3][c] = w - matrix[4 * c + 1];
      planes[4][c] = matrix[4 * c + 2];
      planes[5][c] = w - matrix[4 * c + 2];
      absolutePlanes[0][c] = absolutePlanes[1][c] =
          std::abs(w) + std::abs(double(matrix[4 * c]));
      absolutePlanes[2][c] = absolutePlanes[3][c] =
          std::abs(w) + std::abs(double(matrix[4 * c + 1]));
      absolutePlanes[4][c] = std::abs(double(matrix[4 * c + 2]));
      absolutePlanes[5][c] = std::abs(w) + absolutePlanes[4][c];
    }
  }
  bool outside(const WorldBounds &bounds) const {
    if (!finite || !bounds.valid)
      return false;
    for (int p = 0; p < 6; ++p) {
      const auto &plane = planes[p];
      double maximum = 0, magnitude = 0;
      for (int c = 0; c < 4; ++c) {
        maximum +=
            plane[c] * bounds.center[c] + std::abs(plane[c]) * bounds.radius[c];
        magnitude += absolutePlanes[p][c] *
                     (std::abs(bounds.center[c]) + bounds.radius[c]);
      }
      if (std::isfinite(maximum) && std::isfinite(magnitude) &&
          maximum < -1e-5 * std::max(1.0, magnitude))
        return true;
    }
    return false;
  }
};

// A draw resolved to a single cull/winding/pipeline state.
struct ResolvedDraw {
  uint32_t firstIndex, indexCount, firstInstance, instanceCount;
  bool cull, frontClockwise, opacity, transparent;
  double depth{};
};

// A single translucent instance ordered back-to-front by projected depth.
struct TransparentDraw {
  uint32_t firstIndex, indexCount, firstInstance;
  bool cull, frontClockwise, finite;
  float depth;
};

// Column-major 4x4 inverse (Gauss-Jordan), matching the Vulkan backend. Used to
// reconstruct world position from depth in the SSAO kernels.
std::array<float, 16> inverseMatrix(const std::array<float, 16> &matrix) {
  double a[4][8]{};
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col)
      a[row][col] = matrix[col * 4 + row];
    a[row][4 + row] = 1;
  }
  for (int col = 0; col < 4; ++col) {
    int pivot = col;
    for (int row = col + 1; row < 4; ++row)
      if (std::abs(a[row][col]) > std::abs(a[pivot][col]))
        pivot = row;
    if (!std::isfinite(a[pivot][col]) || std::abs(a[pivot][col]) < 1e-30)
      throw std::invalid_argument("AO requires an invertible camera matrix");
    for (int j = 0; j < 8; ++j)
      std::swap(a[col][j], a[pivot][j]);
    double divisor = a[col][col];
    for (int j = 0; j < 8; ++j)
      a[col][j] /= divisor;
    for (int row = 0; row < 4; ++row)
      if (row != col) {
        double scale = a[row][col];
        for (int j = 0; j < 8; ++j)
          a[row][j] -= scale * a[col][j];
      }
  }
  std::array<float, 16> result;
  for (int row = 0; row < 4; ++row)
    for (int col = 0; col < 4; ++col) {
      result[col * 4 + row] = float(a[row][col + 4]);
      if (!std::isfinite(result[col * 4 + row]))
        throw std::invalid_argument("AO camera inverse is not finite");
    }
  return result;
}

// Matches the MSL FrameLighting: Lighting plus the two camera matrices.
struct FrameLightingData {
  Lighting lighting;
  std::array<float, 16> viewProjection;
  std::array<float, 16> inverseViewProjection;
};
} // namespace

// Immutable retained color. The Shared buffer holds the packed RGBA8 pixels and
// keeps its device alive via ARC, so copyToHost works after resize and renderer
// destruction with no queue or backend. copyToHost is a plain memcpy.
struct MetalColorStorage final : ColorStorage {
  id<MTLBuffer> pixels = nil;
  size_t byteSize = 0;
  void copyToHost(std::span<uint8_t> destination) const override {
    if (destination.size() != byteSize)
      throw std::invalid_argument("Retained color size mismatch");
    std::memcpy(destination.data(), pixels.contents, byteSize);
  }
};

// Retained private array texture. Explicit readback remains usable after the
// renderer is gone; ARC retains the command queue, texture and their device.
struct MetalDepthStorage final : DepthStorage {
  id<MTLTexture> texture = nil;
  id<MTLCommandQueue> queue = nil;
  void copyToHost(std::span<float> destination) const override {
    @autoreleasepool {
      const size_t width = texture.width, height = texture.height,
                   layers = texture.arrayLength;
      if (destination.size() != width * height * layers)
        throw std::invalid_argument("Retained depth size mismatch");
      const size_t rowBytes = (width * sizeof(float) + 255) & ~size_t(255);
      const size_t layerBytes = rowBytes * height;
      auto staging = makeShared(texture.device, layerBytes * layers);
      auto command = [queue commandBuffer];
      if (!command)
        throw std::runtime_error(
            "Metal depth readback command allocation failed");
      auto copy = [command blitCommandEncoder];
      if (!copy)
        throw std::runtime_error(
            "Metal depth readback encoder allocation failed");
      for (size_t layer = 0; layer < layers; ++layer)
        [copy copyFromTexture:texture
                         sourceSlice:layer
                         sourceLevel:0
                        sourceOrigin:(MTLOrigin){0, 0, 0}
                          sourceSize:(MTLSize){width, height, 1}
                            toBuffer:staging
                   destinationOffset:layer * layerBytes
              destinationBytesPerRow:rowBytes
            destinationBytesPerImage:layerBytes];
      [copy endEncoding];
      [command commit];
      [command waitUntilCompleted];
      if (command.status == MTLCommandBufferStatusError)
        throw std::runtime_error("Metal depth readback failed");
      for (size_t layer = 0; layer < layers; ++layer)
        for (size_t y = 0; y < height; ++y)
          std::memcpy(destination.data() + (layer * height + y) * width,
                      static_cast<const uint8_t *>(staging.contents) +
                          layer * layerBytes + y * rowBytes,
                      width * sizeof(float));
    }
  }
};

struct MetalBackend::Impl {
  id<MTLBuffer> captureInstances = nil;
  size_t captureInstanceCapacity{};
  id<MTLDevice> device = nil;
  id<MTLCommandQueue> queue = nil;
  id<MTLLibrary> library = nil;
  id<MTLRenderPipelineState> areaPipeline = nil, areaOpacityPipeline = nil,
                             areaTransparentPipeline = nil;
  struct LitPipelines {
    id<MTLRenderPipelineState> opaque = nil, opacity = nil, transparent = nil;
  };
  std::array<LitPipelines, 2> shadowedPipelines;
  const bool areaMultiview = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_MULTIVIEW");
    return value && std::strcmp(value, "0") != 0;
  }();
  id<MTLRenderPipelineState> pipeline = nil;
  id<MTLRenderPipelineState> opacityPipeline = nil;
  id<MTLRenderPipelineState> transparentPipeline = nil;
  id<MTLRenderPipelineState> cameraDepthPipeline = nil,
                             cameraDepthOpacityPipeline = nil;
  id<MTLRenderPipelineState> shadowPipeline = nil;
  id<MTLRenderPipelineState> shadowOpacityPipeline = nil;
  id<MTLRenderPipelineState> aoPipeline = nil;
  id<MTLRenderPipelineState> aoOpacityPipeline = nil;
  id<MTLComputePipelineState> spatialPipeline = nil;
  id<MTLBuffer> spatialDummy = nil;
  id<MTLComputePipelineState> ssaoPipeline = nil;
  id<MTLComputePipelineState> aoBlurPipeline = nil;
  id<MTLComputePipelineState> clusterPipeline = nil;
  id<MTLComputePipelineState> clusterCountPipeline = nil,
                              clusterPrefixPipeline = nil,
                              clusterGroupsPipeline = nil;
  detail::LightRecords lights;
  uint64_t lightRevision{1};
  detail::ShadowScene shadowScene;
  const bool selectiveShadowViews = detail::shadowViewCacheEnabled();
  detail::ShadowViewState shadowViews;
  detail::ShadowViewEpochs staticShadowEpochs{};
  id<MTLTexture> staticShadowAtlas = nil;
  uint64_t staticShadowRevision{};
  uint32_t staticShadowViewCount{}, staticShadowTileSize{};
  std::array<detail::ShadowMatrix, detail::shadowViewLimit>
      staticShadowMatrices{};
  std::array<detail::ShadowDepth, detail::shadowViewLimit> staticShadowDepth{};
  id<MTLDepthStencilState> depthState = nil;
  id<MTLDepthStencilState> captureDepthState = nil;
  id<MTLDepthStencilState> depthTestState =
      nil; // Greater, no write (transparency)
  id<MTLDepthStencilState> shadowDepthState = nil;
  id<MTLDepthStencilState> reverseShadowDepthState = nil;
  id<MTLSamplerState> sampler = nil;
  id<MTLSamplerState> shadowSampler = nil;
  id<MTLSamplerState> aoSampler = nil;    // linear clamp, for screen occlusion
  id<MTLSamplerState> depthSampler = nil; // nearest clamp, for compute reads
  id<MTLTexture> dummyTexture = nil;      // fills unused texture-table slots
  id<MTLTexture> dummyShadow = nil;       // bound when shadows are disabled
  id<MTLTexture> dummyAO = nil;           // bound when SSAO is disabled
  static constexpr uint32_t kShadowSize = 2048;
  std::string name;
  uint32_t width = 0, height = 0, outputWidth = 0, outputHeight = 0,
           scalePercent = 100, samples = 1;
  bool frustumCull = true; // OVR_FRUSTUM_CULL=0 disables bounds culling

  id<MTLBuffer> lightingData = nil;
  id<MTLBuffer> vertices = nil;
  id<MTLBuffer> indices = nil;
  uint32_t indexCount = 0;
  std::vector<id<MTLTexture>> residentTextures;
  uint32_t textureCount = 0;

  struct Slot {
    id<MTLTexture> color = nil;
    id<MTLTexture> depth = nil;
    id<MTLBuffer> readback = nil, gpuColor = nil;
    id<MTLBuffer> depthReadback = nil;
    id<MTLBuffer> instances = nil;
    size_t instanceCapacity = 0;
    id<MTLBuffer> lights = nil, clusterCounts = nil, clusterIndices = nil;
    uint64_t lightRevision{}, clusterRevision{};
    bool lightRecordsShadowed{};
    detail::ClusterParams assignedClusters{};
    size_t lightCapacity{}, clusterCapacity{};
    id<MTLTexture> shadow = nil; // lazily allocated when shadows are enabled
    id<MTLTexture> lightAtlas = nil;
    id<MTLBuffer> shadowParameters = nil;
    uint32_t shadowViewCount{}, lightAtlasTileSize{};
    uint64_t shadowSceneRevision{};
    detail::ShadowViewEpochs shadowEpochs{};
    std::array<detail::ShadowMatrix, detail::shadowViewLimit> shadowMatrices{};
    std::array<detail::ShadowDepth, detail::shadowViewLimit> shadowDepth{};
    id<MTLTexture> aoDepth = nil, aoNormal = nil; // full-res prepass targets
    id<MTLTexture> aoRaw = nil, aoBlur = nil;     // half-res AO (compute)
    id<MTLCommandBuffer> inflight = nil;
    double gpuMilliseconds = 0; // whole-frame GPU time, captured on completion
    uint64_t serial = 0;
    bool capture = false, captureDepth = false, captureGpu = false;
    bool depthReadbackNormalized = false;
  };
  std::array<Slot, kFrameCount> slots;
  uint64_t serial = 0;

  explicit Impl(const RendererOptions &options) {
    if(options.areaShadows.mode!=AreaShadowMode::Raster)
      throw std::invalid_argument("Retained area shadows are not implemented by Metal");
    if(options.indirectLighting.mode!=IndirectLightingMode::Environment)
      throw std::runtime_error("Metal backend: scene probe GI is not implemented");
    if(options.screenSpaceReflections)
      throw std::runtime_error("Metal backend: screen reflections are not implemented");
    if (options.samples != 1 && options.samples != 4)
      throw std::invalid_argument("Sample count must be 1 or 4");
    if (options.samples == 4)
      throw std::runtime_error(
          "Metal backend: 4x MSAA is not implemented yet (arrives with M1)");
    if (!options.width || !options.height)
      throw std::invalid_argument("Image dimensions must be positive");
    if (options.width > kMaxDimension || options.height > kMaxDimension)
      throw std::invalid_argument("Image dimensions exceed device limit");
    outputWidth = options.width;
    outputHeight = options.height;
    scalePercent = options.renderScalePercent;
    width = detail::renderExtent(outputWidth, scalePercent);
    height = detail::renderExtent(outputHeight, scalePercent);
    samples = options.samples;
    if (const char *setting = std::getenv("OVR_FRUSTUM_CULL"))
      frustumCull = std::strcmp(setting, "0") != 0;

    device = MTLCreateSystemDefaultDevice();
    if (!device)
      throw std::runtime_error("No Metal device available");
    queue = [device newCommandQueue];
    if (!queue)
      throw std::runtime_error("Failed to create a Metal command queue");
    const char *deviceName = [[device name] UTF8String];
    name = deviceName ? deviceName : "Metal device";

    dispatch_data_t blob =
        dispatch_data_create(metalLibraryData, metalLibraryData_size, nullptr,
                             DISPATCH_DATA_DESTRUCTOR_DEFAULT);
    NSError *error = nil;
    library = [device newLibraryWithData:blob error:&error];
    if (!library)
      throw std::runtime_error(
          std::string("Failed to load embedded Metal library: ") +
          (error ? error.localizedDescription.UTF8String : "unknown error"));

    const auto &tables = detail::lightingTables();
    lightingData = makeShared(device, sizeof(tables));
    std::memcpy(lightingData.contents, &tables, sizeof(tables));
    createPipeline();
    if (scalePercent != 100) {
      auto fn = [library newFunctionWithName:@"spatial_resolve"];
      spatialPipeline = [device newComputePipelineStateWithFunction:fn
                                                              error:&error];
      if (!spatialPipeline)
        throw std::runtime_error(
            "Metal spatial resolve pipeline creation failed");
      spatialDummy = makeShared(device, 16);
    }
    createSampler();
    for (auto &slot : slots)
      makeTargets(slot);
  }

  void createSampler() {
    MTLSamplerDescriptor *sd = [[MTLSamplerDescriptor alloc] init];
    sd.minFilter = MTLSamplerMinMagFilterLinear;
    sd.magFilter = MTLSamplerMinMagFilterLinear;
    sd.mipFilter = MTLSamplerMipFilterLinear;
    sd.sAddressMode = MTLSamplerAddressModeRepeat;
    sd.tAddressMode = MTLSamplerAddressModeRepeat;
    sd.maxAnisotropy = 16;
    sampler = [device newSamplerStateWithDescriptor:sd];
    if (!sampler)
      throw std::runtime_error("Failed to create Metal sampler");

    // 1x1 opaque white; bound to unused texture slots and never sampled.
    MTLTextureDescriptor *dd = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
                                     width:1
                                    height:1
                                 mipmapped:NO];
    dd.usage = MTLTextureUsageShaderRead;
    dd.storageMode = MTLStorageModeShared;
    dummyTexture = [device newTextureWithDescriptor:dd];
    const uint8_t white[4] = {255, 255, 255, 255};
    [dummyTexture replaceRegion:MTLRegionMake2D(0, 0, 1, 1)
                    mipmapLevel:0
                      withBytes:white
                    bytesPerRow:4];
    if (!dummyTexture)
      throw std::runtime_error("Failed to create Metal fallback texture");

    // Comparison sampler for shadow PCF (linear -> hardware 2x2 per tap).
    MTLSamplerDescriptor *ss = [[MTLSamplerDescriptor alloc] init];
    ss.minFilter = MTLSamplerMinMagFilterLinear;
    ss.magFilter = MTLSamplerMinMagFilterLinear;
    ss.sAddressMode = MTLSamplerAddressModeClampToEdge;
    ss.tAddressMode = MTLSamplerAddressModeClampToEdge;
    ss.compareFunction = MTLCompareFunctionLessEqual;
    shadowSampler = [device newSamplerStateWithDescriptor:ss];
    if (!shadowSampler)
      throw std::runtime_error("Failed to create Metal shadow sampler");

    // 1x1 depth texture bound when shadows are disabled (never sampled).
    MTLTextureDescriptor *sd2 = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatDepth32Float
                                     width:1
                                    height:1
                                 mipmapped:NO];
    sd2.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    sd2.storageMode = MTLStorageModePrivate;
    dummyShadow = [device newTextureWithDescriptor:sd2];
    if (!dummyShadow)
      throw std::runtime_error(
          "Failed to create Metal fallback shadow texture");

    // AO read samplers: nearest-clamp for the compute passes (matches the
    // Vulkan depth sampler), linear-clamp for the main-pass occlusion lookup.
    MTLSamplerDescriptor *asd = [[MTLSamplerDescriptor alloc] init];
    asd.sAddressMode = MTLSamplerAddressModeClampToEdge;
    asd.tAddressMode = MTLSamplerAddressModeClampToEdge;
    asd.minFilter = MTLSamplerMinMagFilterLinear;
    asd.magFilter = MTLSamplerMinMagFilterLinear;
    aoSampler = [device newSamplerStateWithDescriptor:asd];
    asd.minFilter = MTLSamplerMinMagFilterNearest;
    asd.magFilter = MTLSamplerMinMagFilterNearest;
    depthSampler = [device newSamplerStateWithDescriptor:asd];
    if (!aoSampler || !depthSampler)
      throw std::runtime_error("Failed to create Metal AO samplers");

    // 1x1 R32F white bound when SSAO is disabled (never sampled: ssao.x gates
    // it).
    MTLTextureDescriptor *ad = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatR32Float
                                     width:1
                                    height:1
                                 mipmapped:NO];
    ad.usage = MTLTextureUsageShaderRead;
    ad.storageMode = MTLStorageModeShared;
    dummyAO = [device newTextureWithDescriptor:ad];
    const float one = 1.0f;
    [dummyAO replaceRegion:MTLRegionMake2D(0, 0, 1, 1)
               mipmapLevel:0
                 withBytes:&one
               bytesPerRow:4];
    if (!dummyAO)
      throw std::runtime_error("Failed to create Metal fallback AO texture");
  }

  // mesh_fragment / shadow_opacity_fragment specialize the evaluateOpacity
  // function constant. Fetch a variant for the requested value.
  id<MTLFunction> specialized(NSString *name, bool opacity, bool area = false,
                              bool shadows = false) {
    MTLFunctionConstantValues *values =
        [[MTLFunctionConstantValues alloc] init];
    BOOL flag = opacity ? YES : NO;
    [values setConstantValue:&flag type:MTLDataTypeBool atIndex:0];
    BOOL areaFlag = area ? YES : NO;
    [values setConstantValue:&areaFlag type:MTLDataTypeBool atIndex:1];
    BOOL shadowFlag = shadows ? YES : NO;
    [values setConstantValue:&shadowFlag type:MTLDataTypeBool atIndex:2];
    BOOL multiviewFlag = areaMultiview ? YES : NO;
    [values setConstantValue:&multiviewFlag type:MTLDataTypeBool atIndex:4];
    NSError *error = nil;
    id<MTLFunction> fn = [library newFunctionWithName:name
                                       constantValues:values
                                                error:&error];
    if (!fn)
      throw std::runtime_error(
          std::string("Metal function specialization failed: ") +
          (error ? error.localizedDescription.UTF8String : "unknown error"));
    return fn;
  }

  void createPipeline(bool area = false, bool shadows = false,
                      bool depthOnly = false) {
    auto &pipeline = shadows ? shadowedPipelines[area].opaque
                             : (area ? areaPipeline : this->pipeline);
    auto &opacityPipeline =
        shadows ? shadowedPipelines[area].opacity
                : (area ? areaOpacityPipeline : this->opacityPipeline);
    auto &transparentPipeline =
        shadows ? shadowedPipelines[area].transparent
                : (area ? areaTransparentPipeline : this->transparentPipeline);
    id<MTLFunction> vertexFn =
        [library newFunctionWithName:depthOnly ? @"camera_depth_vertex"
                                               : @"mesh_vertex"];
    id<MTLFunction> fragmentFn =
        specialized(depthOnly ? @"shadow_opacity_fragment" : @"mesh_fragment",
                    false, area, shadows);
    if (!vertexFn || !fragmentFn)
      throw std::runtime_error("Metal shader functions not found in library");

    MTLVertexDescriptor *vd = [[MTLVertexDescriptor alloc] init];
    // Per-vertex stream (buffer 0): position, color (ovr::Vertex layout).
    vd.attributes[0].format = MTLVertexFormatFloat3;
    vd.attributes[0].offset = offsetof(Vertex, position);
    vd.attributes[0].bufferIndex = 0;
    vd.attributes[1].format = MTLVertexFormatFloat3;
    vd.attributes[1].offset = offsetof(Vertex, color);
    vd.attributes[1].bufferIndex = 0;
    vd.layouts[0].stride = sizeof(Vertex);
    vd.layouts[0].stepFunction = MTLVertexStepFunctionPerVertex;
    // Per-instance stream (buffer 1): the four transform columns, then tint.
    for (uint32_t i = 0; i < 4; ++i) {
      vd.attributes[2 + i].format = MTLVertexFormatFloat4;
      vd.attributes[2 + i].offset = i * 16;
      vd.attributes[2 + i].bufferIndex = 1;
    }
    vd.attributes[6].format = MTLVertexFormatFloat4;
    vd.attributes[6].offset = offsetof(Instance, tint);
    vd.attributes[6].bufferIndex = 1;
    // Per-vertex normal.
    vd.attributes[7].format = MTLVertexFormatFloat3;
    vd.attributes[7].offset = offsetof(Vertex, normal);
    vd.attributes[7].bufferIndex = 0;
    // Per-instance lighting/material parameters used by the lit path.
    vd.attributes[8].format = MTLVertexFormatFloat4; // surface
    vd.attributes[8].offset = offsetof(Instance, surface);
    vd.attributes[8].bufferIndex = 1;
    vd.attributes[9].format = MTLVertexFormatFloat4; // emission
    vd.attributes[9].offset = offsetof(Instance, emission);
    vd.attributes[9].bufferIndex = 1;
    vd.attributes[13].format =
        MTLVertexFormatFloat4; // occlusion/opacity factors
    vd.attributes[13].offset = offsetof(Instance, occlusion);
    vd.attributes[13].bufferIndex = 1;
    // Texturing attributes.
    vd.attributes[10].format = MTLVertexFormatFloat2; // uv (per-vertex)
    vd.attributes[10].offset = offsetof(Vertex, uv);
    vd.attributes[10].bufferIndex = 0;
    vd.attributes[11].format = MTLVertexFormatInt4; // base/rough/metal/normal
    vd.attributes[11].offset = offsetof(Instance, baseTexture);
    vd.attributes[11].bufferIndex = 1;
    vd.attributes[12].format = MTLVertexFormatFloat4; // texture params
    vd.attributes[12].offset = offsetof(Instance, textureParams);
    vd.attributes[12].bufferIndex = 1;
    vd.attributes[14].format =
        MTLVertexFormatInt4; // occlusion/emissive/opacity
    vd.attributes[14].offset = offsetof(Instance, occlusionTexture);
    vd.attributes[14].bufferIndex = 1;
    vd.attributes[15].format = MTLVertexFormatFloat4;
    vd.attributes[15].offset = offsetof(Instance, pbr);
    vd.attributes[15].bufferIndex = 1;
    vd.layouts[1].stride = sizeof(Instance);
    vd.layouts[1].stepFunction = MTLVertexStepFunctionPerInstance;

    MTLRenderPipelineDescriptor *pd =
        [[MTLRenderPipelineDescriptor alloc] init];
    pd.vertexFunction = vertexFn;
    pd.fragmentFunction = fragmentFn;
    pd.vertexDescriptor = vd;
    pd.rasterSampleCount = samples;
    pd.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA8Unorm;
    pd.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;

    NSError *error = nil;
    if (depthOnly) {
      pd.colorAttachments[0].pixelFormat = MTLPixelFormatInvalid;
      cameraDepthPipeline =
          [device newRenderPipelineStateWithDescriptor:pd error:&error];
      if (!cameraDepthPipeline)
        throw std::runtime_error(
            "Failed to create Metal camera depth pipeline");
      pd.fragmentFunction = specialized(@"shadow_opacity_fragment", true);
      cameraDepthOpacityPipeline =
          [device newRenderPipelineStateWithDescriptor:pd error:&error];
      if (!cameraDepthOpacityPipeline)
        throw std::runtime_error(
            "Failed to create Metal camera depth opacity pipeline");
      return;
    }
    pipeline = [device newRenderPipelineStateWithDescriptor:pd error:&error];
    if (!pipeline)
      throw std::runtime_error(
          std::string("Failed to create Metal render pipeline: ") +
          (error ? error.localizedDescription.UTF8String : "unknown error"));

    // Cutout variant: same state, opacity-evaluating fragment (depth write on,
    // no blend). Sorted transparency blending arrives in M4.
    pd.fragmentFunction = specialized(@"mesh_fragment", true, area, shadows);
    opacityPipeline = [device newRenderPipelineStateWithDescriptor:pd
                                                             error:&error];
    if (!opacityPipeline)
      throw std::runtime_error(
          std::string("Failed to create Metal opacity pipeline: ") +
          (error ? error.localizedDescription.UTF8String : "unknown error"));

    // Transparent variant: same opacity fragment with alpha blending. Depth
    // write is disabled via depthTestState at encode time; depth test stays on.
    MTLRenderPipelineColorAttachmentDescriptor *ca = pd.colorAttachments[0];
    ca.blendingEnabled = YES;
    ca.sourceRGBBlendFactor = MTLBlendFactorSourceAlpha;
    ca.destinationRGBBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
    ca.rgbBlendOperation = MTLBlendOperationAdd;
    ca.sourceAlphaBlendFactor = MTLBlendFactorOne;
    ca.destinationAlphaBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
    ca.alphaBlendOperation = MTLBlendOperationAdd;
    transparentPipeline = [device newRenderPipelineStateWithDescriptor:pd
                                                                 error:&error];
    if (!transparentPipeline)
      throw std::runtime_error(
          std::string("Failed to create Metal transparent pipeline: ") +
          (error ? error.localizedDescription.UTF8String : "unknown error"));

    if (area || shadows)
      return;
    MTLDepthStencilDescriptor *dsd = [[MTLDepthStencilDescriptor alloc] init];
    dsd.depthCompareFunction = MTLCompareFunctionGreater;
    dsd.depthWriteEnabled = YES;
    depthState = [device newDepthStencilStateWithDescriptor:dsd];
    if (!depthState)
      throw std::runtime_error("Failed to create Metal depth-stencil state");
    // Public layered depth captures keep their forward projection and depth.
    dsd.depthCompareFunction = MTLCompareFunctionLess;
    captureDepthState = [device newDepthStencilStateWithDescriptor:dsd];
    if (!captureDepthState)
      throw std::runtime_error("Failed to create Metal capture depth state");
    dsd.depthCompareFunction = MTLCompareFunctionGreater;

    // Transparency tests depth but does not write it.
    dsd.depthWriteEnabled = NO;
    depthTestState = [device newDepthStencilStateWithDescriptor:dsd];
    if (!depthTestState)
      throw std::runtime_error("Failed to create Metal depth-test state");

    // Depth-only shadow pipeline: vertex transforms by the light matrix; no
    // fragment or color attachment. Reuses the same vertex descriptor.
    id<MTLFunction> shadowFn = [library newFunctionWithName:@"shadow_vertex"];
    if (!shadowFn)
      throw std::runtime_error("Metal shadow vertex function not found");
    MTLRenderPipelineDescriptor *sp =
        [[MTLRenderPipelineDescriptor alloc] init];
    sp.vertexFunction = shadowFn;
    sp.fragmentFunction = nil;
    sp.vertexDescriptor = vd;
    sp.rasterSampleCount = 1;
    sp.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
    shadowPipeline = [device newRenderPipelineStateWithDescriptor:sp
                                                            error:&error];
    if (!shadowPipeline)
      throw std::runtime_error(
          std::string("Failed to create Metal shadow pipeline: ") +
          (error ? error.localizedDescription.UTF8String : "unknown error"));

    // Cutout shadow variant: fragment discards below coverage so cutouts drop
    // out of the shadow map exactly as they do from the camera image.
    sp.vertexFunction = [library newFunctionWithName:@"shadow_opacity_vertex"];
    sp.fragmentFunction = specialized(@"shadow_opacity_fragment", true);
    if (!sp.vertexFunction)
      throw std::runtime_error(
          "Metal shadow opacity vertex function not found");
    shadowOpacityPipeline =
        [device newRenderPipelineStateWithDescriptor:sp error:&error];
    if (!shadowOpacityPipeline)
      throw std::runtime_error(
          std::string("Failed to create Metal shadow opacity pipeline: ") +
          (error ? error.localizedDescription.UTF8String : "unknown error"));

    MTLDepthStencilDescriptor *sdsd = [[MTLDepthStencilDescriptor alloc] init];
    sdsd.depthCompareFunction = MTLCompareFunctionLessEqual;
    sdsd.depthWriteEnabled = YES;
    shadowDepthState = [device newDepthStencilStateWithDescriptor:sdsd];
    if (!shadowDepthState)
      throw std::runtime_error("Failed to create Metal shadow depth state");
    sdsd.depthCompareFunction = MTLCompareFunctionGreaterEqual;
    reverseShadowDepthState = [device newDepthStencilStateWithDescriptor:sdsd];
    if (!reverseShadowDepthState)
      throw std::runtime_error("Failed to create Metal reversed shadow depth state");

    // SSAO depth/normal prepass: writes normalized world normals into an
    // RGBA16F target with full-resolution depth. Opaque + cutout variants.
    id<MTLFunction> aoVertexFn = [library newFunctionWithName:@"ao_vertex"];
    if (!aoVertexFn)
      throw std::runtime_error("Metal ao_vertex function not found");
    MTLRenderPipelineDescriptor *ap =
        [[MTLRenderPipelineDescriptor alloc] init];
    ap.vertexFunction = aoVertexFn;
    ap.vertexDescriptor = vd;
    ap.rasterSampleCount = 1;
    ap.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
    ap.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
    ap.fragmentFunction = specialized(@"ao_fragment", false);
    aoPipeline = [device newRenderPipelineStateWithDescriptor:ap error:&error];
    if (!aoPipeline)
      throw std::runtime_error(
          std::string("Failed to create Metal AO prepass pipeline: ") +
          (error ? error.localizedDescription.UTF8String : "unknown error"));
    ap.fragmentFunction = specialized(@"ao_fragment", true);
    aoOpacityPipeline = [device newRenderPipelineStateWithDescriptor:ap
                                                               error:&error];
    if (!aoOpacityPipeline)
      throw std::runtime_error(
          std::string("Failed to create Metal AO opacity prepass pipeline: ") +
          (error ? error.localizedDescription.UTF8String : "unknown error"));

    // SSAO + depth-aware blur compute pipelines.
    id<MTLFunction> clusterFn =
        [library newFunctionWithName:@"assign_clusters"];
    clusterPipeline = [device newComputePipelineStateWithFunction:clusterFn
                                                            error:&error];
    if (!clusterPipeline)
      throw std::runtime_error("Metal cluster pipeline creation failed");
    auto clusterCompute = [&](NSString *name) {
      auto fn = [library newFunctionWithName:name];
      auto pipeline = [device newComputePipelineStateWithFunction:fn
                                                            error:&error];
      if (!pipeline)
        throw std::runtime_error("Metal cluster compute creation failed");
      return pipeline;
    };
    clusterCountPipeline = clusterCompute(@"count_clusters");
    clusterPrefixPipeline = clusterCompute(@"prefix_clusters");
    clusterGroupsPipeline = clusterCompute(@"prefix_cluster_groups");
    id<MTLFunction> ssaoFn = [library newFunctionWithName:@"ssao"];
    id<MTLFunction> blurFn = [library newFunctionWithName:@"ao_blur"];
    if (!ssaoFn || !blurFn)
      throw std::runtime_error("Metal SSAO compute functions not found");
    ssaoPipeline = [device newComputePipelineStateWithFunction:ssaoFn
                                                         error:&error];
    if (!ssaoPipeline)
      throw std::runtime_error(
          std::string("Failed to create Metal SSAO pipeline: ") +
          (error ? error.localizedDescription.UTF8String : "unknown error"));
    aoBlurPipeline = [device newComputePipelineStateWithFunction:blurFn
                                                           error:&error];
    if (!aoBlurPipeline)
      throw std::runtime_error(
          std::string("Failed to create Metal AO blur pipeline: ") +
          (error ? error.localizedDescription.UTF8String : "unknown error"));
  }

  void makeTargets(Slot &slot) {
    MTLTextureDescriptor *color = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
                                     width:width
                                    height:height
                                 mipmapped:NO];
    color.usage = MTLTextureUsageRenderTarget |
                  (scalePercent != 100 ? MTLTextureUsageShaderRead : 0);
    color.storageMode = MTLStorageModePrivate;
    slot.color = [device newTextureWithDescriptor:color];

    MTLTextureDescriptor *depth = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatDepth32Float
                                     width:width
                                    height:height
                                 mipmapped:NO];
    depth.usage = MTLTextureUsageRenderTarget |
                  (scalePercent != 100 ? MTLTextureUsageShaderRead : 0);
    depth.storageMode = MTLStorageModePrivate;
    slot.depth = [device newTextureWithDescriptor:depth];

    if (!slot.color || !slot.depth)
      throw std::runtime_error("Metal render target allocation failed");
    // Readback buffers are (re)created lazily when a capture is requested.
    slot.readback = nil;
    slot.gpuColor = nil;
    slot.depthReadback = nil;
    slot.serial = 0;
  }

  // Full-res depth/normal prepass targets plus half-res AO storage. Rebuilt on
  // size change; only touched when SSAO is enabled.
  void ensureAoTargets(Slot &slot) {
    if (slot.aoDepth && slot.aoDepth.width == width &&
        slot.aoDepth.height == height)
      return;
    const uint32_t halfW = (width + 1) / 2, halfH = (height + 1) / 2;
    auto make = [&](MTLPixelFormat format, uint32_t w, uint32_t h,
                    MTLTextureUsage usage) -> id<MTLTexture> {
      MTLTextureDescriptor *d =
          [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                                                             width:w
                                                            height:h
                                                         mipmapped:NO];
      d.usage = usage;
      d.storageMode = MTLStorageModePrivate;
      id<MTLTexture> t = [device newTextureWithDescriptor:d];
      if (!t)
        throw std::runtime_error("Metal AO target allocation failed");
      return t;
    };
    const MTLTextureUsage attachment =
        MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    const MTLTextureUsage storage =
        MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
    slot.aoDepth = make(MTLPixelFormatDepth32Float, width, height, attachment);
    slot.aoNormal = make(MTLPixelFormatRGBA16Float, width, height, attachment);
    slot.aoRaw = make(MTLPixelFormatR32Float, halfW, halfH, storage);
    slot.aoBlur = make(MTLPixelFormatR32Float, halfW, halfH, storage);
  }

  void waitSlot(Slot &slot) {
    if (slot.inflight) {
      [slot.inflight waitUntilCompleted];
      // GPUStartTime/GPUEndTime are valid once the command buffer completes.
      slot.gpuMilliseconds =
          (slot.inflight.GPUEndTime - slot.inflight.GPUStartTime) * 1000.0;
      slot.inflight = nil;
    }
  }
};

MetalBackend::MetalBackend(const RendererOptions &options)
    : impl(std::make_unique<Impl>(options)) {}
MetalBackend::~MetalBackend() {
  for (auto &slot : impl->slots)
    impl->waitSlot(slot);
}

const std::string &MetalBackend::deviceName() const { return impl->name; }

BackendCapabilities MetalBackend::capabilities() const noexcept {
  return BackendCapabilities{.gpuCapture = true,
                             .gpuTimestamps = true,
                             .framesInFlight = kFrameCount,
                             .depthCapture = true};
}

void MetalBackend::resize(uint32_t width, uint32_t height) {
  auto &p = *impl;
  if (!width || !height || width > kMaxDimension || height > kMaxDimension)
    throw std::invalid_argument("Invalid output dimensions");
  if (width == p.outputWidth && height == p.outputHeight)
    return;
  for (auto &slot : p.slots)
    p.waitSlot(slot);
  p.width = detail::renderExtent(width, p.scalePercent);
  p.height = detail::renderExtent(height, p.scalePercent);
  p.outputWidth = width;
  p.outputHeight = height;
  for (auto &slot : p.slots) {
    slot.readback = nil;
    slot.depthReadback = nil;
    p.makeTargets(slot);
  }
}

void MetalBackend::upload(std::span<const Vertex> v,
                          std::span<const uint32_t> idx) {
  const GeometryChunk chunk{v, idx};
  uploadChunks(std::span(&chunk, 1));
}

void MetalBackend::uploadChunks(std::span<const GeometryChunk> chunks) {
  auto &p = *impl;
  size_t vertexCount = 0, indexCount = 0;
  for (const auto &chunk : chunks) {
    if (chunk.vertices.size() > UINT32_MAX - vertexCount ||
        chunk.indices.size() > UINT32_MAX - indexCount)
      throw std::invalid_argument("Geometry exceeds 32-bit limits");
    vertexCount += chunk.vertices.size();
    indexCount += chunk.indices.size();
  }
  if (!vertexCount && !indexCount) {
    for (auto &slot : p.slots)
      p.waitSlot(slot);
    p.vertices = nil;
    p.indices = nil;
    p.indexCount = 0;
    p.shadowScene.upload(chunks);
    return;
  }
  if (!vertexCount || !indexCount || indexCount % 3)
    throw std::invalid_argument("Expected indexed triangles");
  for (const auto &chunk : chunks)
    for (auto i : chunk.indices)
      if (i >= vertexCount)
        throw std::invalid_argument("Index outside vertex array");

  for (auto &slot : p.slots)
    p.waitSlot(slot);

  id<MTLBuffer> vertexBuffer =
      makeShared(p.device, vertexCount * sizeof(Vertex));
  id<MTLBuffer> indexBuffer =
      makeShared(p.device, indexCount * sizeof(uint32_t));
  auto *vertexBytes = static_cast<uint8_t *>(vertexBuffer.contents);
  auto *indexBytes = static_cast<uint8_t *>(indexBuffer.contents);
  size_t vertexOffset = 0, indexOffset = 0;
  for (const auto &chunk : chunks) {
    const auto vspan = std::as_bytes(chunk.vertices);
    std::memcpy(vertexBytes + vertexOffset, vspan.data(), vspan.size());
    vertexOffset += vspan.size();
    const auto ispan = std::as_bytes(chunk.indices);
    std::memcpy(indexBytes + indexOffset, ispan.data(), ispan.size());
    indexOffset += ispan.size();
  }
  p.vertices = vertexBuffer;
  p.indices = indexBuffer;
  p.indexCount = uint32_t(indexCount);
  p.shadowScene.upload(chunks);
}

void MetalBackend::uploadTextures(std::span<const Texture> input) {
  auto &p = *impl;
  p.shadowScene.invalidate();
  if (input.size() > kMaxTextures)
    throw std::invalid_argument("Texture array exceeds device limit");

  // Build the new set into a temporary; only swap on full success so a rejected
  // upload leaves the resident textures intact (per the contract).
  std::vector<id<MTLTexture>> images;
  images.reserve(input.size());
  id<MTLCommandBuffer> mipCmd = nil;
  id<MTLBlitCommandEncoder> mipBlit = nil;

  for (const auto &t : input) {
    if (!t.bytesPerPixel() || !t.width || !t.height || t.width > kMaxDimension ||
        t.height > kMaxDimension ||
        uint64_t(t.width) * t.height * t.bytesPerPixel() != t.rgba.size())
      throw std::invalid_argument("Invalid texture dimensions or byte count");

    if (t.format != TextureFormat::Rgba8 && t.srgb)
      throw std::invalid_argument("Floating point textures must be linear");
    if (t.format == TextureFormat::Rgba32Float &&
        !p.device.supports32BitFloatFiltering)
      throw std::runtime_error("Device cannot filter RGBA32Float textures");
    uint32_t levels = 1;
    for (uint32_t d = std::max(t.width, t.height); d > 1; d >>= 1)
      ++levels;
    size_t mipBytes = 0;
    for (uint32_t w = t.width, h = t.height; w > 1 || h > 1;) {
      w = std::max(1u, w / 2);
      h = std::max(1u, h / 2);
      mipBytes += size_t(w) * h * t.bytesPerPixel();
    }
    if (!t.mips.empty() && t.mips.size() != mipBytes)
      throw std::invalid_argument("Incomplete precomputed texture mip chain");

    MTLTextureDescriptor *td = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:(t.format == TextureFormat::Rgba32Float
                                                ? MTLPixelFormatRGBA32Float
                                            : t.format == TextureFormat::Rgba16Float
                                                ? MTLPixelFormatRGBA16Float
                                            : t.srgb
                                                ? MTLPixelFormatRGBA8Unorm_sRGB
                                                : MTLPixelFormatRGBA8Unorm)
                                     width:t.width
                                    height:t.height
                                 mipmapped:(levels > 1)];
    td.mipmapLevelCount = levels;
    td.usage = MTLTextureUsageShaderRead;
    td.storageMode = MTLStorageModeShared;
    id<MTLTexture> texture = [p.device newTextureWithDescriptor:td];
    if (!texture)
      throw std::runtime_error("Metal texture allocation failed");

    [texture replaceRegion:MTLRegionMake2D(0, 0, t.width, t.height)
               mipmapLevel:0
                 withBytes:t.rgba.data()
               bytesPerRow:size_t(t.width) * t.bytesPerPixel()];

    if (!t.mips.empty()) {
      size_t offset = 0;
      for (uint32_t level = 1; level < levels; ++level) {
        uint32_t w = std::max(1u, t.width >> level);
        uint32_t h = std::max(1u, t.height >> level);
        [texture replaceRegion:MTLRegionMake2D(0, 0, w, h)
                   mipmapLevel:level
                     withBytes:t.mips.data() + offset
                   bytesPerRow:size_t(w) * t.bytesPerPixel()];
        offset += size_t(w) * h * t.bytesPerPixel();
      }
    } else if (levels > 1) {
      if (!mipCmd) {
        mipCmd = [p.queue commandBuffer];
        mipBlit = [mipCmd blitCommandEncoder];
      }
      [mipBlit generateMipmapsForTexture:texture];
    }
    images.push_back(texture);
  }

  if (mipBlit) {
    [mipBlit endEncoding];
    [mipCmd commit];
    [mipCmd waitUntilCompleted];
  }

  p.residentTextures = std::move(images);
  p.textureCount = uint32_t(input.size());
}

void MetalBackend::uploadLights(std::span<const Light> lights) {
  if (std::any_of(lights.begin(), lights.end(), [](const auto& l) {return bool(l.photometry);}))
    throw std::invalid_argument("Photometric lights are not yet supported by Metal");
  auto prepared = detail::prepareLights(lights);
  if (impl->lightRevision == UINT64_MAX)
    throw std::overflow_error("Light revision exhausted");
  impl->lights = std::move(prepared);
  ++impl->lightRevision;
}

DepthCapture MetalBackend::captureDepth(const DepthCaptureRequest &request) {
  auto &p = *impl;
  detail::DepthCaptureScene scene(request, p.indexCount, p.textureCount);
  const auto instances = scene.instances;
  if (!p.cameraDepthPipeline || !p.cameraDepthOpacityPipeline)
    p.createPipeline(false, false, true);
  if (instances.size() > p.captureInstanceCapacity) {
    const size_t capacity =
        std::max(instances.size(), p.captureInstanceCapacity * 2);
    p.captureInstances = makeShared(p.device, capacity * sizeof(Instance));
    p.captureInstanceCapacity = capacity;
  }
  copyInstances(p.captureInstances.contents, instances);
  auto descriptor = [[MTLTextureDescriptor alloc] init];
  descriptor.textureType = MTLTextureType2DArray;
  descriptor.pixelFormat = MTLPixelFormatDepth32Float;
  descriptor.width = request.width;
  descriptor.height = request.height;
  descriptor.arrayLength = request.viewProjections.size();
  descriptor.storageMode = MTLStorageModePrivate;
  descriptor.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
  auto output = std::make_shared<MetalDepthStorage>();
  output->texture = [p.device newTextureWithDescriptor:descriptor];
  output->queue = p.queue;
  if (!output->texture)
    throw std::runtime_error("Metal depth capture allocation failed");
  id<MTLTexture> __unsafe_unretained table[kMaxTextures];
  for (uint32_t i = 0; i < kMaxTextures; ++i)
    table[i] = i < p.textureCount ? p.residentTextures[i] : p.dummyTexture;
  std::vector<WorldBounds> bounds;
  bounds.reserve(scene.draws.size());
  for (const auto &item : scene.draws)
    bounds.emplace_back(item.draw, instances.transform(item.draw.firstInstance));
  auto command = [p.queue commandBuffer];
  if (!command)
    throw std::runtime_error("Metal depth capture command allocation failed");
  for (uint32_t layer = 0; layer < request.viewProjections.size(); ++layer) {
    auto pass = [MTLRenderPassDescriptor renderPassDescriptor];
    pass.depthAttachment.texture = output->texture;
    pass.depthAttachment.slice = layer;
    pass.depthAttachment.loadAction = MTLLoadActionClear;
    pass.depthAttachment.storeAction = MTLStoreActionStore;
    pass.depthAttachment.clearDepth = 1;
    auto encoder = [command renderCommandEncoderWithDescriptor:pass];
    if (!encoder)
      throw std::runtime_error("Metal depth capture encoder allocation failed");
    [encoder setViewport:(MTLViewport){0, 0, double(request.width),
                                       double(request.height), 0, 1}];
    [encoder setDepthStencilState:p.captureDepthState];
    const auto &matrix = request.viewProjections[layer];
    [encoder setVertexBytes:matrix.data() length:sizeof(matrix) atIndex:2];
    if (p.indexCount) {
      [encoder setVertexBuffer:p.vertices offset:0 atIndex:0];
      [encoder setVertexBuffer:p.captureInstances offset:0 atIndex:1];
      [encoder setFragmentTextures:table
                         withRange:NSMakeRange(0, kMaxTextures)];
      [encoder setFragmentSamplerState:p.sampler atIndex:0];
    }
    const Frustum frustum(matrix);
    id<MTLRenderPipelineState> current = nil;
    scene.visit(
        [&](size_t index) {
          return p.frustumCull && frustum.outside(bounds[index]);
        },
        [&](const detail::DepthCaptureScene::Item &item) {
          const auto pipeline = item.opacity ? p.cameraDepthOpacityPipeline
                                             : p.cameraDepthPipeline;
          if (pipeline != current) {
            [encoder setRenderPipelineState:pipeline];
            current = pipeline;
          }
          const auto &draw = item.draw;
          [encoder setCullMode:draw.cullBackFaces ? MTLCullModeBack
                                                  : MTLCullModeNone];
          [encoder setFrontFacingWinding:draw.frontFaceClockwise
                                             ? MTLWindingClockwise
                                             : MTLWindingCounterClockwise];
          [encoder
              drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                         indexCount:draw.indexCount
                          indexType:MTLIndexTypeUInt32
                        indexBuffer:p.indices
                  indexBufferOffset:size_t(draw.firstIndex) * sizeof(uint32_t)
                      instanceCount:draw.instanceCount
                         baseVertex:0
                       baseInstance:draw.firstInstance];
        });
    [encoder endEncoding];
  }
  [command commit];
  [command waitUntilCompleted];
  if (command.status == MTLCommandBufferStatusError)
    throw std::runtime_error("Metal depth capture command failed");
  return {
      request.width, request.height, uint32_t(request.viewProjections.size()),
      (command.GPUEndTime - command.GPUStartTime) * 1000, std::move(output)};
}

Frame MetalBackend::submit(const FrameRequest &input) {
  auto request = input;
  request.resetHistory |= request.resetScene;
  request.viewProjection = detail::reverseCameraDepth(input.viewProjection);
  if (request.dmaBufCapture)
    throw std::invalid_argument("DMA-BUF capture requires Vulkan on Linux");
  if (request.meshEdges.style.enabled)
    throw std::invalid_argument("Mesh edge rendering is not supported by Metal");
  if (request.wireframe.enabled)
    throw std::invalid_argument("Wireframe is not implemented by Metal");
  if (!request.debugLines.empty())
    throw std::invalid_argument("Debug lines are not implemented by Metal");
  if (!request.selection.groups.empty())
    throw std::invalid_argument("GPU selection outlines are not implemented by Metal");
  if (request.motionReadback)
    throw std::invalid_argument("Surface motion readback is not implemented by Metal");
  if (request.environmentVisibility.enabled && detail::environmentVisibilityEnabled(request.effects))
    throw std::runtime_error("Metal environment visibility is not implemented");
  const bool lit = detail::lit(request.effects);
  const bool renderShadows = request.effects.shading == ShadingMode::Lit && request.effects.shadows;
  const auto lighting = detail::applyRenderEffects(request.lighting, request.effects);
  auto &p = *impl;
  const bool depthOnly = request.depthOnly;
  if (depthOnly && (request.colorReadback || request.gpuCapture))
    throw std::invalid_argument("Depth-only frames cannot capture color");
  const auto &matrix = request.viewProjection;
  const bool capture = request.colorReadback;
  const bool captureDepth = request.depthReadback;

  auto instances = request.instanceView();
  const bool areaLights = !depthOnly && lit && p.lights.rectangles > 0;
  const bool shadowLights =
      !depthOnly && renderShadows &&
      std::any_of(p.lights.records.begin(), p.lights.records.end(),
                  [](const auto &l) { return l.axisU[3] < 0; });
  auto &variant = p.shadowedPipelines[areaLights];
  auto &scenePipeline = depthOnly ? p.cameraDepthPipeline
                        : shadowLights
                            ? variant.opaque
                            : (areaLights ? p.areaPipeline : p.pipeline);
  auto &sceneOpacityPipeline =
      depthOnly      ? p.cameraDepthOpacityPipeline
      : shadowLights ? variant.opacity
                     : (areaLights ? p.areaOpacityPipeline : p.opacityPipeline);
  auto &sceneTransparentPipeline =
      shadowLights
          ? variant.transparent
          : (areaLights ? p.areaTransparentPipeline : p.transparentPipeline);
  if (!scenePipeline || (depthOnly && !sceneOpacityPipeline))
    p.createPipeline(areaLights, shadowLights, depthOnly);
  detail::validateEnvironmentLighting(lighting, p.textureCount);
  if (lighting.environmentControl[3] != 0 && lighting.environmentDiffuseControl[0] >= 0)
    for (unsigned i = 0; i < 2; ++i) {
      const auto texture = p.residentTextures[size_t(lighting.environmentDiffuseControl[i])];
      detail::validateIrradianceTexture(uint32_t(texture.width), uint32_t(texture.height));
    }
  const Instance identity;
  if (instances.empty())
    instances = InstanceView(std::span(&identity, 1));
  if (instances.size() > UINT32_MAX)
    throw std::invalid_argument("Too many instances");

  auto draws = request.draws;
  Draw defaultDraw{0, p.indexCount, 0, uint32_t(instances.size())};
  if (draws.empty() && p.indexCount)
    draws = std::span(&defaultDraw, 1);
  for (auto draw : draws)
    if (draw.firstIndex > p.indexCount ||
        draw.indexCount > p.indexCount - draw.firstIndex ||
        draw.indexCount % 3 || draw.firstInstance > instances.size() ||
        draw.instanceCount > instances.size() - draw.firstInstance)
      throw std::invalid_argument(
          "Draw range exceeds uploaded geometry or supplied instances");
  for (const auto &instance : instances.records()) {
    for (auto index : {instance.baseTexture, instance.roughnessTexture,
                       instance.metallicTexture, instance.normalTexture,
                       instance.occlusionTexture, instance.emissiveTexture,
                       instance.opacityTexture})
      if (!ovr::detail::validMaterialTexture(index, p.textureCount))
        throw std::invalid_argument("Texture index outside resident array");
    if (!(instance.occlusion >= 0 && instance.occlusion <= 1))
      throw std::invalid_argument("Occlusion outside [0,1]");
    // The metallic channel may carry a constant blend's scale above 4 (adapter materials.cpp).
    if (!(instance.textureParams[0] >= 0 && instance.textureParams[0] <= 3) ||
        !(instance.textureParams[1] >= 0 && instance.textureParams[1] <= 3 + 4 * 1000 &&
          instance.textureParams[1] == std::floor(instance.textureParams[1])))
      throw std::invalid_argument("Texture channel outside RGBA");
    if (!ovr::detail::validPackedTexture(instance.pbr[3], p.textureCount))
      throw std::invalid_argument("PBR texture index outside resident array");
    for (int c = 0; c < 3; ++c)
      if (!std::isfinite(instance.pbr[c]))
        throw std::invalid_argument("Non-finite PBR parameter");
    if (instance.opacityChannel < 0 || instance.opacityChannel > 3)
      throw std::invalid_argument("Opacity channel outside RGBA");
    if (!std::isfinite(instance.opacity) ||
        !std::isfinite(instance.opacityThreshold) ||
        !std::isfinite(instance.tint[3]))
      throw std::invalid_argument("Non-finite opacity parameter");
  }

  // Resolve draws to per-instance cull/winding/pipeline state when they need
  // back-face culling, opacity, or bounds culling; otherwise keep them whole
  // (the common fast path). Camera-visible and shadow-casting instances go to
  // separate lists so an offscreen caster still shadows the visible scene.
  const bool shadowEnabled =
      !depthOnly && lighting.shadowParams[2] > 0.5f;
  const bool sortOpaque = shadowLights && areaLights;
  const Frustum cameraFrustum(matrix),
      shadowFrustum(lighting.shadowMatrix);
  std::vector<ResolvedDraw> cameraDraws, shadowDraws;
  for (auto draw : draws) {
    if (!draw.indexCount)
      continue;
    bool anyOpacity = false;
    for (uint32_t j = 0; j < draw.instanceCount; ++j)
      anyOpacity |= needsOpacity(instances.material(draw.firstInstance + j));
    const bool cullable = p.frustumCull && bounded(draw);
    if (!draw.cullBackFaces && !anyOpacity && !cullable) {
      const ResolvedDraw whole{draw.firstIndex,
                               draw.indexCount,
                               draw.firstInstance,
                               draw.instanceCount,
                               false,
                               draw.frontFaceClockwise,
                               false,
                               false,
                               sortOpaque
                                   ? detail::opaqueDrawDepth(draw, instances, matrix)
                                   : 0};
      cameraDraws.push_back(whole);
      if (shadowEnabled)
        shadowDraws.push_back(whole);
      continue;
    }
    for (uint32_t j = 0; j < draw.instanceCount; ++j) {
      const uint32_t idx = draw.firstInstance + j;
      const auto &inst = instances.material(idx);
      const auto &transform = instances.transform(idx);
      if (inst.opacity <= 0 || inst.tint[3] <= 0)
        continue;
      bool cw = draw.frontFaceClockwise;
      if (draw.cullBackFaces && transformDeterminant(transform) < 0)
        cw = !cw;
      const ResolvedDraw rd{draw.firstIndex,
                            draw.indexCount,
                            idx,
                            1,
                            draw.cullBackFaces,
                            cw,
                            needsOpacity(inst),
                            isTransparent(inst),
                            sortOpaque
                                ? detail::opaqueInstanceDepth(draw, inst, transform, input.viewProjection)
                                : 0};
      const WorldBounds worldBounds(draw, transform);
      if (shadowEnabled && !isTransparent(inst) && !(cullable && shadowFrustum.outside(worldBounds)))
        shadowDraws.push_back(rd);
      if (!(cullable && cameraFrustum.outside(worldBounds)))
        cameraDraws.push_back(rd);
    }
  }

  // Order translucent instances back-to-front by their projected sort center.
  std::vector<TransparentDraw> transparent;
  for (const auto &r : cameraDraws) {
    if (depthOnly || !r.transparent)
      continue;
    const auto &inst = instances.material(r.firstInstance);
    const auto &transform = instances.transform(r.firstInstance);
    float world[4];
    for (int c = 0; c < 4; ++c) {
      world[c] = transform[12 + c];
      for (int k = 0; k < 3; ++k)
        world[c] += transform[4 * k + c] * inst.sortCenter[k];
    }
    float z = 0, w = 0;
    for (int k = 0; k < 4; ++k) {
      z += input.viewProjection[4 * k + 2] * world[k];
      w += input.viewProjection[4 * k + 3] * world[k];
    }
    const float depth = w != 0 ? z / w : 0;
    transparent.push_back({r.firstIndex, r.indexCount, r.firstInstance, r.cull,
                           r.frontClockwise, w != 0 && std::isfinite(depth),
                           depth});
  }
  std::stable_sort(transparent.begin(), transparent.end(),
                   [](const TransparentDraw &a, const TransparentDraw &b) {
                     if (a.finite != b.finite)
                       return a.finite;
                     return a.finite && a.depth > b.depth;
                   });

  // The separate translucent list above retains its back-to-front order.
  // This matches Vulkan's early-depth optimization for soft area shadows.
  if (sortOpaque)
    std::stable_sort(cameraDraws.begin(), cameraDraws.end(),
                     [](const ResolvedDraw &a, const ResolvedDraw &b) {
                       return a.depth < b.depth;
                     });

  const uint32_t slotIndex = uint32_t(p.serial % kFrameCount);
  auto &slot = p.slots[slotIndex];
  p.waitSlot(slot);

  if (instances.size() > slot.instanceCapacity) {
    size_t capacity = std::max(instances.size(), slot.instanceCapacity * 2);
    slot.instances = makeShared(p.device, capacity * sizeof(Instance));
    slot.instanceCapacity = capacity;
  }
  copyInstances(slot.instances.contents, instances);

  const size_t colorBytes = size_t(p.outputWidth) * p.outputHeight * 4;
  if (capture && !slot.readback)
    slot.readback = makeShared(p.device, colorBytes);
  if (captureDepth && !slot.depthReadback)
    slot.depthReadback = makeShared(p.device, colorBytes);
  if (p.spatialPipeline && request.gpuCapture && !slot.gpuColor)
    slot.gpuColor = makeShared(p.device, colorBytes);

  if (shadowEnabled && !slot.shadow) {
    MTLTextureDescriptor *sd = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatDepth32Float
                                     width:Impl::kShadowSize
                                    height:Impl::kShadowSize
                                 mipmapped:NO];
    sd.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    sd.storageMode = MTLStorageModePrivate;
    slot.shadow = [p.device newTextureWithDescriptor:sd];
    if (!slot.shadow)
      throw std::runtime_error("Metal shadow map allocation failed");
  }

  const bool aoEnabled = !depthOnly && lighting.ssao[0] > 0 &&
                         lighting.ssao[3] > 0;
  FrameLightingData frameLighting{lighting, matrix, {}};
  if (aoEnabled) {
    p.ensureAoTargets(slot);
  }
  detail::ClusterParams clusters{};
  detail::ShadowMatrix forwardCameraInverse{};
  if (!depthOnly && lit && !p.lights.records.empty()) {
    frameLighting.inverseViewProjection = inverseMatrix(matrix);
    forwardCameraInverse = inverseMatrix(input.viewProjection);
    clusters = detail::prepareClusters(input.viewProjection,
                                       forwardCameraInverse,
                                       p.width, p.height, p.lights);
  }
  const bool localLights = clusters.counts[0] > clusters.counts[1];
  const size_t clusterCount =
      localLights
          ? size_t(clusters.grid[0]) * clusters.grid[1] * clusters.grid[2]
          : 1;
  const bool rebuildClusters =
      localLights &&
      (slot.clusterRevision != p.lightRevision ||
       std::memcmp(&slot.assignedClusters, &clusters, sizeof(clusters)) != 0);
  const size_t lightCount = std::max<size_t>(1, p.lights.records.size());
  if (lightCount > slot.lightCapacity) {
    slot.lights =
        makeShared(p.device, lightCount * sizeof(detail::LightRecord));
    slot.lightCapacity = lightCount;
    slot.lightRevision = 0;
  }
  if (clusterCount > slot.clusterCapacity) {
    auto counts = makeShared(
        p.device, (2 * clusterCount + (clusterCount + 255) / 256) * 4);
    auto indices = makeShared(p.device, clusterCount * 64 * 4);
    slot.clusterCounts = counts;
    slot.clusterIndices = indices;
    slot.clusterCapacity = clusterCount;
  }
  if (slot.lightRevision != p.lightRevision || (slot.lightRecordsShadowed && !shadowLights)) {
    if (!p.lights.records.empty())
      std::memcpy(slot.lights.contents, p.lights.records.data(),
                  p.lights.records.size() * sizeof(detail::LightRecord));
    slot.lightRevision = p.lightRevision;
  }
  detail::ShadowPlan shadows;
  const bool authoredShadows =
      !depthOnly && renderShadows &&
      std::any_of(p.lights.records.begin(), p.lights.records.end(),
                  [](const auto &l) { return l.axisU[3] < 0; });
  if (authoredShadows) {
    p.shadowScene.update(instances, draws);
    // Cascade fitting uses the public near=0/far=1 endpoints, matching the
    // forward cluster distances rather than internal reversed raster depth.
    shadows = detail::prepareShadows(p.lights, p.shadowScene, clusters,
                                     forwardCameraInverse,
                                     p.areaMultiview);
    if (!shadows.lights.empty())
      std::memcpy(slot.lights.contents, shadows.lights.data(),
                  shadows.lights.size() * sizeof(detail::LightRecord));
  }
  slot.lightRecordsShadowed = authoredShadows && !shadows.lights.empty();
  if (!depthOnly)
    p.shadowViews.update(p.shadowScene, shadows);
  if (!slot.shadowParameters)
    slot.shadowParameters = makeShared(p.device, sizeof(shadows.matrices));
  std::memcpy(slot.shadowParameters.contents, shadows.matrices.data(),
              sizeof(shadows.matrices));
  if (!slot.lightAtlas ||
      (shadows.count && slot.lightAtlas.width != shadows.tileSize)) {
    MTLTextureDescriptor *descriptor = [[MTLTextureDescriptor alloc] init];
    descriptor.textureType = MTLTextureType2DArray;
    descriptor.pixelFormat = MTLPixelFormatDepth32Float;
    descriptor.width = descriptor.height = shadows.count ? shadows.tileSize : 1;
    descriptor.arrayLength =
        shadows.count ? (detail::shadowAtlasSize / shadows.tileSize) *
                            (detail::shadowAtlasSize / shadows.tileSize)
                      : 1;
    descriptor.storageMode = MTLStorageModePrivate;
    descriptor.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    slot.lightAtlas = [p.device newTextureWithDescriptor:descriptor];
    if (!slot.lightAtlas)
      throw std::runtime_error("Metal light shadow atlas allocation failed");
    slot.shadowViewCount = 0;
    slot.shadowSceneRevision = 0;
  }
  if (shadows.count &&
      (!p.staticShadowAtlas || p.staticShadowAtlas.width != shadows.tileSize)) {
    auto descriptor = [[MTLTextureDescriptor alloc] init];
    descriptor.textureType = MTLTextureType2DArray;
    descriptor.pixelFormat = MTLPixelFormatDepth32Float;
    descriptor.width = descriptor.height = shadows.tileSize;
    descriptor.arrayLength = (detail::shadowAtlasSize / shadows.tileSize) *
                             (detail::shadowAtlasSize / shadows.tileSize);
    descriptor.storageMode = MTLStorageModePrivate;
    descriptor.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    p.staticShadowAtlas = [p.device newTextureWithDescriptor:descriptor];
    if (!p.staticShadowAtlas)
      throw std::runtime_error("Metal static shadow cache allocation failed");
  }
  std::vector<uint32_t> dirtyStaticViews;
  for (uint32_t i = 0; i < shadows.count; ++i)
    if (p.staticShadowTileSize != shadows.tileSize ||
        (p.selectiveShadowViews
             ? p.staticShadowEpochs[i] != p.shadowViews.staticEpochs[i]
             : p.staticShadowRevision != p.shadowScene.staticRevision) ||
        i >= p.staticShadowViewCount ||
        p.staticShadowMatrices[i] != shadows.matrices[i] ||
        p.staticShadowDepth[i] != shadows.depth[i])
      dirtyStaticViews.push_back(i);
  std::vector<uint32_t> dirtyShadowViews;
  for (uint32_t i = 0; i < shadows.count; ++i)
    if (slot.lightAtlasTileSize != shadows.tileSize ||
        (p.selectiveShadowViews
             ? slot.shadowEpochs[i] != p.shadowViews.epochs[i]
             : slot.shadowSceneRevision != p.shadowScene.revision) ||
        i >= slot.shadowViewCount ||
        slot.shadowMatrices[i] != shadows.matrices[i] ||
        slot.shadowDepth[i] != shadows.depth[i])
      dirtyShadowViews.push_back(i);
  // AO uses eye-relative positions; CPU cluster/shadow planning above keeps
  // the original world-space inverse and main lighting retains the world eye.
  if (aoEnabled) {
    frameLighting.viewProjection = detail::aoRelativeProjection(matrix, lighting.eye);
    frameLighting.inverseViewProjection = inverseMatrix(frameLighting.viewProjection);
  }
  // The main fragment gates screen occlusion on ssao.x; zero it when the
  // prepass did not run so it never samples the disabled/dummy AO texture.
  Lighting mainLighting = lighting;
  if (!aoEnabled)
    mainLighting.ssao[0] = 0;

  MTLRenderPassDescriptor *pass =
      [MTLRenderPassDescriptor renderPassDescriptor];
  if (!depthOnly) {
    pass.colorAttachments[0].texture = slot.color;
    pass.colorAttachments[0].loadAction = MTLLoadActionClear;
    pass.colorAttachments[0].storeAction = MTLStoreActionStore;
    const auto &bg = lighting.background;
    pass.colorAttachments[0].clearColor =
        MTLClearColorMake(bg[0], bg[1], bg[2], bg[3]);
  }
  pass.depthAttachment.texture = slot.depth;
  pass.depthAttachment.loadAction = MTLLoadActionClear;
  pass.depthAttachment.clearDepth = 0.0;
  pass.depthAttachment.storeAction =
      captureDepth ? MTLStoreActionStore : MTLStoreActionDontCare;

  id<MTLCommandBuffer> cmd = [p.queue commandBuffer];
  if (rebuildClusters) {
    auto clearCounts = [&] {
      id<MTLBlitCommandEncoder> clear = [cmd blitCommandEncoder];
      [clear fillBuffer:slot.clusterCounts
                  range:NSMakeRange(0, clusterCount * 4)
                  value:0];
      [clear endEncoding];
    };
    auto dispatch = [&](id<MTLComputePipelineState> pipeline, size_t groups,
                        size_t threads) {
      id<MTLComputeCommandEncoder> assign = [cmd computeCommandEncoder];
      [assign setComputePipelineState:pipeline];
      [assign setBytes:&clusters length:sizeof(clusters) atIndex:0];
      [assign setBuffer:slot.lights offset:0 atIndex:1];
      [assign setBuffer:slot.clusterCounts offset:0 atIndex:2];
      [assign setBuffer:slot.clusterIndices offset:0 atIndex:3];
      [assign dispatchThreadgroups:MTLSizeMake(groups, 1, 1)
             threadsPerThreadgroup:MTLSizeMake(threads, 1, 1)];
      [assign endEncoding];
    };
    clearCounts();
    dispatch(p.clusterCountPipeline, clusters.counts[0] - clusters.counts[1],
             64);
    dispatch(p.clusterPrefixPipeline, (clusterCount + 255) / 256, 256);
    dispatch(p.clusterGroupsPipeline, 1, 1);
    clearCounts();
    dispatch(p.clusterPipeline, clusters.counts[0] - clusters.counts[1], 64);
  }

  // Fill the whole texture array; unused slots get the fallback so no slot is
  // null. The shader only samples indices validated to be < textureCount.
  id<MTLTexture> __unsafe_unretained table[kMaxTextures];
  for (uint32_t i = 0; i < kMaxTextures; ++i)
    table[i] = i < p.textureCount ? p.residentTextures[i] : p.dummyTexture;

  auto renderResolved = [&](id<MTLRenderCommandEncoder> e,
                            const std::vector<ResolvedDraw> &list,
                            id<MTLRenderPipelineState> opaquePS,
                            id<MTLRenderPipelineState> opacityPS,
                            bool skipTransparent) {
    for (const auto &r : list) {
      if (skipTransparent && r.transparent)
        continue;
      [e setCullMode:(r.cull ? MTLCullModeBack : MTLCullModeNone)];
      [e setFrontFacingWinding:(r.frontClockwise ? MTLWindingClockwise
                                                 : MTLWindingCounterClockwise)];
      // Culled draws already correct hardware winding. Mixed-handed no-cull
      // draws instead recover the authored side in mesh_vertex, without
      // splitting the instanced draw. Depth/AO shaders do not read this buffer.
      const uint32_t rasterControl =
          r.cull ? 0u : OVR_RASTER_CORRECT_REFLECTION_BIT;
      [e setVertexBytes:&rasterControl length:sizeof(rasterControl) atIndex:3];
      [e setRenderPipelineState:(r.opacity ? opacityPS : opaquePS)];
      [e drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                    indexCount:r.indexCount
                     indexType:MTLIndexTypeUInt32
                   indexBuffer:p.indices
             indexBufferOffset:size_t(r.firstIndex) * sizeof(uint32_t)
                 instanceCount:r.instanceCount
                    baseVertex:0
                  baseInstance:r.firstInstance];
    }
  };

  // Shadow depth pass from the light's point of view, into slot.shadow.
  if (shadowEnabled && p.indexCount) {
    MTLRenderPassDescriptor *shadowPass =
        [MTLRenderPassDescriptor renderPassDescriptor];
    shadowPass.depthAttachment.texture = slot.shadow;
    shadowPass.depthAttachment.loadAction = MTLLoadActionClear;
    shadowPass.depthAttachment.clearDepth = 1.0;
    shadowPass.depthAttachment.storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> senc =
        [cmd renderCommandEncoderWithDescriptor:shadowPass];
    [senc setViewport:(MTLViewport){0.0, 0.0, double(Impl::kShadowSize),
                                    double(Impl::kShadowSize), 0.0, 1.0}];
    [senc setDepthStencilState:p.shadowDepthState];
    [senc setDepthBias:4.0 slopeScale:2.0 clamp:0.0];
    [senc setVertexBuffer:p.vertices offset:0 atIndex:0];
    [senc setVertexBuffer:slot.instances offset:0 atIndex:1];
    const detail::ShadowPushConstants shadowPush{lighting.shadowMatrix};
    [senc setVertexBytes:&shadowPush length:sizeof(shadowPush) atIndex:2];
    // Bound for the cutout shadow variant; ignored by the depth-only variant.
    [senc setFragmentTextures:table withRange:NSMakeRange(0, kMaxTextures)];
    [senc setFragmentSamplerState:p.sampler atIndex:0];
    renderResolved(senc, shadowDraws, p.shadowPipeline, p.shadowOpacityPipeline,
                   false);
    [senc endEncoding];
  }

  auto renderAtlasViews = [&](id<MTLTexture> target,
                              std::span<const uint32_t> views,
                              bool staticPass) {
    for (uint32_t view : views) {
      const bool reversed = shadows.depth[view][1] > 0;
      auto pass = [MTLRenderPassDescriptor renderPassDescriptor];
      pass.depthAttachment.texture = target;
      pass.depthAttachment.slice = view;
      pass.depthAttachment.loadAction =
          staticPass ? MTLLoadActionClear : MTLLoadActionLoad;
      pass.depthAttachment.clearDepth = reversed ? 0 : 1;
      pass.depthAttachment.storeAction = MTLStoreActionStore;
      auto encoder = [cmd renderCommandEncoderWithDescriptor:pass];
      [encoder setViewport:(MTLViewport){0, 0, double(shadows.tileSize),
                                         double(shadows.tileSize), 0, 1}];
      [encoder setDepthStencilState:reversed ? p.reverseShadowDepthState
                                            : p.shadowDepthState];
      [encoder setDepthBias:0 slopeScale:0 clamp:0];
      [encoder setVertexBuffer:p.vertices offset:0 atIndex:0];
      [encoder setVertexBuffer:slot.instances offset:0 atIndex:1];
      const detail::ShadowPushConstants shadowPush{shadows.matrices[view],
                                                   shadows.depth[view]};
      [encoder setVertexBytes:&shadowPush length:sizeof(shadowPush) atIndex:2];
      [encoder setFragmentTextures:table
                         withRange:NSMakeRange(0, kMaxTextures)];
      [encoder setFragmentSamplerState:p.sampler atIndex:0];
      for (const auto &caster : p.shadowScene.casters) {
        if (p.shadowScene.dynamicInstances[caster.draw.firstInstance] ==
            staticPass)
          continue;
        if (!detail::shadowIntersects(shadows.matrices[view], caster.bounds))
          continue;
        const auto &d = caster.draw;
        [encoder
            setCullMode:d.cullBackFaces ? MTLCullModeBack : MTLCullModeNone];
        [encoder setFrontFacingWinding:d.frontFaceClockwise
                                           ? MTLWindingClockwise
                                           : MTLWindingCounterClockwise];
        [encoder setRenderPipelineState:caster.opacity ? p.shadowOpacityPipeline
                                                       : p.shadowPipeline];
        [encoder drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                            indexCount:d.indexCount
                             indexType:MTLIndexTypeUInt32
                           indexBuffer:p.indices
                     indexBufferOffset:size_t(d.firstIndex) * sizeof(uint32_t)
                         instanceCount:d.instanceCount
                            baseVertex:0
                          baseInstance:d.firstInstance];
      }
      [encoder endEncoding];
    }
  };
  renderAtlasViews(p.staticShadowAtlas, dirtyStaticViews, true);
  if (!dirtyShadowViews.empty()) {
    auto copy = [cmd blitCommandEncoder];
    for (uint32_t view : dirtyShadowViews)
      [copy copyFromTexture:p.staticShadowAtlas
                sourceSlice:view
                sourceLevel:0
               sourceOrigin:(MTLOrigin){0, 0, 0}
                 sourceSize:(MTLSize){shadows.tileSize, shadows.tileSize, 1}
                  toTexture:slot.lightAtlas
           destinationSlice:view
           destinationLevel:0
          destinationOrigin:(MTLOrigin){0, 0, 0}];
    [copy endEncoding];
    if (std::any_of(p.shadowScene.dynamicInstances.begin(),
                    p.shadowScene.dynamicInstances.end(),
                    [](bool v) { return v; }))
      renderAtlasViews(slot.lightAtlas, dirtyShadowViews, false);
  }

  // SSAO: full-res depth/normal prepass, then half-res compute + depth-aware
  // blur. Metal synchronizes these Private targets across encoders.
  if (aoEnabled && p.indexCount) {
    MTLRenderPassDescriptor *aoPass =
        [MTLRenderPassDescriptor renderPassDescriptor];
    aoPass.colorAttachments[0].texture = slot.aoNormal;
    aoPass.colorAttachments[0].loadAction = MTLLoadActionClear;
    aoPass.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 0, 0);
    aoPass.colorAttachments[0].storeAction = MTLStoreActionStore;
    aoPass.depthAttachment.texture = slot.aoDepth;
    aoPass.depthAttachment.loadAction = MTLLoadActionClear;
    aoPass.depthAttachment.clearDepth = 0.0;
    aoPass.depthAttachment.storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> aoenc =
        [cmd renderCommandEncoderWithDescriptor:aoPass];
    [aoenc setViewport:(MTLViewport){0.0, 0.0, double(p.width),
                                     double(p.height), 0.0, 1.0}];
    [aoenc setDepthStencilState:p.depthState];
    [aoenc setVertexBuffer:p.vertices offset:0 atIndex:0];
    [aoenc setVertexBuffer:slot.instances offset:0 atIndex:1];
    [aoenc setVertexBytes:matrix.data() length:sizeof(float) * 16 atIndex:2];
    [aoenc setFragmentTextures:table withRange:NSMakeRange(0, kMaxTextures)];
    [aoenc setFragmentSamplerState:p.sampler atIndex:0];
    renderResolved(aoenc, cameraDraws, p.aoPipeline, p.aoOpacityPipeline, true);
    [aoenc endEncoding];

    const uint32_t halfW = (p.width + 1) / 2, halfH = (p.height + 1) / 2;
    const MTLSize threadgroup = MTLSizeMake(8, 8, 1);
    const MTLSize groups = MTLSizeMake((halfW + 7) / 8, (halfH + 7) / 8, 1);

    id<MTLComputeCommandEncoder> ssaoEnc = [cmd computeCommandEncoder];
    [ssaoEnc setComputePipelineState:p.ssaoPipeline];
    [ssaoEnc setTexture:slot.aoDepth atIndex:0];
    [ssaoEnc setTexture:slot.aoNormal atIndex:1];
    [ssaoEnc setTexture:slot.aoRaw atIndex:2];
    [ssaoEnc setBytes:&frameLighting length:sizeof(frameLighting) atIndex:0];
    [ssaoEnc setSamplerState:p.depthSampler atIndex:0];
    [ssaoEnc dispatchThreadgroups:groups threadsPerThreadgroup:threadgroup];
    [ssaoEnc endEncoding];

    id<MTLComputeCommandEncoder> blurEnc = [cmd computeCommandEncoder];
    [blurEnc setComputePipelineState:p.aoBlurPipeline];
    [blurEnc setTexture:slot.aoRaw atIndex:0];
    [blurEnc setTexture:slot.aoDepth atIndex:1];
    [blurEnc setTexture:slot.aoBlur atIndex:2];
    [blurEnc setTexture:slot.aoNormal atIndex:3];
    [blurEnc setBytes:&frameLighting length:sizeof(frameLighting) atIndex:0];
    [blurEnc setSamplerState:p.depthSampler atIndex:0];
    [blurEnc dispatchThreadgroups:groups threadsPerThreadgroup:threadgroup];
    [blurEnc endEncoding];
  }

  id<MTLRenderCommandEncoder> enc =
      [cmd renderCommandEncoderWithDescriptor:pass];
  // Normal (positive) Metal viewport already maps +clip-Y to the top row, which
  // is what the Vulkan backend achieves via a negative-height viewport.
  [enc setViewport:(MTLViewport){0.0, 0.0, double(p.width), double(p.height),
                                 0.0, 1.0}];
  if (p.indexCount) {
    [enc setDepthStencilState:p.depthState];
    [enc setVertexBuffer:p.vertices offset:0 atIndex:0];
    [enc setVertexBuffer:slot.instances offset:0 atIndex:1];
    [enc setVertexBytes:matrix.data() length:sizeof(float) * 16 atIndex:2];
    if (!depthOnly) {
      // ovr::Lighting matches the MSL Lighting struct byte-for-byte.
      [enc setFragmentBytes:&mainLighting length:sizeof(Lighting) atIndex:0];
      [enc setFragmentBytes:&clusters length:sizeof(clusters) atIndex:2];
      [enc setFragmentBuffer:slot.lights offset:0 atIndex:3];
      [enc setFragmentBuffer:slot.clusterCounts offset:0 atIndex:4];
      [enc setFragmentBuffer:slot.clusterIndices offset:0 atIndex:5];
      [enc setFragmentBuffer:p.lightingData offset:0 atIndex:6];
      [enc setFragmentBuffer:slot.shadowParameters offset:0 atIndex:7];
      [enc setFragmentTexture:slot.lightAtlas atIndex:kMaxTextures + 2];

      [enc setFragmentTexture:(shadowEnabled ? slot.shadow : p.dummyShadow)
                      atIndex:kMaxTextures];
      [enc setFragmentSamplerState:p.shadowSampler atIndex:1];
      [enc setFragmentTexture:(aoEnabled ? slot.aoBlur : p.dummyAO)
                      atIndex:kMaxTextures + 1];
      [enc setFragmentSamplerState:p.aoSampler atIndex:2];
      const float targetSize[2] = {float(p.width), float(p.height)};
      [enc setFragmentBytes:targetSize length:sizeof(targetSize) atIndex:1];
    }
    [enc setFragmentTextures:table withRange:NSMakeRange(0, kMaxTextures)];
    [enc setFragmentSamplerState:p.sampler atIndex:0];
    // Opaque and cutout first (depth write on), then translucent instances
    // back-to-front with blending and depth-test-no-write.
    renderResolved(enc, cameraDraws, scenePipeline, sceneOpacityPipeline, true);
    if (!depthOnly && !transparent.empty()) {
      [enc setRenderPipelineState:sceneTransparentPipeline];
      [enc setDepthStencilState:p.depthTestState];
      for (const auto &t : transparent) {
        [enc setCullMode:(t.cull ? MTLCullModeBack : MTLCullModeNone)];
        [enc setFrontFacingWinding:(t.frontClockwise
                                        ? MTLWindingClockwise
                                        : MTLWindingCounterClockwise)];
        const uint32_t rasterControl =
            t.cull ? 0u : OVR_RASTER_CORRECT_REFLECTION_BIT;
        [enc setVertexBytes:&rasterControl length:sizeof(rasterControl) atIndex:3];
        [enc drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                        indexCount:t.indexCount
                         indexType:MTLIndexTypeUInt32
                       indexBuffer:p.indices
                 indexBufferOffset:size_t(t.firstIndex) * sizeof(uint32_t)
                     instanceCount:1
                        baseVertex:0
                      baseInstance:t.firstInstance];
      }
    }
  }
  [enc endEncoding];

  if (p.spatialPipeline && (capture || captureDepth || request.gpuCapture)) {
    id<MTLComputeCommandEncoder> resolve = [cmd computeCommandEncoder];
    if (!resolve)
      throw std::runtime_error("Metal spatial encoder allocation failed");
    [resolve setComputePipelineState:p.spatialPipeline];
    [resolve setTexture:slot.color atIndex:0];
    [resolve setTexture:slot.depth atIndex:1];
    [resolve setBuffer:(capture ? slot.readback : p.spatialDummy)
                offset:0
               atIndex:0];
    [resolve setBuffer:(request.gpuCapture ? slot.gpuColor : p.spatialDummy)
                offset:0
               atIndex:1];
    [resolve setBuffer:(captureDepth ? slot.depthReadback : p.spatialDummy)
                offset:0
               atIndex:2];
    const uint32_t parameters[]{
        p.width, p.height, p.outputWidth, p.outputHeight,
        (capture ? 1u : 0u) | (request.gpuCapture ? 2u : 0u) |
            (captureDepth ? 4u : 0u)};
    [resolve setBytes:parameters length:sizeof(parameters) atIndex:3];
    [resolve dispatchThreadgroups:MTLSizeMake((p.outputWidth + 7) / 8,
                                              (p.outputHeight + 7) / 8, 1)
            threadsPerThreadgroup:MTLSizeMake(8, 8, 1)];
    [resolve endEncoding];
  } else if (capture || captureDepth) {
    id<MTLBlitCommandEncoder> blit = [cmd blitCommandEncoder];
    if (capture)
      [blit copyFromTexture:slot.color
                       sourceSlice:0
                       sourceLevel:0
                      sourceOrigin:(MTLOrigin){0, 0, 0}
                        sourceSize:(MTLSize){p.width, p.height, 1}
                          toBuffer:slot.readback
                 destinationOffset:0
            destinationBytesPerRow:size_t(p.width) * 4
          destinationBytesPerImage:colorBytes];
    if (captureDepth)
      [blit copyFromTexture:slot.depth
                       sourceSlice:0
                       sourceLevel:0
                      sourceOrigin:(MTLOrigin){0, 0, 0}
                        sourceSize:(MTLSize){p.width, p.height, 1}
                          toBuffer:slot.depthReadback
                 destinationOffset:0
            destinationBytesPerRow:size_t(p.width) * 4
          destinationBytesPerImage:size_t(p.width) * p.height * 4];
    [blit endEncoding];
  }

  [cmd commit];
  slot.inflight = cmd;
  if (rebuildClusters) {
    slot.assignedClusters = clusters;
    slot.clusterRevision = p.lightRevision;
  }
  if (!depthOnly) {
    p.staticShadowMatrices = shadows.matrices;
    p.staticShadowDepth = shadows.depth;
    p.staticShadowViewCount = shadows.count;
    p.staticShadowTileSize = shadows.tileSize;
    p.staticShadowRevision = p.shadowScene.staticRevision;
    p.staticShadowEpochs = p.shadowViews.staticEpochs;
    slot.shadowMatrices = shadows.matrices;
    slot.shadowDepth = shadows.depth;
    slot.shadowViewCount = shadows.count;
    slot.lightAtlasTileSize = shadows.tileSize;
    slot.shadowSceneRevision = p.shadowScene.revision;
    slot.shadowEpochs = p.shadowViews.epochs;
  }
  slot.serial = ++p.serial;
  slot.capture = capture;
  slot.captureDepth = captureDepth;
  slot.depthReadbackNormalized = false;
  slot.captureGpu = request.gpuCapture;
  return {slot.serial, slotIndex};
}

ColorBuffer MetalBackend::retainColor(Frame frame) {
  waitView(frame); // validates the token and waits for completion
  auto &p = *impl;
  auto &slot = p.slots[frame.slot];
  if (!slot.captureGpu)
    throw std::invalid_argument("Frame has no unconsumed GPU capture");
  const size_t bytes = size_t(p.outputWidth) * p.outputHeight * 4;
  if (p.spatialPipeline) {
    auto storage = std::make_shared<MetalColorStorage>();
    storage->pixels = slot.gpuColor;
    storage->byteSize = bytes;
    slot.gpuColor = nil;
    slot.captureGpu = false;
    return ColorBuffer(storage);
  }
  id<MTLBuffer> pixels =
      [p.device newBufferWithLength:bytes options:MTLResourceStorageModeShared];
  if (!pixels)
    throw std::runtime_error("Retained color allocation failed");
  // Snapshot the (completed) color target into an independent buffer.
  id<MTLCommandBuffer> cmd = [p.queue commandBuffer];
  id<MTLBlitCommandEncoder> blit = [cmd blitCommandEncoder];
  [blit copyFromTexture:slot.color
                   sourceSlice:0
                   sourceLevel:0
                  sourceOrigin:(MTLOrigin){0, 0, 0}
                    sourceSize:(MTLSize){p.width, p.height, 1}
                      toBuffer:pixels
             destinationOffset:0
        destinationBytesPerRow:size_t(p.width) * 4
      destinationBytesPerImage:bytes];
  [blit endEncoding];
  [cmd commit];
  [cmd waitUntilCompleted];

  auto storage = std::make_shared<MetalColorStorage>();
  storage->pixels = pixels;
  storage->byteSize = bytes;
  slot.captureGpu = false;
  return ColorBuffer(storage);
}

FrameView MetalBackend::waitView(Frame frame) {
  auto &p = *impl;
  if (frame.slot >= kFrameCount || !frame.serial ||
      p.slots[frame.slot].serial != frame.serial)
    throw std::invalid_argument("Expired frame token");
  auto &slot = p.slots[frame.slot];
  p.waitSlot(slot);
  if (slot.captureDepth && !slot.depthReadbackNormalized) {
    auto *depth = static_cast<float *>(slot.depthReadback.contents);
    for (size_t i = 0, count = size_t(p.outputWidth) * p.outputHeight; i < count; ++i)
      depth[i] = 1.f - depth[i];
    slot.depthReadbackNormalized = true;
  }

  FrameView result;
  result.gpuMilliseconds = slot.gpuMilliseconds;
  if (slot.capture)
    result.rgba = {static_cast<const uint8_t *>(slot.readback.contents),
                   size_t(p.outputWidth) * p.outputHeight * 4};
  if (slot.captureDepth)
    result.depth = {static_cast<const float *>(slot.depthReadback.contents),
                    size_t(p.outputWidth) * p.outputHeight};
  return result;
}

std::unique_ptr<RenderBackend>
createMetalBackend(const RendererOptions &options) {
  return std::make_unique<MetalBackend>(options);
}
} // namespace ovr
