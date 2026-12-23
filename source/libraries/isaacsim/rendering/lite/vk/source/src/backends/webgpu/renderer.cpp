// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <ovr/detail/udim.h>
#include "renderer.h"

#include "../../core/parallel_ranges.h"
#include "../../lighting/light_buffer.h"
#include "../../lighting/light_far_field.h"
#include "blob_cache.h"
#include "camera_lod.h"
#include "diffuse_gi.h"
#include "webgpu_shaders.h"

#include <ovr/detail/ao_frame.h>
#include <ovr/detail/camera_depth.h>
#include <ovr/detail/camera_lod.h>
#include <ovr/detail/cluster.h>
#include <ovr/detail/depth_capture.h>
#include <ovr/detail/draw_order.h>
#include <ovr/detail/lighting_tables.h>
#include <ovr/detail/lighting_validation.h>
#include <ovr/detail/render_effects.h>
#include <ovr/detail/render_extent.h>
#include <ovr/detail/shadow_atlas.h>
#include <ovr/detail/shadow_view_state.h>
#include <ovr/detail/surface_identity_layout.h>
#include <webgpu/webgpu_cpp.h>

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

// Offscreen WebGPU rendering that follows the Vulkan backend's forward path:
// key and atlas shadows, clustered lights, SSAO, opacity and sorted
// transparency, three frame slots, host readback, retained color capture and
// layered depth capture. Shaders are the Vulkan GLSL (or a forward subset of
// mesh.frag) translated to WGSL at build time; README.md lists substitutions.

namespace ovr {
namespace {
constexpr uint32_t kFrameCount = 3;
constexpr uint32_t kMaxDimension = 16384;
// Must match OVR_WEBGPU_TEXTURE_BUCKETS in shaders/webgpu_textures.glsl.
constexpr uint32_t kTextureBuckets = 10;
constexpr uint32_t kShadowSize = 2048;
// Frame timestamps: the frame's bracketing pair, its end pair and the OVR_PROFILE_GPU_PASSES marks
// (two queries each).
constexpr uint32_t kTimestampMarks = 24;
constexpr uint32_t kTimestampQueries = 4 + 2 * kTimestampMarks;

bool profileGpuPasses() {
  static const bool enabled = std::getenv("OVR_PROFILE_GPU_PASSES") != nullptr;
  return enabled;
}
// Push-constant records are dynamic uniform offsets; 256 is the WebGPU
// minUniformBufferOffsetAlignment ceiling, so it is valid on every adapter.
constexpr uint32_t kPushStride = 256;
constexpr wgpu::TextureFormat kColorFormat = wgpu::TextureFormat::RGBA8Unorm;
constexpr wgpu::TextureFormat kDepthFormat = wgpu::TextureFormat::Depth32Float;
// Selection queries: (instance, draw ordinal, depth bits) per pixel.
constexpr wgpu::TextureFormat kSelectionFormat = wgpu::TextureFormat::RGBA32Uint;
// Selection outlines: the selection group of each pixel's surface.
constexpr wgpu::TextureFormat kOutlineMaskFormat = wgpu::TextureFormat::R8Uint;

// outline.frag's style block: width and fill mode, then each group's outline and fill colors.
struct OutlineStyle {
  uint32_t settings[4]{};
  std::array<std::array<float, 4>, 256> outline{}, fill{};
};
constexpr wgpu::TextureFormat kNormalFormat = wgpu::TextureFormat::RGBA16Float;

bool needsOpacity(const Instance &i) {
  return i.opacity != 1 || i.opacityThreshold > 0 || i.tint[3] != 1 || i.opacityTexture >= 0;
}

// Blended (not cutout): sorted alpha blending, and excluded from the AO prepass
// so translucent geometry does not occlude. Matches the Vulkan classification.
bool isTransparent(const Instance &i) {
  return i.opacityThreshold <= 0 &&
         (i.opacity < 0.999f || i.tint[3] < 0.999f || i.opacityTexture >= 0);
}

double transformDeterminant(const std::array<float, 16> &m) {
  return double(m[0]) * (double(m[5]) * m[10] - double(m[6]) * m[9]) -
         double(m[1]) * (double(m[4]) * m[10] - double(m[6]) * m[8]) +
         double(m[2]) * (double(m[4]) * m[9] - double(m[5]) * m[8]);
}

// Conservative frustum culling, identical to the Vulkan and Metal backends.
bool bounded(const Draw &draw) {
  for (int c = 0; c < 3; ++c)
    if (!std::isfinite(draw.boundsMin[c]) || !std::isfinite(draw.boundsMax[c]) ||
        draw.boundsMin[c] > draw.boundsMax[c])
      return false;
  return true;
}

struct WorldBounds {
  double center[4]{}, radius[4]{};
  bool valid;
  WorldBounds(const Draw &draw, const std::array<float, 16> &transform) : valid(bounded(draw)) {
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
      absolutePlanes[0][c] = absolutePlanes[1][c] = std::abs(w) + std::abs(double(matrix[4 * c]));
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
        maximum += plane[c] * bounds.center[c] + std::abs(plane[c]) * bounds.radius[c];
        magnitude += absolutePlanes[p][c] * (std::abs(bounds.center[c]) + bounds.radius[c]);
      }
      if (std::isfinite(maximum) && std::isfinite(magnitude) &&
          maximum < -1e-5 * std::max(1.0, magnitude))
        return true;
    }
    return false;
  }
};

struct ResolvedDraw {
  uint32_t firstIndex, indexCount, firstInstance, instanceCount;
  bool cull, frontClockwise, opacity, transparent;
  double depth{};
  // Outside the pass's frustum: drawn only inside a merged run, where all its fragments are
  // clipped.
  bool culled{};
  // The draw's object-space bounds, which occlusion culling tests each instance's with (invalid:
  // always drawn).
  std::array<float, 3> lower{1, 1, 1}, upper{-1, -1, -1};
  // The frame's draw it resolves.
  uint32_t source{};
};

// Consecutive opaque instances of one mesh with the same state draw as one
// instanced draw. Resolving culling, winding and opacity per instance issues a
// draw per instance otherwise, and a browser's GPU process pays for each draw.
// A run also spans instances of its mesh that the frustum culled: drawing one
// changes no pixel, since every fragment is clipped, so a run ends only where
// another mesh, a state change or an instance that is not drawn at all (one
// invisible by its material) interrupts it. A culled instance also joins a run of
// its own draw at another LOD level. Culled entries outside runs drop.
void mergeInstances(std::vector<ResolvedDraw> &draws) {
  size_t count = 0, trailing = 0;
  bool open = false; // draws[count - 1] is an opaque run that may grow
  const auto close = [&] {
    if (open)
      draws[count - 1].instanceCount -= uint32_t(trailing);
    open = false;
    trailing = 0;
  };
  for (size_t i = 0; i < draws.size(); ++i) {
    const ResolvedDraw draw = draws[i];
    bool joins = false;
    if (open) {
      const auto &last = draws[count - 1];
      const bool sameRange =
          last.firstIndex == draw.firstIndex && last.indexCount == draw.indexCount;
      joins = last.firstInstance + last.instanceCount == draw.firstInstance &&
              (sameRange || (draw.culled && last.source == draw.source));
      if (!draw.culled)
        joins = joins && !draw.transparent && last.cull == draw.cull &&
                last.frontClockwise == draw.frontClockwise && last.opacity == draw.opacity;
    }
    if (joins) {
      draws[count - 1].instanceCount += draw.instanceCount;
      trailing = draw.culled ? trailing + draw.instanceCount : 0;
      continue;
    }
    close();
    if (draw.culled)
      continue;
    draws[count++] = draw;
    open = !draw.transparent;
  }
  close();
  draws.resize(count);
}

struct TransparentDraw {
  uint32_t firstIndex, indexCount, firstInstance;
  // frontClockwise already accounts for a mirroring transform when cull is set; mirrored records it
  // for drawing an unculled surface's two sides (OVR_BLEND_BACK_FACES).
  bool cull, frontClockwise, mirrored, finite;
  float depth;
};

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

// Vulkan renders shadow maps with a positive-height viewport, so +Y clip maps
// to the bottom texel row. WebGPU has no negative viewports in either
// direction; negating clip Y reproduces the Vulkan image and the shared
// shadow lookups need no change. The flip reverses framebuffer winding.
std::array<float, 16> vulkanShadowClip(std::array<float, 16> matrix) {
  for (int c = 0; c < 4; ++c)
    matrix[4 * c + 1] = -matrix[4 * c + 1];
  return matrix;
}

// lighting.glsl: ovr::Lighting plus the AO camera matrices.
struct FrameLightingData {
  Lighting lighting;
  std::array<float, 16> viewProjection;
  std::array<float, 16> inverseViewProjection;
};

struct CameraPush {
  std::array<float, 16> viewProjection;
  uint32_t pad[3]{};
  uint32_t rasterControl{};
};
static_assert(offsetof(CameraPush, rasterControl) == OVR_RASTER_CONTROL_OFFSET);

uint16_t halfFromFloat(float value) {
  const uint32_t bits = std::bit_cast<uint32_t>(value);
  const uint32_t sign = (bits >> 16) & 0x8000u;
  const int32_t exponent = int32_t((bits >> 23) & 0xffu) - 127 + 15;
  uint32_t mantissa = bits & 0x7fffffu;
  if (((bits >> 23) & 0xffu) == 0xffu)
    return uint16_t(sign | 0x7c00u | (mantissa ? 0x200u : 0u));
  if (exponent >= 31)
    return uint16_t(sign | 0x7c00u);
  if (exponent <= 0) {
    if (exponent < -10)
      return uint16_t(sign);
    mantissa |= 0x800000u;
    const uint32_t shift = uint32_t(14 - exponent);
    uint32_t half = mantissa >> shift;
    const uint32_t rest = mantissa & ((1u << shift) - 1u), mid = 1u << (shift - 1);
    if (rest > mid || (rest == mid && (half & 1u)))
      ++half;
    return uint16_t(sign | half);
  }
  uint32_t half = sign | (uint32_t(exponent) << 10) | (mantissa >> 13);
  const uint32_t rest = mantissa & 0x1fffu;
  if (rest > 0x1000u || (rest == 0x1000u && (half & 1u)))
    ++half;
  return uint16_t(half);
}

std::string text(wgpu::StringView value) {
  return value.data ? std::string(value.data, value.length == WGPU_STRLEN ? std::strlen(value.data)
                                                                          : value.length)
                    : std::string();
}

// Errors arrive through callbacks; the submission thread rethrows them.
struct ErrorState {
  // Callback targets that must outlive the device. Retained storages keep
  // the device alive after the renderer, so they share this state too.
  std::shared_ptr<void> cache;
  std::mutex mutex;
  std::string message;
  void record(std::string value) {
    std::lock_guard lock(mutex);
    if (message.empty())
      message = std::move(value);
  }
  void rethrow() {
    std::lock_guard lock(mutex);
    if (!message.empty()) {
      auto value = std::move(message);
      message.clear();
      throw std::runtime_error("WebGPU: " + value);
    }
  }
};

void waitFuture(const wgpu::Instance &instance, wgpu::Future future) {
  if (instance.WaitAny(future, UINT64_MAX) != wgpu::WaitStatus::Success)
    throw std::runtime_error("WebGPU wait failed");
}

wgpu::Buffer makeBuffer(const wgpu::Device &device, uint64_t size, wgpu::BufferUsage usage,
                        const char *label) {
  wgpu::BufferDescriptor descriptor{};
  descriptor.label = label;
  descriptor.size = std::max<uint64_t>((size + 3) & ~uint64_t(3), 16);
  descriptor.usage = usage;
  auto buffer = device.CreateBuffer(&descriptor);
  if (!buffer)
    throw std::runtime_error(std::string("WebGPU buffer allocation failed: ") + label);
  return buffer;
}

wgpu::Texture makeTexture(const wgpu::Device &device, uint32_t width, uint32_t height,
                          uint32_t layers, wgpu::TextureFormat format, wgpu::TextureUsage usage,
                          uint32_t levels = 1) {
  wgpu::TextureDescriptor descriptor{};
  descriptor.size = {width, height, layers};
  descriptor.format = format;
  descriptor.usage = usage;
  descriptor.mipLevelCount = levels;
  auto texture = device.CreateTexture(&descriptor);
  if (!texture)
    throw std::runtime_error("WebGPU texture allocation failed");
  return texture;
}

wgpu::TextureView
subresource(const wgpu::Texture &texture, uint32_t level, uint32_t layer,
            wgpu::TextureViewDimension dimension = wgpu::TextureViewDimension::e2D) {
  wgpu::TextureViewDescriptor descriptor{};
  descriptor.dimension = dimension;
  descriptor.baseMipLevel = level;
  descriptor.mipLevelCount = 1;
  descriptor.baseArrayLayer = layer;
  descriptor.arrayLayerCount = 1;
  return texture.CreateView(&descriptor);
}

wgpu::TextureView arrayView(const wgpu::Texture &texture) {
  wgpu::TextureViewDescriptor descriptor{};
  descriptor.dimension = wgpu::TextureViewDimension::e2DArray;
  return texture.CreateView(&descriptor);
}

// Bind group layout entries. Bindings keep their Vulkan numbers; split
// samplers live at binding + 100 (tools/webgpu_shader.py).
wgpu::BindGroupLayoutEntry uniformEntry(uint32_t binding, wgpu::ShaderStage visibility,
                                        bool dynamic = false) {
  wgpu::BindGroupLayoutEntry entry{};
  entry.binding = binding;
  entry.visibility = visibility;
  entry.buffer.type = wgpu::BufferBindingType::Uniform;
  entry.buffer.hasDynamicOffset = dynamic;
  return entry;
}
wgpu::BindGroupLayoutEntry storageEntry(uint32_t binding, wgpu::ShaderStage visibility,
                                        bool readOnly) {
  wgpu::BindGroupLayoutEntry entry{};
  entry.binding = binding;
  entry.visibility = visibility;
  entry.buffer.type =
      readOnly ? wgpu::BufferBindingType::ReadOnlyStorage : wgpu::BufferBindingType::Storage;
  return entry;
}
wgpu::BindGroupLayoutEntry
textureEntry(uint32_t binding, wgpu::ShaderStage visibility, wgpu::TextureSampleType type,
             wgpu::TextureViewDimension dimension = wgpu::TextureViewDimension::e2D) {
  wgpu::BindGroupLayoutEntry entry{};
  entry.binding = binding;
  entry.visibility = visibility;
  entry.texture.sampleType = type;
  entry.texture.viewDimension = dimension;
  return entry;
}
wgpu::BindGroupLayoutEntry samplerEntry(uint32_t binding, wgpu::ShaderStage visibility,
                                        wgpu::SamplerBindingType type) {
  wgpu::BindGroupLayoutEntry entry{};
  entry.binding = binding;
  entry.visibility = visibility;
  entry.sampler.type = type;
  return entry;
}
wgpu::BindGroupLayoutEntry storageTextureEntry(uint32_t binding, wgpu::ShaderStage visibility,
                                               wgpu::TextureFormat format) {
  wgpu::BindGroupLayoutEntry entry{};
  entry.binding = binding;
  entry.visibility = visibility;
  entry.storageTexture.access = wgpu::StorageTextureAccess::WriteOnly;
  entry.storageTexture.format = format;
  entry.storageTexture.viewDimension = wgpu::TextureViewDimension::e2D;
  return entry;
}

wgpu::BindGroupEntry bindBuffer(uint32_t binding, const wgpu::Buffer &buffer,
                                uint64_t size = WGPU_WHOLE_SIZE, uint64_t offset = 0) {
  wgpu::BindGroupEntry entry{};
  entry.binding = binding;
  entry.buffer = buffer;
  entry.offset = offset;
  entry.size = size;
  return entry;
}
wgpu::BindGroupEntry bindView(uint32_t binding, const wgpu::TextureView &view) {
  wgpu::BindGroupEntry entry{};
  entry.binding = binding;
  entry.textureView = view;
  return entry;
}
wgpu::BindGroupEntry bindSampler(uint32_t binding, const wgpu::Sampler &sampler) {
  wgpu::BindGroupEntry entry{};
  entry.binding = binding;
  entry.sampler = sampler;
  return entry;
}

// Push-constant substitute: records at 256-byte dynamic offsets in one
// uniform buffer, written before the submission that reads them.
struct PushRing {
  std::vector<uint8_t> data;
  wgpu::Buffer buffer;
  wgpu::BindGroup group;
  uint64_t capacity{};
  uint32_t add(const void *bytes, size_t size) {
    if (size > kPushStride)
      throw std::logic_error("Push record exceeds stride");
    const auto offset = uint32_t(data.size());
    data.resize(data.size() + kPushStride);
    std::memcpy(data.data() + offset, bytes, size);
    return offset;
  }
  void flush(const wgpu::Device &device, const wgpu::Queue &queue,
             const wgpu::BindGroupLayout &layout) {
    if (data.empty())
      data.resize(kPushStride);
    if (data.size() > capacity) {
      capacity = std::max<uint64_t>(data.size(), capacity * 2);
      buffer = makeBuffer(device, capacity, wgpu::BufferUsage::Uniform | wgpu::BufferUsage::CopyDst,
                          "push constants");
      const auto entry = bindBuffer(0, buffer, kPushStride);
      wgpu::BindGroupDescriptor descriptor{};
      descriptor.layout = layout;
      descriptor.entryCount = 1;
      descriptor.entries = &entry;
      group = device.CreateBindGroup(&descriptor);
    }
    queue.WriteBuffer(buffer, 0, data.data(), data.size());
  }
  void reset() { data.clear(); }
};

// Retained captures that their consumers released, for later captures to
// reuse: a canvas shows most frames and nothing reads their captures, so a new
// buffer for every frame would cost the GPU an allocation per frame.
struct RetainedColorPool {
  static constexpr size_t kLimit = 8;
  std::mutex mutex;
  std::vector<wgpu::Buffer> buffers;
  void give(wgpu::Buffer buffer) {
    std::lock_guard lock(mutex);
    if (buffers.size() < kLimit)
      buffers.push_back(std::move(buffer));
  }
  wgpu::Buffer take(uint64_t size) {
    std::lock_guard lock(mutex);
    while (!buffers.empty()) {
      auto buffer = std::move(buffers.back());
      buffers.pop_back();
      if (buffer.GetSize() == size)
        return buffer;
    }
    return {};
  }
};

// Retained color: a mapped readback buffer. Dawn destroys a device, and
// unmaps its buffers, when the last external device reference is released,
// so the storage keeps the device. The mapped range is read once, making
// concurrent copyToHost calls plain memcpy without WebGPU calls.
struct WebGpuColorStorage final : ColorStorage {
  std::shared_ptr<ErrorState> errors;
  std::shared_ptr<RetainedColorPool> pool;
  wgpu::Instance instance;
  wgpu::Device device;
  wgpu::Buffer pixels;
  // Deferred storage maps on the first wait, so a frame nobody reads (a canvas shows it) is never
  // read back: the map future resolves, then the range is read.
  mutable wgpu::Future future{};
  mutable bool mapping = false;
  std::shared_ptr<bool> ready;
  mutable const void *mapped = nullptr;
  mutable bool complete = true;
  size_t byteSize = 0;
  ~WebGpuColorStorage() override {
    // Releasing a mapped buffer does not unmap it in the browser: Emscripten's WebGPU keeps the
    // heap copy that GetConstMappedRange made until Unmap or Destroy, so each released frame would
    // leak its pixels. A pending map is aborted, which its callback expects.
    if (pixels && pixels.GetMapState() != wgpu::BufferMapState::Unmapped)
      pixels.Unmap();
    if (pixels && pool)
      pool->give(std::move(pixels));
  }
  bool wait(uint64_t timeoutNs) const override {
    if (complete)
      return true;
    if (!mapping) {
      future = pixels.MapAsync(
          wgpu::MapMode::Read, 0, WGPU_WHOLE_MAP_SIZE, wgpu::CallbackMode::WaitAnyOnly,
          [errors = errors, ready = ready](wgpu::MapAsyncStatus status, wgpu::StringView message) {
            if (status == wgpu::MapAsyncStatus::Success)
              *ready = true;
            // Releasing the storage before its map resolves aborts it; that is no failure.
            else if (status != wgpu::MapAsyncStatus::Aborted)
              errors->record("retained color mapping failed: " + text(message));
          });
      mapping = true;
    }
    const auto status = instance.WaitAny(future, timeoutNs);
    if (status == wgpu::WaitStatus::TimedOut)
      return false;
    // A frame that cannot be read (the device was lost while it waited) reads as black, and the
    // failure stays recorded for the next submission to report: an exception from here would cross
    // the provider's C entry points, which consumers waiting for frames call without expecting one.
    complete = true;
    if (status != wgpu::WaitStatus::Success)
      errors->record("retained color wait failed");
    else if (!ready || !*ready)
      errors->record("retained color is not mapped");
    else if (!(mapped = pixels.GetConstMappedRange(0, byteSize)))
      errors->record("retained color is not readable");
    return true;
  }
  void copyToHost(std::span<uint8_t> destination) const override {
    if (destination.size() != byteSize)
      throw std::invalid_argument("Retained color size mismatch");
    wait(UINT64_MAX);
    if (mapped)
      std::memcpy(destination.data(), mapped, byteSize);
    else
      std::memset(destination.data(), 0, byteSize);
  }
};

// Retained depth array. Explicit readback stays usable after the renderer is
// gone; the instance, device and queue are reference counted.
struct WebGpuDepthStorage final : DepthStorage {
  std::shared_ptr<ErrorState> errors;
  wgpu::Instance instance;
  wgpu::Device device;
  wgpu::Queue queue;
  wgpu::Texture texture;
  uint32_t width{}, height{}, layers{};
  void copyToHost(std::span<float> destination) const override {
    if (destination.size() != size_t(width) * height * layers)
      throw std::invalid_argument("Retained depth size mismatch");
    const uint32_t rowBytes = (width * 4 + 255) & ~255u;
    const uint64_t layerBytes = uint64_t(rowBytes) * height;
    // Scoped errors stay with this readback instead of the renderer's state.
    device.PushErrorScope(wgpu::ErrorFilter::Validation);
    device.PushErrorScope(wgpu::ErrorFilter::OutOfMemory);
    auto staging = makeBuffer(device, layerBytes * layers,
                              wgpu::BufferUsage::MapRead | wgpu::BufferUsage::CopyDst,
                              "depth capture readback");
    auto encoder = device.CreateCommandEncoder();
    for (uint32_t layer = 0; layer < layers; ++layer) {
      wgpu::TexelCopyTextureInfo source{};
      source.texture = texture;
      source.origin = {0, 0, layer};
      source.aspect = wgpu::TextureAspect::DepthOnly;
      wgpu::TexelCopyBufferInfo target{};
      target.buffer = staging;
      target.layout.offset = layer * layerBytes;
      target.layout.bytesPerRow = rowBytes;
      target.layout.rowsPerImage = height;
      wgpu::Extent3D extent{width, height, 1};
      encoder.CopyTextureToBuffer(&source, &target, &extent);
    }
    auto commands = encoder.Finish();
    queue.Submit(1, &commands);
    std::string scopeError;
    for (int i = 0; i < 2; ++i)
      waitFuture(instance,
                 device.PopErrorScope(wgpu::CallbackMode::WaitAnyOnly,
                                      [&](wgpu::PopErrorScopeStatus, wgpu::ErrorType type,
                                          wgpu::StringView message) {
                                        if (type != wgpu::ErrorType::NoError && scopeError.empty())
                                          scopeError = text(message);
                                      }));
    if (!scopeError.empty())
      throw std::runtime_error("WebGPU depth readback: " + scopeError);
    bool mapped = false;
    waitFuture(instance, staging.MapAsync(wgpu::MapMode::Read, 0, WGPU_WHOLE_MAP_SIZE,
                                          wgpu::CallbackMode::WaitAnyOnly,
                                          [&](wgpu::MapAsyncStatus status, wgpu::StringView) {
                                            mapped = status == wgpu::MapAsyncStatus::Success;
                                          }));
    if (!mapped)
      throw std::runtime_error("WebGPU depth readback failed");
    const auto *bytes = static_cast<const uint8_t *>(staging.GetConstMappedRange());
    for (uint32_t layer = 0; layer < layers; ++layer)
      for (uint32_t y = 0; y < height; ++y)
        std::memcpy(destination.data() + (size_t(layer) * height + y) * width,
                    bytes + layer * layerBytes + size_t(y) * rowBytes,
                    size_t(width) * sizeof(float));
    staging.Unmap();
  }
};

// Raster pipeline variants. Vulkan sets cull mode and winding dynamically;
// WebGPU fixes them in the pipeline, so each combination is cached.
enum class RasterKind : uint8_t {
  Mesh,
  CameraDepth,
  CaptureDepth,
  KeyShadow,
  AtlasShadow,
  AtlasShadowReversed,
  Ao,
  Select,
  OutlineMask,       // depth-tested against the frame
  OutlineMaskXray,   // every selected surface, also behind others
  ColorDepthPrepass, // the color pass's depth, biased away from the camera
  NormalDepthPrepass // ColorDepthPrepass that also writes the AO pass's normals (ao.frag)
};
struct RasterKey {
  RasterKind kind;
  bool opacity, area, shadows, transparent, cull, clockwise, multisample{};
  uint32_t pack() const {
    return uint32_t(kind) | uint32_t(opacity) << 4 | uint32_t(area) << 5 | uint32_t(shadows) << 6 |
           uint32_t(transparent) << 7 | uint32_t(cull) << 8 | uint32_t(clockwise) << 9 |
           uint32_t(multisample) << 10;
  }
};

// Per-slot bind groups rebuilt only when a bound resource changes. Keys are
// raw handles; the cached group holds its resources, so handles in a live
// key cannot be recycled for different objects.
struct CachedGroup {
  std::vector<const void *> key;
  wgpu::BindGroup group;
};
template <class Build>
const wgpu::BindGroup &cached(CachedGroup &cache, std::vector<const void *> key, Build build) {
  if (!cache.group || cache.key != key) {
    cache.group = build();
    cache.key = std::move(key);
  }
  return cache.group;
}

struct TextureSlot {
  uint32_t bucket, layer, width, height, levels, pad[3];
};
static_assert(sizeof(TextureSlot) == 32);
} // namespace

struct WebGpuBackend::Impl {
  // Declared first so they outlive the device and its callbacks.
  std::shared_ptr<ErrorState> errors = std::make_shared<ErrorState>();

  wgpu::Instance instance;
  wgpu::Adapter adapter;
  wgpu::Device device;
  wgpu::Queue queue;
  std::string name;
  bool timestamps{}, filterableFloat32{};
  // Vulkan's Fast preset (1x only) filters rectangle shadows with fixed
  // four-origin PCF quadrature; Quality keeps single-origin PCSS.
  // OVR_AREA_SHADOW_FILTER overrides it as on Vulkan.
  bool fastPreset{}, areaShadowPcf{}, areaMultiview{};
  const bool profilePipelines = std::getenv("OVR_WEBGPU_PROFILE_PIPELINES") != nullptr;
  void selectAreaShadowFilter(const RendererOptions &options) {
    fastPreset = options.preset == RasterPreset::Fast && options.samples == 1;
    const char *filter = std::getenv("OVR_AREA_SHADOW_FILTER");
    if (!filter)
      areaShadowPcf = fastPreset;
    else if (!std::strcmp(filter, "pcss"))
      areaShadowPcf = false;
    else if (!std::strcmp(filter, "pcf"))
      areaShadowPcf = true;
    else if (!std::strcmp(filter, "evsm"))
      throw std::runtime_error(
          "WebGPU backend: filterable (EVSM) area shadows are not implemented");
    else
      throw std::invalid_argument("OVR_AREA_SHADOW_FILTER must be pcss, pcf or evsm");
    const char *multiview = std::getenv("OVR_AREA_SHADOW_MULTIVIEW");
    areaMultiview = areaShadowPcf || (multiview && std::strcmp(multiview, "0") != 0);
  }

  std::unordered_map<std::string_view, wgpu::ShaderModule> modules;
  wgpu::BindGroupLayout frameLayout, textureLayout, pushLayout, emptyLayout, clusterLayout,
      ssaoLayout, blurLayout, resolveLayout, resolveMultisampleLayout, blitLayout, tileCopyLayout,
      outlineLayout, visibleDepthLayout, visibleDepthMultisampleLayout, reduceLayout,
      reduceMultisampleLayout, cullLayout, shadowRangeLayout;
  wgpu::PipelineLayout meshPipelineLayout, passPipelineLayout, blitPipelineLayout,
      tileClearPipelineLayout, tileCopyPipelineLayout, outlinePipelineLayout;
  wgpu::BindGroup emptyGroup;
  std::unordered_map<uint32_t, wgpu::RenderPipeline> rasterPipelines;
  std::map<wgpu::TextureFormat, wgpu::RenderPipeline> blitPipelines;
  wgpu::RenderPipeline tileClearPipeline, tileCopyPipeline, outlineComposite, edgeAaPipeline;
  // Camera-visible dome and rectangle emitters (dome_background.frag), by [emitter][4x MSAA].
  wgpu::RenderPipeline domeBackgroundPipelines[2][2];
  wgpu::ComputePipeline ssaoPipeline, aoBlurPipeline, clusterCountPipeline, clusterPipeline,
      clusterPrefixPipeline, clusterGroupsPipeline, resolvePipeline, resolveMultisamplePipeline,
      visibleDepthPipeline, reduceBasePipeline, reduceBaseMultisamplePipeline, reduceLevelPipeline,
      cullPipeline, historyPipeline, shadowRangePipeline, clusterBoundsPipeline,
      visibleDepthMultisamplePipeline;
  // The farthest depth the camera recently saw, in cluster depth units (negative: unknown): it caps
  // the sun cascades and fits the scene-probe grid, as on Vulkan (runtime/visible_depth.cpp).
  double visibleFarDepth{-1};
  uint64_t visibleDepthObserved{}; // the frame serial visibleFarDepth came from

  wgpu::Sampler materialSampler, comparisonSampler, linearClamp, nearestClamp;
  wgpu::Texture dummyDepth, dummyAo, dummyBucket;
  wgpu::Buffer lightingData, dummyStorage;

  detail::LightRecords lights;
  // IES profiles of the lights, in their order, written after the records
  // (lighting/light_buffer.h).
  std::shared_ptr<const lighting::PhotometricResources> photometry;
  uint64_t lightRevision{1};
  // Scene-probe GI (IndirectLightingMode::SceneProbesFast): the field and software scene, the mesh
  // pipelines' layout with the gather's group 3, and the instance version the field last saw.
  bool sceneProbes{};
  std::unique_ptr<webgpu::DiffuseGi> gi;
  wgpu::PipelineLayout meshGiPipelineLayout;
  InstanceView::Version giInstanceVersion{};
  std::vector<InstanceView::Range> giChangedInstances;
  size_t giInstanceCount{};
  bool giInstancesKnown{};
  // The software scene's draws (DiffuseGi::proxyDraws), selected again when the draws change, an
  // instance starts moving, or camera LOD's published levels have settled and shrink the scene's
  // arena by a fifth or keep a tenth more of its ranges (each new selection rebuilds the scene and
  // restarts the probes, so not at every publish).
  std::vector<Draw> giDraws, giSourceDraws;
  uint64_t giDrawsRevision{};
  // Camera LOD publishes levels in batches for tens of seconds after load; each new selection
  // rebuilds the software scene and restarts every probe. A level revision is adopted once it has
  // held for kGiLodSettleFrames frames.
  static constexpr uint32_t kGiLodSettleFrames = 90;
  uint64_t giSeenRevision{};
  uint32_t giRevisionFrames{};
  // Instances whose records changed since the field started (robots, props): the software scene
  // leaves their draws out, so the probes converge and stop updating while they move
  // (OVR_GI_DYNAMIC=1 keeps them).
  std::vector<uint8_t> giDynamic;
  webgpu::DiffuseGi::ProxyStats giProxy;
  detail::ShadowScene shadowScene;
  // Snapped or retained sun cascades (detail::shadowCascadeHistory), as on Vulkan: a camera that
  // follows a robot otherwise re-fit, and redrew, every cascade of the sun each frame.
  std::optional<detail::ShadowCascadeHistory> shadowCascades;
  const bool selectiveShadowViews = detail::shadowViewCacheEnabled();
  detail::ShadowViewState shadowViews;
  detail::ShadowViewEpochs staticShadowEpochs{};
  wgpu::Texture staticShadowAtlas;
  uint64_t staticShadowRevision{};
  uint32_t staticShadowViewCount{}, staticShadowTileSize{};
  std::array<detail::ShadowMatrix, detail::shadowViewLimit> staticShadowMatrices{};
  std::array<detail::ShadowDepth, detail::shadowViewLimit> staticShadowDepth{};

  uint32_t width = 0, height = 0, outputWidth = 0, outputHeight = 0, scalePercent = 100,
           samples = 1;
  bool frustumCull = true;
  // OVR_SCREEN_SPECULAR_OCCLUSION=1: mesh.frag traces each reflection through the camera depth
  // (binding 2) and occludes rectangle and environment specular blocked within a few metres. Needs
  // SSAO's depth.
  int screenSpecularOcclusion = [] {
    const char *value = std::getenv("OVR_SCREEN_SPECULAR_OCCLUSION");
    return value ? std::atoi(value) : 0;
  }();
  // OVR_AREA_SPECULAR_SAMPLES=N: ratio-estimated specular of broad rectangles (area_light.h), N
  // samples (0-64).
  int areaSpecularSamples = [] {
    const char *value = std::getenv("OVR_AREA_SPECULAR_SAMPLES");
    return value ? std::clamp(std::atoi(value), 0, 64) : 0;
  }();
  // Far-field light grid over the receiver region (lighting/light_far_field.h), as on Vulkan:
  // unshadowed unbounded local lights keep an exact near range and their remainder comes from SH on
  // a world grid (mesh.frag).
  std::optional<std::pair<std::array<float, 3>, std::array<float, 3>>> lightFieldRegion;
  lighting::LightFarField lightFarField;
  // OVR_AREA_SHADOW_RAY_PASS=N (2 or 4, with scene-probe GI and SSAO): shadowed rectangles'
  // visibility ray traced through GI's software scene on a grid of 1/N resolution
  // (shaders/area_visibility.comp), denoised (area_denoise.comp) and read by mesh_gi.frag instead
  // of shadow maps; dispatched after SSAO. The value is the grid's divisor of the frame (2: half
  // resolution, 4: quarter); every grid pixel traces a ray.
  const uint32_t areaRayPass = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_RAY_PASS");
    const long divisor = value ? std::strtol(value, nullptr, 10) : 0;
    return divisor == 1 || divisor == 2 ? 2u : divisor >= 3 ? 4u : 0u;
  }();
  // With the ray pass, OVR_AREA_SHADOW_SPHERES=1 traces shadowed sphere and spot lights in it too,
  // and OVR_AREA_SHADOW_SUN=1 distant lights, on a second plane without history (one more ray per
  // grid pixel); they then get no shadow views. Off by default here (on for Vulkan): it suits large
  // soft emitters (luxtest sphere RMSE 0.057 -> 0.041) but its receivers, rebuilt from depth, start
  // 3 cm off the surface to clear the software scene's coarse proxies, which shifts hard and
  // small-light shadow edges (sphere_lights 0.011 -> 0.029, wide_angle 0.021
  // -> 0.057) and lights a clipped closed box's inside. Shadow maps stay the real-time default.
  const bool areaRaySpheres = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_SPHERES");
    return value && std::strcmp(value, "0") != 0;
  }();
  const bool areaRaySuns = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_SUN");
    return value && std::strcmp(value, "0") != 0;
  }();
  wgpu::BindGroupLayout areaVisibilityLayout, areaDenoiseLayout;
  wgpu::ComputePipeline areaVisibilityPipeline, areaFilterPipeline, areaTemporalPipeline;
  // Two planes in areaRaw and areaResolved: rectangles, then (from a 256-byte boundary) the traced
  // spheres, spots and suns, which keep no history (areaPointHistory holds only this frame's
  // samples for the spatial filter).
  wgpu::Buffer areaRaw, areaReceivers, areaParameters, areaHistory, areaResolved,
      areaDenoiseParameters;
  wgpu::Buffer areaPointHistory, areaPointDenoiseParameters;
  uint64_t areaRawPixels{};
  // The previous frame's eye-relative view-projection and eye, for reprojection
  // (area_denoise.comp).
  std::array<float, 16> areaPreviousViewProjection{};
  std::array<float, 3> areaPreviousEye{};
  bool areaHistoryValid{};
  // A hash of the traced light records: when they change (moved, resized, reshaped, dimmed) the
  // denoiser starts afresh for a frame, as the Vulkan pass does per plane, since its history
  // estimated the old lights; that frame traces a fixed sample pattern.
  uint64_t areaLightsHash{};
  // OVR_AREA_SHADOW_RAY_SAMPLES=N (0-64) with scene-probe GI: shadowed rectangles' visibility from
  // N software segments per pixel through GI's software scene (mesh.frag
  // areaSoftwareRayVisibility), not shadow maps. Moving instances then stay in that scene (as
  // OVR_GI_DYNAMIC=1), so they cast. Offline use: ~1 s per 1080p frame.
  int areaShadowRaySamples = [] {
    const char *value = std::getenv("OVR_AREA_SHADOW_RAY_SAMPLES");
    return value ? std::clamp(std::atoi(value), 0, 64) : 0;
  }();
  // Whole-range camera LOD (WebGpuCameraLods). OVR_GEOMETRY_LOD=1 or 0 forces it on or off; by
  // default it is on for a large scene, and otherwise from the first frame whose draws hold
  // kLodTriangles instanced triangles, so a small scene starts no preparation threads. lods exists
  // unless LOD is off; lodActive selects levels.
  static constexpr double kLodTriangles = 16e6;
  enum class LodMode { Off, Automatic, On } lodMode = LodMode::Automatic;
  bool largeScene = false, lodActive = false;
  std::unique_ptr<WebGpuCameraLods> lods;
  // Occlusion culling of the camera's opaque draws against the depth prepass: it needs indirect
  // draws with a first instance (indirect-first-instance). OVR_CAMERA_OCCLUSION=0 disables it.
  bool indirectFirstInstance{}, occlusionCull = true;
  // chromium-experimental-multi-draw-indirect: consecutive culled runs draw with one call
  // (OVR_WEBGPU_MULTI_DRAW=0 off).
  bool multiDrawIndirect{};
  // One word per instance, nonzero for an instance visible in the previous frame
  // (occlusion_cull.comp). Frames run in submission order, so every slot shares it; a new instance
  // count starts it again with nothing visible.
  wgpu::Buffer occlusionHistory;
  size_t occlusionHistoryCount{};
  // With occlusion culling the GPU tests each instance against the frustum, so a draw needs
  // per-instance work on the CPU only for LOD levels and translucent instances. Otherwise it draws
  // as its segments: maximal runs of instances with one culling, winding and opacity state, without
  // the instances that are invisible by their material. They are found again only when the draws or
  // the instances change.
  struct InstanceSegment {
    uint32_t firstInstance, instanceCount;
    bool clockwise, opacity;
  };
  struct SegmentPlan {
    std::vector<Draw> draws;
    InstanceView::Version version{};
    size_t instanceCount{};
    bool valid{};
    // Advances when the segments change, so a draw's resolved entries persist while it is unchanged
    // (submit).
    uint64_t revision{};
    // Per instance, what its segments depend on (segmentKey): a frame whose changed instances keep
    // their keys (moved robots) keeps the plan.
    std::vector<uint8_t> keys;
    std::vector<InstanceView::Range> changed;
    // Per draw: its segments' range, or none when it has a translucent instance.
    std::vector<std::array<uint32_t, 2>> ranges;
    std::vector<InstanceSegment> segments;
  } segmentPlan;
  // Up to four host threads for per-frame CPU work (draw resolution, shadow caster tests), started
  // with the first frame so that they do not compete with loading for a browser's fixed thread
  // pool.
  std::unique_ptr<detail::ParallelRanges> hostWork;
  detail::ParallelRanges &parallel() {
    if (!hostWork) hostWork = std::make_unique<detail::ParallelRanges>();
    return *hostWork;
  }
  // Per draw, its resolved camera and key-shadow entries (kept to reuse their allocations), and the
  // segment plan revision its entries were resolved from: a draw that draws as its segments keeps
  // them while the plan holds.
  std::vector<std::pair<std::vector<ResolvedDraw>, std::vector<ResolvedDraw>>> resolvedPerDraw;
  std::vector<uint64_t> resolvedSegmentRevision;
  // Per draw, its published LOD levels, kept while the draws and the LOD publications are
  // unchanged.
  std::vector<std::span<const WebGpuCameraLods::Level>> drawLevels;
  std::vector<Draw> drawLevelsDraws;
  uint64_t drawLevelsRevision{};
  // Per shadow caster, one byte per tested view: whether the caster falls in it.
  std::vector<uint8_t> casterViews;
  // Per shadow caster, the first caster of its chain (adjacent casters of one mesh range with
  // adjacent instances, which a view's run spans across casters it does not draw), and the chain's
  // instances and triangles up to it.
  struct CasterChains {
    uint64_t revision{};
    size_t count{};
    std::vector<uint32_t> start;
    std::vector<uint64_t> instances, triangles;
  } casterChains;
  const CasterChains &chains() {
    const auto &casters = shadowScene.casters;
    auto &c = casterChains;
    if (c.revision == shadowScene.revision && c.count == casters.size() &&
        c.start.size() == casters.size())
      return c;
    c.revision = shadowScene.revision;
    c.count = casters.size();
    c.start.resize(casters.size());
    c.instances.resize(casters.size());
    c.triangles.resize(casters.size());
    for (size_t i = 0; i < casters.size(); ++i) {
      const auto &d = casters[i].draw;
      const uint64_t triangles = uint64_t(d.indexCount / 3) * d.instanceCount;
      const Draw *last = i ? &casters[i - 1].draw : nullptr;
      if (last && last->firstIndex == d.firstIndex && last->indexCount == d.indexCount &&
          last->firstInstance + last->instanceCount == d.firstInstance) {
        c.start[i] = c.start[i - 1];
        c.instances[i] = c.instances[i - 1] + d.instanceCount;
        c.triangles[i] = c.triangles[i - 1] + triangles;
      } else {
        c.start[i] = uint32_t(i);
        c.instances[i] = d.instanceCount;
        c.triangles[i] = triangles;
      }
    }
    return c;
  }

  wgpu::Buffer vertices, indices;
  uint32_t indexCount = 0;
  wgpu::Buffer captureInstances;
  std::shared_ptr<RetainedColorPool> retainedPool = std::make_shared<RetainedColorPool>();
  std::vector<Instance> stagedInstances; // records merged with a separate transform stream
  size_t captureInstanceCapacity{};
  std::vector<wgpu::Texture> buckets;
  wgpu::Buffer textureTable;
  std::vector<TextureSlot> textureSlots;
  // Authored extents, and whether overflow resampled the image.
  struct TextureSource {
    uint32_t width, height;
    bool resampled;
    wgpu::TextureFormat format;
  };
  std::vector<TextureSource> textureSources;
  wgpu::BindGroup textureGroup;
  uint32_t textureCount = 0;

  struct Slot {
    wgpu::Texture color, depth;
    wgpu::Texture multisampleColor, multisampleDepth; // 4x MSAA targets
    wgpu::Buffer hostColor, hostDepth, deviceColor, resolveParameters;
    wgpu::Buffer readColor, readDepth, retained;
    std::vector<float> depthValues;
    wgpu::Buffer instances;
    size_t instanceCapacity = 0;
    // The buffer holds every record of this version (none known while the
    // count is zero), so the slot uploads only what changed since.
    InstanceView::Version instanceVersion{};
    size_t instanceCount = 0;
    std::vector<InstanceView::Range> changedInstances;
    wgpu::Buffer frameLighting, clusterParameters, shadowParameters;
    wgpu::Buffer lights, clusterCounts, clusterIndices;
    uint64_t lightRevision{}, clusterRevision{};
    bool lightRecordsShadowed{};
    detail::ClusterParams assignedClusters{};
    size_t lightCapacity{}, clusterCapacity{};
    wgpu::Texture shadow, lightAtlas;
    uint32_t shadowViewCount{}, lightAtlasTileSize{};
    uint64_t shadowSceneRevision{};
    detail::ShadowViewEpochs shadowEpochs{};
    std::array<detail::ShadowMatrix, detail::shadowViewLimit> shadowMatrices{};
    std::array<detail::ShadowDepth, detail::shadowViewLimit> shadowDepth{};
    wgpu::Texture aoDepth, aoNormal, aoRaw, aoBlur;
    wgpu::Texture outlineMask;
    // The frame's copy that edge anti-aliasing reads (edge_aa.frag).
    wgpu::Texture edgeAaSource;
    wgpu::Buffer outlineStyle;
    PushRing push, outlinePush;
    CachedGroup frameGroup, ssaoGroup, blurGroup, resolveGroup, tileCopyGroup, outlineGroup,
        edgeAaGroup;
    wgpu::QuerySet queries;
    wgpu::Buffer queryResolve, queryRead;
    std::vector<wgpu::Future> pending;
    std::vector<wgpu::Buffer> mapped;
    bool inflight{}, timed{}, timingMapped{};
    double gpuMilliseconds = 0;
    // OVR_PROFILE_GPU_PASSES: the frame's named timestamp marks (query 4 + 2 * mark), printed when
    // it is read.
    std::vector<const char *> markNames;
    uint64_t serial = 0;
    bool capture = false, captureDepth = false, captureGpu = false;
    bool depthReadbackNormalized = false;
    // The frame's farthest covered depth (recordVisibleDepth): the reduction's word, its mapped
    // copy that later frames poll, and the camera it was rendered with.
    wgpu::Buffer visibleDepth, visibleDepthRead;
    CachedGroup visibleDepthGroup;
    wgpu::Future visibleDepthMapped{};
    bool visibleDepthPending{};
    uint64_t visibleDepthSerial{};
    detail::ShadowMatrix visibleDepthInverse{};
    std::array<float, 4> visibleDepthRow{};
    // Occlusion culling (occlusion_cull.comp): the depth prepass's hierarchy, made for
    // hierarchySource, with one reduction group per level; each run's bounds and indirect
    // arguments; and the visible instances.
    wgpu::Texture hierarchy;
    const void *hierarchySource{};
    uint32_t hierarchyWidth{}, hierarchyHeight{};
    std::vector<wgpu::BindGroup> reduceGroups;
    // Shadow ranges (shadow_range.comp): local views this slot redrew, measured at the start of its
    // next frame, before its cluster pass, into its own light buffer (as Vulkan's
    // shadow_range.cpp).
    struct ShadowRangeView {
      uint32_t view{};
      detail::ShadowMatrix matrix{};
      detail::ShadowRangePush push{};
    };
    std::vector<ShadowRangeView> shadowRangeViews;
    size_t shadowRangeLights{};
    const void *shadowRangeAtlas{};
    detail::ShadowRangeState shadowRangeState;
    // The light buffer's layout when its tail (ranges, photometry) was last written: while the
    // light count and photometry are kept, light updates rewrite only the records, so measured
    // ranges survive them.
    size_t lightTailRecords{SIZE_MAX};
    const void *lightTailPhotometry{};
    uint64_t lightTailFarField{}; // lightRevision whose far-field words the buffer holds
    CachedGroup shadowRangeGroup;
    wgpu::Buffer occlusionRuns, occlusionArguments, visibleInstances, revealedInstances;
    // Indirect arguments of the shadow atlas views' draws (multi-draw); capacity in records of 5
    // words.
    wgpu::Buffer atlasArguments;
    size_t atlasArgumentCapacity = 0, atlasArgumentDemand = 0;
    size_t occlusionRunCapacity{}, visibleInstanceCapacity{};
    CachedGroup cullGroup;
  };
  std::array<Slot, kFrameCount> slots;
  uint64_t serial = 0;

  // A slot's output-sized targets. Viewports of different sizes render in turn (one product after
  // another), so resize() keeps each size's targets and swaps them back in, instead of waiting for
  // every slot and reallocating at each switch: four browser panes of four sizes otherwise doubled
  // the frame time.
  struct SizedTargets {
    wgpu::Texture color, depth, multisampleColor, multisampleDepth, aoDepth, aoNormal, aoRaw,
        aoBlur, outlineMask, edgeAaSource;
    wgpu::Buffer hostColor, hostDepth, deviceColor, readColor, readDepth;
  };
  static constexpr size_t kRetainedSizes = 8;
  std::map<std::pair<uint32_t, uint32_t>, std::array<SizedTargets, kFrameCount>> sizedTargets;
  static SizedTargets takeTargets(Slot &slot) {
    SizedTargets t{std::move(slot.color),
                   std::move(slot.depth),
                   std::move(slot.multisampleColor),
                   std::move(slot.multisampleDepth),
                   std::move(slot.aoDepth),
                   std::move(slot.aoNormal),
                   std::move(slot.aoRaw),
                   std::move(slot.aoBlur),
                   std::move(slot.outlineMask),
                   std::move(slot.edgeAaSource),
                   std::move(slot.hostColor),
                   std::move(slot.hostDepth),
                   std::move(slot.deviceColor),
                   std::move(slot.readColor),
                   std::move(slot.readDepth)};
    slot.color = slot.depth = slot.multisampleColor = slot.multisampleDepth = nullptr;
    slot.aoDepth = slot.aoNormal = slot.aoRaw = slot.aoBlur = slot.outlineMask = nullptr;
    slot.edgeAaSource = nullptr;
    slot.hostColor = slot.hostDepth = slot.deviceColor = slot.readColor = slot.readDepth = nullptr;
    return t;
  }
  static void giveTargets(Slot &slot, SizedTargets &&t) {
    slot.color = std::move(t.color);
    slot.depth = std::move(t.depth);
    slot.multisampleColor = std::move(t.multisampleColor);
    slot.multisampleDepth = std::move(t.multisampleDepth);
    slot.aoDepth = std::move(t.aoDepth);
    slot.aoNormal = std::move(t.aoNormal);
    slot.aoRaw = std::move(t.aoRaw);
    slot.aoBlur = std::move(t.aoBlur);
    slot.outlineMask = std::move(t.outlineMask);
    slot.edgeAaSource = std::move(t.edgeAaSource);
    slot.hostColor = std::move(t.hostColor);
    slot.hostDepth = std::move(t.hostDepth);
    slot.deviceColor = std::move(t.deviceColor);
    slot.readColor = std::move(t.readColor);
    slot.readDepth = std::move(t.readDepth);
  }

  explicit Impl(const RendererOptions &options) {
    if (options.areaShadows.mode != AreaShadowMode::Raster)
      throw std::invalid_argument("Retained area shadows are not implemented by WebGPU");
    if (options.indirectLighting.mode == IndirectLightingMode::SceneProbes)
      throw std::invalid_argument("WebGPU scene-probe GI supports only scene_probes_fast");
    sceneProbes = options.indirectLighting.mode == IndirectLightingMode::SceneProbesFast;
    if (sceneProbes && options.samples != 1)
      throw std::invalid_argument("Scene probe GI requires 1x samples");
    if (options.screenSpaceReflections)
      throw std::runtime_error("WebGPU backend: screen reflections are not implemented");
    if (options.samples != 1 && options.samples != 4)
      throw std::invalid_argument("Sample count must be 1 or 4");
    if (!options.width || !options.height)
      throw std::invalid_argument("Image dimensions must be positive");
    if (options.width > kMaxDimension || options.height > kMaxDimension)
      throw std::invalid_argument("Image dimensions exceed device limit");
    outputWidth = options.width;
    outputHeight = options.height;
    scalePercent = options.renderScalePercent;
    samples = options.samples;
    selectAreaShadowFilter(options);
    width = detail::renderExtent(outputWidth, scalePercent);
    height = detail::renderExtent(outputHeight, scalePercent);
    if (const char *setting = std::getenv("OVR_FRUSTUM_CULL"))
      frustumCull = std::strcmp(setting, "0") != 0;
    if (const char *setting = std::getenv("OVR_CAMERA_OCCLUSION")) {
      if (std::strcmp(setting, "0") != 0 && std::strcmp(setting, "1") != 0)
        throw std::invalid_argument("OVR_CAMERA_OCCLUSION must be 0 or 1");
      occlusionCull = std::strcmp(setting, "0") != 0;
    }
    largeScene = options.largeScene;
    if (const char *setting = std::getenv("OVR_GEOMETRY_LOD")) {
      // Only whole-range LOD exists here, so "regional" (a Vulkan mode) selects it too.
      if (std::strcmp(setting, "0") != 0 && std::strcmp(setting, "1") != 0 &&
          std::strcmp(setting, "regional") != 0)
        throw std::invalid_argument("OVR_GEOMETRY_LOD must be 0, 1 or regional");
      lodMode = std::strcmp(setting, "0") != 0 ? LodMode::On : LodMode::Off;
    }
    createDevice(options.validation);
    createLayouts();
    createSamplersAndFallbacks();
    createComputePipelines();
    if (sceneProbes) {
      namespace s = webgpu_shaders;
      const auto giOptions = detail::sceneProbeOptions(options.indirectLighting, options.preset);
      const bool transport = giOptions.lightBounces > 1;
      const char *update = transport ? s::diffuse_transport_comp : s::diffuse_update_comp;
      const webgpu::DiffuseGi::Shaders shaders{
          module("software_scene_build.comp", s::software_scene_build_comp),
          module(transport ? "diffuse_transport.comp" : "diffuse_update.comp", update),
          s::software_scene_build_comp, update, areaShadowRaySamples > 0 || areaRayPass > 0};
      gi = std::make_unique<webgpu::DiffuseGi>(device, queue, giOptions, shaders, textureLayout,
                                               comparisonSampler);
      meshGiPipelineLayout =
          pipelineLayout({frameLayout, textureLayout, pushLayout, gi->sceneLayout()});
      errors->rethrow();
    }
    const auto &tables = detail::lightingTables();
    lightingData =
        makeBuffer(device, sizeof(tables), wgpu::BufferUsage::Storage | wgpu::BufferUsage::CopyDst,
                   "lighting tables");
    queue.WriteBuffer(lightingData, 0, &tables, sizeof(tables));
    uploadTextureSet({});
    for (auto &slot : slots)
      makeTargets(slot);
    errors->rethrow();
  }

  void createDevice(bool validation) {
    static constexpr auto kTimedWait = wgpu::InstanceFeatureName::TimedWaitAny;
    wgpu::InstanceDescriptor instanceDescriptor{};
    instanceDescriptor.requiredFeatureCount = 1;
    instanceDescriptor.requiredFeatures = &kTimedWait;
    instance = wgpu::CreateInstance(&instanceDescriptor);
    if (!instance)
      throw std::runtime_error("Failed to create a WebGPU instance");
    wgpu::RequestAdapterOptions adapterOptions{};
    adapterOptions.powerPreference = wgpu::PowerPreference::HighPerformance;
    std::string adapterError;
    waitFuture(instance,
               instance.RequestAdapter(&adapterOptions, wgpu::CallbackMode::WaitAnyOnly,
                                       [&](wgpu::RequestAdapterStatus status, wgpu::Adapter result,
                                           wgpu::StringView message) {
                                         if (status == wgpu::RequestAdapterStatus::Success)
                                           adapter = std::move(result);
                                         else
                                           adapterError = text(message);
                                       }));
    if (!adapter)
      throw std::runtime_error("No WebGPU adapter available: " + adapterError);
    wgpu::AdapterInfo info;
    adapter.GetInfo(&info);
    name = text(info.device);
    if (name.empty())
      name = text(info.description);
    // Browsers may withhold device names; vendor/architecture remain.
    if (name.empty()) {
      name = "WebGPU";
      for (const auto &part : {text(info.vendor), text(info.architecture)})
        if (!part.empty())
          name += " " + part;
    }

    std::vector<wgpu::FeatureName> features;
    timestamps = adapter.HasFeature(wgpu::FeatureName::TimestampQuery);
    filterableFloat32 = adapter.HasFeature(wgpu::FeatureName::Float32Filterable);
    if (timestamps)
      features.push_back(wgpu::FeatureName::TimestampQuery);
    if (filterableFloat32)
      features.push_back(wgpu::FeatureName::Float32Filterable);
    indirectFirstInstance = adapter.HasFeature(wgpu::FeatureName::IndirectFirstInstance);
    if (indirectFirstInstance) features.push_back(wgpu::FeatureName::IndirectFirstInstance);
    {
      const char *setting = std::getenv("OVR_WEBGPU_MULTI_DRAW");
      multiDrawIndirect = adapter.HasFeature(wgpu::FeatureName::MultiDrawIndirect) &&
                          !(setting && std::strcmp(setting, "0") == 0);
      if (multiDrawIndirect) features.push_back(wgpu::FeatureName::MultiDrawIndirect);
    }
    wgpu::Limits supported{};
    adapter.GetLimits(&supported);
    wgpu::Limits required{};
    required.maxTextureDimension2D = std::min(supported.maxTextureDimension2D, kMaxDimension);
    required.maxTextureArrayLayers = supported.maxTextureArrayLayers;
    required.maxBufferSize = supported.maxBufferSize;
    required.maxStorageBufferBindingSize = supported.maxStorageBufferBindingSize;
    // Scene-probe GI's update reads 14 storage buffers in one stage (the default limit is 8) and
    // its fused transport update shares 17 KB of workgroup memory (16 KB).
    required.maxStorageBuffersPerShaderStage = supported.maxStorageBuffersPerShaderStage;
    required.maxComputeWorkgroupStorageSize = supported.maxComputeWorkgroupStorageSize;
    required.maxBindingsPerBindGroup = std::max(supported.maxBindingsPerBindGroup, 116u);
    if (supported.maxBindingsPerBindGroup < 116)
      throw std::runtime_error("WebGPU adapter allows too few bindings per group");
    wgpu::DeviceDescriptor descriptor{};
    descriptor.label = "lite.wgpu";
#ifndef __EMSCRIPTEN__
    // Dawn quantizes timestamps for browser privacy. Native frame timing,
    // like Vulkan's, reports the device's full resolution.
    static const char *const kDisabledToggles[]{"timestamp_quantization"};
    wgpu::DawnTogglesDescriptor toggles{};
    toggles.disabledToggleCount = 1;
    toggles.disabledToggles = kDisabledToggles;
    descriptor.nextInChain = &toggles;
    // Persistent pipeline cache, as VkPipelineCache on the Vulkan backend.
    wgpu::DawnCacheDeviceDescriptor cache{};
    auto blobs = std::make_shared<webgpu::BlobCache>();
    errors->cache = blobs;
    if (blobs->enabled()) {
      auto *blobCache = blobs.get();
      cache.isolationKey = "lite.wgpu";
      cache.SetDawnLoadCacheDataCallback(
          [](std::span<const std::byte> key, std::span<std::byte> value, webgpu::BlobCache *blobs) {
            return blobs->load(key.data(), key.size(), value.data(), value.size());
          },
          blobCache);
      cache.SetDawnStoreCacheDataCallback(
          [](std::span<const std::byte> key, std::span<const std::byte> value,
             webgpu::BlobCache *blobs) {
            blobs->store(key.data(), key.size(), value.data(), value.size());
          },
          blobCache);
      toggles.nextInChain = &cache;
    }
#endif
    descriptor.requiredFeatureCount = features.size();
    descriptor.requiredFeatures = features.data();
    descriptor.requiredLimits = &required;
    auto errorState = errors;
    // Repeatable callbacks take userdata, not captures. Every object that
    // keeps the device alive also holds a reference to this error state.
    descriptor.SetUncapturedErrorCallback([](const wgpu::Device &, wgpu::ErrorType,
                                             wgpu::StringView message,
                                             ErrorState *state) { state->record(text(message)); },
                                          errorState.get());
    descriptor.SetDeviceLostCallback(wgpu::CallbackMode::AllowSpontaneous,
                                     [errorState](const wgpu::Device &,
                                                  wgpu::DeviceLostReason reason,
                                                  wgpu::StringView message) {
                                       if (reason != wgpu::DeviceLostReason::Destroyed &&
                                           reason != wgpu::DeviceLostReason::CallbackCancelled)
                                         errorState->record("device lost: " + text(message));
                                     });
    (void)validation; // Dawn validates every call; Vulkan layers stay external.
    std::string deviceError;
    waitFuture(instance, adapter.RequestDevice(&descriptor, wgpu::CallbackMode::WaitAnyOnly,
                                               [&](wgpu::RequestDeviceStatus status,
                                                   wgpu::Device result, wgpu::StringView message) {
                                                 if (status == wgpu::RequestDeviceStatus::Success)
                                                   device = std::move(result);
                                                 else
                                                   deviceError = text(message);
                                               }));
    if (!device)
      throw std::runtime_error("Failed to create a WebGPU device: " + deviceError);
    queue = device.GetQueue();
    wgpu::Limits limits{};
    device.GetLimits(&limits);
    maxArrayLayers = limits.maxTextureArrayLayers;
    maxStorageBinding = limits.maxStorageBufferBindingSize;
    maxBufferSize = limits.maxBufferSize;
  }
  uint32_t maxArrayLayers = 256;
  uint64_t maxStorageBinding = 128ull << 20;
  uint64_t maxBufferSize = 256ull << 20;

  wgpu::ShaderModule module(std::string_view key, const char *source) {
    auto found = modules.find(key);
    if (found != modules.end())
      return found->second;
    wgpu::ShaderSourceWGSL wgsl{};
    wgsl.code = source;
    wgpu::ShaderModuleDescriptor descriptor{};
    descriptor.nextInChain = &wgsl;
    descriptor.label = wgpu::StringView(key);
    auto result = device.CreateShaderModule(&descriptor);
    errors->rethrow();
    return modules[key] = result;
  }

  wgpu::BindGroupLayout layout(std::initializer_list<wgpu::BindGroupLayoutEntry> entries) {
    std::vector<wgpu::BindGroupLayoutEntry> list(entries);
    wgpu::BindGroupLayoutDescriptor descriptor{};
    descriptor.entryCount = list.size();
    descriptor.entries = list.data();
    return device.CreateBindGroupLayout(&descriptor);
  }

  wgpu::BindGroupLayout layout(const std::vector<wgpu::BindGroupLayoutEntry> &list) {
    wgpu::BindGroupLayoutDescriptor descriptor{};
    descriptor.entryCount = list.size();
    descriptor.entries = list.data();
    return device.CreateBindGroupLayout(&descriptor);
  }

  wgpu::PipelineLayout pipelineLayout(std::initializer_list<wgpu::BindGroupLayout> groups) {
    std::vector<wgpu::BindGroupLayout> list(groups);
    wgpu::PipelineLayoutDescriptor descriptor{};
    descriptor.bindGroupLayoutCount = list.size();
    descriptor.bindGroupLayouts = list.data();
    return device.CreatePipelineLayout(&descriptor);
  }

  wgpu::BindGroup bindGroup(const wgpu::BindGroupLayout &groupLayout,
                            std::vector<wgpu::BindGroupEntry> list,
                            std::initializer_list<wgpu::BindGroupEntry> entries) {
    list.insert(list.end(), entries.begin(), entries.end());
    wgpu::BindGroupDescriptor descriptor{};
    descriptor.layout = groupLayout;
    descriptor.entryCount = list.size();
    descriptor.entries = list.data();
    return device.CreateBindGroup(&descriptor);
  }

  wgpu::BindGroup bindGroup(const wgpu::BindGroupLayout &groupLayout,
                            std::initializer_list<wgpu::BindGroupEntry> entries) {
    std::vector<wgpu::BindGroupEntry> list(entries);
    wgpu::BindGroupDescriptor descriptor{};
    descriptor.layout = groupLayout;
    descriptor.entryCount = list.size();
    descriptor.entries = list.data();
    return device.CreateBindGroup(&descriptor);
  }

  void createLayouts() {
    using S = wgpu::ShaderStage;
    using T = wgpu::TextureSampleType;
    using B = wgpu::SamplerBindingType;
    const auto F = S::Fragment, C = S::Compute;
    // mesh.frag group 0, the Vulkan forward set 0 subset.
    std::vector<wgpu::BindGroupLayoutEntry> frameEntries{
        uniformEntry(0, F),
        textureEntry(1, F, T::Depth),
        samplerEntry(101, F, B::Comparison),
        textureEntry(2, F, T::UnfilterableFloat),
        samplerEntry(102, F, B::NonFiltering),
        textureEntry(6, F, filterableFloat32 ? T::Float : T::UnfilterableFloat),
        samplerEntry(106, F, filterableFloat32 ? B::Filtering : B::NonFiltering),
        storageEntry(8, F, true),
        // The light buffer again, as words: its IES profile tail (photometric_light.glsl).
        storageEntry(208, F, true),
        storageEntry(9, F, true),
        storageEntry(10, F, true),
        uniformEntry(11, F),
        storageEntry(12, F, true),
        uniformEntry(13, F),
        textureEntry(14, F, T::Depth),
        samplerEntry(114, F, B::Comparison),
        textureEntry(15, F, T::UnfilterableFloat),
        samplerEntry(115, F, B::NonFiltering),
    };
    if (sceneProbes) {
      // The GI gather's probe field and dependency arena (diffuse_irradiance.glsl), and the
      // half-resolution ray-traced rectangle visibility (area_denoise.comp; mesh.frag
      // areaTracedVisibility).
      frameEntries.push_back(storageEntry(21, F, true));
      frameEntries.push_back(storageEntry(22, F, true));
      frameEntries.push_back(storageEntry(37, F, true));
    }
    frameLayout = layout(frameEntries);
    // Replaces Vulkan set 1's bindless textures[] (webgpu_textures.glsl); the GI update reads it
    // too.
    std::vector<wgpu::BindGroupLayoutEntry> textures{samplerEntry(0, F | C, B::Filtering),
                                                     storageEntry(1, F | C, true)};
    for (uint32_t i = 0; i < kTextureBuckets; ++i)
      textures.push_back(
          textureEntry(2 + i, F | C, T::Float, wgpu::TextureViewDimension::e2DArray));
    wgpu::BindGroupLayoutDescriptor textureDescriptor{};
    textureDescriptor.entryCount = textures.size();
    textureDescriptor.entries = textures.data();
    textureLayout = device.CreateBindGroupLayout(&textureDescriptor);
    pushLayout = layout({uniformEntry(0, S::Vertex | S::Fragment | S::Compute, true)});
    emptyLayout = layout({});
    // clusters.comp also reads the light buffer as words (its shadow-range
    // tail), which tools/webgpu_shader.py moves to binding 8 + 200.
    clusterLayout =
        layout({storageEntry(8, C, true), storageEntry(208, C, true), storageEntry(9, C, false),
                storageEntry(10, C, false), uniformEntry(11, C)});
    areaVisibilityLayout =
        layout({uniformEntry(0, C), textureEntry(2, C, T::UnfilterableFloat),
                samplerEntry(102, C, B::NonFiltering), textureEntry(3, C, T::UnfilterableFloat),
                samplerEntry(103, C, B::NonFiltering), storageEntry(8, C, true),
                storageEntry(30, C, false), storageEntry(31, C, false), uniformEntry(32, C),
                storageEntry(34, C, true)});
    areaDenoiseLayout =
        layout({uniformEntry(0, C), storageEntry(30, C, true), storageEntry(31, C, true),
                storageEntry(34, C, false), storageEntry(35, C, false), uniformEntry(36, C)});
    ssaoLayout =
        layout({uniformEntry(0, C), textureEntry(2, C, T::UnfilterableFloat),
                samplerEntry(102, C, B::NonFiltering), textureEntry(3, C, T::UnfilterableFloat),
                samplerEntry(103, C, B::NonFiltering),
                storageTextureEntry(5, C, wgpu::TextureFormat::R32Float)});
    blurLayout =
        layout({uniformEntry(0, C), textureEntry(2, C, T::UnfilterableFloat),
                samplerEntry(102, C, B::NonFiltering), textureEntry(3, C, T::UnfilterableFloat),
                samplerEntry(103, C, B::NonFiltering), textureEntry(4, C, T::UnfilterableFloat),
                samplerEntry(104, C, B::NonFiltering),
                storageTextureEntry(7, C, wgpu::TextureFormat::R32Float)});
    resolveLayout =
        layout({textureEntry(0, C, T::UnfilterableFloat), textureEntry(1, C, T::UnfilterableFloat),
                samplerEntry(2, C, B::NonFiltering), storageEntry(3, C, false),
                storageEntry(4, C, false), storageEntry(5, C, false), uniformEntry(6, C)});
    auto multisampleDepth = textureEntry(1, C, T::UnfilterableFloat);
    multisampleDepth.texture.multisampled = true;
    resolveMultisampleLayout =
        layout({textureEntry(0, C, T::UnfilterableFloat), multisampleDepth,
                samplerEntry(2, C, B::NonFiltering), storageEntry(3, C, false),
                storageEntry(4, C, false), storageEntry(5, C, false), uniformEntry(6, C)});
    // visible_depth.comp: the camera depth (with its unused split sampler), or one 4x MSAA sample
    // of it.
    visibleDepthLayout = layout({textureEntry(0, C, T::UnfilterableFloat),
                                 samplerEntry(100, C, B::NonFiltering), storageEntry(1, C, false)});
    auto multisampleCameraDepth = textureEntry(0, C, T::UnfilterableFloat);
    multisampleCameraDepth.texture.multisampled = true;
    visibleDepthMultisampleLayout = layout({multisampleCameraDepth, storageEntry(1, C, false)});
    // camera_depth_reduce.comp: the prepass depth (or one level) to the next level; 4x MSAA depth
    // reads every sample.
    reduceLayout =
        layout({textureEntry(0, C, T::UnfilterableFloat), samplerEntry(100, C, B::NonFiltering),
                storageTextureEntry(1, C, wgpu::TextureFormat::RGBA32Float)});
    reduceMultisampleLayout = layout(
        {multisampleCameraDepth, storageTextureEntry(1, C, wgpu::TextureFormat::RGBA32Float)});
    // shadow_range.comp: a slot's light atlas, and its light buffer, as words.
    shadowRangeLayout = layout({textureEntry(0, C, T::UnfilterableFloat),
                                samplerEntry(100, C, B::NonFiltering), storageEntry(1, C, false)});
    // occlusion_cull.comp, both phases: runs, source instances, visible instances, indirect
    // arguments, the hierarchy, the history and the revealed instances.
    cullLayout =
        layout({storageEntry(0, C, true), storageEntry(1, C, true), storageEntry(2, C, false),
                storageEntry(3, C, false), textureEntry(4, C, T::UnfilterableFloat),
                samplerEntry(104, C, B::NonFiltering), storageEntry(5, C, false),
                storageEntry(6, C, false)});
    blitLayout = layout({textureEntry(0, F, T::Float, wgpu::TextureViewDimension::e2DArray),
                         samplerEntry(1, F, B::Filtering)});
    tileCopyLayout =
        layout({textureEntry(0, F, T::UnfilterableFloat), samplerEntry(1, F, B::NonFiltering)});
    meshPipelineLayout = pipelineLayout({frameLayout, textureLayout, pushLayout});
    passPipelineLayout = pipelineLayout({emptyLayout, textureLayout, pushLayout});
    blitPipelineLayout = pipelineLayout({blitLayout, emptyLayout, pushLayout});
    tileClearPipelineLayout = pipelineLayout({emptyLayout, emptyLayout, pushLayout});
    tileCopyPipelineLayout = pipelineLayout({tileCopyLayout});
    outlineLayout = layout(
        {textureEntry(0, F, T::Uint), uniformEntry(1, F), samplerEntry(2, F, B::NonFiltering)});
    outlinePipelineLayout = pipelineLayout({outlineLayout});
    emptyGroup = bindGroup(emptyLayout, {});
  }

  void createSamplersAndFallbacks() {
    wgpu::SamplerDescriptor material{};
    material.addressModeU = material.addressModeV = wgpu::AddressMode::Repeat;
    material.magFilter = material.minFilter = wgpu::FilterMode::Linear;
    material.mipmapFilter = wgpu::MipmapFilterMode::Linear;
    material.maxAnisotropy = 16;
    materialSampler = device.CreateSampler(&material);
    wgpu::SamplerDescriptor comparison{};
    comparison.magFilter = comparison.minFilter = wgpu::FilterMode::Linear;
    comparison.compare = wgpu::CompareFunction::LessEqual;
    comparisonSampler = device.CreateSampler(&comparison);
    wgpu::SamplerDescriptor linear{};
    linear.magFilter = linear.minFilter = wgpu::FilterMode::Linear;
    linearClamp = device.CreateSampler(&linear);
    wgpu::SamplerDescriptor nearest{};
    nearestClamp = device.CreateSampler(&nearest);

    const auto sampled = wgpu::TextureUsage::TextureBinding | wgpu::TextureUsage::CopyDst;
    dummyDepth =
        makeTexture(device, 1, 1, 1, kDepthFormat,
                    wgpu::TextureUsage::TextureBinding | wgpu::TextureUsage::RenderAttachment);
    dummyAo = makeTexture(device, 1, 1, 1, wgpu::TextureFormat::R32Float, sampled);
    const float one = 1;
    writeTexel(dummyAo, &one, 4);
    dummyBucket = makeTexture(device, 1, 1, 1, wgpu::TextureFormat::RGBA8Unorm, sampled);
    const uint8_t white[4]{255, 255, 255, 255};
    writeTexel(dummyBucket, white, 4);
    dummyStorage = makeBuffer(device, 16, wgpu::BufferUsage::Storage, "fallback storage");
    // WebGPU zero-initializes textures; clear the fallback depth to far.
    auto encoder = device.CreateCommandEncoder();
    wgpu::RenderPassDepthStencilAttachment depth{};
    depth.view = dummyDepth.CreateView();
    depth.depthLoadOp = wgpu::LoadOp::Clear;
    depth.depthStoreOp = wgpu::StoreOp::Store;
    depth.depthClearValue = 1;
    wgpu::RenderPassDescriptor pass{};
    pass.depthStencilAttachment = &depth;
    encoder.BeginRenderPass(&pass).End();
    auto commands = encoder.Finish();
    queue.Submit(1, &commands);
  }

  void writeTexel(const wgpu::Texture &texture, const void *data, uint32_t bytes) {
    wgpu::TexelCopyTextureInfo target{};
    target.texture = texture;
    wgpu::TexelCopyBufferLayout dataLayout{};
    dataLayout.bytesPerRow = bytes;
    wgpu::Extent3D extent{1, 1, 1};
    queue.WriteTexture(&target, data, bytes, &dataLayout, &extent);
  }

  wgpu::ComputePipeline compute(std::string_view key, const char *source,
                                const wgpu::BindGroupLayout &groupLayout,
                                std::vector<wgpu::ConstantEntry> constants = {}) {
    wgpu::ComputePipelineDescriptor descriptor{};
    descriptor.layout = pipelineLayout({groupLayout});
    descriptor.compute.module = module(key, source);
    descriptor.compute.entryPoint = "main";
    descriptor.compute.constantCount = constants.size();
    descriptor.compute.constants = constants.data();
    auto result = device.CreateComputePipeline(&descriptor);
    errors->rethrow();
    return result;
  }

  static wgpu::ConstantEntry constant(const char *key, double value) {
    wgpu::ConstantEntry entry{};
    entry.key = key;
    entry.value = value;
    return entry;
  }

  void createComputePipelines() {
    namespace s = webgpu_shaders;
    ssaoPipeline = compute("ssao.comp", s::ssao_comp, ssaoLayout);
    aoBlurPipeline = compute("ao_blur.comp", s::ao_blur_comp, blurLayout);
    clusterCountPipeline =
        compute("clusters.comp", s::clusters_comp, clusterLayout, {constant("0", 0)});
    clusterPipeline = compute("clusters.comp", s::clusters_comp, clusterLayout, {constant("0", 1)});
    clusterPrefixPipeline = compute("clusters_prefix.comp", s::clusters_prefix_comp, clusterLayout);
    clusterGroupsPipeline = compute("clusters_groups.comp", s::clusters_groups_comp, clusterLayout);
    // Each cell's world bounds, for the per-cell shadow test (clusters.comp's prepareBounds).
    clusterBoundsPipeline =
        compute("clusters.comp", s::clusters_comp, clusterLayout, {constant("1", 1)});
    {
      wgpu::ComputePipelineDescriptor descriptor{};
      descriptor.layout = pipelineLayout({shadowRangeLayout, emptyLayout, pushLayout});
      descriptor.compute.module = module("shadow_range.comp", s::shadow_range_comp);
      descriptor.compute.entryPoint = "main";
      shadowRangePipeline = device.CreateComputePipeline(&descriptor);
      errors->rethrow();
    }
    resolvePipeline = compute("spatial_resolve.comp", s::spatial_resolve_comp, resolveLayout);
    if (samples == 4)
      resolveMultisamplePipeline =
          compute("spatial_resolve_ms.comp", s::spatial_resolve_ms_comp, resolveMultisampleLayout);
    visibleDepthPipeline = compute("visible_depth.comp", s::visible_depth_comp, visibleDepthLayout);
    if (samples == 4)
      visibleDepthMultisamplePipeline =
          compute("visible_depth_ms.comp", s::visible_depth_ms_comp, visibleDepthMultisampleLayout);
    if (indirectFirstInstance && occlusionCull) {
      reduceBasePipeline =
          compute("camera_depth_reduce_base.comp", s::camera_depth_reduce_base_comp, reduceLayout);
      if (samples == 4)
        reduceBaseMultisamplePipeline =
            compute("camera_depth_reduce_base_ms.comp", s::camera_depth_reduce_base_ms_comp,
                    reduceMultisampleLayout);
      reduceLevelPipeline =
          compute("camera_depth_reduce.comp", s::camera_depth_reduce_comp, reduceLayout);
      const auto cullPipelineLayout = pipelineLayout({cullLayout, emptyLayout, pushLayout});
      const auto cull = [&](std::string_view key, const char *source) {
        wgpu::ComputePipelineDescriptor descriptor{};
        descriptor.layout = cullPipelineLayout;
        descriptor.compute.module = module(key, source);
        descriptor.compute.entryPoint = "main";
        auto pipeline = device.CreateComputePipeline(&descriptor);
        errors->rethrow();
        return pipeline;
      };
      historyPipeline = cull("occlusion_history.comp", s::occlusion_history_comp);
      cullPipeline = cull("occlusion_cull.comp", s::occlusion_cull_comp);
    }

    const auto fullscreen = module("fullscreen.vert", s::fullscreen_vert);
    for (bool copy : {false, true}) {
      wgpu::DepthStencilState depth{};
      depth.format = kDepthFormat;
      depth.depthWriteEnabled = true;
      depth.depthCompare = wgpu::CompareFunction::Always;
      wgpu::FragmentState fragment{};
      fragment.module = copy ? module("tile_copy.frag", s::tile_copy_frag)
                             : module("tile_clear.frag", s::tile_clear_frag);
      fragment.entryPoint = "main";
      wgpu::RenderPipelineDescriptor descriptor{};
      descriptor.layout = copy ? tileCopyPipelineLayout : tileClearPipelineLayout;
      descriptor.vertex.module = fullscreen;
      descriptor.vertex.entryPoint = "main";
      descriptor.fragment = &fragment;
      descriptor.depthStencil = &depth;
      (copy ? tileCopyPipeline : tileClearPipeline) = device.CreateRenderPipeline(&descriptor);
    }
    errors->rethrow();
  }

  // Composites selection outlines over the shaded frame, alpha-blended.
  wgpu::RenderPipeline outlinePipeline() {
    if (outlineComposite)
      return outlineComposite;
    namespace s = webgpu_shaders;
    wgpu::BlendState blend{};
    blend.color = {wgpu::BlendOperation::Add, wgpu::BlendFactor::SrcAlpha,
                   wgpu::BlendFactor::OneMinusSrcAlpha};
    blend.alpha = {wgpu::BlendOperation::Add, wgpu::BlendFactor::One,
                   wgpu::BlendFactor::OneMinusSrcAlpha};
    wgpu::ColorTargetState target{};
    target.format = kColorFormat;
    target.blend = &blend;
    wgpu::FragmentState fragment{};
    fragment.module = module("outline.frag", s::outline_frag);
    fragment.entryPoint = "main";
    fragment.targetCount = 1;
    fragment.targets = &target;
    wgpu::RenderPipelineDescriptor descriptor{};
    descriptor.layout = outlinePipelineLayout;
    descriptor.vertex.module = module("fullscreen.vert", s::fullscreen_vert);
    descriptor.vertex.entryPoint = "main";
    descriptor.fragment = &fragment;
    outlineComposite = device.CreateRenderPipeline(&descriptor);
    errors->rethrow();
    return outlineComposite;
  }

  // Edge-aware anti-aliasing of the final colour, as the Vulkan backend's (OVR_EDGE_AA=0 turns it
  // off in both).
  static bool edgeAaEnabled() {
    static const bool enabled = [] {
      const char *value = std::getenv("OVR_EDGE_AA");
      return !value || std::strcmp(value, "0") != 0;
    }();
    return enabled;
  }
  wgpu::RenderPipeline edgeAa() {
    if (edgeAaPipeline)
      return edgeAaPipeline;
    namespace s = webgpu_shaders;
    wgpu::ColorTargetState target{};
    target.format = kColorFormat;
    wgpu::FragmentState fragment{};
    fragment.module = module("edge_aa.frag", s::edge_aa_frag);
    fragment.entryPoint = "main";
    fragment.targetCount = 1;
    fragment.targets = &target;
    wgpu::RenderPipelineDescriptor descriptor{};
    descriptor.layout = tileCopyPipelineLayout;
    descriptor.vertex.module = module("fullscreen.vert", s::fullscreen_vert);
    descriptor.vertex.entryPoint = "main";
    descriptor.fragment = &fragment;
    edgeAaPipeline = device.CreateRenderPipeline(&descriptor);
    errors->rethrow();
    return edgeAaPipeline;
  }

  // The camera-visible dome (emitter = false) draws first in the main colour pass, without depth,
  // and surfaces then cover it. Camera-visible rectangle lights (emitter = true) draw after the
  // opaque surfaces, depth-tested and writing their depth, as the Vulkan backend's DomeBackground
  // passes do.
  wgpu::RenderPipeline domeBackground(bool emitter) {
    auto &pipeline = domeBackgroundPipelines[emitter][samples == 4];
    if (pipeline) return pipeline;
    namespace s = webgpu_shaders;
    wgpu::ColorTargetState target{};
    target.format = kColorFormat;
    const wgpu::ConstantEntry constants[]{constant("0", emitter ? 1 : 0)};
    wgpu::FragmentState fragment{};
    fragment.module = module("dome_background.frag", s::dome_background_frag);
    fragment.entryPoint = "main";
    fragment.constantCount = 1;
    fragment.constants = constants;
    fragment.targetCount = 1;
    fragment.targets = &target;
    wgpu::DepthStencilState depth{};
    depth.format = kDepthFormat;
    depth.depthWriteEnabled = emitter;
    depth.depthCompare = emitter ? wgpu::CompareFunction::Greater : wgpu::CompareFunction::Always;
    wgpu::RenderPipelineDescriptor descriptor{};
    descriptor.layout = meshPipelineLayout;
    descriptor.vertex.module = module("fullscreen.vert", s::fullscreen_vert);
    descriptor.vertex.entryPoint = "main";
    descriptor.fragment = &fragment;
    descriptor.depthStencil = &depth;
    descriptor.multisample.count = samples == 4 ? 4 : 1;
    pipeline = device.CreateRenderPipeline(&descriptor);
    errors->rethrow();
    return pipeline;
  }

  wgpu::RenderPipeline blitPipeline(wgpu::TextureFormat format) {
    auto &pipeline = blitPipelines[format];
    if (pipeline)
      return pipeline;
    namespace s = webgpu_shaders;
    wgpu::ColorTargetState target{};
    target.format = format;
    wgpu::FragmentState fragment{};
    fragment.module = module("mip_blit.frag", s::mip_blit_frag);
    fragment.entryPoint = "main";
    fragment.targetCount = 1;
    fragment.targets = &target;
    wgpu::RenderPipelineDescriptor descriptor{};
    descriptor.layout = blitPipelineLayout;
    descriptor.vertex.module = module("fullscreen.vert", s::fullscreen_vert);
    descriptor.vertex.entryPoint = "main";
    descriptor.fragment = &fragment;
    pipeline = device.CreateRenderPipeline(&descriptor);
    errors->rethrow();
    return pipeline;
  }

  // Shared vertex interface: ovr::Vertex per vertex, ovr::Instance per
  // instance, with the Vulkan attribute locations.
  struct VertexLayout {
    std::array<wgpu::VertexAttribute, 4> vertex;
    std::array<wgpu::VertexAttribute, 12> instance;
    std::array<wgpu::VertexBufferLayout, 2> buffers;
    VertexLayout() {
      using VF = wgpu::VertexFormat;
      vertex = {{{nullptr, VF::Float32x3, offsetof(Vertex, position), 0},
                 {nullptr, VF::Float32x3, offsetof(Vertex, color), 1},
                 {nullptr, VF::Float32x3, offsetof(Vertex, normal), 7},
                 {nullptr, VF::Float32x2, offsetof(Vertex, uv), 10}}};
      instance = {{{nullptr, VF::Float32x4, offsetof(Instance, transform) + 0, 2},
                   {nullptr, VF::Float32x4, offsetof(Instance, transform) + 16, 3},
                   {nullptr, VF::Float32x4, offsetof(Instance, transform) + 32, 4},
                   {nullptr, VF::Float32x4, offsetof(Instance, transform) + 48, 5},
                   {nullptr, VF::Float32x4, offsetof(Instance, tint), 6},
                   {nullptr, VF::Float32x4, offsetof(Instance, surface), 8},
                   {nullptr, VF::Float32x4, offsetof(Instance, emission), 9},
                   {nullptr, VF::Sint32x4, offsetof(Instance, baseTexture), 11},
                   {nullptr, VF::Float32x4, offsetof(Instance, textureParams), 12},
                   {nullptr, VF::Float32x4, offsetof(Instance, occlusion), 13},
                   {nullptr, VF::Sint32x4, offsetof(Instance, occlusionTexture), 14},
                   {nullptr, VF::Float32x4, offsetof(Instance, pbr), 15}}};
      buffers[0].stepMode = wgpu::VertexStepMode::Vertex;
      buffers[0].arrayStride = sizeof(Vertex);
      buffers[0].attributeCount = vertex.size();
      buffers[0].attributes = vertex.data();
      buffers[1].stepMode = wgpu::VertexStepMode::Instance;
      buffers[1].arrayStride = sizeof(Instance);
      buffers[1].attributeCount = instance.size();
      buffers[1].attributes = instance.data();
    }
  };

  wgpu::RenderPipeline raster(const RasterKey &key) {
    auto &pipeline = rasterPipelines[key.pack()];
    if (pipeline)
      return pipeline;
    namespace s = webgpu_shaders;
    static const VertexLayout vertexLayout;
    const bool shadowPass = key.kind == RasterKind::KeyShadow ||
                            key.kind == RasterKind::AtlasShadow ||
                            key.kind == RasterKind::AtlasShadowReversed;
    wgpu::RenderPipelineDescriptor descriptor{};
    descriptor.layout = key.kind == RasterKind::Mesh
                            ? (gi ? meshGiPipelineLayout : meshPipelineLayout)
                            : passPipelineLayout;
    descriptor.vertex.entryPoint = "main";
    descriptor.vertex.bufferCount = vertexLayout.buffers.size();
    descriptor.vertex.buffers = vertexLayout.buffers.data();
    switch (key.kind) {
    case RasterKind::Mesh:
      descriptor.vertex.module = module("mesh.vert", s::mesh_vert);
      break;
    case RasterKind::CameraDepth:
    case RasterKind::CaptureDepth:
    case RasterKind::ColorDepthPrepass:
      descriptor.vertex.module = module("depth.vert", s::depth_vert);
      break;
    case RasterKind::Ao:
    case RasterKind::NormalDepthPrepass:
      descriptor.vertex.module = module("ao.vert", s::ao_vert);
      break;
    case RasterKind::Select:
    case RasterKind::OutlineMask:
    case RasterKind::OutlineMaskXray:
      descriptor.vertex.module = module("select.vert", s::select_vert);
      break;
    default:
      descriptor.vertex.module = module("shadow.vert", s::shadow_vert);
    }
    descriptor.primitive.topology = wgpu::PrimitiveTopology::TriangleList;
    descriptor.primitive.cullMode = key.cull ? wgpu::CullMode::Back : wgpu::CullMode::None;
    // Shadow passes negate clip Y (vulkanShadowClip), reversing winding.
    descriptor.primitive.frontFace =
        key.clockwise != shadowPass ? wgpu::FrontFace::CW : wgpu::FrontFace::CCW;
    wgpu::DepthStencilState depth{};
    depth.format = kDepthFormat;
    depth.depthWriteEnabled = !key.transparent;
    switch (key.kind) {
    case RasterKind::CaptureDepth:
    case RasterKind::Select:
      depth.depthCompare = wgpu::CompareFunction::Less;
      break;
    case RasterKind::OutlineMask:
      // The frame's reverse-Z depth: a selected surface the frame shows is the nearest one.
      depth.depthCompare = wgpu::CompareFunction::GreaterEqual;
      depth.depthWriteEnabled = false;
      break;
    case RasterKind::KeyShadow:
      depth.depthCompare = wgpu::CompareFunction::LessEqual;
      depth.depthBias = 4;
      depth.depthBiasSlopeScale = 2;
      break;
    case RasterKind::AtlasShadow:
      depth.depthCompare = wgpu::CompareFunction::LessEqual;
      break;
    case RasterKind::AtlasShadowReversed:
      depth.depthCompare = wgpu::CompareFunction::GreaterEqual;
      break;
    case RasterKind::ColorDepthPrepass:
    case RasterKind::NormalDepthPrepass:
      // As Vulkan's color depth prepass: stored depth moves conservatively away from the camera
      // (reverse-Z: downward), so the color pass's strict Greater test keeps each pixel's nearest
      // surface.
      depth.depthCompare = wgpu::CompareFunction::Greater;
      depth.depthBias = -4;
      break;
    default:
      depth.depthCompare = wgpu::CompareFunction::Greater; // Reverse-Z camera.
    }
    if (key.kind != RasterKind::OutlineMaskXray)
      descriptor.depthStencil = &depth;
    descriptor.multisample.count = key.multisample ? 4 : 1;

    std::vector<wgpu::ConstantEntry> constants{constant("0", key.opacity)};
    wgpu::BlendState blend{};
    blend.color = {wgpu::BlendOperation::Add, wgpu::BlendFactor::SrcAlpha,
                   wgpu::BlendFactor::OneMinusSrcAlpha};
    blend.alpha = {wgpu::BlendOperation::Add, wgpu::BlendFactor::One,
                   wgpu::BlendFactor::OneMinusSrcAlpha};
    wgpu::ColorTargetState target{};
    wgpu::FragmentState fragment{};
    fragment.entryPoint = "main";
    bool hasFragment = true;
    if (key.kind == RasterKind::Mesh) {
      fragment.module =
          gi ? module("mesh_gi.frag", s::mesh_gi_frag) : module("mesh.frag", s::mesh_frag);
      if (gi) {
        // OVR_GI_CONNECTIVITY=5: the gather trusts the filtered probe distances alone
        // (experiments).
        const char *connectivity = std::getenv("OVR_GI_CONNECTIVITY");
        constants.push_back(constant("53", connectivity ? std::strtod(connectivity, nullptr)
                                                        : webgpu::DiffuseGi::kConnectivity));
      }
      if (screenSpecularOcclusion) constants.push_back(constant("75", screenSpecularOcclusion));
      if (areaSpecularSamples) constants.push_back(constant("76", areaSpecularSamples));
      if (gi && areaShadowRaySamples) constants.push_back(constant("77", areaShadowRaySamples));
      if (gi && areaRayPass) constants.push_back(constant("78", areaRayPass));
      constants.push_back(constant("1", key.area));
      constants.push_back(constant("2", key.shadows));
      constants.push_back(constant("4", areaMultiview));
      constants.push_back(constant("14", areaShadowPcf));
      target.format = kColorFormat;
      if (key.transparent)
        target.blend = &blend;
      fragment.targetCount = 1;
      fragment.targets = &target;
    } else if (key.kind == RasterKind::OutlineMask || key.kind == RasterKind::OutlineMaskXray) {
      fragment.module = module("outline_mask.frag", s::outline_mask_frag);
      target.format = kOutlineMaskFormat;
      fragment.targetCount = 1;
      fragment.targets = &target;
    } else if (key.kind == RasterKind::Select) {
      fragment.module = module("select.frag", s::select_frag);
      target.format = kSelectionFormat;
      fragment.targetCount = 1;
      fragment.targets = &target;
    } else if (key.kind == RasterKind::Ao || key.kind == RasterKind::NormalDepthPrepass) {
      fragment.module = module("ao.frag", s::ao_frag);
      target.format = kNormalFormat;
      fragment.targetCount = 1;
      fragment.targets = &target;
    } else {
      // Depth-only: the opacity fragment discards cutout texels.
      hasFragment = key.opacity;
      fragment.module = module("shadow.frag", s::shadow_frag);
    }
    fragment.constantCount = constants.size();
    fragment.constants = constants.data();
    if (hasFragment)
      descriptor.fragment = &fragment;
    const auto start = std::chrono::steady_clock::now();
    pipeline = device.CreateRenderPipeline(&descriptor);
    if (profilePipelines)
      std::fprintf(
          stderr, "webgpu pipeline kind=%u key=%#x %.1f ms\n", unsigned(key.kind), key.pack(),
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
              .count());
    errors->rethrow();
    if (!pipeline)
      throw std::runtime_error("WebGPU render pipeline creation failed");
    return pipeline;
  }

  void makeTargets(Slot &slot) {
    using U = wgpu::TextureUsage;
    // CopySrc lets canvas presentation copy the frame.
    slot.color = makeTexture(device, width, height, 1, kColorFormat,
                             U::RenderAttachment | U::TextureBinding | U::CopySrc);
    slot.edgeAaSource = edgeAaEnabled() ? makeTexture(device, width, height, 1, kColorFormat,
                                                      U::TextureBinding | U::CopyDst)
                                        : nullptr;
    slot.depth = makeTexture(device, width, height, 1, kDepthFormat,
                             U::RenderAttachment | U::TextureBinding | U::CopySrc);
    if (samples == 4) {
      wgpu::TextureDescriptor descriptor{};
      descriptor.size = {width, height, 1};
      descriptor.sampleCount = 4;
      descriptor.format = kColorFormat;
      descriptor.usage = U::RenderAttachment;
      slot.multisampleColor = device.CreateTexture(&descriptor);
      descriptor.format = kDepthFormat;
      descriptor.usage = U::RenderAttachment | U::TextureBinding;
      slot.multisampleDepth = device.CreateTexture(&descriptor);
    }
    slot.hostColor = slot.hostDepth = slot.deviceColor = nullptr;
    slot.readColor = slot.readDepth = nullptr;
    slot.aoDepth = slot.aoNormal = slot.aoRaw = slot.aoBlur = nullptr;
    slot.serial = 0;
  }

  void ensureAoTargets(Slot &slot) {
    if (slot.aoDepth && slot.aoDepth.GetWidth() == width && slot.aoDepth.GetHeight() == height)
      return;
    using U = wgpu::TextureUsage;
    const uint32_t halfW = (width + 1) / 2, halfH = (height + 1) / 2;
    slot.aoDepth = makeTexture(device, width, height, 1, kDepthFormat,
                               U::RenderAttachment | U::TextureBinding | U::CopyDst);
    slot.aoNormal = makeTexture(device, width, height, 1, kNormalFormat,
                                U::RenderAttachment | U::TextureBinding);
    slot.aoRaw = makeTexture(device, halfW, halfH, 1, wgpu::TextureFormat::R32Float,
                             U::StorageBinding | U::TextureBinding);
    slot.aoBlur = makeTexture(device, halfW, halfH, 1, wgpu::TextureFormat::R32Float,
                              U::StorageBinding | U::TextureBinding);
  }

  // The render product that the next submissions draw (setPresentationTarget).
  std::string presentationTarget;

#ifdef __EMSCRIPTEN__
  // Canvas presentation. OVR_WEBGPU_CANVAS names where color frames go: one canvas, by CSS selector
  // or Module.specialHTMLTargets key, that shows every frame, or "product=canvas;product=canvas"
  // entries that show each render product's frames in its own canvas (a product without an entry is
  // not presented). Each presented frame is copied into its canvas's current texture, which the
  // browser presents when the calling task ends, so a page shows frames without reading them back.
  // A canvas takes the render size; style it to scale.
  struct CanvasSurface {
    wgpu::Surface surface;
    uint32_t width = 0, height = 0;
  };
  std::map<std::string, CanvasSurface> canvasSurfaces;

  /** The canvas that shows a product's frames under the setting, or empty. */
  static std::string canvasFor(std::string_view setting, std::string_view product) {
    if (setting.find('=') == std::string_view::npos)
      return std::string(setting);
    for (size_t start = 0; start <= setting.size();) {
      const size_t end = std::min(setting.find(';', start), setting.size());
      const std::string_view entry = setting.substr(start, end - start);
      const size_t separator = entry.find('=');
      if (separator != std::string_view::npos && entry.substr(0, separator) == product)
        return std::string(entry.substr(separator + 1));
      start = end + 1;
    }
    return {};
  }

  void presentToCanvas(const wgpu::CommandEncoder &encoder, const wgpu::Texture &color) {
    const char *value = std::getenv("OVR_WEBGPU_CANVAS");
    const std::string_view setting = value ? value : "";
    // Release the surfaces of canvases the setting no longer names.
    for (auto it = canvasSurfaces.begin(); it != canvasSurfaces.end();) {
      if (setting.find(it->first) == std::string_view::npos)
        it = canvasSurfaces.erase(it);
      else
        ++it;
    }
    const std::string selector =
        setting.empty() ? std::string() : canvasFor(setting, presentationTarget);
    if (selector.empty())
      return;
    auto &canvas = canvasSurfaces[selector];
    if (!canvas.surface) {
      wgpu::EmscriptenSurfaceSourceCanvasHTMLSelector source{};
      source.selector = selector.c_str();
      wgpu::SurfaceDescriptor descriptor{};
      descriptor.nextInChain = &source;
      canvas.surface = instance.CreateSurface(&descriptor);
      if (!canvas.surface) {
        canvasSurfaces.erase(selector);
        throw std::runtime_error("Cannot present to canvas " + selector);
      }
    }
    if (canvas.width != width || canvas.height != height) {
      wgpu::SurfaceConfiguration configuration{};
      configuration.device = device;
      configuration.format = kColorFormat;
      configuration.usage = wgpu::TextureUsage::CopyDst;
      configuration.width = width;
      configuration.height = height;
      configuration.alphaMode = wgpu::CompositeAlphaMode::Opaque;
      canvas.surface.Configure(&configuration);
      canvas.width = width;
      canvas.height = height;
    }
    wgpu::SurfaceTexture current{};
    canvas.surface.GetCurrentTexture(&current);
    if (current.status != wgpu::SurfaceGetCurrentTextureStatus::SuccessOptimal &&
        current.status != wgpu::SurfaceGetCurrentTextureStatus::SuccessSuboptimal)
      throw std::runtime_error("Canvas " + selector + " has no current texture");
    wgpu::TexelCopyTextureInfo source{};
    source.texture = color;
    wgpu::TexelCopyTextureInfo destination{};
    destination.texture = current.texture;
    const wgpu::Extent3D extent{width, height, 1};
    encoder.CopyTextureToTexture(&source, &destination, &extent);
  }
#endif

  // A slot's readbacks complete before it is reused or its frame is read.
  // Nothing else waits for the GPU: queue writes and passes are ordered after
  // the work that used a buffer or texture before, so a frame that a canvas
  // shows (no readback) leaves nothing to wait for. Timestamps map only when
  // the frame is read (`timing`), since mapping them for every frame would
  // make each slot reuse wait for the GPU process to report the frame; in a
  // browser that report can lag several frames behind the work.
  void waitSlot(Slot &slot, bool timing = false) {
    if (!slot.inflight)
      return;
    if (timing && slot.timed && !slot.timingMapped) {
      mapReadback(slot, slot.queryRead);
      slot.timingMapped = true;
    }
    for (auto &future : slot.pending)
      waitFuture(instance, future);
    slot.pending.clear();
    slot.inflight = false;
    // Restore the slot before reporting errors so a failure cannot leave the
    // timestamp buffer mapped for the next submission.
    slot.gpuMilliseconds = 0;
    if (slot.timingMapped) {
      const auto *ticks = static_cast<const uint64_t *>(
          slot.queryRead.GetConstMappedRange(0, kTimestampQueries * 8));
      if (ticks && ticks[3] > ticks[0])
        slot.gpuMilliseconds = double(ticks[3] - ticks[0]) * 1e-6;
      if (ticks && !slot.markNames.empty()) {
        // Each mark's time since the previous one (the first since the frame began), then the rest.
        std::string line = "OVRGPUPASSES";
        uint64_t previous = ticks[0];
        for (size_t index = 0; index < slot.markNames.size(); ++index) {
          const uint64_t at = ticks[4 + 2 * index];
          line += " " + std::string(slot.markNames[index]) + "=" +
                  std::to_string(double(at > previous ? at - previous : 0) * 1e-6);
          previous = at;
        }
        line +=
            " rest=" + std::to_string(double(ticks[3] > previous ? ticks[3] - previous : 0) * 1e-6);
        std::fprintf(stderr, "%s\n", line.c_str());
      }
      slot.queryRead.Unmap();
    }
    slot.timed = false;
    slot.timingMapped = false;
    errors->rethrow();
  }

  void mapReadback(Slot &slot, const wgpu::Buffer &buffer) {
    slot.pending.push_back(buffer.MapAsync(
        wgpu::MapMode::Read, 0, WGPU_WHOLE_MAP_SIZE, wgpu::CallbackMode::WaitAnyOnly,
        [errors = errors](wgpu::MapAsyncStatus status, wgpu::StringView message) {
          if (status != wgpu::MapAsyncStatus::Success)
            errors->record("readback mapping failed: " + text(message));
        }));
  }

  // Visible depth, the Vulkan backend's runtime/visible_depth.cpp: after the colour pass a
  // reduction finds the farthest covered camera depth (visible_depth.comp) and copies it to a word
  // the slot maps. Later frames poll the mapping without waiting, since waiting would make each
  // frame wait for the GPU process; the result lags the frames in flight, which the cascade and
  // grid fits allow for. A slot whose mapping is still pending skips the reduction.
  void recordVisibleDepth(Slot &slot, const wgpu::CommandEncoder &encoder,
                          const wgpu::Texture &depth, const detail::ShadowMatrix &forwardInverse,
                          const detail::ClusterParams &clusters) {
    using BU = wgpu::BufferUsage;
    ensureBuffer(slot.visibleDepth, 4, BU::Storage | BU::CopySrc | BU::CopyDst, "visible depth");
    ensureBuffer(slot.visibleDepthRead, 4, BU::MapRead | BU::CopyDst, "visible depth readback");
    // Nothing covered. The queue write precedes the frame's commands, after the slot's previous
    // use.
    const uint32_t none = 0xffffffffu;
    queue.WriteBuffer(slot.visibleDepth, 0, &none, sizeof(none));
    const bool multisampled = depth.GetSampleCount() > 1;
    auto pass = encoder.BeginComputePass();
    pass.SetPipeline(multisampled ? visibleDepthMultisamplePipeline : visibleDepthPipeline);
    pass.SetBindGroup(
        0, cached(slot.visibleDepthGroup, {depth.Get(), slot.visibleDepth.Get()}, [&] {
          if (multisampled)
            return bindGroup(visibleDepthMultisampleLayout,
                             {bindView(0, depth.CreateView()), bindBuffer(1, slot.visibleDepth)});
          return bindGroup(visibleDepthLayout,
                           {bindView(0, depth.CreateView()), bindSampler(100, nearestClamp),
                            bindBuffer(1, slot.visibleDepth)});
        }));
    pass.DispatchWorkgroups((depth.GetWidth() + 15) / 16, (depth.GetHeight() + 15) / 16, 1);
    pass.End();
    encoder.CopyBufferToBuffer(slot.visibleDepth, 0, slot.visibleDepthRead, 0, 4);
    slot.visibleDepthInverse = forwardInverse;
    slot.visibleDepthRow = clusters.depthRow;
  }

  // After the submission that recorded it.
  void mapVisibleDepth(Slot &slot, uint64_t frameSerial) {
    slot.visibleDepthMapped =
        slot.visibleDepthRead.MapAsync(wgpu::MapMode::Read, 0, 4, wgpu::CallbackMode::WaitAnyOnly,
                                       [](wgpu::MapAsyncStatus, wgpu::StringView) {});
    slot.visibleDepthPending = true;
    slot.visibleDepthSerial = frameSerial;
  }

  // Take the reductions that finished, keeping the newest frame's. A browser delivers WebGPU
  // completions to the module only while it waits for one (wasm-browser notes: the host's yields
  // starve them), so a poll sees the results the renderer's fence and readback waits brought in.
  // Until the first result arrives the oldest pending one is waited for instead: the first frames
  // then fit their cascades and probe grid to what the camera sees.
  void observeVisibleDepth() {
    Slot *oldest = nullptr;
    for (auto &slot : slots)
      if (slot.visibleDepthPending &&
          (!oldest || slot.visibleDepthSerial < oldest->visibleDepthSerial))
        oldest = &slot;
    if (oldest && !visibleDepthObserved) waitFuture(instance, oldest->visibleDepthMapped);
    for (auto &slot : slots) {
      if (!slot.visibleDepthPending ||
          instance.WaitAny(slot.visibleDepthMapped, 0) != wgpu::WaitStatus::Success)
        continue;
      slot.visibleDepthPending = false;
      const auto *bits =
          static_cast<const uint32_t *>(slot.visibleDepthRead.GetConstMappedRange(0, 4));
      if (bits && slot.visibleDepthSerial > visibleDepthObserved) {
        visibleFarDepth =
            detail::visibleClusterDepth(*bits, slot.visibleDepthInverse, slot.visibleDepthRow);
        visibleDepthObserved = slot.visibleDepthSerial;
      }
      slot.visibleDepthRead.Unmap();
    }
  }

  // Work-done fences bound how far recording runs ahead of the GPU now that
  // slot reuse does not: one fence every kFenceInterval submissions, and past
  // kFences the oldest is waited for. Each wait can cost a round trip to the
  // GPU process even when the work finished long ago, so they are sparse.
  static constexpr size_t kFenceInterval = 4, kFences = 3;
  std::deque<wgpu::Future> workFences;
  size_t unfencedSubmissions = 0;

  void fence() {
    if (++unfencedSubmissions < kFenceInterval)
      return;
    unfencedSubmissions = 0;
    workFences.push_back(queue.OnSubmittedWorkDone(
        wgpu::CallbackMode::WaitAnyOnly, [](wgpu::QueueWorkDoneStatus, wgpu::StringView) {}));
    while (workFences.size() > kFences) {
      waitFuture(instance, workFences.front());
      workFences.pop_front();
    }
  }

  // Readback buffers stay mapped for FrameView until the slot is reused.
  void releaseMappings(Slot &slot) {
    for (auto &buffer : slot.mapped)
      buffer.Unmap();
    slot.mapped.clear();
  }

  // Material textures: one texture_2d_array per (format, extent). Vulkan
  // binds them as one bindless array; WebGPU core cannot. When more extents
  // than buckets exist, textures resample to power-of-two bucket extents.
  struct BucketKey {
    wgpu::TextureFormat format;
    uint32_t width, height;
    auto operator<=>(const BucketKey &) const = default;
  };

  static uint32_t levelCount(uint32_t w, uint32_t h) {
    return uint32_t(std::bit_width(std::max(w, h)));
  }

  wgpu::TextureFormat textureFormat(const Texture &t) const {
    switch (t.format) {
    case TextureFormat::Rgba32Float:
      return filterableFloat32 ? wgpu::TextureFormat::RGBA32Float
                               : wgpu::TextureFormat::RGBA16Float;
    case TextureFormat::Rgba16Float:
      return wgpu::TextureFormat::RGBA16Float;
    case TextureFormat::Rgba8:
      break;
    }
    return t.srgb ? wgpu::TextureFormat::RGBA8UnormSrgb : wgpu::TextureFormat::RGBA8Unorm;
  }

  // Upload bytes in the WebGPU texture format (RGBA32F becomes RGBA16F when
  // the adapter cannot filter 32-bit floats); other bytes upload as they are.
  std::span<const uint8_t> converted(const Texture &t, std::span<const uint8_t> bytes,
                                     std::vector<uint8_t> &result) const {
    if (t.format != TextureFormat::Rgba32Float || filterableFloat32) return bytes;
    result.assign(bytes.size() / 2, 0);
    for (size_t i = 0; i < bytes.size() / 4; ++i) {
      float value;
      std::memcpy(&value, bytes.data() + 4 * i, 4);
      const auto half = halfFromFloat(value);
      std::memcpy(result.data() + 2 * i, &half, 2);
    }
    return result;
  }

  static uint32_t texelBytes(wgpu::TextureFormat format) {
    switch (format) {
    case wgpu::TextureFormat::RGBA32Float:
      return 16;
    case wgpu::TextureFormat::RGBA16Float:
      return 8;
    default:
      return 4;
    }
  }

  void writeLevel(const wgpu::Texture &texture, uint32_t layer, uint32_t level, uint32_t w,
                  uint32_t h, std::span<const uint8_t> bytes, uint32_t bytesPerTexel) {
    wgpu::TexelCopyTextureInfo target{};
    target.texture = texture;
    target.mipLevel = level;
    target.origin = {0, 0, layer};
    wgpu::TexelCopyBufferLayout dataLayout{};
    dataLayout.bytesPerRow = w * bytesPerTexel;
    dataLayout.rowsPerImage = h;
    wgpu::Extent3D extent{w, h, 1};
    queue.WriteTexture(&target, bytes.data(), bytes.size(), &dataLayout, &extent);
  }

  // A filtered draw into one level of a bucket layer: mip generation, resampling into a larger
  // bucket extent, and re-bucketing a previous layer.
  struct MipDraw {
    wgpu::TextureView source;
    float sourceLayer, level;
    wgpu::Texture target;
    uint32_t layer, targetLevel;
  };

  static void appendMipChain(std::vector<MipDraw> &draws, const wgpu::Texture &bucket,
                             uint32_t layer) {
    for (uint32_t level = 1; level < bucket.GetMipLevelCount(); ++level) {
      wgpu::TextureViewDescriptor sourceView{};
      sourceView.dimension = wgpu::TextureViewDimension::e2DArray;
      sourceView.baseMipLevel = level - 1;
      sourceView.mipLevelCount = 1;
      sourceView.baseArrayLayer = layer;
      sourceView.arrayLayerCount = 1;
      draws.push_back({bucket.CreateView(&sourceView), 0, 0, bucket, layer, level});
    }
  }

  // Record the draws in order; each reads levels the earlier ones wrote.
  void recordMipDraws(const wgpu::CommandEncoder &encoder, const std::vector<MipDraw> &draws) {
    PushRing push;
    for (const auto &draw : draws) {
      const float parameters[4]{draw.sourceLayer, draw.level, 0, 0};
      push.add(parameters, sizeof(parameters));
    }
    push.flush(device, queue, pushLayout);
    for (size_t i = 0; i < draws.size(); ++i) {
      const auto &d = draws[i];
      const uint32_t offset = uint32_t(i * kPushStride);
      wgpu::RenderPassColorAttachment color{};
      color.view = subresource(d.target, d.targetLevel, d.layer);
      color.loadOp = wgpu::LoadOp::Clear;
      color.storeOp = wgpu::StoreOp::Store;
      wgpu::RenderPassDescriptor descriptor{};
      descriptor.colorAttachmentCount = 1;
      descriptor.colorAttachments = &color;
      auto pass = encoder.BeginRenderPass(&descriptor);
      pass.SetPipeline(blitPipeline(d.target.GetFormat()));
      pass.SetBindGroup(
          0, bindGroup(blitLayout, {bindView(0, d.source), bindSampler(1, linearClamp)}));
      pass.SetBindGroup(1, emptyGroup);
      pass.SetBindGroup(2, push.group, 1, &offset);
      pass.Draw(3);
      pass.End();
    }
  }

  // Write an image's bytes into its bucket layer. At the bucket extent its levels upload directly
  // (supplied mips, or generated ones); at a smaller authored extent it stages, then filters into
  // the bucket extent. Filtered levels append to `staged` (resampling) and `mips` (generation),
  // recorded after every write.
  void writeImage(const Texture &t, const wgpu::Texture &bucket, uint32_t layer, bool resampled,
                  std::vector<MipDraw> &staged,
                  std::vector<std::pair<wgpu::Texture, uint32_t>> &mips) {
    const auto format = bucket.GetFormat();
    const uint32_t bytesPerTexel = texelBytes(format), levels = bucket.GetMipLevelCount();
    std::vector<uint8_t> scratch;
    if (resampled) {
      using U = wgpu::TextureUsage;
      auto staging =
          makeTexture(device, t.width, t.height, 1, format, U::TextureBinding | U::CopyDst);
      writeLevel(staging, 0, 0, t.width, t.height, converted(t, t.rgba, scratch), bytesPerTexel);
      staged.push_back({arrayView(staging), 0, 0, bucket, layer, 0});
      mips.emplace_back(bucket, layer);
      return;
    }
    writeLevel(bucket, layer, 0, t.width, t.height, converted(t, t.rgba, scratch), bytesPerTexel);
    if (t.mips.empty()) {
      if (levels > 1) mips.emplace_back(bucket, layer);
      return;
    }
    const auto chain = converted(t, t.mips, scratch);
    size_t offset = 0;
    for (uint32_t level = 1; level < levels; ++level) {
      const uint32_t w = std::max(1u, t.width >> level), h = std::max(1u, t.height >> level);
      const size_t bytes = size_t(w) * h * bytesPerTexel;
      writeLevel(bucket, layer, level, w, h, chain.subspan(offset, bytes), bytesPerTexel);
      offset += bytes;
    }
  }

  void uploadTextureSet(std::span<const Texture> input, std::span<const uint32_t> previous = {}) {
    const uint32_t maxExtent = 16384;
    std::vector<BucketKey> exact;
    for (const auto &t : input)
      exact.push_back({textureFormat(t), t.width, t.height});
    // Exact-texel tables (environment, DFG, irradiance) keep their extents and buckets. A bucket
    // key holds only format and extent, so classes that contain one never round or merge.
    std::set<BucketKey> pinned;
    for (size_t i = 0; i < input.size(); ++i)
      if (input[i].exactTexels) pinned.insert(exact[i]);
    auto keys = exact;
    std::vector<bool> resampled(input.size(), false);
    // Buckets a set of keys needs, one per maxArrayLayers textures of each key.
    const auto bucketsNeeded = [&](const std::map<BucketKey, uint32_t> &counts) {
      size_t total = 0;
      for (const auto &[key, count] : counts)
        total += (count + maxArrayLayers - 1) / maxArrayLayers;
      return total;
    };
    const auto countKeys = [&] {
      std::map<BucketKey, uint32_t> counts;
      for (const auto &key : keys) ++counts[key];
      return counts;
    };
    const auto resamplable = [&](const BucketKey &key) { return !pinned.contains(key); };
    if (bucketsNeeded(countKeys()) > kTextureBuckets) {
      // Power-of-two extent classes first.
      for (auto &key : keys)
        if (resamplable(key))
          key = {key.format, std::min(std::bit_ceil(key.width), maxExtent),
                 std::min(std::bit_ceil(key.height), maxExtent)};
      // Then merge two classes of one format into their enclosing extent, the pair that adds the
      // fewest texels first, until the set fits. Textures of the smaller class resample up to it.
      for (auto counts = countKeys(); bucketsNeeded(counts) > kTextureBuckets;
           counts = countKeys()) {
        std::optional<std::pair<BucketKey, BucketKey>> best;
        uint64_t bestCost = UINT64_MAX;
        for (auto a = counts.begin(); a != counts.end(); ++a)
          for (auto b = std::next(a); b != counts.end(); ++b) {
            if (a->first.format != b->first.format || !resamplable(a->first) ||
                !resamplable(b->first))
              continue;
            const uint64_t w = std::max(a->first.width, b->first.width);
            const uint64_t h = std::max(a->first.height, b->first.height);
            const uint64_t cost = (w * h - uint64_t(a->first.width) * a->first.height) * a->second +
                                  (w * h - uint64_t(b->first.width) * b->first.height) * b->second;
            if (cost < bestCost) {
              bestCost = cost;
              best = {a->first, b->first};
            }
          }
        if (!best)
          throw std::invalid_argument("WebGPU texture set needs more than " +
                                      std::to_string(kTextureBuckets) + " buckets of " +
                                      std::to_string(maxArrayLayers) + " layers");
        const BucketKey merged{best->first.format, std::max(best->first.width, best->second.width),
                               std::max(best->first.height, best->second.height)};
        for (auto &key : keys)
          if (key == best->first || key == best->second) key = merged;
      }
      for (size_t i = 0; i < keys.size(); ++i) resampled[i] = keys[i] != exact[i];
    }
    std::map<BucketKey, std::vector<uint32_t>> grouped;
    for (uint32_t i = 0; i < keys.size(); ++i)
      grouped[keys[i]].push_back(i);
    // Split groups beyond the device's array-layer limit into more buckets.
    std::vector<std::pair<BucketKey, std::vector<uint32_t>>> members;
    for (auto &[key, indices] : grouped)
      for (size_t first = 0; first < indices.size(); first += maxArrayLayers)
        members.emplace_back(
            key, std::vector<uint32_t>(indices.begin() + first,
                                       indices.begin() +
                                           std::min(indices.size(), first + maxArrayLayers)));
    if (members.size() > kTextureBuckets)
      throw std::invalid_argument("WebGPU texture set exceeds " + std::to_string(kTextureBuckets) +
                                  " buckets of " + std::to_string(maxArrayLayers) + " layers");

    std::vector<wgpu::Texture> newBuckets;
    std::vector<TextureSlot> table(std::max<size_t>(input.size(), 1));
    auto encoder = device.CreateCommandEncoder();
    std::vector<std::pair<wgpu::Texture, uint32_t>> generateMips;
    // Re-bucketed previous layers first, then staged images, then generated mips, which read what
    // both wrote.
    std::vector<MipDraw> resamples, staged;
    for (const auto &[key, indices] : members) {
      const uint32_t levels = levelCount(key.width, key.height);
      using U = wgpu::TextureUsage;
      auto bucket =
          makeTexture(device, key.width, key.height, uint32_t(indices.size()), key.format,
                      U::TextureBinding | U::CopyDst | U::CopySrc | U::RenderAttachment, levels);
      const uint32_t bucketIndex = uint32_t(newBuckets.size());
      for (uint32_t layer = 0; layer < indices.size(); ++layer) {
        const uint32_t index = indices[layer];
        const auto &t = input[index];
        table[index] = {bucketIndex, layer, key.width, key.height, levels, {}};
        // A byte-identical image from the previous table with the same
        // bucket format and extent copies on the GPU, mips included.
        if (index < previous.size() && previous[index] != UINT32_MAX) {
          const auto &old = textureSlots.at(previous[index]);
          const auto &source = buckets.at(old.bucket);
          if (source.GetFormat() == key.format && old.width == key.width &&
              old.height == key.height && old.levels == levels) {
            for (uint32_t level = 0; level < levels; ++level) {
              wgpu::TexelCopyTextureInfo from{};
              from.texture = source;
              from.mipLevel = level;
              from.origin = {0, 0, old.layer};
              wgpu::TexelCopyTextureInfo to{};
              to.texture = bucket;
              to.mipLevel = level;
              to.origin = {0, 0, layer};
              wgpu::Extent3D extent{std::max(1u, key.width >> level),
                                    std::max(1u, key.height >> level), 1};
              encoder.CopyTextureToTexture(&from, &to, &extent);
            }
            continue;
          }
          // A reused image whose bucket extent changed and whose bytes were omitted resamples on
          // the GPU, each new level from the smallest previous level that still covers it.
          if (t.rgba.empty()) {
            if (source.GetFormat() != key.format)
              throw std::invalid_argument("Texture reuse source differs from resident image");
            const auto view = arrayView(source);
            for (uint32_t level = 0; level < levels; ++level) {
              const uint32_t w = std::max(1u, key.width >> level),
                             h = std::max(1u, key.height >> level);
              uint32_t from = 0;
              while (from + 1 < old.levels && std::max(1u, old.width >> (from + 1)) >= w &&
                     std::max(1u, old.height >> (from + 1)) >= h)
                ++from;
              resamples.push_back({view, float(old.layer), float(from), bucket, layer, level});
            }
            continue;
          }
        }
        // A pending image (no bytes, no reuse source) is written by writeTextures.
        if (t.rgba.empty()) continue;
        writeImage(t, bucket, layer, resampled[index], staged, generateMips);
      }
      newBuckets.push_back(bucket);
    }
    auto draws = std::move(resamples);
    draws.insert(draws.end(), staged.begin(), staged.end());
    for (const auto &[bucket, layer] : generateMips) appendMipChain(draws, bucket, layer);
    recordMipDraws(encoder, draws);
    auto commands = encoder.Finish();
    queue.Submit(1, &commands);

    auto tableBuffer =
        makeBuffer(device, table.size() * sizeof(TextureSlot),
                   wgpu::BufferUsage::Storage | wgpu::BufferUsage::CopyDst, "texture table");
    queue.WriteBuffer(tableBuffer, 0, table.data(), table.size() * sizeof(TextureSlot));
    std::vector<wgpu::BindGroupEntry> entries{bindSampler(0, materialSampler),
                                              bindBuffer(1, tableBuffer)};
    const auto fallback = arrayView(dummyBucket);
    for (uint32_t i = 0; i < kTextureBuckets; ++i)
      entries.push_back(
          bindView(2 + i, i < newBuckets.size() ? arrayView(newBuckets[i]) : fallback));
    wgpu::BindGroupDescriptor descriptor{};
    descriptor.layout = textureLayout;
    descriptor.entryCount = entries.size();
    descriptor.entries = entries.data();
    auto group = device.CreateBindGroup(&descriptor);
    errors->rethrow();
    std::vector<TextureSource> sources;
    for (size_t i = 0; i < input.size(); ++i)
      sources.push_back({input[i].width, input[i].height, bool(resampled[i]), keys[i].format});
    buckets = std::move(newBuckets);
    textureSources = std::move(sources);
    textureTable = tableBuffer;
    textureSlots = std::move(table);
    textureGroup = group;
    textureCount = uint32_t(input.size());
  }

  wgpu::Buffer &ensureBuffer(wgpu::Buffer &buffer, uint64_t size, wgpu::BufferUsage usage,
                             const char *label) {
    if (!buffer || buffer.GetSize() < size)
      buffer = makeBuffer(device, size, usage, label);
    return buffer;
  }

  // Instance attributes are interleaved records, as on Vulkan; records upload
  // directly, and an optional, authoritative transform stream merges in.
  void writeInstances(const wgpu::Buffer &buffer, const InstanceView &instances, size_t first,
                      size_t count) {
    const auto records = instances.records().subspan(first, count);
    if (!instances.separateTransforms()) {
      queue.WriteBuffer(buffer, first * sizeof(Instance), records.data(), records.size_bytes());
      return;
    }
    stagedInstances.assign(records.begin(), records.end());
    for (size_t i = 0; i < count; ++i)
      stagedInstances[i].transform = instances.transform(first + i);
    queue.WriteBuffer(buffer, first * sizeof(Instance), stagedInstances.data(),
                      records.size_bytes());
  }
  void writeInstances(const wgpu::Buffer &buffer, const InstanceView &instances) {
    writeInstances(buffer, instances, 0, instances.size());
  }

  // Every view of a step submits the same instances, each into its own slot:
  // a slot catches up from the version its buffer holds, so only records
  // edited since then upload. A history that cannot say what changed (a
  // replaced table, another count, an untracked view) uploads every record.
  void uploadInstances(Slot &slot, const InstanceView &instances) {
    auto &ranges = slot.changedInstances;
    if (!slot.instanceCount || slot.instanceCount != instances.size() || !instances.tracked() ||
        !instances.changesSince(slot.instanceVersion, ranges)) {
      writeInstances(slot.instances, instances);
    } else if (!ranges.empty()) {
      // Nearby edits share one write; scattered ones past a few writes
      // upload as a single span, since each write has a fixed cost.
      constexpr size_t kGap = 16, kMaxWrites = 32;
      size_t merged = 0;
      for (const auto range : ranges) {
        if (merged && range.first <= ranges[merged - 1].first + ranges[merged - 1].count + kGap)
          ranges[merged - 1].count = range.first + range.count - ranges[merged - 1].first;
        else
          ranges[merged++] = range;
      }
      ranges.resize(merged);
      if (ranges.size() > kMaxWrites)
        ranges = {{ranges.front().first,
                   ranges.back().first + ranges.back().count - ranges.front().first}};
      for (const auto range : ranges)
        writeInstances(slot.instances, instances, range.first, range.count);
    }
    slot.instanceVersion = instances.version();
    slot.instanceCount = instances.tracked() ? instances.size() : 0;
  }

  // The occlusion hierarchy of a slot's prepass depth, as the Vulkan backend builds it
  // (CameraOcclusion): level 0 holds each 8 x 8 pixel cell's depth range, of the render extent
  // padded to powers of two, and each further level halves it. Levels and their reduction groups
  // are made again only for another depth target.
  void prepareHierarchy(Slot &slot, const wgpu::Texture &depth) {
    if (slot.hierarchy && slot.hierarchySource == depth.Get()) return;
    slot.hierarchyWidth = std::max(1u, std::bit_ceil(width) / 8);
    slot.hierarchyHeight = std::max(1u, std::bit_ceil(height) / 8);
    const uint32_t levels = std::bit_width(std::max(slot.hierarchyWidth, slot.hierarchyHeight));
    wgpu::TextureDescriptor descriptor{};
    descriptor.size = {slot.hierarchyWidth, slot.hierarchyHeight, 1};
    descriptor.format = wgpu::TextureFormat::RGBA32Float;
    descriptor.mipLevelCount = levels;
    descriptor.usage = wgpu::TextureUsage::StorageBinding | wgpu::TextureUsage::TextureBinding;
    descriptor.label = "occlusion hierarchy";
    slot.hierarchy = device.CreateTexture(&descriptor);
    slot.reduceGroups.clear();
    const auto level = [&](uint32_t index) {
      wgpu::TextureViewDescriptor view{};
      view.baseMipLevel = index;
      view.mipLevelCount = 1;
      return slot.hierarchy.CreateView(&view);
    };
    for (uint32_t i = 0; i < levels; ++i) {
      if (i == 0 && samples == 4)
        slot.reduceGroups.push_back(bindGroup(
            reduceMultisampleLayout, {bindView(0, depth.CreateView()), bindView(1, level(0))}));
      else
        slot.reduceGroups.push_back(
            bindGroup(reduceLayout, {bindView(0, i ? level(i - 1) : depth.CreateView()),
                                     bindSampler(100, nearestClamp), bindView(1, level(i))}));
    }
    slot.hierarchySource = depth.Get();
  }

  const SegmentPlan &planSegments(std::span<const Draw> draws, const InstanceView &instances) {
    auto &plan = segmentPlan;
    const auto same = [](const Draw &a, const Draw &b) {
      return a.firstIndex == b.firstIndex && a.indexCount == b.indexCount &&
             a.firstInstance == b.firstInstance && a.instanceCount == b.instanceCount &&
             a.boundsMin == b.boundsMin && a.boundsMax == b.boundsMax &&
             a.cullBackFaces == b.cullBackFaces && a.frontFaceClockwise == b.frontFaceClockwise;
    };
    // Visibility, translucency, opacity and the transform's handedness: a segment's inputs from one
    // instance.
    const auto segmentKey = [&](size_t index) {
      const auto &material = instances.material(index);
      return uint8_t((material.opacity > 0 && material.tint[3] > 0 ? 1 : 0) |
                     (isTransparent(material) ? 2 : 0) | (needsOpacity(material) ? 4 : 0) |
                     (transformDeterminant(instances.transform(index)) < 0 ? 8 : 0));
    };
    if (plan.valid && instances.tracked() && plan.instanceCount == instances.size() &&
        plan.keys.size() == instances.size() &&
        std::equal(draws.begin(), draws.end(), plan.draws.begin(), plan.draws.end(), same)) {
      if (plan.version == instances.version()) return plan;
      bool kept = instances.changesSince(plan.version, plan.changed);
      for (size_t r = 0; kept && r < plan.changed.size(); ++r)
        for (size_t i = plan.changed[r].first;
             kept && i < plan.changed[r].first + plan.changed[r].count; ++i)
          kept = segmentKey(i) == plan.keys[i];
      if (kept) {
        plan.version = instances.version();
        return plan;
      }
    }
    ++plan.revision;
    plan.draws.assign(draws.begin(), draws.end());
    plan.version = instances.version();
    plan.instanceCount = instances.size();
    plan.keys.resize(instances.size());
    for (size_t i = 0; i < instances.size(); ++i) plan.keys[i] = segmentKey(i);
    plan.ranges.assign(draws.size(), {0, 0});
    plan.segments.clear();
    for (size_t d = 0; d < draws.size(); ++d) {
      const auto &draw = draws[d];
      const auto begin = uint32_t(plan.segments.size());
      bool translucent = false;
      for (uint32_t j = 0; j < draw.instanceCount && !translucent; ++j) {
        const uint32_t index = draw.firstInstance + j;
        const auto &material = instances.material(index);
        if (material.opacity <= 0 || material.tint[3] <= 0) continue;
        translucent = isTransparent(material);
        const bool clockwise =
            draw.cullBackFaces && transformDeterminant(instances.transform(index)) < 0
                ? !draw.frontFaceClockwise
                : draw.frontFaceClockwise;
        const bool opacity = needsOpacity(material);
        auto *last = plan.segments.size() > begin ? &plan.segments.back() : nullptr;
        if (last && last->firstInstance + last->instanceCount == index &&
            last->clockwise == clockwise && last->opacity == opacity)
          ++last->instanceCount;
        else
          plan.segments.push_back({index, 1, clockwise, opacity});
      }
      if (translucent)
        plan.segments.resize(begin);
      else
        plan.ranges[d] = {begin, uint32_t(plan.segments.size()) - begin};
    }
    plan.valid = true;
    return plan;
  }

  void setVertexInput(const wgpu::RenderPassEncoder &pass, const wgpu::Buffer &instanceBuffer) {
    pass.SetVertexBuffer(0, vertices);
    pass.SetVertexBuffer(1, instanceBuffer);
    pass.SetIndexBuffer(indices, wgpu::IndexFormat::Uint32);
  }
};

WebGpuBackend::WebGpuBackend(const RendererOptions &options)
    : impl(std::make_unique<Impl>(options)) {}
WebGpuBackend::~WebGpuBackend() {
  for (auto &slot : impl->slots) {
    try {
      impl->waitSlot(slot);
    } catch (...) {
    }
    impl->releaseMappings(slot);
  }
}

const std::string &WebGpuBackend::deviceName() const { return impl->name; }

BackendCapabilities WebGpuBackend::capabilities() const noexcept {
  return BackendCapabilities{.gpuCapture = true,
                             .gpuTimestamps = impl->timestamps,
                             .framesInFlight = kFrameCount,
                             .depthCapture = true,
                             .sceneDiffuseGI = impl->gi != nullptr,
                             .selection = true,
                             .selectionOutlines = true};
}

void WebGpuBackend::resize(uint32_t width, uint32_t height) {
  auto &p = *impl;
  if (!width || !height || width > kMaxDimension || height > kMaxDimension)
    throw std::invalid_argument("Invalid output dimensions");
  if (width == p.outputWidth && height == p.outputHeight)
    return;
  // Keep the current size's targets for when it renders again. Submission waits for and unmaps a
  // slot before reusing it, so a kept set needs no wait here; textures still in flight stay alive
  // until the GPU is done.
  if (p.outputWidth && p.outputHeight && p.slots[0].color) {
    if (p.sizedTargets.size() >= Impl::kRetainedSizes)
      p.sizedTargets.erase(p.sizedTargets.begin());
    auto &kept = p.sizedTargets[{p.outputWidth, p.outputHeight}];
    for (size_t i = 0; i < kFrameCount; ++i)
      kept[i] = Impl::takeTargets(p.slots[i]);
  }
  p.width = detail::renderExtent(width, p.scalePercent);
  p.height = detail::renderExtent(height, p.scalePercent);
  p.outputWidth = width;
  p.outputHeight = height;
  if (auto found = p.sizedTargets.find({width, height}); found != p.sizedTargets.end()) {
    for (size_t i = 0; i < kFrameCount; ++i) {
      Impl::giveTargets(p.slots[i], std::move(found->second[i]));
      p.slots[i].serial = 0; // Tokens of frames rendered at another size expire.
    }
    p.sizedTargets.erase(found);
    return;
  }
  for (auto &slot : p.slots) {
    p.waitSlot(slot);
    p.releaseMappings(slot);
    p.makeTargets(slot);
  }
}

void WebGpuBackend::setPresentationTarget(std::string_view product) {
  impl->presentationTarget.assign(product);
}

void WebGpuBackend::upload(std::span<const Vertex> v, std::span<const uint32_t> idx) {
  const GeometryChunk chunk{v, idx};
  uploadChunks(std::span(&chunk, 1));
}

void WebGpuBackend::uploadChunks(std::span<const GeometryChunk> chunks) {
  auto &p = *impl;
  size_t vertexCount = 0, indexCount = 0;
  for (const auto &chunk : chunks) {
    if (chunk.vertices.size() > UINT32_MAX - vertexCount ||
        chunk.indices.size() > UINT32_MAX - indexCount)
      throw std::invalid_argument("Geometry exceeds 32-bit limits");
    vertexCount += chunk.vertices.size();
    indexCount += chunk.indices.size();
  }
  // In-flight frames keep the replaced buffers alive; no slot waits needed.
  if (p.lodMode != Impl::LodMode::Off && !p.lods)
    p.lods = std::make_unique<WebGpuCameraLods>(p.largeScene);
  // New geometry is weighed again by its first frame.
  p.lodActive = p.lodMode == Impl::LodMode::On || p.largeScene;
  if (!vertexCount && !indexCount) {
    p.vertices = nullptr;
    p.indices = nullptr;
    p.indexCount = 0;
    if (p.lods) p.lods->reset({}, 0);
    p.shadowScene.upload(chunks);
    return;
  }
  if (!vertexCount || !indexCount || indexCount % 3)
    throw std::invalid_argument("Expected indexed triangles");
  for (const auto &chunk : chunks)
    for (auto i : chunk.indices)
      if (i >= vertexCount)
        throw std::invalid_argument("Index outside vertex array");
  const auto copyDst = wgpu::BufferUsage::CopyDst;
  // GI's software scene reads the geometry as storage (software_scene_build.comp).
  const auto storage = p.sceneProbes ? wgpu::BufferUsage::Storage : wgpu::BufferUsage::None;
  auto vertexBuffer = makeBuffer(p.device, vertexCount * sizeof(Vertex),
                                 wgpu::BufferUsage::Vertex | storage | copyDst, "vertices");
  // LOD chains append to the scene's indices. Large-scene chains keep 5.25% of a candidate's
  // triangles; a quarter of the scene's indices leaves room for every candidate, within the
  // device's buffer (and storage binding) limits.
  size_t indexCapacity = indexCount;
  if (p.lods) {
    const uint64_t limit =
        std::min<uint64_t>(p.maxBufferSize, storage != wgpu::BufferUsage::None ? p.maxStorageBinding
                                                                               : p.maxBufferSize) /
        sizeof(uint32_t);
    indexCapacity =
        size_t(std::clamp<uint64_t>(std::min<uint64_t>(indexCount + indexCount / 4, UINT32_MAX),
                                    indexCount, std::max<uint64_t>(limit, indexCount)));
  }
  auto indexBuffer = makeBuffer(p.device, indexCapacity * sizeof(uint32_t),
                                wgpu::BufferUsage::Index | storage | copyDst, "indices");
  size_t vertexOffset = 0, indexOffset = 0;
  for (const auto &chunk : chunks) {
    const auto vspan = std::as_bytes(chunk.vertices);
    // WriteBuffer sizes must be multiples of four; Vertex is 44 bytes.
    if (!vspan.empty())
      p.queue.WriteBuffer(vertexBuffer, vertexOffset, vspan.data(), vspan.size());
    vertexOffset += vspan.size();
    const auto ispan = std::as_bytes(chunk.indices);
    if (!ispan.empty())
      p.queue.WriteBuffer(indexBuffer, indexOffset, ispan.data(), ispan.size());
    indexOffset += ispan.size();
  }
  p.errors->rethrow();
  p.vertices = vertexBuffer;
  p.indices = indexBuffer;
  p.indexCount = uint32_t(indexCount);
  if (p.lods) p.lods->reset(chunks, uint32_t(indexCapacity));
  if (p.gi) p.gi->schedule().invalidate(true); // Retained probe hits address the replaced geometry.
  p.shadowScene.upload(chunks);
}

void WebGpuBackend::uploadTextures(std::span<const Texture> input) {
  uploadTexturesWithReuse(input, {}, detail::TextureCoverageChange::Unknown);
}

namespace {
// An image's extent, format and color space, and its bytes unless `withoutBytes`.

void validateTexture(const Texture &t, bool withoutBytes) {
  if (!t.bytesPerPixel() || !t.width || !t.height || t.width > kMaxDimension ||
      t.height > kMaxDimension ||
      (!withoutBytes && uint64_t(t.width) * t.height * t.bytesPerPixel() != t.rgba.size()))
    throw std::invalid_argument("Invalid texture dimensions or byte count");
  if (t.format != TextureFormat::Rgba8 && t.srgb)
    throw std::invalid_argument("Floating point textures must be linear");
  size_t mipBytes = 0;
  for (uint32_t w = t.width, h = t.height; w > 1 || h > 1;) {
    w = std::max(1u, w / 2);
    h = std::max(1u, h / 2);
    mipBytes += size_t(w) * h * t.bytesPerPixel();
  }
  if (!t.mips.empty() && t.mips.size() != mipBytes)
    throw std::invalid_argument("Incomplete precomputed texture mip chain");
}
} // namespace

void WebGpuBackend::uploadTexturesWithReuse(std::span<const Texture> input,
                                            std::span<const uint32_t> previousIndices,
                                            detail::TextureCoverageChange coverage) {
  auto &p = *impl;
  if (!previousIndices.empty() && previousIndices.size() != input.size())
    throw std::invalid_argument("Texture reuse map size differs from table");
  for (auto index : previousIndices)
    if (index != UINT32_MAX && index >= p.textureCount)
      throw std::invalid_argument("Texture reuse index outside previous table");
  for (size_t i = 0; i < input.size(); ++i) {
    const auto &t = input[i];
    // A reused image may omit its bytes; it must keep the resident image's extent and format. An
    // image without bytes or a reuse source is pending: writeTextures supplies it.
    const uint32_t previous = previousIndices.empty() ? UINT32_MAX : previousIndices[i];
    const bool withoutBytes = t.rgba.empty() && t.mips.empty();
    if (withoutBytes && previous != UINT32_MAX) {
      const auto &resident = p.textureSources.at(previous);
      if (resident.width != t.width || resident.height != t.height ||
          resident.format != p.textureFormat(t))
        throw std::invalid_argument("Texture reuse source differs from resident image");
    }
    validateTexture(t, withoutBytes);
  }
  // The new set replaces the resident set only after every upload succeeds.
  p.uploadTextureSet(input, previousIndices);
  if (p.gi) p.gi->schedule().invalidate(); // Probe hits shade with the replaced textures.
  if (coverage == detail::TextureCoverageChange::Unknown)
    p.shadowScene.invalidate();
}

void WebGpuBackend::writeTextures(std::span<const uint32_t> indices,
                                  std::span<const Texture> textures) {
  auto &p = *impl;
  if (indices.size() != textures.size())
    throw std::invalid_argument("Texture write indices differ from images");
  for (size_t i = 0; i < indices.size(); ++i) {
    const auto &t = textures[i];
    if (indices[i] >= p.textureCount)
      throw std::invalid_argument("Texture write outside the table");
    const auto &entry = p.textureSources[indices[i]];
    if (entry.width != t.width || entry.height != t.height || entry.format != p.textureFormat(t))
      throw std::invalid_argument("Texture write differs from its table entry");
    validateTexture(t, false);
  }
  auto encoder = p.device.CreateCommandEncoder();
  std::vector<Impl::MipDraw> draws;
  std::vector<std::pair<wgpu::Texture, uint32_t>> generateMips;
  for (size_t i = 0; i < indices.size(); ++i) {
    const auto &slot = p.textureSlots[indices[i]];
    p.writeImage(textures[i], p.buckets.at(slot.bucket), slot.layer,
                 p.textureSources[indices[i]].resampled, draws, generateMips);
  }
  for (const auto &[bucket, layer] : generateMips) Impl::appendMipChain(draws, bucket, layer);
  p.recordMipDraws(encoder, draws);
  auto commands = encoder.Finish();
  p.queue.Submit(1, &commands);
  p.errors->rethrow();
  if (p.gi) p.gi->schedule().invalidate(); // Probe hits shade with the written textures.
  p.shadowScene.invalidate();              // Cutouts read them.
}

void WebGpuBackend::setLightFieldRegion(const std::array<float, 3> &lo,
                                        const std::array<float, 3> &hi) {
  impl->lightFieldRegion = std::make_pair(lo, hi);
}

void WebGpuBackend::uploadLights(std::span<const Light> lights) {
  // Local lights are bounded where their irradiance falls below a fraction of the brightest
  // directional light's (detail::boundLightRanges; OVR_LIGHT_CUTOFF overrides it): USD falloff is
  // unbounded, so otherwise every light reaches every cluster. Large scenes use 0.15, as on Vulkan,
  // whose far field keeps the bounded lights' distant light; here it is dropped. Scenes with many
  // local lights use 0.01: an indoor sun makes 0.15 a short range, and each light's range window
  // then left a dim disk around it (a 54k-prim warehouse with 551 rectangle lights: 11/255 darker
  // on average, half its pixels off by more than 8/255, against 1/255 and none at 0.01). Unbounded,
  // that warehouse's colour pass took 54 ms of GPU time.
  constexpr size_t kManyLocalLights = 256;
  const size_t localLights =
      size_t(std::count_if(lights.begin(), lights.end(), [](const Light &light) {
        return light.type != LightType::Directional;
      }));
  const float cutoff = impl->largeScene ? .15f : localLights >= kManyLocalLights ? .01f : 0.f;
  // With a receiver region (setLightFieldRegion), eligible lights split into a near range and the
  // far field, and only the rest are bounded by the cutoff (the Vulkan backend's materials.cpp
  // uploadLights).
  const auto settings = lighting::LightFarFieldSettings::fromEnvironment();
  const bool field = impl->lightFieldRegion && settings.enabled;
  auto prepared = detail::prepareLights(lights, cutoff, field);
  if (field) {
    std::vector<const lighting::PhotometricLookup *> profiles;
    std::vector<float> peaks;
    std::vector<char> photometric;
    for (bool directional : {true, false})
      for (const auto &light : lights)
        if ((light.type == LightType::Directional) == directional) {
          photometric.push_back(bool(light.photometry));
          profiles.push_back(light.photometry.get());
          peaks.push_back(detail::photometricPeak(light));
        }
    std::unique_ptr<bool[]> flags(new bool[photometric.size()]);
    for (size_t i = 0; i < photometric.size(); ++i) flags[i] = photometric[i] != 0;
    std::vector<float> before;
    for (const auto &record : prepared.records) before.push_back(record.positionRange[3]);
    impl->lightFarField = lighting::buildLightFarField(
        prepared.records, {flags.get(), photometric.size()}, impl->lightFieldRegion->first,
        impl->lightFieldRegion->second, settings, &impl->lightFarField, detail::shadowViewLimit,
        std::span<const lighting::PhotometricLookup *const>(profiles));
    std::unique_ptr<bool[]> taken(new bool[before.size()]);
    for (size_t i = 0; i < before.size(); ++i)
      taken[i] = prepared.records[i].positionRange[3] != before[i];
    detail::boundLightRanges(prepared.records, peaks, detail::lightCutoffFraction(cutoff),
                             {taken.get(), before.size()});
  } else
    impl->lightFarField = {};
  const size_t prefix = lights.size() * sizeof(detail::LightRecord) + 16;
  if (prefix > impl->maxStorageBinding)
    throw std::length_error("Light buffer exceeds the device's storage binding size");
  auto photometry =
      lighting::prepareLightPhotometry(lights, impl->maxStorageBinding - prefix, impl->photometry);
  if (impl->lightRevision == UINT64_MAX)
    throw std::overflow_error("Light revision exhausted");
  impl->lights = std::move(prepared);
  impl->photometry = std::move(photometry);
  ++impl->lightRevision;
}

DepthCapture WebGpuBackend::captureDepth(const DepthCaptureRequest &request) {
  auto &p = *impl;
  detail::DepthCaptureScene scene(request, p.indexCount, p.textureCount);
  const auto instances = scene.instances;
  if (instances.size() > p.captureInstanceCapacity) {
    const size_t capacity = std::max(instances.size(), p.captureInstanceCapacity * 2);
    p.captureInstances =
        makeBuffer(p.device, capacity * sizeof(Instance),
                   wgpu::BufferUsage::Vertex | wgpu::BufferUsage::CopyDst, "capture instances");
    p.captureInstanceCapacity = capacity;
  }
  if (!instances.empty()) {
    p.writeInstances(p.captureInstances, instances);
  }
  const auto layers = uint32_t(request.viewProjections.size());
  auto output = std::make_shared<WebGpuDepthStorage>();
  output->instance = p.instance;
  output->device = p.device;
  output->queue = p.queue;
  output->errors = p.errors;
  output->width = request.width;
  output->height = request.height;
  output->layers = layers;
  output->texture =
      makeTexture(p.device, request.width, request.height, layers, kDepthFormat,
                  wgpu::TextureUsage::RenderAttachment | wgpu::TextureUsage::TextureBinding |
                      wgpu::TextureUsage::CopySrc);
  std::vector<WorldBounds> bounds;
  bounds.reserve(scene.draws.size());
  for (const auto &item : scene.draws)
    bounds.emplace_back(item.draw, instances.transform(item.draw.firstInstance));
  PushRing push;
  for (const auto &matrix : request.viewProjections) {
    CameraPush record{matrix};
    push.add(&record, sizeof(record));
  }
  push.flush(p.device, p.queue, p.pushLayout);
  auto encoder = p.device.CreateCommandEncoder();
  for (uint32_t layer = 0; layer < layers; ++layer) {
    wgpu::RenderPassDepthStencilAttachment depth{};
    depth.view = subresource(output->texture, 0, layer);
    depth.depthLoadOp = wgpu::LoadOp::Clear;
    depth.depthStoreOp = wgpu::StoreOp::Store;
    depth.depthClearValue = 1;
    wgpu::RenderPassDescriptor descriptor{};
    descriptor.depthStencilAttachment = &depth;
    auto pass = encoder.BeginRenderPass(&descriptor);
    const uint32_t offset = layer * kPushStride;
    if (p.indexCount) {
      p.setVertexInput(pass, p.captureInstances);
      pass.SetBindGroup(0, p.emptyGroup);
      pass.SetBindGroup(1, p.textureGroup);
      pass.SetBindGroup(2, push.group, 1, &offset);
    }
    const Frustum frustum(request.viewProjections[layer]);
    uint32_t current = UINT32_MAX;
    scene.visit([&](size_t index) { return p.frustumCull && frustum.outside(bounds[index]); },
                [&](const detail::DepthCaptureScene::Item &item) {
                  const auto &draw = item.draw;
                  const RasterKey key{
                      RasterKind::CaptureDepth, item.opacity,           false, false, false,
                      draw.cullBackFaces,       draw.frontFaceClockwise};
                  if (key.pack() != current) {
                    pass.SetPipeline(p.raster(key));
                    current = key.pack();
                  }
                  pass.DrawIndexed(draw.indexCount, draw.instanceCount, draw.firstIndex, 0,
                                   draw.firstInstance);
                });
    pass.End();
  }
  auto commands = encoder.Finish();
  p.queue.Submit(1, &commands);
  waitFuture(p.instance,
             p.queue.OnSubmittedWorkDone(wgpu::CallbackMode::WaitAnyOnly,
                                         [](wgpu::QueueWorkDoneStatus, wgpu::StringView) {}));
  p.errors->rethrow();
  return {request.width, request.height, layers, 0, std::move(output)};
}

std::vector<SelectionHit> WebGpuBackend::select(const SelectionRequest &request) {
  auto &p = *impl;
  const auto rect = request.rectangle;
  if (!request.width || !request.height || request.width > kMaxDimension ||
      request.height > kMaxDimension || rect.x > request.width || rect.y > request.height ||
      rect.width > request.width - rect.x || rect.height > request.height - rect.y)
    throw std::invalid_argument("Selection rectangle outside the output");
  for (float value : request.viewProjection)
    if (!std::isfinite(value))
      throw std::invalid_argument("Non-finite selection matrix");
  if (!rect.width || !rect.height || !p.indexCount)
    return {};
  Instance identity;
  auto instances = request.instanceView();
  if (instances.empty())
    instances = InstanceView(std::span(&identity, 1));
  if (!request.eligible.empty() && request.eligible.size() != instances.size())
    throw std::invalid_argument("Selection eligibility differs from instances");
  if (instances.size() > p.captureInstanceCapacity) {
    const size_t capacity = std::max(instances.size(), p.captureInstanceCapacity * 2);
    p.captureInstances =
        makeBuffer(p.device, capacity * sizeof(Instance),
                   wgpu::BufferUsage::Vertex | wgpu::BufferUsage::CopyDst, "capture instances");
    p.captureInstanceCapacity = capacity;
  }
  p.writeInstances(p.captureInstances, instances);

  // One draw per covered instance: every visible surface occludes, including blended ones, and its
  // record carries the draw ordinal that maps a pixel back to the draw's first index.
  struct Item {
    Draw draw;
    bool opacity;
  };
  std::vector<Item> items;
  const Draw whole{0, p.indexCount, 0, uint32_t(instances.size())};
  for (auto draw : request.draws.empty() ? std::span(&whole, 1) : request.draws) {
    if (draw.firstIndex > p.indexCount || draw.indexCount > p.indexCount - draw.firstIndex ||
        draw.firstInstance > instances.size() ||
        draw.instanceCount > instances.size() - draw.firstInstance)
      throw std::invalid_argument("Selection draw range outside scene");
    for (uint32_t j = 0; draw.indexCount && j < draw.instanceCount; ++j) {
      const auto index = draw.firstInstance + j;
      const auto &material = instances.material(index);
      if (material.opacity <= 0 || material.tint[3] <= 0)
        continue;
      auto resolved = draw;
      resolved.firstInstance = index;
      resolved.instanceCount = 1;
      if (draw.cullBackFaces && transformDeterminant(instances.transform(index)) < 0)
        resolved.frontFaceClockwise = !resolved.frontFaceClockwise;
      items.push_back({resolved, material.opacityThreshold > 0 || material.opacityTexture >= 0});
    }
  }

  auto ids = makeTexture(p.device, request.width, request.height, 1, kSelectionFormat,
                         wgpu::TextureUsage::RenderAttachment | wgpu::TextureUsage::CopySrc);
  auto depthTexture = makeTexture(p.device, request.width, request.height, 1, kDepthFormat,
                                  wgpu::TextureUsage::RenderAttachment);
  PushRing push;
  for (uint32_t ordinal = 0; ordinal < items.size(); ++ordinal) {
    CameraPush record{request.viewProjection};
    record.rasterControl = ordinal;
    push.add(&record, sizeof(record));
  }
  push.flush(p.device, p.queue, p.pushLayout);
  auto encoder = p.device.CreateCommandEncoder();
  {
    wgpu::RenderPassColorAttachment color{};
    color.view = subresource(ids, 0, 0);
    color.loadOp = wgpu::LoadOp::Clear;
    color.storeOp = wgpu::StoreOp::Store;
    color.clearValue = {double(UINT32_MAX), double(UINT32_MAX), 0, 0};
    wgpu::RenderPassDepthStencilAttachment depth{};
    depth.view = subresource(depthTexture, 0, 0);
    depth.depthLoadOp = wgpu::LoadOp::Clear;
    depth.depthStoreOp = wgpu::StoreOp::Store;
    depth.depthClearValue = 1;
    wgpu::RenderPassDescriptor descriptor{};
    descriptor.colorAttachmentCount = 1;
    descriptor.colorAttachments = &color;
    descriptor.depthStencilAttachment = &depth;
    auto pass = encoder.BeginRenderPass(&descriptor);
    pass.SetScissorRect(rect.x, rect.y, rect.width, rect.height);
    p.setVertexInput(pass, p.captureInstances);
    pass.SetBindGroup(0, p.emptyGroup);
    pass.SetBindGroup(1, p.textureGroup);
    uint32_t current = UINT32_MAX;
    for (uint32_t ordinal = 0; ordinal < items.size(); ++ordinal) {
      const auto &draw = items[ordinal].draw;
      const RasterKey key{RasterKind::Select, items[ordinal].opacity, false, false, false,
                          draw.cullBackFaces, draw.frontFaceClockwise};
      if (key.pack() != current) {
        pass.SetPipeline(p.raster(key));
        current = key.pack();
      }
      const uint32_t offset = ordinal * kPushStride;
      pass.SetBindGroup(2, push.group, 1, &offset);
      pass.DrawIndexed(draw.indexCount, 1, draw.firstIndex, 0, draw.firstInstance);
    }
    pass.End();
  }
  // Read back the rectangle's identities and depth.
  constexpr uint32_t kTexelBytes = 16;
  const uint32_t idRow = (rect.width * kTexelBytes + 255) & ~255u;
  auto idStaging =
      makeBuffer(p.device, uint64_t(idRow) * rect.height,
                 wgpu::BufferUsage::MapRead | wgpu::BufferUsage::CopyDst, "selection identities");
  {
    const wgpu::Extent3D extent{rect.width, rect.height, 1};
    wgpu::TexelCopyTextureInfo source{};
    source.texture = ids;
    source.origin = {rect.x, rect.y, 0};
    wgpu::TexelCopyBufferInfo target{};
    target.buffer = idStaging;
    target.layout.bytesPerRow = idRow;
    target.layout.rowsPerImage = rect.height;
    encoder.CopyTextureToBuffer(&source, &target, &extent);
  }
  auto commands = encoder.Finish();
  p.queue.Submit(1, &commands);
  bool mapped = false;
  waitFuture(p.instance, idStaging.MapAsync(wgpu::MapMode::Read, 0, WGPU_WHOLE_MAP_SIZE,
                                            wgpu::CallbackMode::WaitAnyOnly,
                                            [&](wgpu::MapAsyncStatus status, wgpu::StringView) {
                                              mapped = status == wgpu::MapAsyncStatus::Success;
                                            }));
  p.errors->rethrow();
  if (!mapped)
    throw std::runtime_error("WebGPU selection readback failed");

  // One representative hit per eligible instance: its first covered pixel in row-major order.
  const auto inverse = inverseMatrix(request.viewProjection);
  const auto *idBytes = static_cast<const uint8_t *>(idStaging.GetConstMappedRange());
  std::map<uint32_t, SelectionHit> hits;
  for (uint32_t y = 0; y < rect.height; ++y)
    for (uint32_t x = 0; x < rect.width; ++x) {
      uint32_t identity[3];
      std::memcpy(identity, idBytes + size_t(y) * idRow + size_t(x) * kTexelBytes,
                  sizeof(identity));
      const uint32_t instance = identity[0], ordinal = identity[1];
      if (instance == UINT32_MAX || ordinal >= items.size() || instance >= instances.size() ||
          hits.count(instance) || (!request.eligible.empty() && !request.eligible[instance]))
        continue;
      float depth;
      std::memcpy(&depth, &identity[2], sizeof(depth));
      SelectionHit hit;
      hit.instance = instance;
      hit.firstIndex = items[ordinal].draw.firstIndex;
      hit.pixelX = rect.x + x;
      hit.pixelY = rect.y + y;
      hit.depth = depth;
      // Public camera clip space has +Y up and forward depth in [0, 1], column-major matrices.
      const double ndc[4]{(hit.pixelX + .5) / request.width * 2 - 1,
                          1 - (hit.pixelY + .5) / request.height * 2, depth, 1};
      double world[4]{};
      for (int row = 0; row < 4; ++row)
        for (int column = 0; column < 4; ++column)
          world[row] += double(inverse[column * 4 + row]) * ndc[column];
      for (int axis = 0; axis < 3; ++axis)
        hit.position[axis] = float(world[axis] / world[3]);
      hits.emplace(instance, hit);
    }
  idStaging.Unmap();
  std::vector<SelectionHit> result;
  result.reserve(hits.size());
  for (auto &[instance, hit] : hits)
    result.push_back(hit);
  return result;
}

Frame WebGpuBackend::submit(const FrameRequest &input) {
  auto request = input;
  request.resetHistory |= request.resetScene;
  request.viewProjection = detail::reverseCameraDepth(input.viewProjection);
  if (request.dmaBufCapture)
    throw std::invalid_argument("DMA-BUF capture requires Vulkan on Linux");
  if (request.meshEdges.style.enabled)
    throw std::invalid_argument("Mesh edge rendering is not supported by WebGPU");
  if (request.wireframe.enabled)
    throw std::invalid_argument("Wireframe is not implemented by WebGPU");
  if (!request.debugLines.empty())
    throw std::invalid_argument("Debug lines are not implemented by WebGPU");
  if (request.motionReadback)
    throw std::invalid_argument("Surface motion readback is not implemented by WebGPU");
  if (request.environmentVisibility.enabled &&
      detail::environmentVisibilityEnabled(request.effects))
    throw std::runtime_error("WebGPU environment visibility is not implemented");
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
  const bool shadowLights = !depthOnly && renderShadows &&
                            std::any_of(p.lights.records.begin(), p.lights.records.end(),
                                        [](const auto &l) { return l.axisU[3] < 0; });
  detail::validateEnvironmentLighting(lighting, p.textureCount);
  if (lighting.environmentControl[3] != 0) {
    // Environment, DFG and irradiance lookups address exact texels. Bucket
    // overflow resamples images, so these must keep their own extents.
    auto exact = [&](float index) {
      if (index >= 0 && p.textureSources[size_t(index)].resampled)
        throw std::invalid_argument(
            "WebGPU environment textures cannot be resampled; reduce distinct texture extents");
    };
    exact(lighting.environmentControl[0]);
    exact(lighting.environmentControl[1]);
    if (lighting.environmentDiffuseControl[0] >= 0)
      for (unsigned i = 0; i < 2; ++i) {
        exact(lighting.environmentDiffuseControl[i]);
        const auto &source = p.textureSources[size_t(lighting.environmentDiffuseControl[i])];
        detail::validateIrradianceTexture(source.width, source.height);
      }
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
    if (draw.firstIndex > p.indexCount || draw.indexCount > p.indexCount - draw.firstIndex ||
        draw.indexCount % 3 || draw.firstInstance > instances.size() ||
        draw.instanceCount > instances.size() - draw.firstInstance)
      throw std::invalid_argument("Draw range exceeds uploaded geometry or supplied instances");
  for (const auto &instance : instances.records()) {
    for (auto index : {instance.baseTexture, instance.roughnessTexture, instance.metallicTexture,
                       instance.normalTexture, instance.occlusionTexture, instance.emissiveTexture,
                       instance.opacityTexture})
      if (!ovr::detail::validMaterialTexture(index, p.textureCount))
        throw std::invalid_argument("Texture index outside resident array");
    if (!(instance.occlusion >= 0 && instance.occlusion <= 1))
      throw std::invalid_argument("Occlusion outside [0,1]");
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
    if (!std::isfinite(instance.opacity) || !std::isfinite(instance.opacityThreshold) ||
        !std::isfinite(instance.tint[3]))
      throw std::invalid_argument("Non-finite opacity parameter");
  }

  // Resolve draws to per-instance cull/winding/pipeline state when they need
  // back-face culling, opacity, or bounds culling; otherwise keep them whole.
  // Camera-visible and shadow-casting instances go to separate lists so an
  // offscreen caster still shadows the visible scene.
  const bool shadowEnabled = !depthOnly && lighting.shadowParams[2] > 0.5f;
  // The opaque camera depth before the color pass (Vulkan's color depth prepass), so that the color
  // pass shades each pixel's nearest surface once instead of every surface drawn nearer than those
  // before it. OVR_COLOR_DEPTH_PREPASS=0 disables it; unlike Vulkan, it is on by default.
  static const bool colorDepthPrepassEnabled = [] {
    const char *value = std::getenv("OVR_COLOR_DEPTH_PREPASS");
    if (value && std::strcmp(value, "0") != 0 && std::strcmp(value, "1") != 0)
      throw std::invalid_argument("OVR_COLOR_DEPTH_PREPASS must be 0 or 1");
    return !value || std::strcmp(value, "0") != 0;
  }();
  const bool colorDepthPrepass = !depthOnly && p.indexCount && colorDepthPrepassEnabled;
  // With the prepass, the prepass phases and the AO and colour passes draw only the instances whose
  // bounds are in the frustum and not hidden by the prepass depth, through indirect draws
  // (occlusion_cull.comp), when the instances fit one storage binding. Their runs then need no
  // depth order, since the prepass already keeps the colour pass from shading hidden surfaces, and
  // frustum-culled instances may bridge them whatever their LOD.
  const bool occlusionPlanned = colorDepthPrepass && p.cullPipeline &&
                                instances.size() * sizeof(Instance) <= p.maxStorageBinding;
  const bool sortOpaque = shadowLights && areaLights && !occlusionPlanned;
  const Frustum cameraFrustum(matrix), shadowFrustum(lighting.shadowMatrix);
  // Camera LOD, as on Vulkan, also for the visible-surface passes that reuse the camera draws, but
  // not for depth-only frames. Prepared chains are written before this frame's draws can select
  // them.
  if (p.lods && !p.lodActive && !depthOnly) {
    double triangles = 0;
    for (const auto &draw : draws) triangles += double(draw.indexCount / 3) * draw.instanceCount;
    p.lodActive = triangles >= Impl::kLodTriangles;
  }
  auto *lods = depthOnly || !p.lodActive ? nullptr : p.lods.get();
  if (lods && p.indices)
    lods->publish(
        [&](uint32_t first, std::span<const uint32_t> indices) {
          p.queue.WriteBuffer(p.indices, uint64_t(first) * 4, indices.data(), indices.size_bytes());
        },
        32u << 20);
  // With occlusion culling (and no key-light shadow list), draws without LOD levels or translucent
  // instances draw as their segments; the GPU culls their instances.
  const Impl::SegmentPlan *segments =
      occlusionPlanned && !shadowEnabled ? &p.planSegments(draws, instances) : nullptr;
  // Each draw resolves into its own lists, on up to four threads, joined in draw order. LOD
  // candidates register first, on this thread. The levels each draw selects from: looked up again
  // only when the draws or the published levels change (a lookup per draw was about 0.4 ms of a
  // 27,500-draw browser frame).
  auto &drawLevels = p.drawLevels;
  {
    const auto sameDraw = [](const Draw &a, const Draw &b) {
      return a.firstIndex == b.firstIndex && a.indexCount == b.indexCount &&
             a.instanceCount == b.instanceCount;
    };
    const uint64_t revision = lods ? lods->revision() : 0;
    if (!lods || p.drawLevelsRevision != revision || drawLevels.size() != draws.size() ||
        !std::equal(draws.begin(), draws.end(), p.drawLevelsDraws.begin(), p.drawLevelsDraws.end(),
                    sameDraw)) {
      drawLevels.assign(draws.size(), {});
      if (lods)
        for (size_t source = 0; source < draws.size(); ++source)
          if (draws[source].indexCount) drawLevels[source] = lods->levels(draws[source]);
      p.drawLevelsDraws.assign(draws.begin(), draws.end());
      // levels() can register candidates, never publish them: the revision read before it holds.
      p.drawLevelsRevision = lods ? revision : 0;
    }
  }
  if (p.resolvedPerDraw.size() < draws.size()) p.resolvedPerDraw.resize(draws.size());
  p.resolvedSegmentRevision.resize(draws.size(), 0);
  const auto resolveDraw = [&](size_t source) {
    auto &[cameraDraws, shadowDraws] = p.resolvedPerDraw[source];
    const auto &draw = draws[source];
    const auto levels = drawLevels[source];
    const bool asSegments = segments && draw.indexCount && levels.empty() &&
                            segments->ranges[source][1] && bounded(draw);
    // A draw that draws as its segments resolves to them alone: its entries hold while the plan
    // does.
    if (asSegments && p.resolvedSegmentRevision[source] == segments->revision) return;
    p.resolvedSegmentRevision[source] = 0;
    cameraDraws.clear();
    shadowDraws.clear();
    if (!draw.indexCount) return;
    if (asSegments) {
      p.resolvedSegmentRevision[source] = segments->revision;
      const auto [first, count] = segments->ranges[source];
      for (uint32_t k = first; k < first + count; ++k) {
        const auto &segment = segments->segments[k];
        ResolvedDraw run{
            draw.firstIndex,    draw.indexCount,   segment.firstInstance, segment.instanceCount,
            draw.cullBackFaces, segment.clockwise, segment.opacity,       false};
        run.lower = draw.boundsMin;
        run.upper = draw.boundsMax;
        run.source = uint32_t(source);
        cameraDraws.push_back(run);
      }
      return;
    }
    bool anyOpacity = false;
    for (uint32_t j = 0; j < draw.instanceCount; ++j)
      anyOpacity |= needsOpacity(instances.material(draw.firstInstance + j));
    const bool cullable = p.frustumCull && bounded(draw);
    if (!draw.cullBackFaces && !anyOpacity && !cullable) {
      ResolvedDraw whole{draw.firstIndex,
                         draw.indexCount,
                         draw.firstInstance,
                         draw.instanceCount,
                         false,
                         draw.frontFaceClockwise,
                         false,
                         false,
                         sortOpaque ? detail::opaqueDrawDepth(draw, instances, input.viewProjection)
                                    : 0};
      whole.lower = draw.boundsMin;
      whole.upper = draw.boundsMax;
      whole.source = uint32_t(source);
      cameraDraws.push_back(whole);
      if (shadowEnabled)
        shadowDraws.push_back(whole);
      return;
    }
    for (uint32_t j = 0; j < draw.instanceCount; ++j) {
      const uint32_t idx = draw.firstInstance + j;
      const auto &inst = instances.material(idx);
      const auto &transform = instances.transform(idx);
      if (inst.opacity <= 0 || inst.tint[3] <= 0)
        continue;
      bool cw = draw.frontFaceClockwise;
      if (draw.cullBackFaces && transformDeterminant(transform) < 0) cw = !cw;
      ResolvedDraw rd{draw.firstIndex,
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
      rd.lower = draw.boundsMin;
      rd.upper = draw.boundsMax;
      rd.source = uint32_t(source);
      const WorldBounds worldBounds(draw, transform);
      if (shadowEnabled && !isTransparent(inst)) {
        shadowDraws.push_back(rd);
        shadowDraws.back().culled = cullable && shadowFrustum.outside(worldBounds);
      }
      cameraDraws.push_back(rd);
      cameraDraws.back().culled = cullable && cameraFrustum.outside(worldBounds);
      if (!levels.empty() && !cameraDraws.back().culled) {
        const detail::LodProjection projection(input.viewProjection, transform, draw.boundsMin,
                                               draw.boundsMax, p.width, p.height);
        if (const auto *level = lods->select(levels, projection)) {
          cameraDraws.back().firstIndex = level->firstIndex;
          cameraDraws.back().indexCount = level->indexCount;
        }
      }
    }
  };
  p.parallel().run(draws.size(), 1, 4, [&](size_t begin, size_t end, unsigned) {
    for (size_t source = begin; source < end; ++source) resolveDraw(source);
  });
  std::vector<ResolvedDraw> cameraDraws, shadowDraws;
  {
    size_t cameraCount = 0, shadowCount = 0;
    for (size_t source = 0; source < draws.size(); ++source) {
      cameraCount += p.resolvedPerDraw[source].first.size();
      shadowCount += p.resolvedPerDraw[source].second.size();
    }
    cameraDraws.reserve(cameraCount);
    shadowDraws.reserve(shadowCount);
    for (size_t source = 0; source < draws.size(); ++source) {
      const auto &[camera, shadow] = p.resolvedPerDraw[source];
      cameraDraws.insert(cameraDraws.end(), camera.begin(), camera.end());
      shadowDraws.insert(shadowDraws.end(), shadow.begin(), shadow.end());
    }
  }

  // Order translucent instances back-to-front by their projected sort center.
  std::vector<TransparentDraw> transparent;
  for (const auto &r : cameraDraws) {
    if (depthOnly || !r.transparent || r.culled)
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
    transparent.push_back({r.firstIndex, r.indexCount, r.firstInstance, r.cull, r.frontClockwise,
                           transformDeterminant(transform) < 0, w != 0 && std::isfinite(depth),
                           depth});
  }
  std::stable_sort(transparent.begin(), transparent.end(),
                   [](const TransparentDraw &a, const TransparentDraw &b) {
                     if (a.finite != b.finite)
                       return a.finite;
                     return a.finite && a.depth > b.depth;
                   });
  if (sortOpaque) {
    // Depth order replaces instance order, so culled instances cannot bridge runs. The order is
    // coarse: 32 slices of the drawn depth range, instance order within each, so instances of one
    // mesh in a slice still draw as one instanced draw. Each draw is a call out of WebAssembly:
    // with a strict order, recording Moore Lane's frame took 340 ms; sliced, it records about
    // 40,000 draws in 8 ms.
    std::erase_if(cameraDraws, [](const ResolvedDraw &r) { return r.culled; });
    double nearest = std::numeric_limits<double>::infinity(), farthest = -nearest;
    for (const auto &r : cameraDraws)
      if (std::isfinite(r.depth)) {
        nearest = std::min(nearest, r.depth);
        farthest = std::max(farthest, r.depth);
      }
    const double sliceScale = farthest > nearest ? 32 / (farthest - nearest) : 0;
    const auto slice = [&](double depth) {
      return std::isfinite(depth) ? std::min(31, int((depth - nearest) * sliceScale)) : 32;
    };
    std::stable_sort(cameraDraws.begin(), cameraDraws.end(),
                     [&](const ResolvedDraw &a, const ResolvedDraw &b) {
                       return slice(a.depth) < slice(b.depth);
                     });
  }
  mergeInstances(cameraDraws);
  mergeInstances(shadowDraws);
  if (occlusionPlanned) {
    // Each opaque run is one workgroup of the occlusion dispatches, which test its instances 64 at
    // a time: runs of at most kCullRun instances keep the GPU busy, for a few more indirect draws.
    constexpr uint32_t kCullRun = 256;
    std::vector<ResolvedDraw> pieces;
    pieces.reserve(cameraDraws.size() + instances.size() / kCullRun);
    for (const auto &r : cameraDraws) {
      if (r.transparent || r.instanceCount <= kCullRun) {
        pieces.push_back(r);
        continue;
      }
      for (uint32_t first = 0; first < r.instanceCount; first += kCullRun) {
        auto piece = r;
        piece.firstInstance += first;
        piece.instanceCount = std::min(kCullRun, r.instanceCount - first);
        pieces.push_back(piece);
      }
    }
    cameraDraws.swap(pieces);
    // Group the runs by pipeline state: each change is a pipeline switch in every pass that draws
    // them, and consecutive runs of one state draw with one multi-draw call. Opaque order does not
    // change the image (the depth test decides), and the culling arguments follow this order.
    // Translucent runs keep their order. A stable counting sort over the 16 states: a comparison
    // sort of the frame's tens of thousands of runs took about a millisecond.
    const auto state = [](const ResolvedDraw &r) {
      return (r.transparent ? 8u : 0u) | (r.opacity ? 4u : 0u) | (r.cull ? 2u : 0u) |
             (r.frontClockwise ? 1u : 0u);
    };
    std::array<size_t, 17> starts{};
    for (const auto &r : cameraDraws) ++starts[state(r) + 1];
    for (size_t k = 1; k < starts.size(); ++k) starts[k] += starts[k - 1];
    std::vector<ResolvedDraw> grouped(cameraDraws.size());
    for (const auto &r : cameraDraws) grouped[starts[state(r)]++] = r;
    cameraDraws.swap(grouped);
  }

  const uint32_t slotIndex = uint32_t(p.serial % kFrameCount);
  auto &slot = p.slots[slotIndex];
  p.waitSlot(slot);
  p.observeVisibleDepth();
  // The previous token expires before its mapped data does, even if this
  // submission throws before completing.
  slot.serial = 0;
  slot.captureGpu = false;
  p.releaseMappings(slot);
  slot.push.reset();

  using BU = wgpu::BufferUsage;
  if (instances.size() > slot.instanceCapacity) {
    size_t capacity = std::max(instances.size(), slot.instanceCapacity * 2);
    // Occlusion culling copies visible records out of the instances (occlusion_cull.comp).
    const auto storage = p.cullPipeline ? BU::Storage : BU::None;
    slot.instances = makeBuffer(p.device, capacity * sizeof(Instance),
                                BU::Vertex | BU::CopyDst | storage, "instances");
    slot.instanceCapacity = capacity;
    slot.instanceCount = 0;
  }
  p.uploadInstances(slot, instances);

  const size_t pixels = size_t(p.outputWidth) * p.outputHeight, colorBytes = pixels * 4;
  if (shadowEnabled && !slot.shadow)
    slot.shadow =
        makeTexture(p.device, kShadowSize, kShadowSize, 1, kDepthFormat,
                    wgpu::TextureUsage::RenderAttachment | wgpu::TextureUsage::TextureBinding);
  const bool aoEnabled = !depthOnly && lighting.ssao[0] > 0 && lighting.ssao[3] > 0;
  FrameLightingData frameLighting{lighting, matrix, {}};
  if (aoEnabled)
    p.ensureAoTargets(slot);

  detail::ClusterParams clusters{};
  detail::ShadowMatrix forwardCameraInverse{};
  if (!depthOnly && lit && !p.lights.records.empty()) {
    frameLighting.inverseViewProjection = inverseMatrix(matrix);
    forwardCameraInverse = inverseMatrix(input.viewProjection);
    clusters = detail::prepareClusters(input.viewProjection, forwardCameraInverse, p.width,
                                       p.height, p.lights);
  }
  // The camera-visible dome and emitters reconstruct view rays from the frame's inverse
  // (dome_background.frag).
  const bool domeVisible = !depthOnly && lighting.environmentDiffuseRadiance[3] > .5f;
  const bool cameraEmitters = !depthOnly && lit && p.lights.cameraEmitters > 0;
  if ((domeVisible || cameraEmitters) &&
      frameLighting.inverseViewProjection == std::array<float, 16>{})
    frameLighting.inverseViewProjection = inverseMatrix(matrix);
  const bool localLights = clusters.counts[0] > clusters.counts[1];
  const size_t clusterCount =
      localLights ? size_t(clusters.grid[0]) * clusters.grid[1] * clusters.grid[2] : 1;
  bool rebuildClusters =
      localLights && (slot.clusterRevision != p.lightRevision ||
                      std::memcmp(&slot.assignedClusters, &clusters, sizeof(clusters)) != 0);
  // The records, then the tail clusters.comp and the photometric lookups read: shadow ranges, IES
  // profiles.
  const auto lightLayout = lighting::lightBufferLayout(p.lights.records.size(), p.photometry.get(),
                                                       SIZE_MAX, p.lightFarField.words());
  const size_t lightBytes = std::max(lightLayout.bytes(), sizeof(detail::LightRecord));
  if (lightBytes > slot.lightCapacity) {
    slot.lights = makeBuffer(p.device, lightBytes, BU::Storage | BU::CopyDst, "lights");
    slot.lightCapacity = lightBytes;
    slot.lightRevision = 0;
    slot.lightTailRecords = SIZE_MAX;
  }
  if (clusterCount > slot.clusterCapacity) {
    // Cell counts, offsets, group offsets, the assignment total, then each cell's world bounding
    // box (6 floats, clusters.comp H56).
    slot.clusterCounts =
        makeBuffer(p.device, (8 * clusterCount + (clusterCount + 255) / 256 + 1) * 4,
                   BU::Storage | BU::CopyDst, "cluster counts");
    slot.clusterIndices =
        makeBuffer(p.device, clusterCount * 64 * 4, BU::Storage, "cluster indices");
    slot.clusterCapacity = clusterCount;
  }
  if (slot.lightRevision != p.lightRevision || (slot.lightRecordsShadowed && !shadowLights)) {
    if (slot.lightTailRecords == p.lights.records.size() &&
        slot.lightTailPhotometry == p.photometry.get()) {
      if (!p.lights.records.empty())
        p.queue.WriteBuffer(slot.lights, 0, p.lights.records.data(),
                            p.lights.records.size() * sizeof(detail::LightRecord));
      // A light edit rebuilds the far field (uploadLights); its words follow the photometric tail.
      if (slot.lightTailFarField != p.lightRevision && !p.lightFarField.empty()) {
        std::vector<std::byte> field(size_t(lightLayout.words - lightLayout.farFieldWord) * 4);
        p.lightFarField.write(field);
        p.queue.WriteBuffer(slot.lights, uint64_t(lightLayout.farFieldWord) * 4, field.data(),
                            field.size());
      }
      slot.lightTailFarField = p.lightRevision;
    } else {
      std::vector<std::byte> words(lightLayout.bytes());
      if (!p.lights.records.empty())
        std::memcpy(words.data(), p.lights.records.data(),
                    p.lights.records.size() * sizeof(detail::LightRecord));
      lighting::writeLightPhotometry(words, p.lights.records.size(), p.photometry.get(),
                                     p.lightFarField.words());
      p.lightFarField.write(std::span(words.data() + size_t(lightLayout.farFieldWord) * 4,
                                      words.size() - size_t(lightLayout.farFieldWord) * 4));
      p.queue.WriteBuffer(slot.lights, 0, words.data(), words.size());
      slot.lightTailFarField = p.lightRevision;
      slot.lightTailRecords = p.lights.records.size();
      slot.lightTailPhotometry = p.photometry.get();
      slot.shadowRangeState.reset(); // The tail's ranges are unbounded again.
    }
    slot.lightRevision = p.lightRevision;
  }
  detail::ShadowPlan shadows;
  if (shadowLights) {
    p.shadowScene.update(instances, draws);
    // Cascade fitting uses the public near=0/far=1 endpoints, matching the
    // forward cluster distances rather than internal reversed raster depth.
    // The visible depth caps the sun cascades where the view sees a small part of the scene
    // (shadow_atlas.h).
    if (!p.shadowCascades) p.shadowCascades = detail::shadowCascadeHistory(p.largeScene);
    shadows =
        // Lights the ray pass traces (OVR_AREA_SHADOW_RAY_PASS) get no shadow views: nothing reads
        // them.
        detail::prepareShadows(p.lights, p.shadowScene, clusters, forwardCameraInverse,
                               p.areaMultiview, 1.f / 64, &*p.shadowCascades,
                               detail::visibleDepthEnabled() ? p.visibleFarDepth : -1.0, false,
                               p.areaRayPass && p.gi, p.areaRayPass && p.gi && p.areaRaySpheres,
                               p.areaRayPass && p.gi && p.areaRaySuns);
    if (!shadows.lights.empty())
      p.queue.WriteBuffer(slot.lights, 0, shadows.lights.data(),
                          shadows.lights.size() * sizeof(detail::LightRecord));
  }
  slot.lightRecordsShadowed = shadowLights && !shadows.lights.empty();
  // The views this slot redrew last frame are measured now, before its cluster pass, from the same
  // atlas (Vulkan's recordShadowRanges): their words are reset (or left unbounded when the view
  // changed since), and their axes written, ahead of the measuring dispatches. A light buffer
  // rewritten since holds +inf and stays unbounded.
  std::vector<uint32_t> shadowRangePushes;
  if (detail::shadowRangesEnabled() && localLights) {
    const uint32_t region = detail::shadowRangeRegion(p.lights.records.size());
    const auto pending = std::move(slot.shadowRangeViews);
    slot.shadowRangeViews.clear();
    const bool layoutKept = slot.shadowRangeLights == p.lights.records.size() &&
                            slot.shadowRangeAtlas == slot.lightAtlas.Get() && slot.lightAtlas;
    std::array<uint32_t, 256> grid{};
    if (!layoutKept) slot.shadowRangeState.reset();
    for (const auto &entry : pending) {
      if (!layoutKept) break;
      const bool changed =
          entry.view >= shadows.count || shadows.matrices[entry.view] != entry.matrix;
      const uint32_t reset = changed ? 0x7f800000u : 0u;
      grid.fill(reset);
      p.queue.WriteBuffer(slot.lights, uint64_t(region + entry.view) * 4, &reset, 4);
      p.queue.WriteBuffer(slot.lights, uint64_t(region + 256 + entry.view * 256) * 4, grid.data(),
                          sizeof(grid));
      slot.shadowRangeState.record(entry.view, entry.matrix, !changed);
      if (changed) continue;
      // The view's axes for clusters.comp: x and y times the projection scale, then its axis
      // (matrix rows).
      const auto &m = entry.matrix;
      const float axes[12]{m[0], m[4], m[8], 0, m[1], m[5], m[9], 0, m[3], m[7], m[11], 0};
      p.queue.WriteBuffer(slot.lights, uint64_t(detail::shadowRangeAxes(region, entry.view)) * 4,
                          axes, sizeof(axes));
      auto push = entry.push;
      push.tile[3] = region + entry.view;
      push.grid[0] = region + 256 + entry.view * 256;
      shadowRangePushes.push_back(slot.push.add(&push, sizeof(push)));
    }
    // The per-cell switch, after any view 0 axes that share its word.
    const uint32_t cells = detail::shadowCellsEnabled() ? 1u : 0u;
    p.queue.WriteBuffer(slot.lights, uint64_t(detail::shadowRangeAxes(region, 0) + 3) * 4, &cells,
                        4);
    // New ranges narrow the light's cells: assign them again.
    rebuildClusters |= !shadowRangePushes.empty();
  }
  if (!depthOnly)
    p.shadowViews.update(p.shadowScene, shadows);
  p.ensureBuffer(slot.shadowParameters, sizeof(shadows.matrices), BU::Uniform | BU::CopyDst,
                 "shadow matrices");
  p.queue.WriteBuffer(slot.shadowParameters, 0, shadows.matrices.data(), sizeof(shadows.matrices));
  // Vulkan's single 2D atlas; each view owns one tile.
  if (shadows.count &&
      (!slot.lightAtlas || slot.lightAtlas.GetWidth() != detail::shadowAtlasSize)) {
    slot.lightAtlas =
        makeTexture(p.device, detail::shadowAtlasSize, detail::shadowAtlasSize, 1, kDepthFormat,
                    wgpu::TextureUsage::RenderAttachment | wgpu::TextureUsage::TextureBinding);
    slot.shadowViewCount = 0;
    slot.shadowSceneRevision = 0;
  }
  if (shadows.count && !p.staticShadowAtlas)
    p.staticShadowAtlas =
        makeTexture(p.device, detail::shadowAtlasSize, detail::shadowAtlasSize, 1, kDepthFormat,
                    wgpu::TextureUsage::RenderAttachment | wgpu::TextureUsage::TextureBinding);
  std::vector<uint32_t> dirtyStaticViews;
  for (uint32_t i = 0; i < shadows.count; ++i)
    if (p.staticShadowTileSize != shadows.tileSize ||
        (p.selectiveShadowViews ? p.staticShadowEpochs[i] != p.shadowViews.staticEpochs[i]
                                : p.staticShadowRevision != p.shadowScene.staticRevision) ||
        i >= p.staticShadowViewCount || p.staticShadowMatrices[i] != shadows.matrices[i] ||
        p.staticShadowDepth[i] != shadows.depth[i])
      dirtyStaticViews.push_back(i);
  std::vector<uint32_t> dirtyShadowViews;
  for (uint32_t i = 0; i < shadows.count; ++i)
    if (slot.lightAtlasTileSize != shadows.tileSize ||
        (p.selectiveShadowViews ? slot.shadowEpochs[i] != p.shadowViews.epochs[i]
                                : slot.shadowSceneRevision != p.shadowScene.revision) ||
        i >= slot.shadowViewCount || slot.shadowMatrices[i] != shadows.matrices[i] ||
        slot.shadowDepth[i] != shadows.depth[i])
      dirtyShadowViews.push_back(i);
  // AO uses eye-relative positions; CPU cluster/shadow planning above keeps
  // the original world-space inverse and main lighting retains the world eye.
  if (aoEnabled) {
    frameLighting.viewProjection = detail::aoRelativeProjection(matrix, lighting.eye);
    frameLighting.inverseViewProjection = inverseMatrix(frameLighting.viewProjection);
  } else {
    // The main fragment gates screen occlusion on ssao.x.
    frameLighting.lighting.ssao[0] = 0;
  }
  p.ensureBuffer(slot.frameLighting, sizeof(frameLighting), BU::Uniform | BU::CopyDst,
                 "frame lighting");
  // displayControl.y: the frame serial's low bits, seeding per-frame sample patterns (mesh.frag).
  frameLighting.lighting.displayControl[1] = float(uint32_t(p.serial) & 0xffffu);
  p.queue.WriteBuffer(slot.frameLighting, 0, &frameLighting, sizeof(frameLighting));
  p.ensureBuffer(slot.clusterParameters, sizeof(clusters), BU::Uniform | BU::CopyDst,
                 "cluster parameters");
  p.queue.WriteBuffer(slot.clusterParameters, 0, &clusters, sizeof(clusters));

  // Push-constant records for this frame.
  CameraPush camera{matrix};
  const uint32_t cameraPush = slot.push.add(&camera, sizeof(camera));
  camera.rasterControl = OVR_RASTER_CORRECT_REFLECTION_BIT;
  const uint32_t reflectedCameraPush = slot.push.add(&camera, sizeof(camera));
  struct DomePush {
    std::array<float, 16> viewProjection;
    float size[2];
    uint32_t lightCount, dome;
  } domeRecord{matrix,
               {float(p.width), float(p.height)},
               cameraEmitters ? uint32_t(p.lights.records.size()) : 0u,
               domeVisible ? 1u : 0u};
  const uint32_t domePush =
      domeVisible || cameraEmitters ? slot.push.add(&domeRecord, sizeof(domeRecord)) : 0u;
  const detail::ShadowPushConstants keyShadow{vulkanShadowClip(lighting.shadowMatrix)};
  const uint32_t keyShadowPush = slot.push.add(&keyShadow, sizeof(keyShadow));
  std::vector<uint32_t> viewPush(shadows.count);
  for (uint32_t view = 0; view < shadows.count; ++view) {
    const detail::ShadowPushConstants record{vulkanShadowClip(shadows.matrices[view]),
                                             shadows.depth[view]};
    viewPush[view] = slot.push.add(&record, sizeof(record));
  }
  std::array<uint32_t, 2> tileClearPush{};
  for (int reversed = 0; reversed < 2; ++reversed) {
    const float clear[4]{reversed ? 0.f : 1.f, 0, 0, 0};
    tileClearPush[reversed] = slot.push.add(clear, sizeof(clear));
  }
  const bool occlusion = occlusionPlanned && !cameraDraws.empty();
  uint32_t cullPush = 0;
  if (occlusion) {
    struct {
      std::array<float, 16> viewProjection;
      std::array<uint32_t, 4> work;
    } cull{matrix, {p.width, p.height, uint32_t(cameraDraws.size()), 0}};
    cullPush = slot.push.add(&cull, sizeof(cull));
  }
  slot.push.flush(p.device, p.queue, p.pushLayout);

  auto encoder = p.device.CreateCommandEncoder();
  slot.timed = p.timestamps;
  if (slot.timed) {
    if (!slot.queries) {
      wgpu::QuerySetDescriptor queries{};
      queries.type = wgpu::QueryType::Timestamp;
      queries.count = kTimestampQueries;
      slot.queries = p.device.CreateQuerySet(&queries);
      slot.queryResolve =
          makeBuffer(p.device, kTimestampQueries * 8, BU::QueryResolve | BU::CopySrc, "timestamps");
      slot.queryRead = makeBuffer(p.device, kTimestampQueries * 8, BU::MapRead | BU::CopyDst,
                                  "timestamp readback");
    }
    // Empty bracketing passes. Both indices are defined: the browser
    // binding does not translate an undefined index into an absent one.
    wgpu::PassTimestampWrites writes{};
    writes.querySet = slot.queries;
    writes.beginningOfPassWriteIndex = 0;
    writes.endOfPassWriteIndex = 1;
    wgpu::ComputePassDescriptor begin{};
    begin.timestampWrites = &writes;
    encoder.BeginComputePass(&begin).End();
  }
  slot.markNames.clear();
  // A named GPU timestamp between the frame's phases (OVR_PROFILE_GPU_PASSES): an empty compute
  // pass that writes it.
  const auto mark = [&](const char *name) {
    if (!slot.timed || !profileGpuPasses() || slot.markNames.size() >= kTimestampMarks) return;
    wgpu::PassTimestampWrites writes{};
    writes.querySet = slot.queries;
    writes.beginningOfPassWriteIndex = uint32_t(4 + 2 * slot.markNames.size());
    writes.endOfPassWriteIndex = writes.beginningOfPassWriteIndex + 1;
    wgpu::ComputePassDescriptor marker{};
    marker.timestampWrites = &writes;
    encoder.BeginComputePass(&marker).End();
    slot.markNames.push_back(name);
  };

  if (!shadowRangePushes.empty()) {
    auto pass = encoder.BeginComputePass();
    pass.SetPipeline(p.shadowRangePipeline);
    pass.SetBindGroup(
        0, cached(slot.shadowRangeGroup, {slot.lightAtlas.Get(), slot.lights.Get()}, [&] {
          return p.bindGroup(p.shadowRangeLayout,
                             {bindView(0, slot.lightAtlas.CreateView()),
                              bindSampler(100, p.nearestClamp), bindBuffer(1, slot.lights)});
        }));
    pass.SetBindGroup(1, p.emptyGroup);
    for (const uint32_t push : shadowRangePushes) {
      pass.SetBindGroup(2, slot.push.group, 1, &push);
      const uint32_t tile = shadows.tileSize;
      pass.DispatchWorkgroups((tile + 15) / 16, (tile + 15) / 16, 1);
    }
    pass.End();
  }
  mark("ranges");

  if (rebuildClusters) {
    auto group = p.bindGroup(
        p.clusterLayout, {bindBuffer(8, slot.lights), bindBuffer(208, slot.lights),
                          bindBuffer(9, slot.clusterCounts), bindBuffer(10, slot.clusterIndices),
                          bindBuffer(11, slot.clusterParameters)});
    auto dispatch = [&](const wgpu::ComputePipeline &pipeline, uint32_t groups) {
      auto pass = encoder.BeginComputePass();
      pass.SetPipeline(pipeline);
      pass.SetBindGroup(0, group);
      pass.DispatchWorkgroups(groups, 1, 1);
      pass.End();
    };
    const uint32_t local = clusters.counts[0] - clusters.counts[1];
    encoder.ClearBuffer(slot.clusterCounts, 0, clusterCount * 4);
    if (detail::shadowCellsEnabled())
      dispatch(p.clusterBoundsPipeline, uint32_t((clusterCount + 63) / 64));
    dispatch(p.clusterCountPipeline, local);
    dispatch(p.clusterPrefixPipeline, uint32_t((clusterCount + 255) / 256));
    dispatch(p.clusterGroupsPipeline, 1);
    encoder.ClearBuffer(slot.clusterCounts, 0, clusterCount * 4);
    dispatch(p.clusterPipeline, local);
  }

  // With arguments, opaque runs draw through their indirect draws (occlusion culling): one per run,
  // in list order, in each of the buffer's sections.

  auto renderResolved = [&](const wgpu::RenderPassEncoder &pass,
                            const std::vector<ResolvedDraw> &list, RasterKind kind,
                            bool skipTransparent, bool area = false, bool lightShadows = false,
                            const wgpu::Buffer *arguments = nullptr, uint64_t section = 0) {
    uint32_t currentPipeline = UINT32_MAX, currentPush = UINT32_MAX;
    // Consecutive indirect runs, drawn with one multi-draw call when the device has it.
    uint64_t batchFirst = 0;
    uint32_t batchCount = 0;
    const auto flush = [&] {
      if (!batchCount) return;
      const uint64_t offset = (section * list.size() + batchFirst) * 5 * sizeof(uint32_t);
      if (batchCount == 1)
        pass.DrawIndexedIndirect(*arguments, offset);
      else
        pass.MultiDrawIndexedIndirect(*arguments, offset, batchCount);
      batchCount = 0;
    };
    for (const auto &r : list) {
      if (skipTransparent && r.transparent)
        continue;
      const bool mainPass = kind == RasterKind::Mesh || kind == RasterKind::CameraDepth ||
                            kind == RasterKind::ColorDepthPrepass ||
                            kind == RasterKind::NormalDepthPrepass;
      const RasterKey key{kind,
                          r.opacity,
                          area,
                          lightShadows,
                          false,
                          r.cull,
                          r.frontClockwise,
                          mainPass && p.samples == 4};
      const uint32_t push =
          kind == RasterKind::Mesh ? (r.cull ? cameraPush : reflectedCameraPush) : currentPush;
      if (key.pack() != currentPipeline || push != currentPush) flush();
      if (key.pack() != currentPipeline) {
        pass.SetPipeline(p.raster(key));
        currentPipeline = key.pack();
      }
      // Culled draws already correct hardware winding. Mixed-handed no-cull
      // draws recover the authored side in mesh.vert without splitting.
      if (kind == RasterKind::Mesh && push != currentPush) {
        pass.SetBindGroup(2, slot.push.group, 1, &push);
        currentPush = push;
      }
      const uint64_t index = uint64_t(&r - list.data());
      if (arguments && !r.transparent) {
        if (!p.multiDrawIndirect) {
          pass.DrawIndexedIndirect(*arguments,
                                   (section * list.size() + index) * 5 * sizeof(uint32_t));
          continue;
        }
        if (batchCount && batchFirst + batchCount != index) flush();
        if (!batchCount) batchFirst = index;
        ++batchCount;
      } else {
        flush();
        pass.DrawIndexed(r.indexCount, r.instanceCount, r.firstIndex, 0, r.firstInstance);
      }
    }
    flush();
  };

  mark("clusters");

  // Key-light shadow map, rendered with Vulkan's positive-height orientation.
  if (shadowEnabled && p.indexCount) {
    wgpu::RenderPassDepthStencilAttachment depth{};
    depth.view = slot.shadow.CreateView();
    depth.depthLoadOp = wgpu::LoadOp::Clear;
    depth.depthStoreOp = wgpu::StoreOp::Store;
    depth.depthClearValue = 1;
    wgpu::RenderPassDescriptor descriptor{};
    descriptor.depthStencilAttachment = &depth;
    auto pass = encoder.BeginRenderPass(&descriptor);
    p.setVertexInput(pass, slot.instances);
    pass.SetBindGroup(0, p.emptyGroup);
    pass.SetBindGroup(1, p.textureGroup);
    pass.SetBindGroup(2, slot.push.group, 1, &keyShadowPush);
    renderResolved(pass, shadowDraws, RasterKind::KeyShadow, false);
    pass.End();
  }

  mark("sun");
  // Shadow atlas views. Vulkan clears and copies individual tiles; WebGPU
  // writes those tiles with viewport-limited depth draws.
  // Whether any caster moves: the dynamic atlas otherwise only copies its static tiles.
  const bool dynamicCasters =
      std::any_of(p.shadowScene.dynamicInstances.begin(), p.shadowScene.dynamicInstances.end(),
                  [](bool v) { return v; });
  // The casters that move, in caster order: the only ones the dynamic atlas draws.
  std::vector<uint32_t> movingCasters;
  if (dynamicCasters)
    for (size_t c = 0; c < p.shadowScene.casters.size(); ++c)
      if (p.shadowScene.dynamicInstances[p.shadowScene.casters[c].draw.firstInstance])
        movingCasters.push_back(uint32_t(c));
  // The casters each view draws, on up to four threads. Dynamic views draw casters only when some
  // move.
  std::vector<uint32_t> testedViews(dirtyStaticViews.begin(), dirtyStaticViews.end());
  if (dynamicCasters)
    testedViews.insert(testedViews.end(), dirtyShadowViews.begin(), dirtyShadowViews.end());
  std::sort(testedViews.begin(), testedViews.end());
  testedViews.erase(std::unique(testedViews.begin(), testedViews.end()), testedViews.end());
  const auto &casters = p.shadowScene.casters;
  if (!testedViews.empty() && p.indexCount) {
    // A caster narrower than detail::shadowMinimumCasterHalf of a view counts as outside it, as on
    // Vulkan.
    std::vector<detail::ShadowPlanes> planes;
    std::vector<double> minimumHalf;
    for (uint32_t view : testedViews) {
      planes.push_back(detail::shadowPlanes(shadows.matrices[view]));
      minimumHalf.push_back(detail::shadowMinimumCasterHalf(shadows.matrices[view],
                                                            shadows.tileSize, casters.size()));
    }
    const size_t viewCount = testedViews.size();
    p.casterViews.resize(casters.size() * viewCount);
    // The size test first: for a sun cascade it is cheaper than the planes, and rejects most
    // casters.
    const auto test = [&](size_t c, size_t k) {
      p.casterViews[c * viewCount + k] =
          !(minimumHalf[k] > 0 &&
            detail::shadowCasterHalfExtent(shadows.matrices[testedViews[k]], casters[c].bounds) <
                minimumHalf[k]) &&
          detail::shadowIntersects(planes[k], casters[c].bounds);
    };
    // The static pass draws only static casters into the dirty static views, and the dynamic pass
    // only moving casters: each caster is tested against the views of the passes that draw it. With
    // a few moving casters (robots in a warehouse) and every local light's view dirty, testing
    // every caster against every view cost more than the rest of the frame.
    std::vector<size_t> staticTested;
    for (size_t k = 0; k < viewCount; ++k)
      if (std::binary_search(dirtyStaticViews.begin(), dirtyStaticViews.end(), testedViews[k]))
        staticTested.push_back(k);
    if (!staticTested.empty())
      p.parallel().run(casters.size(), 4096, 4, [&](size_t begin, size_t end, unsigned) {
        for (size_t c = begin; c < end; ++c)
          if (!p.shadowScene.dynamicInstances[casters[c].draw.firstInstance])
            for (const size_t k : staticTested) test(c, k);
      });
    for (const uint32_t c : movingCasters)
      for (size_t k = 0; k < viewCount; ++k) test(c, k);
  }
  // With multi-draw, the atlas views' draws become indirect records written once per frame:
  // consecutive draws of one pipeline in one view are one call. A frame that needs more records
  // than last frame's buffer holds draws the rest directly and grows the buffer for the next frame.
  std::vector<uint32_t> atlasArguments;
  const bool atlasMultiDraw = p.multiDrawIndirect && slot.atlasArgumentCapacity;
  if (atlasMultiDraw) atlasArguments.reserve(slot.atlasArgumentCapacity * 5);
  size_t atlasDemand = 0;
  auto renderAtlasViews = [&](const wgpu::Texture &target, std::span<const uint32_t> views,
                              bool staticPass) {
    if (views.empty())
      return;
    wgpu::RenderPassDepthStencilAttachment depth{};
    depth.view = target.CreateView();
    depth.depthLoadOp = wgpu::LoadOp::Load;
    depth.depthStoreOp = wgpu::StoreOp::Store;
    // The default is NaN ("undefined"). Dawn ignores it for Load, but the
    // browser binding rejects every non-finite float.
    depth.depthClearValue = 1;
    wgpu::RenderPassDescriptor descriptor{};
    descriptor.depthStencilAttachment = &depth;
    auto pass = encoder.BeginRenderPass(&descriptor);
    const uint32_t grid = detail::shadowAtlasSize / shadows.tileSize;
    wgpu::BindGroup copyGroup;
    if (!staticPass)
      copyGroup = cached(slot.tileCopyGroup, {p.staticShadowAtlas.Get()}, [&] {
        return p.bindGroup(p.tileCopyLayout, {bindView(0, p.staticShadowAtlas.CreateView()),
                                              bindSampler(1, p.nearestClamp)});
      });
    for (uint32_t view : views) {
      const bool reversed = shadows.depth[view][1] > 0;
      const uint32_t x = (view % grid) * shadows.tileSize, y = (view / grid) * shadows.tileSize;
      pass.SetViewport(float(x), float(y), float(shadows.tileSize), float(shadows.tileSize), 0, 1);
      pass.SetScissorRect(x, y, shadows.tileSize, shadows.tileSize);
      if (staticPass) {
        pass.SetPipeline(p.tileClearPipeline);
        pass.SetBindGroup(0, p.emptyGroup);
        pass.SetBindGroup(1, p.emptyGroup);
        pass.SetBindGroup(2, slot.push.group, 1, &tileClearPush[reversed]);
      } else {
        pass.SetPipeline(p.tileCopyPipeline);
        pass.SetBindGroup(0, copyGroup);
      }
      pass.Draw(3);
      if (!staticPass && !dynamicCasters) continue;
      if (!p.indexCount)
        continue;
      p.setVertexInput(pass, slot.instances);
      pass.SetBindGroup(0, p.emptyGroup);
      pass.SetBindGroup(1, p.textureGroup);
      pass.SetBindGroup(2, slot.push.group, 1, &viewPush[view]);
      uint32_t current = UINT32_MAX;
      // Consecutive casters of one mesh and pipeline with adjacent
      // instances draw as one instanced draw (as mergeInstances); a run
      // also spans casters outside this view, whose fragments clip. A
      // reversed view replaces clip depth (shadow.vert), so there the
      // near and far planes no longer clip and no run spans a caster.
      // The spanned casters still cost vertex work: a run spans them only
      // while their triangles stay within the run's own (or a small floor).
      // Unbounded, Moore Lane's sun cascades processed 17.2 billion
      // triangles in a frame (13.4 billion bounded).
      constexpr uint64_t spanFloor = 65536;
      const size_t viewCount = testedViews.size(),
                   tested = size_t(std::lower_bound(testedViews.begin(), testedViews.end(), view) -
                                   testedViews.begin());
      Draw run{};
      uint32_t trailing = 0;
      uint64_t drawn = 0, spanned = 0, pending = 0;
      const auto triangles = [](const Draw &d) {
        return uint64_t(d.indexCount / 3) * d.instanceCount;
      };
      size_t batchFirst = 0, batchCount = 0;
      const auto flushBatch = [&] {
        if (batchCount == 1)
          pass.DrawIndexedIndirect(slot.atlasArguments, batchFirst * 5 * sizeof(uint32_t));
        else if (batchCount)
          pass.MultiDrawIndexedIndirect(slot.atlasArguments, batchFirst * 5 * sizeof(uint32_t),
                                        uint32_t(batchCount));
        batchCount = 0;
      };
      auto flush = [&] {
        if (run.instanceCount > trailing) {
          ++atlasDemand;
          const size_t record = atlasArguments.size() / 5;
          if (atlasMultiDraw && record < slot.atlasArgumentCapacity) {
            atlasArguments.insert(atlasArguments.end(),
                                  {run.indexCount, run.instanceCount - trailing, run.firstIndex, 0,
                                   run.firstInstance});
            if (!batchCount) batchFirst = record;
            ++batchCount;
          } else {
            flushBatch();
            pass.DrawIndexed(run.indexCount, run.instanceCount - trailing, run.firstIndex, 0,
                             run.firstInstance);
          }
        }
        run.instanceCount = 0;
        trailing = 0;
        drawn = spanned = pending = 0;
      };
      const auto extends = [&](const Draw &d) {
        return run.instanceCount && run.firstIndex == d.firstIndex &&
               run.indexCount == d.indexCount &&
               run.firstInstance + run.instanceCount == d.firstInstance;
      };
      // Without moving casters, the static pass visits only the casters the view draws: the casters
      // between two of them extend the run exactly when they continue its chain (casterChains), as
      // visiting each would.
      const bool sparse = staticPass && !dynamicCasters;
      const auto &chain = p.chains();
      std::optional<size_t> previous;
      // The dynamic pass visits only the moving casters; a static caster between two of them ends
      // the run, as visiting it would.
      const size_t visited = staticPass ? casters.size() : movingCasters.size();
      for (size_t i = 0; i < visited; ++i) {
        const size_t c = staticPass ? i : movingCasters[i];
        if (!staticPass && i && c != movingCasters[i - 1] + 1) flush();
        const auto &caster = casters[c];
        const auto &d = caster.draw;
        if (sparse) {
          if (!p.casterViews[c * viewCount + tested]) continue;
          if (previous && c > *previous + 1) {
            const size_t first = *previous, last = c - 1;
            if (!reversed && run.instanceCount && chain.start[last] <= first) {
              const auto instances = uint32_t(chain.instances[last] - chain.instances[first]);
              run.instanceCount += instances;
              trailing += instances;
              pending += chain.triangles[last] - chain.triangles[first];
            } else {
              flush();
            }
          }
          previous = c;
        } else {
          if (p.shadowScene.dynamicInstances[d.firstInstance] == staticPass) {
            flush();
            continue;
          }
          if (!p.casterViews[c * viewCount + tested]) {
            if (!reversed && extends(d)) {
              run.instanceCount += d.instanceCount;
              trailing += d.instanceCount;
              pending += triangles(d);
            } else {
              flush();
            }
            continue;
          }
        }
        const RasterKey key{reversed ? RasterKind::AtlasShadowReversed : RasterKind::AtlasShadow,
                            caster.opacity,
                            false,
                            false,
                            false,
                            d.cullBackFaces,
                            d.frontFaceClockwise};
        if (key.pack() != current) {
          flush();
          flushBatch();
          pass.SetPipeline(p.raster(key));
          current = key.pack();
        }
        if (extends(d) && spanned + pending <= std::max(drawn + triangles(d), spanFloor)) {
          run.instanceCount += d.instanceCount;
          trailing = 0;
          drawn += triangles(d);
          spanned += pending;
          pending = 0;
          continue;
        }
        flush();
        run = d;
        drawn = triangles(d);
      }
      flush();
      flushBatch();
    }
    pass.End();
  };
  renderAtlasViews(p.staticShadowAtlas, dirtyStaticViews, true);
  mark("atlas-static");
  renderAtlasViews(slot.lightAtlas, dirtyShadowViews, false);
  // The recorded draws read the records this frame's queue writes before it submits them.
  if (!atlasArguments.empty())
    p.queue.WriteBuffer(slot.atlasArguments, 0, atlasArguments.data(),
                        atlasArguments.size() * sizeof(uint32_t));
  slot.atlasArgumentDemand = atlasDemand;
  if (p.multiDrawIndirect && atlasDemand > slot.atlasArgumentCapacity) {
    // Sized for the next frame, before any of its draws are recorded.
    slot.atlasArgumentCapacity = std::max<size_t>(atlasDemand + atlasDemand / 2, 1024);
    slot.atlasArguments =
        makeBuffer(p.device, slot.atlasArgumentCapacity * 5 * sizeof(uint32_t),
                   wgpu::BufferUsage::Indirect | wgpu::BufferUsage::CopyDst, "atlas arguments");
  }
  // The local views this slot measures at its next frame: those redrawn into its atlas, and any its
  // light buffer holds no range for with the view's current matrix (detail::ShadowRangeState).
  if (detail::shadowRangesEnabled() && shadows.count) {
    if (slot.shadowRangeAtlas != slot.lightAtlas.Get() ||
        slot.shadowRangeLights != p.lights.records.size())
      slot.shadowRangeState.reset();
    const auto owner = detail::shadowViewOwners(shadows);
    for (uint32_t view : slot.shadowRangeState.pending(shadows, dirtyShadowViews))
      if (view < owner.size() && owner[view])
        slot.shadowRangeViews.push_back({view, shadows.matrices[view],
                                         detail::shadowRangePush(*owner[view], shadows, view, 0)});
    slot.shadowRangeLights = p.lights.records.size();
    slot.shadowRangeAtlas = slot.lightAtlas.Get();
  }

  mark("atlas-dynamic");
  // Scene-probe GI, after the shadow passes whose atlas its sources may read (as Vulkan records
  // it): the host schedule (topology, placement, light changes, invalidation), then the software
  // scene and the field update.
  const bool giActive = p.gi && !depthOnly && request.effects.shading == ShadingMode::Lit &&
                        request.effects.globalIllumination && p.indexCount;
  webgpu::DiffuseGi::Frame giFrame;
  if (giActive) {
    auto &schedule = p.gi->schedule();
    // (topology follows the software scene's draws below; a new selection restarts the probes)
    // Fit the probe grid to what the camera sees (DiffuseProbeSchedule::focus). Scene bounds only
    // refine the hysteresis; the GPU placement clips to the real ones.
    std::array<float, 3> lo{-1e30f, -1e30f, -1e30f}, hi{1e30f, 1e30f, 1e30f};
    if (const auto &bounds = p.shadowScene.bounds; bounds.valid())
      for (int c = 0; c < 3; ++c) {
        lo[c] = float(bounds.lo[c]);
        hi[c] = float(bounds.hi[c]);
      }
    schedule.focus({lighting.eye[0], lighting.eye[1], lighting.eye[2]},
                   detail::visibleDepthEnabled() ? p.visibleFarDepth : -1.0, lo, hi, false);
    p.gi->lights().trackChanges(schedule, p.lights.records);
    // Instance records changed since the field's last update: the GPU compares them with the
    // retained records and updates the probes their rays cross. Without a history, every probe
    // restarts.
    bool instancesChanged = true;
    static const bool giDynamicRequested = [] {
      const char *value = std::getenv("OVR_GI_DYNAMIC");
      return value && value[0] == '1';
    }();
    // Area-shadow rays (mesh.frag areaSoftwareRayVisibility) test the software scene: moving
    // casters stay in it.
    const bool giKeepsDynamic = giDynamicRequested || p.areaShadowRaySamples > 0;
    bool newlyDynamic = false;
    if (p.giDynamic.size() != instances.size()) p.giDynamic.assign(instances.size(), 0);
    if (!p.giInstancesKnown || p.giInstanceCount != instances.size() || !instances.tracked() ||
        !instances.changesSince(p.giInstanceVersion, p.giChangedInstances)) {
      schedule.invalidate();
      schedule.invalidateGeometry();
    } else if (!p.giChangedInstances.empty()) {
      bool staticChanged = giKeepsDynamic;
      if (!giKeepsDynamic)
        for (const auto &range : p.giChangedInstances)
          for (size_t i = range.first; i < range.first + range.count && i < p.giDynamic.size(); ++i)
            if (!p.giDynamic[i]) {
              p.giDynamic[i] = 1;
              newlyDynamic = true;
            }
      // Changes of excluded instances cross no probe ray; a newly excluded one changes the topology
      // below.
      if (staticChanged)
        schedule.invalidateGeometry();
      else
        instancesChanged = false;
    } else
      instancesChanged = false;
    giFrame.lighting = slot.frameLighting;
    giFrame.lights = slot.lights;
    giFrame.clusters = slot.clusterParameters;
    giFrame.shadowParameters = slot.shadowParameters;
    giFrame.shadowAtlas = (slot.lightAtlas ? slot.lightAtlas : p.dummyDepth).CreateView();
    giFrame.textures = p.textureGroup;
    giFrame.vertices = p.vertices;
    giFrame.indices = p.indices;
    giFrame.vertexCount = uint32_t(p.vertices.GetSize() / sizeof(Vertex));
    // The whole index buffer: camera LOD chains follow the scene's own indices, and GI geometry may
    // use them.
    giFrame.indexCount = uint32_t(p.indices.GetSize() / sizeof(uint32_t));
    giFrame.origin = {lighting.eye[0], lighting.eye[1], lighting.eye[2], 0};
    {
      const auto sameDraw = [](const Draw &a, const Draw &b) {
        return a.firstIndex == b.firstIndex && a.indexCount == b.indexCount &&
               a.instanceCount == b.instanceCount;
      };
      const bool drawsChanged = !std::equal(draws.begin(), draws.end(), p.giSourceDraws.begin(),
                                            p.giSourceDraws.end(), sameDraw);
      const uint64_t revision = p.drawLevelsRevision;
      if (revision != p.giSeenRevision) {
        p.giSeenRevision = revision;
        p.giRevisionFrames = 0;
      } else if (p.giRevisionFrames < Impl::kGiLodSettleFrames)
        ++p.giRevisionFrames;
      const bool levelsSettled =
          revision != p.giDrawsRevision && p.giRevisionFrames >= Impl::kGiLodSettleFrames;
      if (drawsChanged || newlyDynamic || p.giDraws.empty() || levelsSettled) {
        // Largest scale of each draw's instances (the columns of their transforms), and the scene's
        // bounds from its instances' translations.
        std::vector<float> scales(draws.size(), 1.f);
        std::array<double, 3> lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
        for (size_t d = 0; d < draws.size(); ++d) {
          float scale = 0;
          for (uint32_t j = 0; j < draws[d].instanceCount; ++j) {
            const auto &m = instances.transform(draws[d].firstInstance + j);
            for (int c = 0; c < 3; ++c) {
              scale = std::max(scale, std::sqrt(m[4 * c] * m[4 * c] + m[4 * c + 1] * m[4 * c + 1] +
                                                m[4 * c + 2] * m[4 * c + 2]));
              if (std::isfinite(m[12 + c])) {
                lo[c] = std::min(lo[c], double(m[12 + c]));
                hi[c] = std::max(hi[c], double(m[12 + c]));
              }
            }
          }
          scales[d] = scale > 0 && std::isfinite(scale) ? scale : 1.f;
        }
        // OVR_GI_GEOMETRY_ERROR: the coarsest LOD a draw's GI geometry may use, in world units
        // (default 2e-4 of the scene's diagonal, 2 cm across a 100 m warehouse).
        // OVR_GI_GEOMETRY_MIB: the arena budget (default 1024 MiB, at most the adapter's storage
        // binding limit).
        double diagonal = 0;
        for (int c = 0; c < 3; ++c)
          if (hi[c] >= lo[c]) diagonal += (hi[c] - lo[c]) * (hi[c] - lo[c]);
        float tolerance = float(2e-4 * std::sqrt(diagonal));
        if (const char *value = std::getenv("OVR_GI_GEOMETRY_ERROR"))
          tolerance = std::strtof(value, nullptr);
        uint64_t budget = 1024ull << 20;
        if (const char *value = std::getenv("OVR_GI_GEOMETRY_MIB"))
          budget = std::strtoull(value, nullptr, 10) << 20;
        budget = std::min(budget, p.maxStorageBinding);
        webgpu::DiffuseGi::ProxyStats stats;
        auto next = webgpu::DiffuseGi::proxyDraws(
            draws, std::span(p.drawLevels.data(), std::min(p.drawLevels.size(), draws.size())),
            scales, tolerance, budget, &stats);
        if (!giKeepsDynamic)
          for (size_t d = 0; d < next.size(); ++d)
            for (uint32_t j = 0; j < draws[d].instanceCount && next[d].indexCount; ++j)
              if (draws[d].firstInstance + j < p.giDynamic.size() &&
                  p.giDynamic[draws[d].firstInstance + j])
                next[d].indexCount = 0;
        const bool adopt = drawsChanged || newlyDynamic || p.giDraws.empty() ||
                           stats.bytes * 5 < p.giProxy.bytes * 4 ||
                           uint64_t(stats.ranges) * 10 > uint64_t(p.giProxy.ranges) * 11;
        if (adopt) {
          // Sky portals: the world boxes of clear transmissive instances (opacity under a tenth,
          // blended), the openings the environment reaches the interior through.
          std::vector<std::array<float, 3>> portals;
          for (size_t d = 0; d < draws.size() && portals.size() < 2 * 1024; ++d) {
            const auto &draw = draws[d];
            if (!draw.indexCount || !(draw.boundsMin[0] <= draw.boundsMax[0])) continue;
            for (uint32_t j = 0; j < draw.instanceCount && portals.size() < 2 * 1024; ++j) {
              const auto &material = instances.material(draw.firstInstance + j);
              if (!(material.opacity < .1f) || material.opacityThreshold > 0) continue;
              const auto &m = instances.transform(draw.firstInstance + j);
              std::array<float, 3> low{1e30f, 1e30f, 1e30f}, high{-1e30f, -1e30f, -1e30f};
              for (int corner = 0; corner < 8; ++corner) {
                const float x = corner & 1 ? draw.boundsMax[0] : draw.boundsMin[0];
                const float y = corner & 2 ? draw.boundsMax[1] : draw.boundsMin[1];
                const float z = corner & 4 ? draw.boundsMax[2] : draw.boundsMin[2];
                for (int c = 0; c < 3; ++c) {
                  const float w = m[c] * x + m[4 + c] * y + m[8 + c] * z + m[12 + c];
                  low[c] = std::min(low[c], w);
                  high[c] = std::max(high[c], w);
                }
              }
              portals.push_back(low);
              portals.push_back(high);
            }
          }
          // OVR_SKY_PORTALS=0 leaves reflections to the probes alone.
          if (const char *value = std::getenv("OVR_SKY_PORTALS"); value && value[0] == '0')
            portals.clear();
          p.gi->skyPortals(portals);
          if (std::getenv("OVR_PROFILE_GI_GEOMETRY"))
            std::fprintf(stderr, "OVRSKYPORTALS %zu\n", portals.size() / 2);
          p.giDraws = std::move(next);
          p.giProxy = stats;
          if (std::getenv("OVR_PROFILE_GI_GEOMETRY"))
            std::fprintf(stderr,
                         "OVRGIGEOMETRY ranges=%u coarsened=%u dropped=%u triangles=%llu/%llu "
                         "bytes=%.1f/%.1f MiB tolerance=%g\n",
                         stats.ranges, stats.coarsened, stats.dropped,
                         (unsigned long long)stats.triangles,
                         (unsigned long long)stats.sourceTriangles, stats.bytes / 1048576.0,
                         stats.sourceBytes / 1048576.0, tolerance);
        }
        p.giSourceDraws.assign(draws.begin(), draws.end());
        p.giDrawsRevision = revision;
      }
    }
    schedule.topology(p.giDraws);
    p.gi->prepare(p.giDraws, giFrame, instances, instancesChanged);
    p.gi->lights().relight(schedule, p.lights.records, p.lightRevision, lighting);
    p.gi->record(encoder, giFrame, request.indirectUpdateBudget);
  }

  const wgpu::Texture &cameraDepth = p.samples == 4 ? slot.multisampleDepth : slot.depth;
  mark("gi");
  // The depth prepass, drawing every run directly or, with occlusion culling, in two phases.
  // Single-sampled with SSAO, it also writes the AO pass's normals, and SSAO reads its depth: the
  // AO pass then draws nothing (it drew every visible run a second time, about 5 ms of GPU time in
  // a wide warehouse shot).
  const bool normalPrepass =
      aoEnabled && p.indexCount && p.samples == 1 && (occlusion || colorDepthPrepass);
  const auto prepass = [&](bool load, const wgpu::Buffer &instanceBuffer,
                           const wgpu::Buffer *arguments, uint64_t section) {
    wgpu::RenderPassDepthStencilAttachment depth{};
    depth.view = cameraDepth.CreateView();
    depth.depthLoadOp = load ? wgpu::LoadOp::Load : wgpu::LoadOp::Clear;
    depth.depthStoreOp = wgpu::StoreOp::Store;
    depth.depthClearValue = 0;
    wgpu::RenderPassDescriptor descriptor{};
    descriptor.depthStencilAttachment = &depth;
    wgpu::RenderPassColorAttachment normal{};
    if (normalPrepass) {
      normal.view = slot.aoNormal.CreateView();
      normal.loadOp = load ? wgpu::LoadOp::Load : wgpu::LoadOp::Clear;
      normal.storeOp = wgpu::StoreOp::Store;
      normal.clearValue = {0, 0, 0, 0};
      descriptor.colorAttachmentCount = 1;
      descriptor.colorAttachments = &normal;
    }
    auto pass = encoder.BeginRenderPass(&descriptor);
    // The near endpoint is guarded so that the bias can move every stored depth away from the
    // camera.
    pass.SetViewport(0, 0, float(p.width), float(p.height), 0, 1.f - 1e-5f);
    p.setVertexInput(pass, instanceBuffer);
    pass.SetBindGroup(0, p.emptyGroup);
    pass.SetBindGroup(1, p.textureGroup);
    pass.SetBindGroup(2, slot.push.group, 1, &cameraPush);
    renderResolved(pass, cameraDraws,
                   normalPrepass ? RasterKind::NormalDepthPrepass : RasterKind::ColorDepthPrepass,
                   true, false, false, arguments, section);
    pass.End();
  };
  if (colorDepthPrepass && !occlusion) prepass(false, slot.instances, nullptr, 0);
  if (occlusion) {
    // Each run's bounds and instances, and its three indirect draws with no instances yet (first
    // prepass phase, visible instances, second prepass phase); translucent runs keep their direct
    // draws, so they test nothing.
    struct Run {
      std::array<float, 4> lower, upper;
      std::array<uint32_t, 4> draw;
    };
    const size_t runCount = cameraDraws.size();
    std::vector<Run> runs(runCount);
    std::vector<uint32_t> arguments(runCount * 15);
    for (size_t k = 0; k < runCount; ++k) {
      const auto &r = cameraDraws[k];
      runs[k] = {{r.lower[0], r.lower[1], r.lower[2], 0},
                 {r.upper[0], r.upper[1], r.upper[2], 0},
                 {r.firstInstance, r.transparent ? 0 : r.instanceCount, 0, 0}};
      const std::array<uint32_t, 5> draw{r.indexCount, 0, r.firstIndex, 0, r.firstInstance};
      for (size_t section = 0; section < 3; ++section)
        std::copy(draw.begin(), draw.end(),
                  arguments.begin() + ptrdiff_t((section * runCount + k) * 5));
    }
    if (runCount > slot.occlusionRunCapacity) {
      slot.occlusionRunCapacity = std::max(runCount, slot.occlusionRunCapacity * 2);
      slot.occlusionRuns = makeBuffer(p.device, slot.occlusionRunCapacity * sizeof(Run),
                                      BU::Storage | BU::CopyDst, "occlusion runs");
      slot.occlusionArguments =
          makeBuffer(p.device, slot.occlusionRunCapacity * 15 * sizeof(uint32_t),
                     BU::Indirect | BU::Storage | BU::CopyDst, "occlusion arguments");
    }
    if (instances.size() > slot.visibleInstanceCapacity) {
      slot.visibleInstanceCapacity = std::max(instances.size(), slot.visibleInstanceCapacity * 2);
      slot.visibleInstances = makeBuffer(p.device, slot.visibleInstanceCapacity * sizeof(Instance),
                                         BU::Vertex | BU::Storage, "visible instances");
      slot.revealedInstances = makeBuffer(p.device, slot.visibleInstanceCapacity * sizeof(Instance),
                                          BU::Vertex | BU::Storage, "revealed instances");
    }
    if (instances.size() != p.occlusionHistoryCount) {
      // New buffers are zeroed: nothing was visible, so the second phase draws every visible
      // instance.
      p.occlusionHistory =
          makeBuffer(p.device, std::max<size_t>(instances.size(), 1) * sizeof(uint32_t),
                     BU::Storage, "occlusion history");
      p.occlusionHistoryCount = instances.size();
    }
    p.queue.WriteBuffer(slot.occlusionRuns, 0, runs.data(), runs.size() * sizeof(Run));
    p.queue.WriteBuffer(slot.occlusionArguments, 0, arguments.data(),
                        arguments.size() * sizeof(uint32_t));
    p.prepareHierarchy(slot, cameraDepth);
    const auto &cullGroup =
        cached(slot.cullGroup,
               {slot.occlusionRuns.Get(), slot.instances.Get(), slot.visibleInstances.Get(),
                slot.occlusionArguments.Get(), slot.hierarchy.Get(), p.occlusionHistory.Get(),
                slot.revealedInstances.Get()},
               [&] {
                 return p.bindGroup(
                     p.cullLayout,
                     {bindBuffer(0, slot.occlusionRuns), bindBuffer(1, slot.instances),
                      bindBuffer(2, slot.visibleInstances), bindBuffer(3, slot.occlusionArguments),
                      bindView(4, slot.hierarchy.CreateView()), bindSampler(104, p.nearestClamp),
                      bindBuffer(5, p.occlusionHistory), bindBuffer(6, slot.revealedInstances)});
               });
    // One workgroup per run; past the device's group limit, runs continue in y.
    const auto dispatchRuns = [&](const wgpu::ComputePassEncoder &pass,
                                  const wgpu::ComputePipeline &pipeline) {
      constexpr uint32_t kGroups = 65535;
      const auto count = uint32_t(runCount);
      pass.SetPipeline(pipeline);
      pass.SetBindGroup(0, cullGroup);
      pass.SetBindGroup(1, p.emptyGroup);
      pass.SetBindGroup(2, slot.push.group, 1, &cullPush);
      pass.DispatchWorkgroups(std::min(count, kGroups), (count + kGroups - 1) / kGroups, 1);
    };
    // Phase 1: what was visible last frame, into the prepass.
    auto history = encoder.BeginComputePass();
    dispatchRuns(history, p.historyPipeline);
    history.End();
    prepass(false, slot.visibleInstances, &slot.occlusionArguments, 0);
    // Phase 2: every instance against that depth; the revealed ones complete the prepass.
    auto cull = encoder.BeginComputePass();
    for (uint32_t i = 0; i < slot.reduceGroups.size(); ++i) {
      cull.SetPipeline(i                ? p.reduceLevelPipeline
                       : p.samples == 4 ? p.reduceBaseMultisamplePipeline
                                        : p.reduceBasePipeline);
      cull.SetBindGroup(0, slot.reduceGroups[i]);
      cull.DispatchWorkgroups((std::max(1u, slot.hierarchyWidth >> i) + 7) / 8,
                              (std::max(1u, slot.hierarchyHeight >> i) + 7) / 8, 1);
    }
    dispatchRuns(cull, p.cullPipeline);
    cull.End();
    prepass(true, slot.revealedInstances, &slot.occlusionArguments, 2);
  }
  mark("prepass");
  // The instances the AO and colour passes draw their opaque runs from.
  const wgpu::Buffer &opaqueInstances = occlusion ? slot.visibleInstances : slot.instances;
  const wgpu::Buffer *opaqueArguments = occlusion ? &slot.occlusionArguments : nullptr;
  constexpr uint64_t kVisibleSection = 1;

  // Screen-space specular occlusion reads the camera depth at binding 2, the AO depth: when the
  // prepass wrote the normals, SSAO reads the prepass depth itself and the AO depth is not drawn,
  // so it takes a copy.
  if (p.screenSpecularOcclusion && aoEnabled && normalPrepass && p.samples == 1 && p.indexCount) {
    wgpu::TexelCopyTextureInfo from{}, to{};
    from.texture = cameraDepth;
    to.texture = slot.aoDepth;
    const wgpu::Extent3D extent{p.width, p.height, 1};
    encoder.CopyTextureToTexture(&from, &to, &extent);
  }
  // SSAO: full-resolution depth/normal prepass, then half-resolution compute
  // and a depth-aware blur, as on Vulkan.
  // The depth SSAO reads: the prepass's when it wrote the normals, else the AO pass's own.
  const wgpu::Texture &aoDepthSource = normalPrepass ? cameraDepth : slot.aoDepth;
  if (aoEnabled && p.indexCount && !normalPrepass) {
    wgpu::RenderPassColorAttachment normal{};
    normal.view = slot.aoNormal.CreateView();
    normal.loadOp = wgpu::LoadOp::Clear;
    normal.storeOp = wgpu::StoreOp::Store;
    normal.clearValue = {0, 0, 0, 0};
    wgpu::RenderPassDepthStencilAttachment depth{};
    depth.view = slot.aoDepth.CreateView();
    depth.depthLoadOp = wgpu::LoadOp::Clear;
    depth.depthStoreOp = wgpu::StoreOp::Store;
    depth.depthClearValue = 0;
    wgpu::RenderPassDescriptor descriptor{};
    descriptor.colorAttachmentCount = 1;
    descriptor.colorAttachments = &normal;
    descriptor.depthStencilAttachment = &depth;
    auto pass = encoder.BeginRenderPass(&descriptor);
    p.setVertexInput(pass, opaqueInstances);
    pass.SetBindGroup(0, p.emptyGroup);
    pass.SetBindGroup(1, p.textureGroup);
    pass.SetBindGroup(2, slot.push.group, 1, &cameraPush);
    renderResolved(pass, cameraDraws, RasterKind::Ao, true, false, false, opaqueArguments,
                   kVisibleSection);
    pass.End();
  }
  if (aoEnabled && p.indexCount) {

    const uint32_t halfW = (p.width + 1) / 2, halfH = (p.height + 1) / 2;
    const std::vector<const void *> aoKey{slot.frameLighting.Get(), aoDepthSource.Get(),
                                          slot.aoNormal.Get(), slot.aoRaw.Get(), slot.aoBlur.Get()};
    auto ssao = encoder.BeginComputePass();
    ssao.SetPipeline(p.ssaoPipeline);
    ssao.SetBindGroup(0, cached(slot.ssaoGroup, aoKey, [&] {
                        return p.bindGroup(p.ssaoLayout, {bindBuffer(0, slot.frameLighting),
                                                          bindView(2, aoDepthSource.CreateView()),
                                                          bindSampler(102, p.nearestClamp),
                                                          bindView(3, slot.aoNormal.CreateView()),
                                                          bindSampler(103, p.nearestClamp),
                                                          bindView(5, slot.aoRaw.CreateView())});
                      }));
    ssao.DispatchWorkgroups((halfW + 7) / 8, (halfH + 7) / 8, 1);
    ssao.End();
    auto blur = encoder.BeginComputePass();
    blur.SetPipeline(p.aoBlurPipeline);
    blur.SetBindGroup(
        0, cached(slot.blurGroup, aoKey, [&] {
          return p.bindGroup(
              p.blurLayout,
              {bindBuffer(0, slot.frameLighting), bindView(2, aoDepthSource.CreateView()),
               bindSampler(102, p.nearestClamp), bindView(3, slot.aoNormal.CreateView()),
               bindSampler(103, p.nearestClamp), bindView(4, slot.aoRaw.CreateView()),
               bindSampler(104, p.nearestClamp), bindView(7, slot.aoBlur.CreateView())});
        }));
    blur.DispatchWorkgroups((halfW + 7) / 8, (halfH + 7) / 8, 1);
    blur.End();
    if (p.areaRayPass && giActive) {
      // GPU marks (OVR_PROFILE_GPU_PASSES): "ssao" ends at the blur, "area-trace" at the ray pass,
      // and "ao" (below) at the denoiser.
      mark("ssao");
      // Ray-traced rectangle visibility on a grid of 1/areaRayPass resolution
      // (area_visibility.comp).
      const uint32_t gridW = (p.width + p.areaRayPass - 1) / p.areaRayPass,
                     gridH = (p.height + p.areaRayPass - 1) / p.areaRayPass;
      const uint64_t pixels = uint64_t(gridW) * gridH;
      if (pixels > p.areaRawPixels) {
        p.areaRaw = makeBuffer(p.device, ((pixels + 63) / 64 * 64 + pixels) * 4, BU::Storage,
                               "area raw visibility");
        p.areaReceivers = makeBuffer(p.device, pixels * 64, BU::Storage, "area receivers");
        p.areaHistory = makeBuffer(p.device, pixels * 8, BU::Storage, "area visibility history");
        p.areaPointHistory =
            makeBuffer(p.device, pixels * 8, BU::Storage, "area point visibility history");
        p.areaResolved = makeBuffer(p.device, ((pixels + 31) / 32 * 32 + pixels) * 8, BU::Storage,
                                    "area resolved visibility");
        p.areaRawPixels = pixels;
        p.areaHistoryValid = false;
      }
      // Plane 1 keeps no history, so only the rectangles' records reset plane 0's.
      uint64_t lightsHash = 1469598103934665603ull;
      for (const auto &light : p.lights.records)
        if (light.intensityType[3] > 2.5f) {
          const auto *bytes = reinterpret_cast<const unsigned char *>(&light);
          for (size_t b = 0; b < sizeof(light); ++b)
            lightsHash = (lightsHash ^ bytes[b]) * 1099511628211ull;
        }
      if (lightsHash != p.areaLightsHash) p.areaHistoryValid = false;
      p.areaLightsHash = lightsHash;
      if (!p.areaParameters)
        p.areaParameters =
            makeBuffer(p.device, 16, BU::Uniform | BU::CopyDst, "area visibility parameters");
      if (!p.areaVisibilityPipeline) {
        wgpu::ComputePipelineDescriptor descriptor{};
        descriptor.layout = p.pipelineLayout(
            {p.areaVisibilityLayout, p.textureLayout, p.emptyLayout, p.gi->sceneLayout()});
        descriptor.compute.module =
            p.module("area_visibility.comp", webgpu_shaders::area_visibility_comp);
        descriptor.compute.entryPoint = "main";
        p.areaVisibilityPipeline = p.device.CreateComputePipeline(&descriptor);
        p.errors->rethrow();
      }
      // Top bit of the light count: settled tiles trace sparsely (area_visibility.comp), unless
      // OVR_AREA_SHADOW_SPARSE=0; the next: no history, so a fixed sample pattern; the third: plane
      // 1 traces spheres, spots and suns.
      const bool pointPlane = p.areaRaySpheres || p.areaRaySuns;
      static const bool sparseTiles = [] {
        const char *value = std::getenv("OVR_AREA_SHADOW_SPARSE");
        return !value || std::strcmp(value, "0") != 0;
      }();
      const uint32_t parameters[4]{gridW, gridH,
                                   uint32_t(p.lights.records.size()) |
                                       (sparseTiles && p.areaHistoryValid ? 0x80000000u : 0u) |
                                       (p.areaHistoryValid ? 0u : 0x40000000u) |
                                       (pointPlane ? 0x20000000u : 0u),
                                   uint32_t(p.serial + 1)};
      p.queue.WriteBuffer(p.areaParameters, 0, parameters, sizeof(parameters));
      auto area = encoder.BeginComputePass();
      area.SetPipeline(p.areaVisibilityPipeline);
      area.SetBindGroup(
          0,
          p.bindGroup(p.areaVisibilityLayout,
                      {bindBuffer(0, slot.frameLighting), bindView(2, aoDepthSource.CreateView()),
                       bindSampler(102, p.nearestClamp), bindView(3, slot.aoNormal.CreateView()),
                       bindSampler(103, p.nearestClamp), bindBuffer(8, slot.lights),
                       bindBuffer(30, p.areaRaw), bindBuffer(31, p.areaReceivers),
                       bindBuffer(32, p.areaParameters), bindBuffer(34, p.areaHistory)}));
      area.SetBindGroup(1, p.textureGroup);
      area.SetBindGroup(2, p.emptyGroup);
      area.SetBindGroup(3, p.gi->sceneGroup(giFrame));
      area.DispatchWorkgroups((gridW + 7) / 8, (gridH + 7) / 8, 1);
      area.End();
      mark("area-trace");
      // Denoise: temporal accumulation (OVR_AREA_MODE 0, the "filter" module), then the spatial
      // filter (mode 1) (area_denoise.comp).
      if (!p.areaDenoiseParameters)
        p.areaDenoiseParameters =
            makeBuffer(p.device, 112, BU::Uniform | BU::CopyDst, "area denoise parameters");
      if (!p.areaFilterPipeline) {
        p.areaFilterPipeline =
            p.compute("area_denoise_filter.comp", webgpu_shaders::area_denoise_filter_comp,
                      p.areaDenoiseLayout);
        p.areaTemporalPipeline =
            p.compute("area_denoise_temporal.comp", webgpu_shaders::area_denoise_temporal_comp,
                      p.areaDenoiseLayout);
      }
      struct {
        float previous[16], eye[4];
        uint32_t extent[4];
        float control[4];
      } denoise{};
      std::memcpy(denoise.previous, p.areaPreviousViewProjection.data(), sizeof(denoise.previous));
      std::memcpy(denoise.eye, p.areaPreviousEye.data(), sizeof(p.areaPreviousEye));
      denoise.extent[0] = gridW;
      denoise.extent[1] = gridH;
      denoise.extent[2] = uint32_t(p.serial + 1) & 1u;
      denoise.extent[3] = uint32_t(p.serial + 1);
      denoise.control[0] = 32;
      denoise.control[1] = p.areaHistoryValid ? 1.f : 0.f;
      denoise.control[2] = .02f;
      denoise.control[3] = .002f;
      p.queue.WriteBuffer(p.areaDenoiseParameters, 0, &denoise, sizeof(denoise));
      const auto denoiseGroup =
          p.bindGroup(p.areaDenoiseLayout,
                      {bindBuffer(0, slot.frameLighting), bindBuffer(30, p.areaRaw),
                       bindBuffer(31, p.areaReceivers), bindBuffer(34, p.areaHistory),
                       bindBuffer(35, p.areaResolved), bindBuffer(36, p.areaDenoiseParameters)});
      for (const auto &pipeline : {p.areaFilterPipeline, p.areaTemporalPipeline}) {
        auto denoisePass = encoder.BeginComputePass();
        denoisePass.SetPipeline(pipeline);
        denoisePass.SetBindGroup(0, denoiseGroup);
        denoisePass.DispatchWorkgroups((gridW + 7) / 8, (gridH + 7) / 8, 1);
        denoisePass.End();
      }
      if (pointPlane) {
        // Plane 1: no history (control.y 0), so the temporal mode only seeds this frame's samples
        // and the spatial filter averages them.
        if (!p.areaPointDenoiseParameters)
          p.areaPointDenoiseParameters =
              makeBuffer(p.device, 112, BU::Uniform | BU::CopyDst, "area point denoise parameters");
        auto points = denoise;
        points.control[0] = 1;
        points.control[1] = 0;
        p.queue.WriteBuffer(p.areaPointDenoiseParameters, 0, &points, sizeof(points));
        const auto pointGroup =
            p.bindGroup(p.areaDenoiseLayout,
                        {bindBuffer(0, slot.frameLighting),
                         bindBuffer(30, p.areaRaw, pixels * 4, (pixels + 63) / 64 * 64 * 4),
                         bindBuffer(31, p.areaReceivers), bindBuffer(34, p.areaPointHistory),
                         bindBuffer(35, p.areaResolved, pixels * 8, (pixels + 31) / 32 * 32 * 8),
                         bindBuffer(36, p.areaPointDenoiseParameters)});
        for (const auto &pipeline : {p.areaFilterPipeline, p.areaTemporalPipeline}) {
          auto denoisePass = encoder.BeginComputePass();
          denoisePass.SetPipeline(pipeline);
          denoisePass.SetBindGroup(0, pointGroup);
          denoisePass.DispatchWorkgroups((gridW + 7) / 8, (gridH + 7) / 8, 1);
          denoisePass.End();
        }
      }
      p.areaPreviousViewProjection = frameLighting.viewProjection;
      p.areaPreviousEye = {lighting.eye[0], lighting.eye[1], lighting.eye[2]};
      p.areaHistoryValid = true;
    }
  }

  const auto &selection = request.selection;
  if (!selection.groups.empty() && selection.groups.size() != instances.size())
    throw std::invalid_argument("Selection outline groups differ from instances");
  const bool outlines = !depthOnly && std::any_of(selection.groups.begin(), selection.groups.end(),
                                                  [](uint32_t g) { return g != 0; });
  mark("ao");
  // The visible-depth reduction (recordVisibleDepth) for the sun cascades and the probe grid reads
  // the AO prepass depth when there is one (the same opaque camera depth), else the colour pass's,
  // which then stores.
  const wgpu::Texture *visibleDepthSource = nullptr;
  if ((shadowLights || giActive) && detail::visibleDepthEnabled() && !slot.visibleDepthPending)
    visibleDepthSource = aoEnabled ? &aoDepthSource : &cameraDepth;
  {
    // 4x MSAA renders into multisampled targets; WebGPU's resolve target is
    // Vulkan's VK_RESOLVE_MODE_AVERAGE_BIT color resolve.
    const bool multisample = p.samples == 4;
    wgpu::RenderPassColorAttachment color{};
    color.view = (multisample ? slot.multisampleColor : slot.color).CreateView();
    if (multisample)
      color.resolveTarget = slot.color.CreateView();
    color.loadOp = wgpu::LoadOp::Clear;
    color.storeOp = multisample ? wgpu::StoreOp::Discard : wgpu::StoreOp::Store;
    const auto &bg = lighting.background;
    color.clearValue = {bg[0], bg[1], bg[2], bg[3]};
    wgpu::RenderPassDepthStencilAttachment depth{};
    depth.view = (multisample ? slot.multisampleDepth : slot.depth).CreateView();
    depth.depthLoadOp = colorDepthPrepass ? wgpu::LoadOp::Load : wgpu::LoadOp::Clear;
    depth.depthStoreOp = captureDepth || outlines || visibleDepthSource == &cameraDepth
                             ? wgpu::StoreOp::Store
                             : wgpu::StoreOp::Discard;
    depth.depthClearValue = 0;
    wgpu::RenderPassDescriptor descriptor{};
    if (!depthOnly) {
      descriptor.colorAttachmentCount = 1;
      descriptor.colorAttachments = &color;
    }
    descriptor.depthStencilAttachment = &depth;
    auto pass = encoder.BeginRenderPass(&descriptor);
    // The frame's lighting, shadows and lights: the surfaces' group 0, and the dome's.
    const auto bindFrame = [&] {
      const auto &keyShadow = shadowEnabled ? slot.shadow : p.dummyDepth;
      // Vulkan binds the AO prepass depth at 2; only its extent is read.
      const auto &aoDepth = aoEnabled ? slot.aoDepth : p.dummyDepth;
      const auto &occlusion = aoEnabled ? slot.aoBlur : p.dummyAo;
      const auto &atlas = slot.lightAtlas ? slot.lightAtlas : p.dummyDepth;
      pass.SetBindGroup(
          0, cached(slot.frameGroup,
                    {slot.frameLighting.Get(), keyShadow.Get(), aoDepth.Get(), occlusion.Get(),
                     slot.lights.Get(), slot.clusterCounts.Get(), slot.clusterIndices.Get(),
                     slot.clusterParameters.Get(), slot.shadowParameters.Get(), atlas.Get(),
                     p.gi ? p.gi->field().Get() : nullptr,
                     p.gi ? p.gi->dependencies().Get() : nullptr, p.areaResolved.Get()},
                    [&] {
                      std::vector<wgpu::BindGroupEntry> extra;
                      if (p.gi) {
                        // A frame before the field's first update binds the empty field header.
                        extra.push_back(bindBuffer(21, p.gi->field()));
                        extra.push_back(bindBuffer(22, p.gi->dependencies() ? p.gi->dependencies()
                                                                            : p.dummyStorage));
                        extra.push_back(
                            bindBuffer(37, p.areaResolved ? p.areaResolved : p.dummyStorage));
                      }
                      return p.bindGroup(
                          p.frameLayout, extra,
                          {bindBuffer(0, slot.frameLighting), bindView(1, keyShadow.CreateView()),
                           bindSampler(101, p.comparisonSampler), bindView(2, aoDepth.CreateView()),
                           bindSampler(102, p.nearestClamp), bindView(6, occlusion.CreateView()),
                           bindSampler(106, p.filterableFloat32 ? p.linearClamp : p.nearestClamp),
                           bindBuffer(8, slot.lights), bindBuffer(208, slot.lights),
                           bindBuffer(9, slot.clusterCounts), bindBuffer(10, slot.clusterIndices),
                           bindBuffer(11, slot.clusterParameters), bindBuffer(12, p.lightingData),
                           bindBuffer(13, slot.shadowParameters), bindView(14, atlas.CreateView()),
                           bindSampler(114, p.comparisonSampler), bindView(15, atlas.CreateView()),
                           bindSampler(115, p.nearestClamp)});
                    }));
      if (p.gi) {
        // The GI gather's software scene (mesh_gi.frag group 3).
        webgpu::DiffuseGi::Frame scene;
        scene.vertices = p.vertices;
        scene.indices = p.indices;
        pass.SetBindGroup(3, p.gi->sceneGroup(scene));
      }
    };
    const auto drawDomeBackground = [&](bool emitter) {
      pass.SetPipeline(p.domeBackground(emitter));
      pass.SetBindGroup(2, slot.push.group, 1, &domePush);
      pass.Draw(3);
      pass.SetBindGroup(2, slot.push.group, 1, &cameraPush);
    };
    if (!depthOnly && (domeVisible || cameraEmitters)) {
      bindFrame();
      pass.SetBindGroup(1, p.textureGroup);
      // The dome first: every surface drawn after covers it, and blended ones show it through.
      if (domeVisible) drawDomeBackground(false);
      if (cameraEmitters && !p.indexCount) drawDomeBackground(true);
    }
    if (p.indexCount) {
      p.setVertexInput(pass, slot.instances);
      pass.SetBindGroup(1, p.textureGroup);
      pass.SetBindGroup(2, slot.push.group, 1, &cameraPush);
      if (depthOnly) {
        pass.SetBindGroup(0, p.emptyGroup);
        renderResolved(pass, cameraDraws, RasterKind::CameraDepth, true);
      } else {
        bindFrame();
        // Opaque and cutout first (depth write on), then translucent
        // instances back-to-front with blending and depth-test-no-write.
        pass.SetVertexBuffer(1, opaqueInstances);
        renderResolved(pass, cameraDraws, RasterKind::Mesh, true, areaLights, shadowLights,
                       opaqueArguments, kVisibleSection);
        pass.SetVertexBuffer(1, slot.instances);
        // Camera-visible rectangle lights occlude, and are occluded by, the opaque surfaces.
        if (cameraEmitters) drawDomeBackground(true);
        uint32_t currentPipeline = UINT32_MAX, currentPush = UINT32_MAX;
        auto drawTransparent = [&](const TransparentDraw &t, bool cull, bool clockwise) {
          const RasterKey key{RasterKind::Mesh, true,          areaLights, shadowLights, true, cull,
                              clockwise,        p.samples == 4};
          if (key.pack() != currentPipeline) {
            pass.SetPipeline(p.raster(key));
            currentPipeline = key.pack();
          }
          const uint32_t push = cull ? cameraPush : reflectedCameraPush;
          if (push != currentPush) {
            pass.SetBindGroup(2, slot.push.group, 1, &push);
            currentPush = push;
          }
          pass.DrawIndexed(t.indexCount, 1, t.firstIndex, 0, t.firstInstance);
        };
        // Each blended surface twice, far side first: back faces (front culled), then front faces,
        // as the Vulkan backend draws them, so a closed blended mesh shows both of its layers.
        // OVR_BLEND_BACK_FACES=0 draws each surface once with its authored culling.
        static const bool backFaces = [] {
          const char *value = std::getenv("OVR_BLEND_BACK_FACES");
          return !(value && *value == '0');
        }();
        for (const auto &t : transparent) {
          if (!backFaces) {
            drawTransparent(t, t.cull, t.frontClockwise);
            continue;
          }
          const bool clockwise = t.cull ? t.frontClockwise : t.frontClockwise != t.mirrored;
          drawTransparent(t, true, !clockwise);
          drawTransparent(t, true, clockwise);
        }
      }
    }
    pass.End();
  }

  mark("color");

  // Edge-aware anti-aliasing after every pass that shades the frame and before the selection
  // overlay and the outputs, as Vulkan applies it before its outputs.
  if (!depthOnly && slot.edgeAaSource) {
    wgpu::TexelCopyTextureInfo from{}, to{};
    from.texture = slot.color;
    to.texture = slot.edgeAaSource;
    const wgpu::Extent3D extent{p.width, p.height, 1};
    encoder.CopyTextureToTexture(&from, &to, &extent);
    wgpu::RenderPassColorAttachment target{};
    target.view = slot.color.CreateView();
    target.loadOp = wgpu::LoadOp::Load;
    target.storeOp = wgpu::StoreOp::Store;
    wgpu::RenderPassDescriptor descriptor{};
    descriptor.colorAttachmentCount = 1;
    descriptor.colorAttachments = &target;
    auto pass = encoder.BeginRenderPass(&descriptor);
    pass.SetPipeline(p.edgeAa());
    pass.SetBindGroup(0, cached(slot.edgeAaGroup, {slot.edgeAaSource.Get()}, [&] {
                        return p.bindGroup(p.tileCopyLayout,
                                           {bindView(0, slot.edgeAaSource.CreateView()),
                                            bindSampler(1, p.nearestClamp)});
                      }));
    pass.Draw(3);
    pass.End();
  }

  if (outlines) {
    // Selected surfaces write their group into a mask, depth-tested against the frame (4x MSAA
    // depth cannot test a single-sample mask, so it outlines them as x-ray); outline.frag then
    // composites onto the frame.
    const bool xray = selection.xray || p.samples == 4;
    if (!slot.outlineMask || slot.outlineMask.GetWidth() != p.width ||
        slot.outlineMask.GetHeight() != p.height)
      slot.outlineMask =
          makeTexture(p.device, p.width, p.height, 1, kOutlineMaskFormat,
                      wgpu::TextureUsage::RenderAttachment | wgpu::TextureUsage::TextureBinding);
    OutlineStyle style;
    style.settings[0] = std::min<uint32_t>(selection.width, 15);
    style.settings[1] = selection.fillMode;
    for (auto &color : style.outline)
      color = {1, .6f, 0, 1};
    for (const auto &entry : selection.styles)
      if (entry.group < 256) {
        style.outline[entry.group] = entry.outline;
        style.fill[entry.group] = entry.fill;
      }
    p.ensureBuffer(slot.outlineStyle, sizeof(style), BU::Uniform | BU::CopyDst, "outline style");
    p.queue.WriteBuffer(slot.outlineStyle, 0, &style, sizeof(style));
    struct OutlineDraw {
      Draw draw;
      uint32_t group;
      bool opacity;
    };
    std::vector<OutlineDraw> selected;
    const Draw whole{0, p.indexCount, 0, uint32_t(instances.size())};
    for (auto draw : request.draws.empty() ? std::span(&whole, 1) : request.draws)
      for (uint32_t j = 0; draw.indexCount && j < draw.instanceCount; ++j) {
        const auto index = draw.firstInstance + j;
        const uint32_t group = index < selection.groups.size() ? selection.groups[index] : 0;
        const auto &material = instances.material(index);
        if (!group || group > 255 || material.opacity <= 0 || material.tint[3] <= 0)
          continue;
        auto resolved = draw;
        resolved.firstInstance = index;
        resolved.instanceCount = 1;
        if (draw.cullBackFaces && transformDeterminant(instances.transform(index)) < 0)
          resolved.frontFaceClockwise = !resolved.frontFaceClockwise;
        selected.push_back(
            {resolved, group, material.opacityThreshold > 0 || material.opacityTexture >= 0});
      }
    slot.outlinePush.reset();
    for (const auto &item : selected) {
      CameraPush record{request.viewProjection};
      record.rasterControl = item.group;
      slot.outlinePush.add(&record, sizeof(record));
    }
    slot.outlinePush.flush(p.device, p.queue, p.pushLayout);
    {
      wgpu::RenderPassColorAttachment mask{};
      mask.view = slot.outlineMask.CreateView();
      mask.loadOp = wgpu::LoadOp::Clear;
      mask.storeOp = wgpu::StoreOp::Store;
      mask.clearValue = {0, 0, 0, 0};
      wgpu::RenderPassDepthStencilAttachment depth{};
      depth.view = slot.depth.CreateView();
      depth.depthLoadOp = wgpu::LoadOp::Load;
      depth.depthStoreOp = wgpu::StoreOp::Store;
      // Browsers reject the NaN default even when the depth loads.
      depth.depthClearValue = 0;
      wgpu::RenderPassDescriptor descriptor{};
      descriptor.colorAttachmentCount = 1;
      descriptor.colorAttachments = &mask;
      if (!xray)
        descriptor.depthStencilAttachment = &depth;
      auto pass = encoder.BeginRenderPass(&descriptor);
      if (p.indexCount && !selected.empty()) {
        p.setVertexInput(pass, slot.instances);
        pass.SetBindGroup(0, p.emptyGroup);
        pass.SetBindGroup(1, p.textureGroup);
        uint32_t current = UINT32_MAX;
        for (uint32_t ordinal = 0; ordinal < selected.size(); ++ordinal) {
          const auto &item = selected[ordinal];
          const RasterKey key{xray ? RasterKind::OutlineMaskXray : RasterKind::OutlineMask,
                              item.opacity,
                              false,
                              false,
                              false,
                              item.draw.cullBackFaces,
                              item.draw.frontFaceClockwise};
          if (key.pack() != current) {
            pass.SetPipeline(p.raster(key));
            current = key.pack();
          }
          const uint32_t offset = ordinal * kPushStride;
          pass.SetBindGroup(2, slot.outlinePush.group, 1, &offset);
          pass.DrawIndexed(item.draw.indexCount, 1, item.draw.firstIndex, 0,
                           item.draw.firstInstance);
        }
      }
      pass.End();
    }
    wgpu::RenderPassColorAttachment color{};
    color.view = slot.color.CreateView();
    color.loadOp = wgpu::LoadOp::Load;
    color.storeOp = wgpu::StoreOp::Store;
    wgpu::RenderPassDescriptor descriptor{};
    descriptor.colorAttachmentCount = 1;
    descriptor.colorAttachments = &color;
    auto pass = encoder.BeginRenderPass(&descriptor);
    pass.SetPipeline(p.outlinePipeline());
    pass.SetBindGroup(
        0, cached(slot.outlineGroup, {slot.outlineMask.Get(), slot.outlineStyle.Get()}, [&] {
          return p.bindGroup(p.outlineLayout,
                             {bindView(0, slot.outlineMask.CreateView()),
                              bindBuffer(1, slot.outlineStyle), bindSampler(2, p.nearestClamp)});
        }));
    pass.Draw(3);
    pass.End();
  }

  if (visibleDepthSource)
    p.recordVisibleDepth(slot, encoder, *visibleDepthSource, forwardCameraInverse, clusters);

#ifdef __EMSCRIPTEN__
  if (!depthOnly)
    p.presentToCanvas(encoder, slot.color);
#endif
  mark("post");
  // Readback and retained capture through one packed resolve dispatch.
  if (capture || captureDepth || request.gpuCapture) {
    const auto storage = BU::Storage | BU::CopySrc;
    auto &hostColor =
        p.ensureBuffer(slot.hostColor, capture ? colorBytes : 16, storage, "host color");
    auto &deviceColor = p.ensureBuffer(slot.deviceColor, request.gpuCapture ? colorBytes : 16,
                                       storage, "device color");
    auto &hostDepth =
        p.ensureBuffer(slot.hostDepth, captureDepth ? pixels * 4 : 16, storage, "host depth");
    const uint32_t parameters[8]{p.width, p.height, p.outputWidth, p.outputHeight,
                                 (capture ? 1u : 0u) | (request.gpuCapture ? 2u : 0u) |
                                     (captureDepth ? 4u : 0u)};
    p.ensureBuffer(slot.resolveParameters, sizeof(parameters), BU::Uniform | BU::CopyDst,
                   "resolve parameters");
    p.queue.WriteBuffer(slot.resolveParameters, 0, parameters, sizeof(parameters));
    const bool multisample = p.samples == 4;
    auto pass = encoder.BeginComputePass();
    pass.SetPipeline(multisample ? p.resolveMultisamplePipeline : p.resolvePipeline);
    const auto &color = depthOnly ? p.dummyBucket : slot.color;
    const auto &depth = multisample ? slot.multisampleDepth : slot.depth;
    pass.SetBindGroup(0, cached(slot.resolveGroup,
                                {color.Get(), depth.Get(), hostColor.Get(), deviceColor.Get(),
                                 hostDepth.Get(), slot.resolveParameters.Get()},
                                [&] {
                                  return p.bindGroup(
                                      multisample ? p.resolveMultisampleLayout : p.resolveLayout,
                                      {bindView(0, color.CreateView()),
                                       bindView(1, depth.CreateView()),
                                       bindSampler(2, p.nearestClamp), bindBuffer(3, hostColor),
                                       bindBuffer(4, deviceColor), bindBuffer(5, hostDepth),
                                       bindBuffer(6, slot.resolveParameters)});
                                }));
    pass.DispatchWorkgroups((p.outputWidth + 7) / 8, (p.outputHeight + 7) / 8, 1);
    pass.End();
    const auto read = BU::MapRead | BU::CopyDst;
    if (capture) {
      p.ensureBuffer(slot.readColor, colorBytes, read, "color readback");
      encoder.CopyBufferToBuffer(hostColor, 0, slot.readColor, 0, colorBytes);
    }
    if (captureDepth) {
      p.ensureBuffer(slot.readDepth, pixels * 4, read, "depth readback");
      encoder.CopyBufferToBuffer(hostDepth, 0, slot.readDepth, 0, pixels * 4);
    }
    if (request.gpuCapture) {
      // Each retained capture owns its buffer beyond slot reuse; a slot's
      // unconsumed capture, or one a consumer released, is reused.
      if (!slot.retained || slot.retained.GetSize() != colorBytes)
        slot.retained = p.retainedPool->take(colorBytes);
      if (!slot.retained)
        slot.retained = makeBuffer(p.device, colorBytes, read, "retained color");
      encoder.CopyBufferToBuffer(deviceColor, 0, slot.retained, 0, colorBytes);
    }
  }
  if (slot.timed) {
    wgpu::PassTimestampWrites writes{};
    writes.querySet = slot.queries;
    writes.beginningOfPassWriteIndex = 2;
    writes.endOfPassWriteIndex = 3;
    wgpu::ComputePassDescriptor end{};
    end.timestampWrites = &writes;
    encoder.BeginComputePass(&end).End();
    const uint32_t used = uint32_t(4 + 2 * slot.markNames.size());
    encoder.ResolveQuerySet(slot.queries, 0, used, slot.queryResolve, 0);
    encoder.CopyBufferToBuffer(slot.queryResolve, 0, slot.queryRead, 0, uint64_t(used) * 8);
  }
  auto commands = encoder.Finish();
  p.queue.Submit(1, &commands);
  p.errors->rethrow();

  // The visible depth maps first: a wait for this frame's readback then also delivers it, and the
  // next frame fits to this one's depth (the frame takes serial p.serial + 1 below).
  if (visibleDepthSource) p.mapVisibleDepth(slot, p.serial + 1);

  // Host readbacks map now; timestamps map when the frame is read (waitView),
  // and a retained capture when a consumer first waits for it (WebGpuColorStorage).
  if (capture) {
    p.mapReadback(slot, slot.readColor);
    slot.mapped.push_back(slot.readColor);
  }
  if (captureDepth) {
    p.mapReadback(slot, slot.readDepth);
    slot.mapped.push_back(slot.readDepth);
  }
  slot.inflight = true;
  p.fence();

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
  if (giActive) {
    p.gi->submitted();
    p.gi->lights().submitted(p.lightRevision, lighting);
    p.giInstanceVersion = instances.version();
    p.giInstanceCount = instances.size();
    p.giInstancesKnown = instances.tracked();
  }
  slot.serial = ++p.serial;
  slot.capture = capture;
  slot.captureDepth = captureDepth;
  slot.depthReadbackNormalized = false;
  slot.captureGpu = request.gpuCapture;
  return {slot.serial, slotIndex, false, giActive && p.gi->schedule().converging()};
}

ColorBuffer WebGpuBackend::retainColor(Frame frame) {
  waitView(frame); // validates the token and waits for completion
  auto &p = *impl;
  auto &slot = p.slots[frame.slot];
  if (!slot.captureGpu || !slot.retained)
    throw std::invalid_argument("Frame has no unconsumed GPU capture");
  // The frame completed; its capture maps now.
  bool ready = false;
  waitFuture(p.instance, slot.retained.MapAsync(wgpu::MapMode::Read, 0, WGPU_WHOLE_MAP_SIZE,
                                                wgpu::CallbackMode::WaitAnyOnly,
                                                [&](wgpu::MapAsyncStatus status, wgpu::StringView) {
                                                  ready = status == wgpu::MapAsyncStatus::Success;
                                                }));
  if (!ready)
    throw std::runtime_error("WebGPU retained color is not mapped");
  auto storage = std::make_shared<WebGpuColorStorage>();
  storage->errors = p.errors;
  storage->pool = p.retainedPool;
  storage->device = p.device;
  storage->byteSize = size_t(p.outputWidth) * p.outputHeight * 4;
  storage->mapped = slot.retained.GetConstMappedRange(0, storage->byteSize);
  if (!storage->mapped)
    throw std::runtime_error("WebGPU retained color is not readable");
  storage->pixels = std::move(slot.retained);
  slot.retained = nullptr;
  slot.captureGpu = false;
  return ColorBuffer(storage);
}

ColorBuffer WebGpuBackend::retainColorDeferred(Frame frame) {
  auto &p = *impl;
  if (frame.slot >= kFrameCount || !frame.serial || p.slots[frame.slot].serial != frame.serial)
    throw std::invalid_argument("Expired frame token");
  auto &slot = p.slots[frame.slot];
  if (!slot.captureGpu || !slot.retained)
    throw std::invalid_argument("Frame has no unconsumed GPU capture");
  auto storage = std::make_shared<WebGpuColorStorage>();
  storage->errors = p.errors;
  storage->pool = p.retainedPool;
  storage->instance = p.instance;
  storage->device = p.device;
  storage->byteSize = size_t(p.outputWidth) * p.outputHeight * 4;
  storage->ready = std::make_shared<bool>(false);
  storage->complete = false;
  storage->pixels = std::move(slot.retained);
  slot.retained = nullptr;
  slot.captureGpu = false;
  return ColorBuffer(storage);
}

FrameView WebGpuBackend::waitView(Frame frame) {
  auto &p = *impl;
  if (frame.slot >= kFrameCount || !frame.serial || p.slots[frame.slot].serial != frame.serial)
    throw std::invalid_argument("Expired frame token");
  auto &slot = p.slots[frame.slot];
  p.waitSlot(slot, true);
  const size_t pixels = size_t(p.outputWidth) * p.outputHeight;
  if (slot.captureDepth && !slot.depthReadbackNormalized) {
    // Reverse-Z internally; the contract reports forward depth.
    const auto *raw = static_cast<const float *>(slot.readDepth.GetConstMappedRange(0, pixels * 4));
    slot.depthValues.resize(pixels);
    for (size_t i = 0; i < pixels; ++i)
      slot.depthValues[i] = 1.f - raw[i];
    slot.depthReadbackNormalized = true;
  }
  FrameView result{};
  result.gpuMilliseconds = slot.gpuMilliseconds;
  if (slot.capture)
    result.rgba = {static_cast<const uint8_t *>(slot.readColor.GetConstMappedRange(0, pixels * 4)),
                   pixels * 4};
  if (slot.captureDepth)
    result.depth = {slot.depthValues.data(), pixels};
  return result;
}

std::unique_ptr<RenderBackend> createWebGpuBackend(const RendererOptions &options) {
  return std::make_unique<WebGpuBackend>(options);
}
} // namespace ovr
