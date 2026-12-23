// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "support.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/heap.h>

// mimalloc's process statistics, when the image links it (-sMALLOC=mimalloc).
extern "C" __attribute__((weak)) void mi_process_info(size_t *elapsedMsecs, size_t *userMsecs,
                                                      size_t *systemMsecs, size_t *currentRss,
                                                      size_t *peakRss, size_t *currentCommit,
                                                      size_t *peakCommit, size_t *pageFaults);
#endif

namespace ovr::provider::adapter {
thread_local std::string error;
std::mutex sceneMutex;
void profileResidentMemory(const char *phase) noexcept try {
#ifdef __linux__
  std::ifstream status("/proc/self/status");
  if (!status) {
    std::fprintf(stderr, "OVR process-memory phase=%s unavailable\n", phase);
    return;
  }
  size_t rss = 0, peak = 0;
  for (std::string line; std::getline(status, line);) {
    std::istringstream fields(line);
    std::string name, unit;
    size_t value;
    if (fields >> name >> value >> unit && unit == "kB") {
      if (name == "VmRSS:")
        rss = value * 1024;
      if (name == "VmHWM:")
        peak = value * 1024;
    }
  }
  std::fprintf(stderr,
               "OVR process-memory phase=%s rss-bytes=%zu peak-rss-bytes=%zu\n",
               phase, rss, peak);
#elif defined(__EMSCRIPTEN__)
  // The module's linear memory only grows: its size is the peak memory the process reached. With
  // mimalloc, the memory committed now and at the peak.
  size_t unused = 0, commit = 0, peak = 0;
  if (mi_process_info != nullptr)
    mi_process_info(&unused, &unused, &unused, &unused, &unused, &commit, &peak, &unused);
  std::fprintf(
      stderr,
      "OVR process-memory phase=%s heap-bytes=%zu committed-bytes=%zu peak-committed-bytes=%zu\n",
      phase, size_t(emscripten_get_heap_size()), commit, peak);
#else
  (void)phase;
#endif
} catch (const std::exception &) {
  std::fprintf(stderr, "OVR process-memory phase=%s unavailable\n", phase);
}

bool sameTextureBytes(std::span<const uint8_t> a,
                      std::span<const uint8_t> b) noexcept {
  // Published texture storage is immutable while retained by the renderer.
  // Rebuilt material scenes commonly refer to the same ProgramImage owners;
  // comparing those buffers again can scan the entire resident texture set.
  return a.size() == b.size() &&
         (a.empty() || a.data() == b.data() ||
          std::memcmp(a.data(), b.data(), a.size()) == 0);
}

bool sameTexture(const ovr::Texture &a, std::string_view aIdentity, const ovr::Texture &b,
                 std::string_view bIdentity) noexcept {
  if (a.width != b.width || a.height != b.height || a.srgb != b.srgb || a.format != b.format ||
      a.exactTexels != b.exactTexels || a.udimTile != b.udimTile)
    return false;
  if (!aIdentity.empty() || !bIdentity.empty()) return aIdentity == bIdentity;
  return sameTextureBytes(a.rgba, b.rgba) && sameTextureBytes(a.mips, b.mips);
}

std::vector<uint32_t> textureReuseSources(std::span<const ovr::Texture> current,
                                          std::span<const std::string> currentIdentities,
                                          std::span<const ovr::Texture> resident,
                                          std::span<const std::string> residentIdentities) {
  if (resident.empty()) return {};
  const auto identity = [](std::span<const std::string> identities, size_t i) {
    return i < identities.size() ? std::string_view(identities[i]) : std::string_view();
  };
  // Identified images match by identity. Retained ProgramImage owners keep
  // pixel addresses stable across scene rebuilds: find other moved images by
  // that address, checking the complete view before handing an old GPU image
  // to a new descriptor slot. Comparing the same slot also catches equivalent
  // images copied into a different owner.
  std::unordered_multimap<std::string_view, uint32_t> byIdentity;
  std::unordered_multimap<const uint8_t*, uint32_t> byPixels;
  byPixels.reserve(resident.size());
  for (size_t i=0; i<resident.size(); ++i)
    if (!identity(residentIdentities, i).empty())
      byIdentity.emplace(identity(residentIdentities, i), uint32_t(i));
    else if (!resident[i].rgba.empty())
      byPixels.emplace(resident[i].rgba.data(), uint32_t(i));
  std::vector<uint32_t> sources(current.size(), UINT32_MAX);
  for (size_t i=0; i<current.size(); ++i) {
    const auto id = identity(currentIdentities, i);
    if (i < resident.size() &&
        sameTexture(current[i], id, resident[i], identity(residentIdentities, i))) {
      sources[i]=uint32_t(i);
      continue;
    }
    if (id.empty() && current[i].rgba.empty()) continue;
    const auto [begin, end] = id.empty() ? byPixels.equal_range(current[i].rgba.data())
                                         : std::pair{byPixels.end(), byPixels.end()};
    for (auto candidate=begin; candidate!=end; ++candidate)
      if (sameTexture(current[i], {}, resident[candidate->second], {})) {
        sources[i] = candidate->second;
        break;
      }
    const auto [first, last] =
        id.empty() ? std::pair{byIdentity.end(), byIdentity.end()} : byIdentity.equal_range(id);
    for (auto candidate = first; candidate != last; ++candidate)
      if (sameTexture(current[i], id, resident[candidate->second], id)) {
        sources[i]=candidate->second;
        break;
      }
  }
  return sources;
}

bool streamsTextureImages() {
  return releasesTexturePixels() && ovr::defaultBackend() == ovr::BackendKind::WebGPU;
}

bool releasesTexturePixels() {
#ifdef OVR_BUILD_MDL
  return ovr::defaultBackend() != ovr::BackendKind::Vulkan;
#else
  return true;
#endif
}

void uploadChangedTextures(ovr::Renderer &renderer,
                           std::span<const ovr::Texture> textures,
                           std::span<const uint32_t> previousIndices,
                           ovr::detail::TextureCoverageChange coverage) {
  if (!previousIndices.empty())
    if (auto *reuse=renderer.backendInterface<ovr::detail::TextureReuseBackend>()) {
      reuse->uploadTexturesWithReuse(textures,previousIndices,coverage);
      return;
    }
  renderer.uploadTextures(textures);
}

ovgl_result_t fail(const std::string &message) {
  error = message;
  return {1};
}

Vec sub(Vec a, Vec b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

double dot(Vec a, Vec b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

Vec cross(Vec a, Vec b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}

Vec normalize(Vec v) {
  double length = std::sqrt(dot(v, v));
  if (!std::isfinite(length) || length < 1e-12)
    throw std::invalid_argument("Invalid camera basis");
  for (auto &value : v)
    value /= length;
  return v;
}

Matrix multiply(const Matrix &a, const Matrix &b) {
  Matrix result{};
  for (int c = 0; c < 4; ++c)
    for (int r = 0; r < 4; ++r)
      for (int k = 0; k < 4; ++k)
        result[c * 4 + r] += a[k * 4 + r] * b[c * 4 + k];
  return result;
}

Matrix cameraMatrix(const ovgl_camera_t &camera,
                    const ovgl_projection_t &projection) {
  Vec eye{camera.eye[0], camera.eye[1], camera.eye[2]};
  Vec target{camera.target[0], camera.target[1], camera.target[2]};
  Vec up{camera.up[0], camera.up[1], camera.up[2]};
  Vec f = normalize(sub(target, eye)), s = normalize(cross(f, up)),
      u = cross(s, f);
  Matrix view{float(s[0]),         float(u[0]),         float(-f[0]),       0,
              float(s[1]),         float(u[1]),         float(-f[1]),       0,
              float(s[2]),         float(u[2]),         float(-f[2]),       0,
              float(-dot(s, eye)), float(-dot(u, eye)), float(dot(f, eye)), 1};
  float near = projection.clipping_near > 0 ? projection.clipping_near : .02;
  float far = projection.clipping_far > 0 ? projection.clipping_far : 10000;
  if (!std::isfinite(near) || !std::isfinite(far) || far <= near)
    throw std::invalid_argument("Invalid clipping range");
  float aspect = float(camera.image_width) / camera.image_height;
  Matrix p{};
  if (projection.type == OVGL_PROJECTION_ORTHOGRAPHIC) {
    if (!std::isfinite(projection.vertical_scale) ||
        projection.vertical_scale <= 0)
      throw std::invalid_argument("Invalid orthographic scale");
    p[0] = 2 / (projection.vertical_scale * aspect);
    p[5] = 2 / projection.vertical_scale;
    p[10] = 1 / (near - far);
    p[12] = float(-projection.offset_x);
    p[13] = float(-projection.offset_y);
    p[14] = near / (near - far);
    p[15] = 1;
  } else {
    if (!std::isfinite(camera.fov_y_rad) || camera.fov_y_rad <= 0 ||
        camera.fov_y_rad >= 3.141592653589793)
      throw std::invalid_argument("Invalid camera field of view");
    float scale = 1 / std::tan(camera.fov_y_rad * .5);
    p[0] = scale / aspect;
    p[5] = scale;
    // Lens shift: x_ndc -= offset_x, with clip w = -z_view.
    p[8] = float(projection.offset_x);
    p[9] = float(projection.offset_y);
    p[10] = far / (near - far);
    p[11] = -1;
    p[14] = far * near / (near - far);
  }
  return multiply(p, view);
}
}
