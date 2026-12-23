// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "materials/material_session.h"
#include "materials/material_vertex_inputs.h"
#ifdef OVR_BUILD_MDL
#include "materials/material_system.h"
#include "materials/material_scene.h"
#include "materials/stage_material_reader.h"
#include "backends/vulkan/material-compiler/material_compiler.h"
#include "backends/vulkan/material-compiler/retained_programs.h"
#include <ovr/detail/material_programs.h>
#endif
#include <ovr/detail/texture_reuse.h>
#include "debug_lines.h"
#include <optional>
#include "mesh_edge_geometry.h"
#include "materials/texture_format.h"
#include "images/rgba8.h"
#include "ovgl_asset_io.h"
#include "ovgl_usdz.h"
#include "lighting/environment.h"
#include "lighting/direct_lights.h"
#include "lighting/light_transform.h"
#include "lighting/camera_exposure.h"
// Adapt the shared OVStage scene collector to the backend-neutral Renderer.
// Graphics API resources and submission belong to src/backends/<backend>/.
#include "lighting/view_light_math.h"
#include "ovgl_scene.h"
#include "geometry_sharing.h"
#include "render_output.h"
#include "render_settings.h"
#include <ovr/detail/indirect_lighting.h>
#include <ovr/detail/render_effects.h>
#include "scene/instance_state.h"
#include "scene/selection_identity.h"
#include "source/scene_reader_context.h"
#include "selection_metadata.h"
#include "selection_state.h"
#include "../core/frustum_bounds.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <future>
#include <fstream>
#include <sstream>
#include <unordered_set>
#include <thread>
#include <tuple>
#include <utility>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <mutex>
#include <map>
#include <numeric>
#include <unordered_map>
#include "renderer_interface.h"
#include <ovr/depth.h>
#include <ovr/mesh.h>
#include <ovr/geometry.h>
#include <ovr/normal_texture.h>
#include <ovr/renderer.h>
#include <ovr/detail/area_shadows.h>
#include <ovr/detail/filterable_area_shadows.h>
#include <ovr/detail/gi_visibility_reuse.h>
#include <stdexcept>
#include <string_view>
#if defined(__linux__) && defined(OVR_BUILD_MDL)
#include <pthread.h>
#include <sched.h>
#endif

namespace ovr::provider::adapter {
extern thread_local std::string error;
extern std::mutex sceneMutex; // Inherited collector owns process-global scratch.
// Diagnostic process accounting, not renderer-owned or GPU allocation totals.
void profileResidentMemory(const char *phase) noexcept;

bool sameTextureBytes(std::span<const uint8_t> a,
                      std::span<const uint8_t> b) noexcept;
// A texture with a content identity (ovgl_scene_texture_identity, or a normal pyramid's key)
// compares by it, since the renderer may have released its bytes after uploading them. Textures
// without one compare bytes. Empty identity spans mean none.
bool sameTexture(const ovr::Texture &a, std::string_view aIdentity, const ovr::Texture &b,
                 std::string_view bIdentity) noexcept;
std::vector<uint32_t> textureReuseSources(std::span<const ovr::Texture> current,
                                          std::span<const std::string> currentIdentities,
                                          std::span<const ovr::Texture> resident,
                                          std::span<const std::string> residentIdentities);
// Whether the renderer releases identified images' pixels after uploading them. Vulkan's MDL
// material path reads material images on the CPU again, so it keeps them.
bool releasesTexturePixels();
// Whether the backend receives released images streamed into a planned table (TextureReuseBackend's
// pending entries): the collection then decodes at most kStreamedImageBytes itself, and the rest a
// window at a time.
bool streamsTextureImages();
inline constexpr size_t kStreamedImageBytes = 256u * 1024u * 1024u;
void uploadChangedTextures(ovr::Renderer &renderer,
                           std::span<const ovr::Texture> textures,
                           std::span<const uint32_t> previousIndices,
                           ovr::detail::TextureCoverageChange coverage =
                               ovr::detail::TextureCoverageChange::Unknown);

ovgl_result_t fail(const std::string &message);
using Matrix = std::array<float, 16>;
using Vec = std::array<double, 3>;
Vec sub(Vec a, Vec b);
double dot(Vec a, Vec b);
Vec cross(Vec a, Vec b);
Vec normalize(Vec v);
Matrix multiply(const Matrix &a, const Matrix &b);
Matrix cameraMatrix(const ovgl_camera_t &camera,
                    const ovgl_projection_t &projection);
} // namespace

namespace ovr::provider::adapter {
inline bool directSceneEnabled() {
  const char* setting = std::getenv("OVR_DIRECT_SCENE");
  return !setting || std::strcmp(setting, "0") != 0;
}

#ifdef OVR_BUILD_MDL
using ovr::materials::compatibleMaterialGeometry;
#endif

}
