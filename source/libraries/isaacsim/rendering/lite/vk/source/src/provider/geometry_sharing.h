// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "gl_core/scene.h"
#include "gl_core/gpu.h"
#include <algorithm>
#include <cstdint>
#include <cstring>

namespace ovr::detail {
template<class T>
inline bool sameGeometryArray(const T* a, const T* b, size_t count) {
  return a == b || (a && b && std::memcmp(a, b, count * sizeof(T)) == 0);
}

// Compare only material inputs used to construct Vertex. Shader material state
// remains per instance. Deliberately conservative about equivalent UV mappings.
inline bool sameVertexMaterial(const GpuMaterialParams& a,
                               const GpuMaterialParams& b) {
  if (&a == &b) return true;
  const bool baseA = a.tex_indices[0] >= 0 || !a.use_vertex_color;
  const bool baseB = b.tex_indices[0] >= 0 || !b.use_vertex_color;
  return baseA == baseB &&
      sameGeometryArray(&a.udim_scale_u, &b.udim_scale_u, 1) &&
      sameGeometryArray(&a.udim_scale_v, &b.udim_scale_v, 1) &&
      sameGeometryArray(a.mdl_uv_transform, b.mdl_uv_transform, 4) &&
      a.v_flip == b.v_flip && (a.uv_projection > 0) == (b.uv_projection > 0);
}

// Call only with validated nonnegative dimensions and retained source streams.
// No pointer, fingerprint, material ID or prototype ID alone proves equality.
inline bool sameGeometryInputs(const SceneMesh& a, const GpuMaterialParams& am,
                               const SceneMesh& b, const GpuMaterialParams& bm) {
  return a.nvertices == b.nvertices && a.nindices == b.nindices &&
      a.geometry_boundaries_known == b.geometry_boundaries_known &&
      sameGeometryArray(a.vertex_boundary_locks, b.vertex_boundary_locks, size_t(a.nvertices)) &&
      sameVertexMaterial(am, bm) &&
      // Material-tinted vertices are white. Otherwise the explicit vertex
      // stream takes precedence over display color and the default gray.
      ((am.tex_indices[0]>=0 || !am.use_vertex_color) ||
       ((a.colors!=nullptr)==(b.colors!=nullptr) &&
        (a.colors ? sameGeometryArray(a.colors,b.colors,size_t(a.nvertices)*3) :
         (a.has_display_color==b.has_display_color &&
          (!a.has_display_color || sameGeometryArray(a.display_color,b.display_color,3)))))) &&
      sameGeometryArray(a.positions, b.positions, size_t(a.nvertices) * 3) &&
      sameGeometryArray(a.normals, b.normals, size_t(a.nvertices) * 3) &&
      sameGeometryArray(a.texcoords, b.texcoords, size_t(a.nvertices) * 2) &&
      sameGeometryArray(a.indices, b.indices, size_t(a.nindices));
}

// Sampled lookup hint, always followed by sameGeometryInputs. Bounded sampling
// avoids hashing the complete geometry merely to discover candidate matches.
inline uint64_t geometryFingerprint(const SceneMesh& mesh,
                                    const GpuMaterialParams& material) {
  uint64_t hash = 14695981039346656037ull;
  auto mix = [&](uint64_t word) { hash = (hash ^ word) * 1099511628211ull; };
  auto bytes = [&](const void* data, size_t count) {
    const auto* p = static_cast<const unsigned char*>(data);
    while (count >= sizeof(uint64_t)) {
      uint64_t word;
      std::memcpy(&word, p, sizeof(word));
      mix(word);
      p += sizeof(word);
      count -= sizeof(word);
    }
    if (count) {
      uint64_t tail = 0;
      std::memcpy(&tail, p, count);
      mix(tail);
    }
  };
  auto sample = [&](const auto* data, size_t count) {
    mix(data != nullptr);
    if (!data || !count) return;
    const size_t size = count * sizeof(*data);
    const auto* p = reinterpret_cast<const unsigned char*>(data);
    if (size <= 96) bytes(p, size);
    else {
      bytes(p, 32);
      bytes(p + (size - 32) / 2, 32);
      bytes(p + size - 32, 32);
    }
  };
  mix(uint32_t(mesh.nvertices));
  mix(uint32_t(mesh.nindices));
  mix(uint32_t(mesh.geometry_boundaries_known));
  sample(mesh.vertex_boundary_locks, size_t(mesh.nvertices));
  const bool base = material.tex_indices[0] >= 0 || !material.use_vertex_color;
  mix(base);
  if(!base) {
    mix(mesh.colors!=nullptr);
    if(mesh.colors)sample(mesh.colors,size_t(mesh.nvertices)*3);
    else {
      mix(uint32_t(mesh.has_display_color));
      if(mesh.has_display_color)bytes(mesh.display_color,sizeof(mesh.display_color));
    }
  }
  bytes(&material.udim_scale_u, sizeof(float));
  bytes(&material.udim_scale_v, sizeof(float));
  bytes(material.mdl_uv_transform, sizeof(material.mdl_uv_transform));
  mix(uint32_t(material.v_flip));
  mix(uint32_t(material.uv_projection > 0));
  sample(mesh.positions, size_t(mesh.nvertices) * 3);
  sample(mesh.normals, size_t(mesh.nvertices) * 3);
  sample(mesh.texcoords, size_t(mesh.nvertices) * 2);
  sample(mesh.indices, size_t(mesh.nindices));
  return hash;
}
} // namespace ovr::detail
