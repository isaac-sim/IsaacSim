// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/scene.h>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>

namespace ovr::detail {
enum class TextureCoverageChange {
  Unknown,
  // The caller keeps existing alpha images unchanged, and publishes every
  // changed opacity operand through the instances before the next frame.
  InstanceTracked,
  // All affected materials remain unconditionally opaque.
  Unchanged,
  // Only append unused images to the table. Existing material and lighting
  // operands retain their indices and contents until a later publication.
  // This preserves appearance histories while the new images become resident.
  Unreferenced
};
// Optional backend optimization for a complete replacement texture table.
// Each entry names a byte-identical image in the previous table, or UINT32_MAX
// when this image must be uploaded. The caller proves equality of image, format,
// color space and mip payload, by bytes or by a content identity. Old and new
// table indices may differ after material edits. The backend retains reused GPU
// images across in-flight descriptor generations. A reused entry may omit its
// bytes (empty rgba and mips) but keeps its extent, format and color space:
// the backend never reads it from the CPU again, so the caller may have
// released its pixels after the earlier upload.
class TextureReuseBackend {
public:
  virtual ~TextureReuseBackend() = default;
  // Reserve a bounded reusable host upload window during loading, before
  // progressive image publication begins. Backends may ignore the hint.
  virtual void reserveTextureUploadBytes(size_t) {}
  // Unknown callers retain conservative invalidation. InstanceTracked lets
  // the shadow scene derive dirty caster bounds from the next instance set;
  // Unchanged also preserves receiver coverage and visibility histories.
  virtual void uploadTexturesWithReuse(std::span<const Texture>,
                                      std::span<const uint32_t> previousIndices,
                                      TextureCoverageChange coverage =
                                          TextureCoverageChange::Unknown) = 0;
  // Streaming: whether uploadTexturesWithReuse accepts pending entries, without bytes or a reuse
  // source. Their storage is allocated by the upload and filled by writeTextures before the next
  // frame, so a caller can plan the complete table and then supply its images a few at a time.
  virtual bool acceptsPendingTextures() const { return false; }
  // Write images into entries of the current table; each keeps its entry's extent, format and color
  // space.
  virtual void writeTextures(std::span<const uint32_t>, std::span<const Texture>) {
    throw std::logic_error("Backend does not write texture table entries");
  }
};
} // namespace ovr::detail
