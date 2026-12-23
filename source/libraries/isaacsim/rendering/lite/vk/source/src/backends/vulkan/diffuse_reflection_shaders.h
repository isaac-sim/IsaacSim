// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "frag_resolve_gi_hdr.h"
#include "frag_resolve_gi_reflection_hdr.h"
#include "frag_resolve_probes_gi_hdr.h"
#include "frag_resolve_probes_gi_reflection_hdr.h"
#include "frag_resolve_probes_radiance_gi_hdr.h"
#include "frag_resolve_probes_radiance_gi_reflection_hdr.h"
#include "frag_resolve_gi_cells_profile_hdr.h"
#include "frag_resolve_gi_cells_profile_reflection_hdr.h"
#include "frag_resolve_probes_gi_cells_profile_hdr.h"
#include "frag_resolve_probes_gi_cells_profile_reflection_hdr.h"
#include "frag_resolve_probes_radiance_gi_cells_profile_hdr.h"
#include "frag_resolve_probes_radiance_gi_cells_profile_reflection_hdr.h"
#include "frag_resolve_gi_mask_hdr.h"
#include "frag_resolve_gi_mask_reflection_hdr.h"
#include "frag_resolve_probes_gi_mask_hdr.h"
#include "frag_resolve_probes_gi_mask_reflection_hdr.h"
#include "frag_resolve_probes_radiance_gi_mask_hdr.h"
#include "frag_resolve_probes_radiance_gi_mask_reflection_hdr.h"
#include <span>
#include <stdexcept>

namespace ovr::detail {
inline std::span<const uint32_t> diffuseReflectionShader(const uint32_t *source) {
#define OVR_GI_REFLECTION_VARIANT(name) \
  if (source == name##_hdr_spv) return name##_reflection_hdr_spv
  OVR_GI_REFLECTION_VARIANT(frag_resolve_gi);
  OVR_GI_REFLECTION_VARIANT(frag_resolve_probes_gi);
  OVR_GI_REFLECTION_VARIANT(frag_resolve_probes_radiance_gi);
  OVR_GI_REFLECTION_VARIANT(frag_resolve_gi_cells_profile);
  OVR_GI_REFLECTION_VARIANT(frag_resolve_probes_gi_cells_profile);
  OVR_GI_REFLECTION_VARIANT(frag_resolve_probes_radiance_gi_cells_profile);
  OVR_GI_REFLECTION_VARIANT(frag_resolve_gi_mask);
  OVR_GI_REFLECTION_VARIANT(frag_resolve_probes_gi_mask);
  OVR_GI_REFLECTION_VARIANT(frag_resolve_probes_radiance_gi_mask);
#undef OVR_GI_REFLECTION_VARIANT
  throw std::logic_error("Diffuse shader has no reflection capture variant");
}
} // namespace ovr::detail
