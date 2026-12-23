// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "frag_hdr.h"
#include "frag_msaa_hdr.h"
#include "frag_probes_hdr.h"
#include "frag_probes_radiance_hdr.h"
#include "frag_ray_hdr.h"
#include "frag_ray_msaa_hdr.h"
#include "frag_resolve_direct_hdr.h"
#include "frag_resolve_direct_raster_hdr.h"
#include "frag_resolve_direct_raster_reflection_hdr.h"
#include "frag_resolve_direct_read_hdr.h"
#include "frag_resolve_direct_read_reflection_hdr.h"
#include "frag_resolve_direct_reflection_hdr.h"
#include "frag_resolve_hdr.h"
#include "frag_resolve_probes_hdr.h"
#include "frag_resolve_probes_sky_hdr.h"
#include "frag_resolve_probes_sky_reflection_hdr.h"
#include "frag_resolve_probes_radiance_hdr.h"
#include "frag_resolve_probes_radiance_reflection_hdr.h"
#include "frag_resolve_probes_reflection_hdr.h"
#include "frag_resolve_queued_hdr.h"
#include "frag_resolve_queued_prepared_direct_hdr.h"
#include "frag_resolve_queued_prepared_direct_raster_hdr.h"
#include "frag_resolve_queued_prepared_direct_raster_reflection_hdr.h"
#include "frag_resolve_queued_prepared_direct_read_hdr.h"
#include "frag_resolve_queued_prepared_direct_read_reflection_hdr.h"
#include "frag_resolve_queued_prepared_direct_reflection_hdr.h"
#include "frag_resolve_queued_prepared_hdr.h"
#include "frag_resolve_queued_prepared_reflection_hdr.h"
#include "frag_resolve_queued_reflection_hdr.h"
#include "frag_resolve_ray_hdr.h"
#include "frag_resolve_ray_reflection_hdr.h"
#include "frag_resolve_reflection_hdr.h"
#include "frag_resolve_visibility_hdr.h"
#include "frag_resolve_visibility_ray_hdr.h"
#include "frag_resolve_visibility_ray_reflection_hdr.h"
#include "frag_resolve_visibility_reflection_hdr.h"
#include <span>
#include <stdexcept>

namespace ovr::detail {
// Original shader headers are included by the renderer before this table.
inline std::span<const uint32_t> hdrColorShader(const uint32_t *source,
                                                bool reflection = false) {
  if (reflection) {
#define OVR_REFLECTION_VARIANT(name)                                           \
  if (source == name##_spv)                                                    \
  return name##_reflection_hdr_spv
    OVR_REFLECTION_VARIANT(frag_resolve);
    OVR_REFLECTION_VARIANT(frag_resolve_ray);
    OVR_REFLECTION_VARIANT(frag_resolve_visibility);
    OVR_REFLECTION_VARIANT(frag_resolve_visibility_ray);
    OVR_REFLECTION_VARIANT(frag_resolve_queued);
    OVR_REFLECTION_VARIANT(frag_resolve_queued_prepared);
    OVR_REFLECTION_VARIANT(frag_resolve_direct);
    OVR_REFLECTION_VARIANT(frag_resolve_queued_prepared_direct);
    OVR_REFLECTION_VARIANT(frag_resolve_direct_raster);
    OVR_REFLECTION_VARIANT(frag_resolve_queued_prepared_direct_raster);
    OVR_REFLECTION_VARIANT(frag_resolve_direct_read);
    OVR_REFLECTION_VARIANT(frag_resolve_queued_prepared_direct_read);
    OVR_REFLECTION_VARIANT(frag_resolve_probes);
    OVR_REFLECTION_VARIANT(frag_resolve_probes_sky);
    OVR_REFLECTION_VARIANT(frag_resolve_probes_radiance);
#undef OVR_REFLECTION_VARIANT
    throw std::logic_error("Surface shader has no reflection capture variant");
  }
#define OVR_HDR_VARIANT(name)                                                  \
  if (source == name##_spv)                                                    \
  return name##_hdr_spv
  OVR_HDR_VARIANT(frag);
  OVR_HDR_VARIANT(frag_msaa);
  OVR_HDR_VARIANT(frag_ray);
  OVR_HDR_VARIANT(frag_ray_msaa);
  OVR_HDR_VARIANT(frag_resolve);
  OVR_HDR_VARIANT(frag_resolve_ray);
  OVR_HDR_VARIANT(frag_resolve_visibility);
  OVR_HDR_VARIANT(frag_resolve_visibility_ray);
  OVR_HDR_VARIANT(frag_resolve_queued);
  OVR_HDR_VARIANT(frag_resolve_queued_prepared);
  OVR_HDR_VARIANT(frag_resolve_direct);
  OVR_HDR_VARIANT(frag_resolve_queued_prepared_direct);
  OVR_HDR_VARIANT(frag_resolve_direct_raster);
  OVR_HDR_VARIANT(frag_resolve_queued_prepared_direct_raster);
  OVR_HDR_VARIANT(frag_resolve_direct_read);
  OVR_HDR_VARIANT(frag_resolve_queued_prepared_direct_read);
  OVR_HDR_VARIANT(frag_probes);
  OVR_HDR_VARIANT(frag_resolve_probes);
  OVR_HDR_VARIANT(frag_resolve_probes_sky);
  OVR_HDR_VARIANT(frag_probes_radiance);
  OVR_HDR_VARIANT(frag_resolve_probes_radiance);
#undef OVR_HDR_VARIANT
  throw std::logic_error("Final color shader has no linear HDR variant");
}
} // namespace ovr::detail
