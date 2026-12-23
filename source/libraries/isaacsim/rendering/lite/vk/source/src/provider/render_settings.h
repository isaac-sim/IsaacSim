// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/render_effects.h>
#include <ovr/indirect_lighting.h>
#include <ovr/area_shadows.h>
#include <ovr/filterable_area_shadows.h>
#include <ovr/gi_visibility_reuse.h>
struct ovgl_renderer;
// Private same-library bridge. The public entry point is the extension table.
extern "C" void ovr_set_render_effects(ovgl_renderer *, const ovr::RenderEffects &);
extern "C" ovr::RenderEffects ovr_get_render_effects(const ovgl_renderer *);
extern "C" void ovr_set_transform_precision(ovgl_renderer *, bool strict);
extern "C" bool ovr_get_transform_precision(const ovgl_renderer *);
extern "C" void ovr_set_indirect_lighting(ovgl_renderer *, const ovr::IndirectLightingOptions &);
extern "C" ovr::IndirectLightingOptions ovr_get_indirect_lighting(const ovgl_renderer *);
extern "C" void ovr_set_screen_reflections(ovgl_renderer *, bool);
extern "C" bool ovr_get_screen_reflections(const ovgl_renderer *);
extern "C" void ovr_set_area_shadows(ovgl_renderer *, const ovr::AreaShadowOptions &);
extern "C" ovr::AreaShadowOptions ovr_get_area_shadows(const ovgl_renderer *);
extern "C" void ovr_set_filterable_area_shadows(ovgl_renderer *, const ovr::FilterableAreaShadowSettings &);
extern "C" ovr::FilterableAreaShadowSettings ovr_get_filterable_area_shadows(const ovgl_renderer *);
extern "C" void ovr_set_gi_visibility_reuse(ovgl_renderer *, const ovr::GiVisibilityReuseSettings &);
extern "C" ovr::GiVisibilityReuseSettings ovr_get_gi_visibility_reuse(const ovgl_renderer *);
