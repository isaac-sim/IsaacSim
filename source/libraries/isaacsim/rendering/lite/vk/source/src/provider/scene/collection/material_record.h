// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "material_properties.h"
#include "provider/gl_core/gpu.h"
#include "provider/compat/ovgl/ovgl_usdz.h"

namespace ovr::provider::collection {

void default_material(GpuMaterialParams* material);

// Translate an already-resolved material terminal into the shared raster
// record. Returns false when no supported shader inputs or terminal were read.
bool read_material(const ovr::source::SceneReadContext& context,
                   const std::string& shader, GpuMaterialParams* out, float base_out[3],
                   ovgl::detail::UsdzArchiveCache& archive_cache);

} // namespace ovr::provider::collection
