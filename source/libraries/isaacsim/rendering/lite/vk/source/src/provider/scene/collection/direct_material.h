// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "material_coordinates.h"
#include "material_record.h"
#include "provider/materials/material_scene.h"

namespace ovr::provider::collection {
// Publish shared color/opacity or complete surface records when lookups need
// them. Returns no packet for an unchanged legacy lookup. Normal resources
// retain their reader coefficients for semantic mip preparation by the owner.
// No SDK, pixel evaluation or shader compiler is used during translation.
std::shared_ptr<const ovr::materials::CollectedMaterialRecord> direct_material_record(
    const ovr::source::SceneReadContext&, const std::string& shader,
    const MaterialCoordinates&, const GpuMaterialParams&);
}
