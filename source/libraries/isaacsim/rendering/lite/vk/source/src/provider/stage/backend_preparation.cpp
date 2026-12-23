// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "products.h"
#include "frame_layout.h"
#include "provider/source/product_acquisition.h"

namespace ovr::provider::stage {
ovr_backend_preparation* prepare_product_backend(be_ctx* be, ovstage_ordinal_t ordinal,
        const char* const* products, size_t count, double step_start, double step_end) noexcept {
    if (!ovr_needs_backend_preparation(be->renderer)) return nullptr;
    try {
        std::vector<std::string> paths(products, products + count);
        auto inputs = ovr::source::acquireProductInputs(be->ext, ordinal, paths);
        if (!inputs) return nullptr;
        const auto& metadata = inputs->values;
        auto* dictionary = ovstage_get_path_dictionary(be->ext);
        std::vector<DerivedProduct> derived;
        for (const auto& path : paths) {
            DerivedProduct product;
            std::string error;
            if (derive_render_product(metadata, dictionary, path, "attached stage", &product, &error))
                derived.push_back(std::move(product));
        }
        SensorRenderPlan plan;
        std::map<std::string, be_ctx::SensorHistory> history;
        std::string error;
        if (!plan_sensor_frames(be, derived, step_start, step_end, &plan, &history, &error))
            return nullptr;
        for (size_t i = 0; i < derived.size(); ++i) {
            if (plan[i].empty()) continue;
            size_t bytes = 0;
            if (checked_image_byte_size(derived[i].width, derived[i].height, 4, &bytes))
                return ovr_prepare_backend(be->renderer, derived[i].width, derived[i].height);
            break;
        }
    } catch (...) {
        // The ordinary source and render paths own validation/error reporting.
        // This optional work owns no stage state or sensor-history mutations.
    }
    return nullptr;
}
} // namespace ovr::provider::stage
