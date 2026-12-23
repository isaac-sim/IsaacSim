// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "product_acquisition.h"
#include "stage_api.h"
#include <cstring>
#include <unordered_set>

namespace ovr::source {
std::optional<AcquiredSceneBatch> acquireProductInputs(
        ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
        const std::vector<std::string>& products) {
    auto result = acquireSceneBatch(stage, ordinal, products,
        {"usd-prim-type", "camera", "resolution", "dataWindowNDC", "orderedVars"});
    if (!result) return std::nullopt;
    std::unordered_set<std::string> cameras, vars;
    auto* dictionary = ovstage_get_path_dictionary(stage);
    for (const auto& product : products) {
        const auto prim = result->values.find(product);
        if (prim == result->values.end()) continue;
        for (const char* attribute : {"camera", "orderedVars"}) {
            const auto column = prim->second.find(attribute);
            if (column == prim->second.end() || column->second.deleted) continue;
            const auto& bytes = column->second.bytes;
            if (bytes.size() % sizeof(uint64_t)) {
                set_be_err("Malformed product relationship: " + product + "." + attribute);
                return std::nullopt;
            }
            const bool camera = std::strcmp(attribute, "camera") == 0;
            const size_t count = camera ? std::min(bytes.size(), sizeof(uint64_t)) : bytes.size();
            for (size_t offset = 0; offset < count; offset += sizeof(uint64_t)) {
                uint64_t id = 0;
                std::memcpy(&id, bytes.data() + offset, sizeof(id));
                std::string path;
                if (!dict_path_string(dictionary, ovx_primpath_t{id}, &path)) {
                    set_be_err("Unresolved product relationship: " + product + "." + attribute);
                    return std::nullopt;
                }
                (camera ? cameras : vars).insert(std::move(path));
            }
        }
    }
    auto dependencies = acquireSceneBatches(stage, ordinal, {
        {{cameras.begin(), cameras.end()}, {"usd-prim-type", "focalLength", "horizontalAperture",
            "projection", "exposure", "exposure:iso", "exposure:fStop", "exposure:time",
            "exposure:responsivity", "omni:sensor:frameRate", "omni:sensor:tickRate",
            "omni:sensor:frameLimit", "omni:sensor:startTime", "omni:sensor:captureDuration",
            "omni:sensor:Core:partialOutputs"}},
        {{vars.begin(), vars.end()}, {"sourceName", "sourceType"}},
        {{"/"}, {"usd-metadata:metersPerUnit"}}
    });
    if (!dependencies) return std::nullopt;
    result->merge(std::move(*dependencies));
    return result;
}
}
