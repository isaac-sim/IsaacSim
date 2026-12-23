// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovstage/ovstage_population.h>

namespace ovr::source {
// Keep authored binding opinions available for the collector's ancestor walk.
// Rendering-domain computed bindings alone can be empty on native instances.
// Static selector storage outlives asynchronous population operations.
inline ovstage_population_desc_t renderingPopulationDesc() {
    static const ovx_string_t bindings[] = {
        {"material:binding", 16}, {"skel:skeleton", 13}, {"skel:animationSource", 20},
        {"skel:joints", 11}, {"primvars:skel:jointIndices", 26},
        {"primvars:skel:jointWeights", 26}, {"primvars:skel:geomBindTransform", 31}};
    static const ovstage_population_selector_t selector{
        ovstage_population_prim_predicate_all(),
        ovstage_population_property_predicate_has_name(bindings, sizeof(bindings) / sizeof(bindings[0])),
        nullptr, 0, nullptr, 0};
    ovstage_population_desc_t desc{};
    desc.domains = OVSTAGE_POPULATION_DOMAIN_RENDERING;
    desc.selectors = &selector;
    desc.selector_count = 1;
    return desc;
}
}
