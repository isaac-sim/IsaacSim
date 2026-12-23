// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdint>
#include <vector>

namespace ovr::source {
// Renderer-local, owning declaration of a complete application publication.
// Values are read separately using the attached stage's public OVStage API.
struct TransformWindow {
    uint64_t ordinal = 0;
    std::vector<uint64_t> paths;
};
}
