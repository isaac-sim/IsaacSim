// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "scene_acquisition.h"
namespace ovr::source {
// Product configuration only: world/ancestor transform preparation remains a
// separate dependency. The returned coverage belongs to this sealed ordinal.
std::optional<AcquiredSceneBatch> acquireProductInputs(
    ovstage_instance_t*, ovstage_ordinal_t, const std::vector<std::string>& products);
}
