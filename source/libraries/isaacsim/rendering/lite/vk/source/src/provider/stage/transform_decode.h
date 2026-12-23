// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "scene_sync.h"
#include "provider/source/transform_input.h"

template<class Input>
void decode_direct_transform(const std::string& path, const PulledColumns& columns,
        const ovr::source::NativeInstances& instances, Input& input) {
    ovr::source::decodeTransformInput(path, map_lookup(columns), instances.is_proxy(path), input);
}
