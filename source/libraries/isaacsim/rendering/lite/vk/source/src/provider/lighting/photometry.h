// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/photometry.h>
#include <map>
#include <string>
#include <tuple>
#include <utility>
namespace ovr::lighting {
// One load per unique asset/angular mapping in this collection. LightDefinition
// retains the immutable result across subsequent transform-only refreshes.
class PhotometryLoader {
public:
    // normalize (UsdLux ies:normalize) divides by the profile's solid-angle
    // mean, so the profile shapes the light without changing its total power.
    PhotometricLookupPtr load(const std::string& resolvedPath, float angleScale,
                              bool normalize = false);
private:
    std::map<std::tuple<std::string,float,bool>,PhotometricLookupPtr> profiles_;
};
}
