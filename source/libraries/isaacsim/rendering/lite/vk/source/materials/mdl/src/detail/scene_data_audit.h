// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdexcept>
#include <string>
namespace mi::neuraylib { class ITransaction; class ICompiled_material; }
namespace ovr::mdl::detail {
struct UnsupportedSceneData : std::runtime_error {
  using std::runtime_error::runtime_error;
};
void auditSceneData(mi::neuraylib::ITransaction*,
                    const mi::neuraylib::ICompiled_material*, const std::string& path);
} // namespace ovr::mdl::detail
