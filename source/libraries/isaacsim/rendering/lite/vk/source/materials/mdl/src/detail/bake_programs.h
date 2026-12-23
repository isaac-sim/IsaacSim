// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <mi/mdl_sdk.h>
#include <ovr/mdl/material.h>
#include <span>
#include <unordered_map>

namespace ovr::mdl::detail {
// Transaction-local native expressions. The SDK owns texture sampling and
// resources; the renderer owns only the ordinary UV sample schedule.
struct BakePrograms {
  mi::base::Handle<const mi::neuraylib::ITarget_code> code;
  std::unordered_map<std::string, mi::Size> functions;
  bool evaluate(const std::string &key, const BakeOptions &,
                std::vector<float> &, unsigned &size) const;
};
std::string bakeValueKey(const mi::neuraylib::ICompiled_material *,
                         const std::string &path, const BakeOptions &,
                         bool normal);
struct BakeCache;
BakePrograms
prepareBakePrograms(mi::neuraylib::INeuray *, mi::neuraylib::ITransaction *,
                    std::span<const mi::neuraylib::ICompiled_material *const>,
                    const BakeOptions &, const BakeCache &);
} // namespace ovr::mdl::detail
