// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/selection_outline.h>
#include <functional>
#include <map>
#include <string>
#include <vector>
struct ovgl_renderer;
namespace ovr {
struct ProviderSelection {
  bool enabled{};
  uint32_t width{2}, fillMode{1};
  std::map<std::string,uint32_t,std::less<>> groups;
  std::vector<SelectionStyle> styles;
};
}
extern "C" int ovr_set_selection(ovgl_renderer*, const ovr::ProviderSelection*);
