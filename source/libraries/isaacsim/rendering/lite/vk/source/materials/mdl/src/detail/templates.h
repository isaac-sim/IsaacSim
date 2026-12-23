// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdint>
#include <mi/mdl_sdk.h>
#include <string>
#include <unordered_map>
#include <vector>

namespace ovr::mdl::detail {
// Only database names and parameter indices cross transaction boundaries.
struct DistillationCache {
  struct Entry {
    std::string module;
    std::vector<size_t> arguments;
    uint64_t used{};
  };
  std::unordered_map<std::string, Entry> entries;
  std::vector<std::string> retired;
  uint64_t clock{}, nextId{};
  bool deferRetirement{};
  std::string minimalModule;
  void clear() {
    for (auto &[key, entry] : entries)
      if (!entry.module.empty())
        retired.push_back(std::move(entry.module));
    entries.clear();
    if (!minimalModule.empty())
      retired.push_back(std::move(minimalModule));
    minimalModule.clear();
  }
};
void retireDistilledTemplates(mi::neuraylib::ITransaction *, DistillationCache &);
mi::base::Handle<const mi::neuraylib::ICompiled_material>
prepareDistilledTemplate(mi::neuraylib::INeuray *,
                         mi::neuraylib::ITransaction *,
                         const mi::neuraylib::IMaterial_instance *,
                         mi::neuraylib::IMdl_execution_context *,
                         DistillationCache &, bool minimal, bool classResult = false,
                         std::unordered_map<std::string, std::string> *parameterNames = nullptr);
} // namespace ovr::mdl::detail
