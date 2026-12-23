// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>
namespace ovr::source { class SceneReadContext; }
namespace ovr::provider::collection {
bool collect_schema(const ovr::source::SceneReadContext&, const char*,
                    std::vector<std::pair<std::string, std::string>>&,
                    std::unordered_set<std::string>&);
}
