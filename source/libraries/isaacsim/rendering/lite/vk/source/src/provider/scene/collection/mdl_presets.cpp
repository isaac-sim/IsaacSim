// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "mdl_presets.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <sstream>
#include <unordered_map>

namespace ovr::provider::collection {
namespace {
std::string trim(std::string_view text) {
  size_t a = 0, b = text.size();
  while (a < b && std::isspace(static_cast<unsigned char>(text[a]))) ++a;
  while (b > a && std::isspace(static_cast<unsigned char>(text[b - 1]))) --b;
  return std::string(text.substr(a, b - a));
}
// Removes // and /* */ comments outside string literals.
std::string stripComments(const std::string &text) {
  std::string out;
  out.reserve(text.size());
  for (size_t i = 0; i < text.size(); ++i) {
    if (text[i] == '"') {
      const size_t end = text.find('"', i + 1);
      const size_t stop = end == std::string::npos ? text.size() : end + 1;
      out.append(text, i, stop - i);
      i = stop - 1;
    } else if (text.compare(i, 2, "//") == 0) {
      const size_t end = text.find('\n', i);
      i = (end == std::string::npos ? text.size() : end) - 1;
    } else if (text.compare(i, 2, "/*") == 0) {
      const size_t end = text.find("*/", i + 2);
      i = (end == std::string::npos ? text.size() : end + 2) - 1;
    } else
      out.push_back(text[i]);
  }
  return out;
}
// Splits at top-level commas (outside parentheses and string literals).
std::vector<std::string> splitArguments(std::string_view text) {
  std::vector<std::string> parts;
  int depth = 0;
  bool quoted = false;
  size_t start = 0;
  for (size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    if (c == '"')
      quoted = !quoted;
    else if (!quoted && c == '(')
      ++depth;
    else if (!quoted && c == ')')
      --depth;
    else if (!quoted && depth == 0 && c == ',') {
      parts.push_back(trim(text.substr(start, i - start)));
      start = i + 1;
    }
  }
  if (const auto last = trim(text.substr(start)); !last.empty()) parts.push_back(last);
  return parts;
}
std::optional<float> number(const std::string &text) {
  std::string value = text;
  if (!value.empty() && (value.back() == 'f' || value.back() == 'F')) value.pop_back();
  char *end = nullptr;
  const float result = std::strtof(value.c_str(), &end);
  if (value.empty() || end != value.c_str() + value.size()) return std::nullopt;
  return result;
}
MdlPresetArgument argument(const std::string &expression, const std::filesystem::path &directory) {
  MdlPresetArgument result;
  if (expression == "true" || expression == "false") {
    result.kind = MdlPresetArgument::Kind::Bool;
    result.values = {expression == "true" ? 1.f : 0.f};
    return result;
  }
  if (const auto value = number(expression)) {
    result.kind = MdlPresetArgument::Kind::Number;
    result.values = {*value};
    return result;
  }
  const size_t open = expression.find('(');
  if (open == std::string::npos || expression.back() != ')') return result;
  std::string constructor = trim(std::string_view(expression).substr(0, open));
  if (const size_t scope = constructor.rfind("::"); scope != std::string::npos)
    constructor = constructor.substr(scope + 2);
  const auto inner =
      splitArguments(std::string_view(expression).substr(open + 1, expression.size() - open - 2));
  if (constructor == "texture_2d") {
    result.kind = MdlPresetArgument::Kind::Texture;
    if (!inner.empty() && inner[0].size() >= 2 && inner[0].front() == '"' &&
        inner[0].back() == '"') {
      const std::string name = inner[0].substr(1, inner[0].size() - 2);
      if (!name.empty()) result.path = (directory / name).lexically_normal().generic_string();
    }
    return result;
  }
  if (constructor == "color" || constructor == "float2" || constructor == "float3" ||
      constructor == "float4") {
    for (const auto &part : inner) {
      const auto value = number(part);
      if (!value) return {};
      result.values.push_back(*value);
    }
    if (constructor == "color" && result.values.size() == 1)
      result.values.assign(3, result.values[0]);
    if (result.values.empty()) return {};
    result.kind = MdlPresetArgument::Kind::Vector;
  }
  return result;
}
thread_local std::optional<ActiveMdlPreset> g_active;
} // namespace

std::map<std::string, MdlPreset> parse_mdl_presets(const std::string &source,
                                                   const std::string &module_directory) {
  std::map<std::string, MdlPreset> presets;
  const std::string text = stripComments(source);
  const std::filesystem::path directory(module_directory);
  size_t at = 0;
  while ((at = text.find("export material", at)) != std::string::npos) {
    at += 15;
    // export material Name(*) = Callee(arguments);
    size_t i = at;
    while (i < text.size() && std::isspace(static_cast<unsigned char>(text[i]))) ++i;
    const size_t nameStart = i;
    while (i < text.size() && (std::isalnum(static_cast<unsigned char>(text[i])) || text[i] == '_'))
      ++i;
    const std::string name = text.substr(nameStart, i - nameStart);
    const size_t parameters = text.find('(', i);
    if (name.empty() || parameters == std::string::npos) continue;
    const size_t parametersEnd = text.find(')', parameters);
    if (parametersEnd == std::string::npos ||
        trim(std::string_view(text).substr(parameters + 1, parametersEnd - parameters - 1)) != "*")
      continue; // A material with its own parameter list has a body to evaluate, not a preset.
    size_t equals = parametersEnd + 1;
    while (equals < text.size() && std::isspace(static_cast<unsigned char>(text[equals]))) ++equals;
    if (equals >= text.size() || text[equals] != '=') continue;
    const size_t callOpen = text.find('(', equals);
    if (callOpen == std::string::npos) continue;
    std::string callee = trim(std::string_view(text).substr(equals + 1, callOpen - equals - 1));
    if (const size_t scope = callee.rfind("::"); scope != std::string::npos)
      callee = callee.substr(scope + 2);
    if (callee.empty() || !std::all_of(callee.begin(), callee.end(), [](char c) {
          return std::isalnum(static_cast<unsigned char>(c)) || c == '_';
        }))
      continue;
    // The call's closing parenthesis, then the declaration's semicolon.
    int depth = 0;
    bool quoted = false;
    size_t close = std::string::npos;
    for (size_t k = callOpen; k < text.size(); ++k) {
      if (text[k] == '"')
        quoted = !quoted;
      else if (!quoted && text[k] == '(')
        ++depth;
      else if (!quoted && text[k] == ')' && --depth == 0) {
        close = k;
        break;
      }
    }
    if (close == std::string::npos) continue;
    size_t semicolon = close + 1;
    while (semicolon < text.size() && std::isspace(static_cast<unsigned char>(text[semicolon])))
      ++semicolon;
    if (semicolon >= text.size() || text[semicolon] != ';') continue;
    MdlPreset preset;
    preset.callee = callee;
    for (const auto &part :
         splitArguments(std::string_view(text).substr(callOpen + 1, close - callOpen - 1))) {
      const size_t colon = part.find(':');
      // Named arguments only (name: value); "::" begins a qualified name, not a separator.
      if (colon == std::string::npos || colon + 1 >= part.size() || part[colon + 1] == ':')
        continue;
      const std::string key = trim(std::string_view(part).substr(0, colon));
      if (key.empty()) continue;
      preset.arguments[key] = argument(trim(std::string_view(part).substr(colon + 1)), directory);
    }
    presets[name] = std::move(preset);
    at = semicolon;
  }
  return presets;
}

std::shared_ptr<const std::map<std::string, MdlPreset>>
mdl_presets(const std::string &module_path) {
  static std::mutex mutex;
  static std::unordered_map<std::string, std::shared_ptr<const std::map<std::string, MdlPreset>>>
      cache;
  {
    std::lock_guard lock(mutex);
    if (const auto found = cache.find(module_path); found != cache.end()) return found->second;
  }
  auto presets = std::make_shared<std::map<std::string, MdlPreset>>();
  if (std::ifstream stream{module_path}) {
    std::stringstream text;
    text << stream.rdbuf();
    *presets = parse_mdl_presets(text.str(),
                                 std::filesystem::path(module_path).parent_path().generic_string());
  }
  std::lock_guard lock(mutex);
  return cache.emplace(module_path, std::move(presets)).first->second;
}

const ActiveMdlPreset *active_mdl_preset() { return g_active ? &*g_active : nullptr; }
MdlPresetScope::MdlPresetScope(std::string shader, const MdlPreset *preset) {
  if (g_active) {
    previous_ = *g_active;
    hadPrevious_ = true;
  }
  if (preset)
    g_active = ActiveMdlPreset{std::move(shader), preset};
  else
    g_active.reset();
}
MdlPresetScope::~MdlPresetScope() {
  if (hadPrevious_)
    g_active = previous_;
  else
    g_active.reset();
}
const MdlPresetArgument *mdl_preset_argument(const std::string &prim, const std::string &attr) {
  if (!g_active || !g_active->preset || prim != g_active->shader || attr.rfind("inputs:", 0) != 0)
    return nullptr;
  const auto found = g_active->preset->arguments.find(attr.substr(7));
  return found == g_active->preset->arguments.end() ? nullptr : &found->second;
}
} // namespace ovr::provider::collection
