// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <exception>
#include <glslang/Include/glslang_c_interface.h>
#include <ovr/shader/compiler.h>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace ovr::shader::detail {
// Virtual paths only: this resolver never invokes a filesystem API.
inline std::string includePath(std::string_view path) {
  if (path.empty() || path.front() == '/' || path.find('\\') != path.npos ||
      path.find(':') != path.npos || path.find('\0') != path.npos)
    throw std::runtime_error("Invalid virtual shader path");
  std::vector<std::string_view> parts;
  while (!path.empty()) {
    const auto slash = path.find('/');
    auto part = path.substr(0, slash);
    if (part == "..") {
      if (parts.empty())
        throw std::runtime_error("Shader include escapes source tree");
      parts.pop_back();
    } else if (!part.empty() && part != ".")
      parts.push_back(part);
    if (slash == path.npos)
      break;
    path.remove_prefix(slash + 1);
  }
  std::string result;
  for (auto part : parts) {
    if (!result.empty())
      result += '/';
    result += part;
  }
  if (result.empty())
    throw std::runtime_error("Empty virtual shader filename");
  return result;
}
class Includes {
  std::unordered_map<std::string, std::string> sources;
  std::string root;
  std::exception_ptr failure;

public:
  Includes(std::span<const IncludeSource> input, std::string_view name)
      : root(includePath(name)) {
    sources.reserve(input.size());
    for (const auto &file : input) {
      if (file.source.find('\0') != file.source.npos)
        throw std::runtime_error("Shader include contains NUL");
      if (!sources.emplace(includePath(file.name), file.source).second)
        throw std::runtime_error("Duplicate virtual shader include");
    }
  }
  glsl_include_result_t *resolve(const char *header, const char *includer,
                                 size_t depth, bool local) noexcept {
    try {
      if (depth > 64)
        throw std::runtime_error("Shader include depth exceeds 64");
      const std::string_view request = header ? header : "";
      // Validate absolute/drive paths before joining a relative directory.
      if (request.empty() || request.front() == '/' ||
          request.find('\\') != request.npos ||
          request.find(':') != request.npos ||
          request.find('\0') != request.npos)
        throw std::runtime_error("Invalid shader include request");
      std::string path;
      if (local) {
        const std::string parent = includer && *includer ? includer : root;
        if (const auto slash = parent.rfind('/'); slash != parent.npos)
          path = parent.substr(0, slash + 1);
      }
      path += request;
      auto found = sources.find(includePath(path));
      if (found == sources.end())
        return nullptr;
      return new glsl_include_result_t{
          found->first.c_str(), found->second.c_str(), found->second.size()};
    } catch (...) {
      failure = std::current_exception();
      return nullptr;
    }
  }
  void rethrowFailure() const {
    if (failure)
      std::rethrow_exception(failure);
  }
};
} // namespace ovr::shader::detail
