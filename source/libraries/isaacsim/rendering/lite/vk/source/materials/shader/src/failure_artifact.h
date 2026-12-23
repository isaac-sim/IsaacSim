// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>

namespace ovr::shader::detail {
// Diagnostics only: failure capture cannot turn a rejected shader into success
// or replace its compiler error with an I/O error. Each invocation owns a new
// directory so parallel class compilation never overwrites another failure.
inline std::string failureArtifact(std::string_view original,
                                  const char* preprocessed,
                                  std::string_view sourceName,
                                  const char* extension,
                                  std::string_view diagnostic) {
  const char* setting = std::getenv("OVR_SHADER_FAILURE_DIR");
  if (!setting || !*setting) return {};
  try {
    namespace fs = std::filesystem;
    const fs::path root(setting);
    if (!root.is_absolute())
      return "\nShader capture skipped: OVR_SHADER_FAILURE_DIR must be absolute";
    fs::create_directories(root);
    static std::atomic<unsigned long long> sequence{};
    fs::path directory;
    bool created = false;
    for (int attempt = 0; attempt != 16 && !created; ++attempt) {
      directory = root / ("failure-" + std::to_string(
          std::chrono::steady_clock::now().time_since_epoch().count()) + "-" +
          std::to_string(sequence.fetch_add(1, std::memory_order_relaxed)));
      created = fs::create_directory(directory);
    }
    if (!created) return "\nShader capture failed: cannot create unique directory";
    const auto write = [&](const fs::path& path, std::string_view text) {
      std::ofstream file(path, std::ios::binary);
      file.exceptions(std::ios::badbit | std::ios::failbit);
      file.write(text.data(), static_cast<std::streamsize>(text.size()));
      file.close();
    };
    write(directory / "original.glsl", original);
    write(directory / "diagnostic.txt", std::string(sourceName) + "\n" +
          std::string(diagnostic));
    if (preprocessed && *preprocessed)
      write(directory / (std::string("preprocessed.") + extension), preprocessed);
    return "\nShader failure captured: " + directory.string();
  } catch (const std::exception& error) {
    return std::string("\nShader capture failed: ") + error.what();
  }
}
} // namespace ovr::shader::detail
