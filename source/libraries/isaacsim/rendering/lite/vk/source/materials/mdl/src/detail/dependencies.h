// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <filesystem>
#include <map>
#include <unordered_set>
#include <stdexcept>
namespace ovr::mdl::detail {
struct FileStamp {
  std::filesystem::file_time_type modified;
  uintmax_t size{};
  bool exists{};
  friend bool operator==(const FileStamp &, const FileStamp &) = default;
};
inline FileStamp stamp(const std::filesystem::path &path) {
  std::error_code error;
  const auto modified = std::filesystem::last_write_time(path, error);
  if (error)
    return {};
  const auto size = std::filesystem::file_size(path, error);
  if (error)
    return {};
  return {modified, size, true};
}
struct Dependency {
  std::string filename;
  FileStamp file;
};
struct Dependencies {
  std::map<std::string, Dependency> modules, images;
  uint64_t revision{};
  std::map<std::string, uint64_t> roots;
  std::unordered_set<std::string> dirtyImages;
  void refreshImage(ITransaction *transaction, const std::string &name) {
    auto found = images.find(name);
    if (found == images.end())
      return;
    auto current = stamp(found->second.filename);
    if (!current.exists)
      throw std::runtime_error("Missing MDL image: " + found->second.filename);
    if (current == found->second.file && !dirtyImages.count(name))
      return;
    Handle<IImage> image(transaction->edit<IImage>(name.c_str()));
    if (!image || image->reset_file(found->second.filename.c_str()) != 0)
      throw std::runtime_error("Cannot reload MDL image: " +
                               found->second.filename);
    found->second.file = current;
    dirtyImages.erase(name);
  }
  std::map<std::string, std::string> textures;
  void record(ITransaction *transaction, const std::string &moduleName,
              std::unordered_set<std::string> &seen) {
    if (!seen.insert(moduleName).second)
      return;
    Handle<const IModule> module(
        transaction->access<IModule>(moduleName.c_str()));
    if (!module)
      return;
    if (const char *path = module->get_filename(); path && *path) {
      const auto current = stamp(path);
      if (!current.exists)
        throw std::runtime_error("Missing MDL module: " + std::string(path));
      modules[moduleName] = {path, current};
    }
    for (mi::Size i = 0; i < module->get_resources_count(); ++i) {
      Handle<const IValue_resource> resource(module->get_resource(i));
      if (resource->get_kind() != IValue::VK_TEXTURE || !resource->get_value())
        continue;
      Handle<const ITexture> texture(
          transaction->access<ITexture>(resource->get_value()));
      if (!texture || !texture->get_image())
        continue;
      // An image evicted after an earlier scene has a dummy canvas and no
      // filename until reset_file() restores it. Rehydrate before inspection.
      if (images.contains(texture->get_image()))
        refreshImage(transaction, texture->get_image());
      Handle<const IImage> image(
          transaction->access<IImage>(texture->get_image()));
      if (image && image->get_filename(0, 0)) {
        std::string path = image->get_filename(0, 0);
        images.try_emplace(texture->get_image(), Dependency{path, stamp(path)});
        image = nullptr;
        refreshImage(transaction, texture->get_image());
      }
    }
    for (mi::Size i = 0; i < module->get_import_count(); ++i)
      record(transaction, module->get_import(i), seen);
  }
};
} // namespace ovr::mdl::detail
