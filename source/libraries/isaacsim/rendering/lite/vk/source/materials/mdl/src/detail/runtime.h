// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <iomanip>
#include <mi/mdl_sdk.h>
#include <mutex>
#include <ovr/mdl/runtime.h>
#include <sstream>
#include <stdexcept>
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace ovr::mdl {
namespace detail {
using namespace mi::neuraylib;
template <class T> using Handle = mi::base::Handle<T>;

class Library {
public:
  explicit Library(const std::filesystem::path &path) {
    if (!path.is_absolute())
      throw std::runtime_error("MDL SDK library path must be absolute");
#ifdef _WIN32
    handle_ = LoadLibraryW(path.c_str());
    if (!handle_)
      throw std::runtime_error("Cannot load MDL SDK: " + path.string());
#else
    handle_ = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!handle_)
      throw std::runtime_error("Cannot load MDL SDK: " +
                               std::string(dlerror()));
#endif
  }
  ~Library() {
#ifdef _WIN32
    FreeLibrary(handle_);
#else
    dlclose(handle_);
#endif
  }
  Library(const Library &) = delete;
  Library &operator=(const Library &) = delete;
  void *factory() const {
#ifdef _WIN32
    auto symbol =
        reinterpret_cast<void *>(GetProcAddress(handle_, "mi_factory"));
#else
    auto symbol = dlsym(handle_, "mi_factory");
#endif
    if (!symbol)
      throw std::runtime_error("MDL SDK does not export mi_factory");
    return symbol;
  }

private:
#ifdef _WIN32
  HMODULE handle_{};
#else
  void *handle_{};
#endif
};

// The library outlives every SDK interface, including on constructor failure.
struct Session {
  Library library;
  Handle<INeuray> neuray;
  bool started{};
  explicit Session(const std::filesystem::path &path) : library(path) {
    neuray = mi_factory<INeuray>(library.factory());
    if (!neuray)
      throw std::runtime_error("Cannot acquire MDL SDK: header/runtime ABI "
                               "mismatch or SDK already owned by this process");
  }
  ~Session() {
    if (started)
      neuray->shutdown();
  }
};

template <class T> Handle<T> api(INeuray *neuray) {
  Handle<T> value(neuray->get_api_component<T>());
  if (!value)
    throw std::runtime_error("Required MDL SDK API component is unavailable");
  return value;
}

struct Transaction {
  Handle<ITransaction> value;
  explicit Transaction(IDatabase *database) {
    Handle<IScope> scope(database->get_global_scope());
    value = scope->create_transaction();
    if (!value)
      throw std::runtime_error("Cannot create MDL transaction");
  }
  ~Transaction() {
    if (value && value->is_open())
      value->abort();
  }
};

inline std::vector<std::string> messages(IMdl_execution_context *context) {
  std::vector<std::string> result;
  for (mi::Size i = 0; i < context->get_messages_count(); ++i) {
    Handle<const IMessage> message(context->get_message(i));
    result.emplace_back(message->get_string());
  }
  return result;
}
inline void fail(const std::string &message, IMdl_execution_context *context) {
  std::string error = message;
  for (const auto &text : messages(context))
    error += "\n" + text;
  throw std::runtime_error(error);
}
inline std::string hash(const ICompiled_material *material) {
  const auto id = material->get_hash();
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (auto part : {id.m_id1, id.m_id2, id.m_id3, id.m_id4})
    out << std::setw(8) << part;
  return out.str();
}
} // namespace detail
using namespace detail;

} // namespace ovr::mdl
#include "baker.h"
#include "dependencies.h"
#include "templates.h"
#include "program.h"
namespace ovr::mdl {
struct Runtime::Impl {
  detail::Dependencies dependencies;
  detail::BakeCache bakeCache;
  detail::DistillationCache distillationCache;
  detail::ProgramResources programResources;
  std::deque<std::future<void>> pendingPngCopies;
  Session session;
  std::string version;
  mutable std::mutex mutex;
  explicit Impl(const RuntimeOptions &options) : session(options.library) {
    Handle<const IVersion> info(
        mi_factory<IVersion>(session.library.factory()));
    if (!info)
      throw std::runtime_error("Cannot query MDL SDK version");
    version = info->get_product_version();
    auto config = api<IMdl_configuration>(session.neuray.get());
    for (const auto &path : options.modulePaths)
      if (config->add_mdl_path(path.string().c_str()) != 0)
        throw std::runtime_error("Invalid MDL module path: " + path.string());
    for (const auto &path : options.resourcePaths)
      if (config->add_resource_path(path.string().c_str()) != 0)
        throw std::runtime_error("Invalid MDL resource path: " + path.string());
    api<ILogging_configuration>(session.neuray.get())
        ->set_log_level(mi::base::MESSAGE_SEVERITY_WARNING);
    auto plugins = api<IPlugin_configuration>(session.neuray.get());
    for (const auto &path : options.plugins) {
      if (!path.is_absolute())
        throw std::runtime_error("MDL plugin path must be absolute");
      if (plugins->load_plugin_library(path.string().c_str()) != 0)
        throw std::runtime_error("Cannot load MDL plugin: " + path.string());
    }
    if (session.neuray->start() != 0)
      throw std::runtime_error("MDL SDK startup failed");
    session.started = true;
  }
};

} // namespace ovr::mdl
