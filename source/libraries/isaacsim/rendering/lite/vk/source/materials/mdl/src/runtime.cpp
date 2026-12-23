// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/runtime.h"
#include <exception>

namespace ovr::mdl {
namespace {
bool exceedsImageBudget(ITransaction *transaction, IImage_api *imageApi,
                        const detail::Dependencies &dependencies,
                        size_t budget) {
  size_t total = 0;
  for (const auto &[name, dependency] : dependencies.images) {
    if (dependencies.dirtyImages.contains(name)) continue;
    Handle<const IImage> image(transaction->access<IImage>(name.c_str()));
    if (!image)
      throw std::runtime_error("Cannot inspect MDL image: " + name);
    if (!image->get_length()) return true;
    for (mi::Size frame = 0; frame < image->get_length(); ++frame) {
      if (!image->get_frame_length(frame)) return true;
      for (mi::Size tile = 0; tile < image->get_frame_length(frame); ++tile) {
        const char *type = image->get_type(frame, tile);
        if (!type) return true;
        // Higher-level dimension queries can generate SDK mipmaps. Inspect
        // only level zero, which the non-derivative baker actually consumes.
        size_t bytes = 1;
        for (size_t factor : {size_t(imageApi->get_components_per_pixel(type)),
                             size_t(imageApi->get_bytes_per_component(type)),
                             size_t(image->resolution_x(frame, tile, 0)),
                             size_t(image->resolution_y(frame, tile, 0)),
                             size_t(image->resolution_z(frame, tile, 0))}) {
          // An unknown layout cannot establish that retention is cheap.
          // Compare before multiplication, including on 32-bit size_t.
          if (!factor || bytes > (budget - total) / factor) return true;
          bytes *= factor;
        }
        total += bytes;
      }
    }
  }
  return false;
}
} // namespace
Runtime::Runtime(const RuntimeOptions &options)
    : impl_(std::make_unique<Impl>(options)) {}
Runtime::~Runtime() = default;
void Runtime::drainDeferredImages() {
  std::deque<std::future<void>> pending;
  {
    std::lock_guard lock(impl_->mutex);
    pending.swap(impl_->pendingPngCopies);
  }
  std::exception_ptr failure;
  for (auto &copy : pending)
    try { copy.get(); }
    catch (...) { if (!failure) failure = std::current_exception(); }
  if (failure) std::rethrow_exception(failure);
}
const std::string &Runtime::sdkVersion() const noexcept {
  return impl_->version;
}

std::vector<std::string> Runtime::distillationTargets() const {
  std::lock_guard lock(impl_->mutex);
  auto distiller = api<IMdl_distiller_api>(impl_->session.neuray.get());
  std::vector<std::string> result;
  for (mi::Size i = 0; i < distiller->get_target_count(); ++i)
    result.emplace_back(distiller->get_target_name(i));
  return result;
}

void Runtime::releaseDecodedImages() {
  (void)releaseDecodedImages(0);
}

bool Runtime::releaseDecodedImages(size_t retainedBudgetBytes) {
  std::lock_guard lock(impl_->mutex);
  if (impl_->dependencies.images.empty()) return false;
  auto database = api<IDatabase>(impl_->session.neuray.get());
  Transaction transaction(database.get());
  if (retainedBudgetBytes) {
    auto imageApi = api<IImage_api>(impl_->session.neuray.get());
    if (!exceedsImageBudget(transaction.value.get(), imageApi.get(),
                            impl_->dependencies, retainedBudgetBytes))
      return false;
  }
  auto dependencies = impl_->dependencies;
  size_t evicted = 0;
  for (const auto &[name, file] : dependencies.images) {
    if (dependencies.dirtyImages.contains(name)) continue;
    Handle<IImage> image(transaction.value->edit<IImage>(name.c_str()));
    if (!image)
      throw std::runtime_error("Cannot evict MDL image: " + name);
    dependencies.dirtyImages.insert(name);
    ++evicted;
  }
  if (!evicted) return false;
  if (transaction.value->commit() != 0)
    throw std::runtime_error("MDL image eviction transaction failed");
  impl_->dependencies = std::move(dependencies);
  impl_->bakeCache.clear();
  impl_->distillationCache.clear();
  return true;
}

bool Runtime::hasResidentImages() const {
  std::lock_guard lock(impl_->mutex);
  for (const auto &[name, dependency] : impl_->dependencies.images)
    if (!impl_->dependencies.dirtyImages.contains(name)) return true;
  return false;
}

} // namespace ovr::mdl
