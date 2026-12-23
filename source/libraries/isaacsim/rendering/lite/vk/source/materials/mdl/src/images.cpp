// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/images.h"
#include "detail/png_initial_level.h"
#include "detail/runtime.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <unordered_set>

namespace ovr::mdl::detail {
namespace {
struct TextureInputs {
  ITransaction *transaction;
  const ICompiled_material *material;
  std::vector<Handle<const IImage>> images;
  std::vector<std::string> imageNames;
  std::unordered_set<std::string> names;
  std::unordered_set<mi::Size> temporaries;

  void texture(const char *name) {
    if (!name)
      return;
    Handle<const ITexture> texture(transaction->access<ITexture>(name));
    if (!texture || !texture->get_image() ||
        !names.insert(texture->get_image()).second)
      return;
    Handle<const IImage> image(
        transaction->access<IImage>(texture->get_image()));
    if (image) {
      imageNames.emplace_back(texture->get_image());
      images.push_back(std::move(image));
    }
  }
  void value(const IValue *v) {
    if (v->get_kind() == IValue::VK_TEXTURE) {
      Handle<const IValue_texture> t(v->get_interface<IValue_texture>());
      texture(t->get_value());
      return;
    }
    Handle<const IValue_compound> compound(
        v->get_interface<IValue_compound>());
    if (compound)
      for (mi::Size i = 0; i < compound->get_size(); ++i) {
        Handle<const IValue> item(compound->get_value(i));
        value(item.get());
      }
  }
  void expression(const IExpression *e) {
    switch (e->get_kind()) {
    case IExpression::EK_TEMPORARY: {
      Handle<const IExpression_temporary> t(
          e->get_interface<IExpression_temporary>());
      if (temporaries.insert(t->get_index()).second) {
        Handle<const IExpression> item(material->get_temporary(t->get_index()));
        expression(item.get());
      }
      break;
    }
    case IExpression::EK_CONSTANT: {
      Handle<const IExpression_constant> c(
          e->get_interface<IExpression_constant>());
      Handle<const IValue> v(c->get_value());
      value(v.get());
      break;
    }
    case IExpression::EK_PARAMETER: {
      Handle<const IExpression_parameter> p(
          e->get_interface<IExpression_parameter>());
      Handle<const IValue> v(material->get_argument(p->get_index()));
      if (v)
        value(v.get());
      break;
    }
    case IExpression::EK_DIRECT_CALL: {
      Handle<const IExpression_direct_call> call(
          e->get_interface<IExpression_direct_call>());
      Handle<const IExpression_list> args(call->get_arguments());
      for (mi::Size i = 0; i < args->get_size(); ++i) {
        Handle<const IExpression> arg(args->get_expression(i));
        expression(arg.get());
      }
      break;
    }
    default:
      break;
    }
  }
};
} // namespace

void loadReferencedTexturePixels(ITransaction *transaction,
                                 const ICompiled_material *material,
                                 MaterialProfile profile) {
  loadReferencedTexturePixels(
      transaction, std::span<const ICompiled_material *const>(&material, 1), profile);
}

void loadReferencedTexturePixels(
    ITransaction *transaction,
    std::span<const ICompiled_material *const> materials,
    MaterialProfile materialProfile, const Dependencies *dependencies,
    uint32_t maxImageDimension) {
  const bool profile = std::getenv("OVR_MDL_PROFILE") != nullptr;
  const auto now = [profile] {
    return profile ? std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now().time_since_epoch()).count()
                   : 0.;
  };
  const auto begin = now();
  // Distilled template instances can refer to textures through their expression
  // values even when get_resources_count() does not enumerate those resources.
  TextureInputs inputs{transaction, nullptr, {}, {}, {}};
  for (const auto *material : materials) {
    inputs.material = material;
    // Temporary indices belong to each material, whereas image names belong
    // to the shared transaction and can be deduplicated across the batch.
    inputs.temporaries.clear();
    if (materialProfile == MaterialProfile::FastDiffuse) {
      const auto plan = planSurface(transaction, material, materialProfile);
      for (const auto &[channel, path] : plan.channels) {
        Handle<const IExpression> expression(material->lookup_sub_expression(path.c_str()));
        if (!expression)
          throw std::runtime_error("Missing distilled MDL path: " + path);
        inputs.expression(expression.get());
      }
    } else {
      Handle<const IExpression_direct_call> body(material->get_body());
      inputs.expression(body.get());
    }
  }
  const auto collected = now();
  if (inputs.images.empty())
    return;

  std::atomic<size_t> next{};
  std::exception_ptr failure;
  std::mutex mutex;
  std::vector<double> imageTimes(profile ? inputs.images.size() : 0);
  auto work = [&] {
    try {
      for (size_t i; (i = next.fetch_add(1, std::memory_order_relaxed)) <
                     inputs.images.size();) {
        // Both compact profiles snapshot the same bounded initial image level.
        // Eligible PNGs can be decoded by that snapshot directly, avoiding a
        // redundant full-resolution SDK canvas decode here.
        if (dependencies &&
            streamPngEligible(inputs.images[i].get(), inputs.imageNames[i].c_str(),
                              *dependencies, maxImageDimension))
          continue;
        // Const image access is thread-safe under the SDK transaction contract.
        // get_tile() forces lazy pixel decoding. The SDK owns the resulting
        // storage and preserves the original format, gamma and sampling rules.
        const auto started = now();
        Handle<const ICanvas> canvas(inputs.images[i]->get_canvas(0, 0, 0));
        Handle<const ITile> tile(canvas ? canvas->get_tile() : nullptr);
        if (tile)
          (void)tile->get_data();
        if (profile) imageTimes[i] = now() - started;
      }
    } catch (...) {
      std::lock_guard lock(mutex);
      if (!failure)
        failure = std::current_exception();
    }
  };
  // Full-resolution SDK tiles coexist with decoder scratch. More workers can
  // leave substantially more allocator storage resident after a scene closes,
  // even when all image owners have been released.
  const size_t workers = std::min(
        {size_t(16), inputs.images.size(),
         size_t(std::max(1u, std::thread::hardware_concurrency()))});
  {
    std::vector<std::jthread> threads;
    for (size_t i = 1; i < workers; ++i)
      threads.emplace_back(work);
    work();
  }
  if (failure)
    std::rethrow_exception(failure);
  if (profile) {
    double sum = 0, maximum = 0;
    for (size_t i = 0; i < imageTimes.size(); ++i) {
      const double elapsed = imageTimes[i];
      sum += elapsed;
      maximum = std::max(maximum, elapsed);
      std::fprintf(stderr, "OVR MDL image-detail index=%zu decode=%.3f ms\n",
                   i, elapsed);
    }
    std::fprintf(stderr, "OVR MDL texture-detail images=%zu workers=%zu "
                 "collect=%.3f decode=%.3f image-sum=%.3f image-max=%.3f ms\n",
                 inputs.images.size(), workers, collected - begin,
                 now() - collected, sum, maximum);
  }
}
} // namespace ovr::mdl::detail
