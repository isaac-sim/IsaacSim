// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/baker.h"
#include "detail/bake_programs.h"
#include "detail/color_bake.h"
#include "detail/compact.h"
#include "detail/surface_plan.h"
#include "detail/images.h"
#include "detail/runtime.h"
#include "detail/scene_data_audit.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <new>

namespace ovr::mdl::detail {
namespace {
using Semantic = IFunction_definition::Semantics;
struct Baker {
  INeuray *neuray;
  ITransaction *transaction;
  const ICompiled_material *material;
  const BakeOptions &options;
  Handle<IMdl_distiller_api> distiller;
  MaterialArtifact result;
  BakeCache &cache;
  bool texturesLoaded{};
  bool auditOnly{};
  const BakePrograms *programs{};

  Semantic semantic(const std::string &path) {
    Handle<const IExpression> expression(
        material->lookup_sub_expression(path.c_str()));
    Handle<const IExpression_direct_call> call(
        expression ? expression->get_interface<IExpression_direct_call>()
                   : nullptr);
    if (!call)
      return IFunction_definition::DS_UNKNOWN;
    Handle<const IFunction_definition> definition(
        transaction->access<IFunction_definition>(call->get_definition()));
    return definition ? definition->get_semantic()
                      : IFunction_definition::DS_UNKNOWN;
  }
  bool zeroRadiusCorners(const IExpression *expression, bool &found) {
    if (expression->get_kind() == IExpression::EK_TEMPORARY) {
      Handle<const IExpression_temporary> temp(
          expression->get_interface<IExpression_temporary>());
      Handle<const IExpression> resolved(
          material->get_temporary(temp->get_index()));
      return zeroRadiusCorners(resolved.get(), found);
    }
    Handle<const IExpression_direct_call> call(
        expression->get_interface<IExpression_direct_call>());
    if (!call)
      return true;
    Handle<const IFunction_definition> definition(
        transaction->access<IFunction_definition>(call->get_definition()));
    Handle<const IExpression_list> args(call->get_arguments());
    if (definition->get_semantic() ==
        IFunction_definition::DS_INTRINSIC_STATE_ROUNDED_CORNER_NORMAL) {
      found = true;
      Handle<const IExpression_constant> radius(
          args->get_expression<IExpression_constant>("radius"));
      Handle<const IValue_float> radiusValue(
          radius ? radius->get_value<IValue_float>() : nullptr);
      if (!radiusValue || radiusValue->get_value() != 0)
        return false;
    }
    for (mi::Size i = 0; i < args->get_size(); ++i) {
      Handle<const IExpression> argument(args->get_expression(i));
      if (!zeroRadiusCorners(argument.get(), found))
        return false;
    }
    return true;
  }
  BakedValue value(const std::string &path, bool normal = false) {
    Handle<const IExpression> expression(
        material->lookup_sub_expression(path.c_str()));
    if (!expression)
      throw std::runtime_error("Missing distilled MDL path: " + path);
    const auto key = bakeValueKey(material, path, options, normal);
    auto cached = cache.values.find(key);
    if (cached != cache.values.end()) {
      cached->second.used = ++cache.clock;
      return cached->second.value;
    }
    // Audit generated reachable code, not every unused function in imported
    // modules.
    const bool profile = std::getenv("OVR_MDL_PROFILE") != nullptr;
    if (profile && std::getenv("OVR_MDL_PROFILE_EXPRESSIONS")) {
      auto factory = api<IMdl_factory>(neuray);
      Handle<IExpression_factory> expressions(factory->create_expression_factory(transaction));
      Handle<const mi::IString> dump(expressions->dump(expression.get(), path.c_str()));
      std::fprintf(stderr, "OVR MDL expression-begin %s\n%s\nOVR MDL expression-end\n",
                   path.c_str(), dump ? dump->get_c_str() : "<unavailable>");
      // Temporary indices are material-local. Include their definitions for
      // human inspection; this diagnostic format is never parsed by rendering.
      for (mi::Size i = 0; i < material->get_temporary_count(); ++i) {
        Handle<const IExpression> temporary(material->get_temporary(i));
        Handle<const mi::IString> value(expressions->dump(temporary.get(), nullptr));
        std::fprintf(stderr, "OVR MDL temporary %zu %s\n", size_t(i),
                     value ? value->get_c_str() : "<unavailable>");
      }
    }
    auto now = [profile] {
      return profile ? std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now().time_since_epoch())
                           .count()
                     : 0.;
    };
    const auto begin = now();
    bool compactAuditProved = false;
    if (expression->get_kind() != IExpression::EK_CONSTANT &&
        !std::getenv("OVR_MDL_FORCE_LLVM_BAKE_AUDIT")) {
      // A complete compact graph admits only bounded arithmetic, static 2D
      // texture reads, UV0 and (for normal outputs) the baker's canonical
      // tangent state. That is a stronger state-use proof than an LLVM callable
      // mask and avoids generating bitcode for each expression. Unknown graphs
      // retain the established LLVM audit below.
      try {
        const auto graph = lowerCompact(
            transaction, material, path,
            normal ? CompactStateProfile::CanonicalTangentNormal
                   : CompactStateProfile::UvOnly);
        compactAuditProved = graph.unsupported.empty() && !graph.nodes.empty();
        if (profile)
          std::fprintf(stderr,
                       "OVR MDL compact-audit path=%s proved=%d ms=%.3f reason=%s\n",
                       path.c_str(), int(compactAuditProved), now() - begin,
                       graph.unsupported.c_str());
      } catch (const std::bad_alloc &) {
        throw;
      } catch (const std::exception &) {
        // A failed optional proof must not change the material's SDK result.
      }
    }
    if (expression->get_kind() != IExpression::EK_CONSTANT &&
        (!compactAuditProved ||
         std::getenv("OVR_MDL_VERIFY_COMPACT_BAKE_AUDIT"))) {
      // Scene-data callbacks are absent from the SDK state-usage mask. A UV
      // bake must not freeze unknown per-object values into shared textures.
      try { auditSceneData(transaction, material, path); }
      catch (const UnsupportedSceneData& error) {
        throw UnsupportedBakeState(error.what());
      }
      auto backendApi = api<IMdl_backend_api>(neuray);
      Handle<IMdl_backend> backend(
          backendApi->get_backend(IMdl_backend_api::MB_LLVM_IR));
      // Only dependency metadata is needed here. Emit unoptimized bitcode
      // instead of generating, linking and initializing executable CPU code.
      // The actual material evaluator keeps its normal compilation settings.
      backend->set_option("opt_level", "0");
      backend->set_option("write_bitcode", "on");
      backend->set_option("inline_aggressively", "on");
      backend->set_option("eval_dag_ternary_strictly", "off");
      auto factory = api<IMdl_factory>(neuray);
      Handle<IMdl_execution_context> context(
          factory->create_execution_context());
      Handle<const ITarget_code> code(backend->translate_material_expression(
          transaction, material, path.c_str(), "ovr_audit", context.get()));
      if (!code)
        fail("Cannot audit MDL expression: " + path, context.get());
      // The LLVM-IR backend's aggregate mask can be "all state" even when
      // its callable has precise metadata. Translation exports one expression;
      // check that invariant before querying index zero (invalid indices return
      // zero, which must never be mistaken for a state-independent expression).
      if (code->get_callable_function_count() != 1)
        throw std::runtime_error("Unexpected MDL audit entry points: " + path);
      auto usage = code->get_callable_function_render_state_usage(0);
      auto allowed = ITarget_code::SU_TEXTURE_COORDINATE;
      if (normal)
        allowed = static_cast<ITarget_code::State_usage_property>(
            allowed | ITarget_code::SU_NORMAL |
            ITarget_code::SU_GEOMETRY_NORMAL |
            ITarget_code::SU_TEXTURE_TANGENTS | ITarget_code::SU_TANGENT_SPACE);
      const auto staticStates =
          ITarget_code::SU_NORMAL | ITarget_code::SU_GEOMETRY_NORMAL |
          ITarget_code::SU_TEXTURE_TANGENTS | ITarget_code::SU_TANGENT_SPACE |
          ITarget_code::SU_ANIMATION_TIME;
      if (options.allowStaticState &&
          (usage & ~mi::Uint32(allowed) & staticStates)) {
        result.diagnostics.push_back(
            "Static-state bake at " + std::to_string(options.animationTime) +
            "s in the canonical tangent frame: " + path);
        allowed = static_cast<ITarget_code::State_usage_property>(allowed |
                                                                  staticStates);
      }
      bool cornersFound = false;
      if (normal && zeroRadiusCorners(expression.get(), cornersFound) &&
          cornersFound)
        allowed = static_cast<ITarget_code::State_usage_property>(
            allowed | ITarget_code::SU_ROUNDED_CORNER_NORMAL);
      // Coordinate helper structs can introduce tangent reads that disappear
      // after inlining and scalar replacement. SDKs with refined callable
      // metadata can prove these expressions UV-only. Retry only that case;
      // older SDKs and genuine live-state expressions remain rejected.
      if ((usage & ~mi::Uint32(allowed)) == ITarget_code::SU_TEXTURE_TANGENTS) {
        if (backend->set_option("opt_level", "2") != 0)
          throw std::runtime_error("Cannot optimize MDL state audit: " + path);
        Handle<const ITarget_code> optimized(
            backend->translate_material_expression(
                transaction, material, path.c_str(), "ovr_audit", context.get()));
        if (!optimized)
          fail("Cannot optimize MDL state audit: " + path, context.get());
        if (optimized->get_callable_function_count() != 1)
          throw std::runtime_error("Unexpected MDL audit entry points: " + path);
        usage = optimized->get_callable_function_render_state_usage(0);
      }
      if (usage & ~mi::Uint32(allowed))
        throw UnsupportedBakeState(
            "MDL expression requires live shading state outside the UV bake "
            "profile (usage " +
            std::to_string(usage) + "): " + path);
    }
    if (auditOnly) return {};
    const auto audited = now();
    // State validation needs expression metadata, not image pixels. Reject an
    // unsupported expression before paying for textures it cannot use. Constant
    // minimal channels likewise keep lighting-only maps lazy.
    if (!texturesLoaded && expression->get_kind() != IExpression::EK_CONSTANT) {
      const auto started = now();
      loadReferencedTexturePixels(transaction, material,
          options.baseColorOpacityOnly ? MaterialProfile::FastDiffuse
                                      : MaterialProfile::GeneralRaster);
      texturesLoaded = true;
      if (profile)
        std::fprintf(stderr, "OVR MDL texture-load ms=%.3f\n", now() - started);
    }
    const auto ready = now();
    unsigned size{};
    std::vector<float> data;
    double created = ready;
    const bool native = programs && programs->evaluate(key, options, data, size);
    const bool verifyNative = native && std::getenv("OVR_MDL_VERIFY_NATIVE_BAKERS");
    const auto nativeSize = size;
    const auto nativeData = verifyNative ? data : std::vector<float>{};
    if (!native || verifyNative) {
      Handle<const IBaker> baker(
          distiller->create_baker(material, path.c_str(), BAKE_ON_CPU));
      if (!baker)
        throw std::runtime_error("Cannot create MDL baker: " + path);
      created = now();
      // Float RGBA preserves HDR emission and avoids quantizing material
      // evaluation.
      auto images = api<IImage_api>(neuray);
      size = baker->is_uniform() ? 1 : options.resolution;
      Handle<ICanvas> canvas(images->create_canvas("Color", size, size));
      if (!canvas ||
          baker->bake_texture(canvas.get(), 0, 1, 0, 1, options.animationTime,
                              options.samples) != 0)
        throw std::runtime_error("Cannot bake MDL expression: " + path);
      Handle<const ITile> tile(canvas->get_tile());
      data.resize(size_t(size) * size * 4);
      std::copy_n(static_cast<const float *>(tile->get_data()), data.size(), data.begin());
      if (verifyNative) {
        if (nativeSize != size || nativeData.size() != data.size())
          throw std::runtime_error("Native MDL bake changed image dimensions: " + path);
        float maximum = 0;
        for (size_t i = 0; i < data.size(); ++i) {
          if (!std::isfinite(data[i]) || !std::isfinite(nativeData[i]))
            throw std::runtime_error("Non-finite native MDL verification: " + path);
          maximum = std::max(maximum, std::abs(data[i] - nativeData[i]));
        }
        if (maximum > 1e-5f)
          throw std::runtime_error("Native MDL bake differs from SDK: " + path +
                                   " max=" + std::to_string(maximum));
        std::fprintf(stderr, "OVR MDL native-bake-verify path=%s values=%zu max=%.9g\n",
                     path.c_str(), data.size(), double(maximum));
        data = nativeData;
      }
    }
    if (profile) {
      double mean[4]{};
      for (size_t i = 0; i < data.size(); ++i) mean[i % 4] += data[i];
      const double n = std::max<size_t>(1, data.size() / 4);
      std::fprintf(
          stderr, "OVR MDL value %s audit=%.3f create=%.3f bake=%.3f native=%d ms size=%u mean=%.4f,%.4f,%.4f,%.4f\n",
          path.c_str(), audited - begin, created - ready, now() - created, int(native), size,
          mean[0] / n, mean[1] / n, mean[2] / n, mean[3] / n);
    }
    BakedValue out;
    out.width = size;
    out.height = size;
    out.pixelMin = {std::numeric_limits<float>::infinity(),
                    std::numeric_limits<float>::infinity(),
                    std::numeric_limits<float>::infinity()};
    out.pixelMax = {-std::numeric_limits<float>::infinity(),
                    -std::numeric_limits<float>::infinity(),
                    -std::numeric_limits<float>::infinity()};
    for (size_t i = 0; i < data.size(); i += 4) {
      for (unsigned c = 0; c < 4; ++c)
        if (!std::isfinite(data[i + c]))
          throw std::runtime_error("Non-finite MDL bake: " + path);
      for (unsigned c = 0; c < 3; ++c) {
        out.pixelMin[c] = std::min(out.pixelMin[c], data[i + c]);
        out.pixelMax[c] = std::max(out.pixelMax[c], data[i + c]);
      }
    }
    out.pixelBoundsValid = true;
    std::copy_n(data.begin(), 4, out.constant.begin());
    bool constant = true;
    for (size_t i = 4; i < data.size(); ++i)
      if (data[i] != out.constant[i % 4]) {
        constant = false;
        break;
      }
    if (constant)
      out.width = out.height = 0;
    else
      out.storage = std::make_shared<const std::vector<float>>(std::move(data));
    out.imageId = ++cache.nextId;
    const size_t bytes =
        out.pixels().size() * sizeof(float) + sizeof(BakedValue) + key.size();
    constexpr size_t budget = 256 * 1024 * 1024;
    while (!cache.values.empty() && cache.bytes + bytes > budget) {
      auto oldest = std::min_element(cache.values.begin(), cache.values.end(),
                                     [](const auto &a, const auto &b) {
                                       return a.second.used < b.second.used;
                                     });
      cache.bytes -= oldest->second.bytes;
      cache.values.erase(oldest);
    }
    if (bytes <= budget) {
      cache.values.emplace(key, BakeCache::Entry{out, ++cache.clock, bytes});
      cache.bytes += bytes;
    }
    return out;
  }
  BakedValue colorValue(std::string path) {
    std::array<float, 4> factor{1, 1, 1, 1};
    for (unsigned depth = 0; depth < 64; ++depth) {
      const auto step = colorBakeStep(transaction, material, path);
      if (step.kind == ColorBakeStep::Value)
        break;
      // The public ue4 distiller averages the diffuse and metal tint. When
      // both refer to the same expression, retain its uniform factor and
      // preserve the helper's zero-weight case instead of baking the tint.
      if (step.kind == ColorBakeStep::Average) {
        auto color = colorValue(step.child);
        // Keep the first evaluation's state/finite-value validation. For a
        // proven saturated weight and its complement, their clamped sum is
        // positive everywhere; evaluating the second graph cannot change that.
        auto w1 = value(path + ".w1");
        const bool complementary = step.complementaryWeights;
        bool allNonzero = true;
        if (!complementary) {
          auto w2 = value(path + ".w2");
          const size_t count = std::max(
              {size_t(1), w1.pixels().size() / 4, w2.pixels().size() / 4});
          for (size_t i = 0; i < count; ++i) {
            float a = w1.pixels().empty() ? w1.constant[0] : w1.pixels()[i * 4];
            float b = w2.pixels().empty() ? w2.constant[0] : w2.pixels()[i * 4];
            if (std::clamp(a, 0.f, 1.f) + std::clamp(b, 0.f, 1.f) <= .00001f) {
              allNonzero = false;
              break;
            }
          }
        }
        if (allNonzero) {
          for (unsigned c = 0; c < 3; ++c) {
            if (color.pixels().empty())
              color.constant[c] *= factor[c];
            else
              color.scale[c] *= factor[c];
          }
          return color;
        }
      }

      if (step.kind == ColorBakeStep::Saturate) {
        auto candidate = colorValue(step.child);
        unsigned outside = 0;
        const auto pixels = candidate.pixels();
        if (pixels.empty()) {
          for (unsigned c = 0; c < 3; ++c)
            outside |= unsigned(candidate.constant[c] < 0) |
                       unsigned(candidate.constant[c] > 1);
        } else {
          if (candidate.pixelBoundsValid &&
              std::all_of(candidate.scale.begin(), candidate.scale.begin() + 3,
                          [](float x) { return std::isfinite(x); })) {
            // A fixed finite scale is monotone, or reversed when negative.
            // Its extrema give the same clamp decision as a full texel scan.
            for (unsigned c = 0; c < 3; ++c) {
              const float a = candidate.pixelMin[c] * candidate.scale[c];
              const float b = candidate.pixelMax[c] * candidate.scale[c];
              outside |= unsigned(std::min(a, b) < 0) |
                         unsigned(std::max(a, b) > 1);
            }
          } else {
            // Retain the exact scan for values without validated bounds.
            for (size_t begin = 0; begin < pixels.size() && !outside;
                 begin += 1024) {
              const size_t end = std::min(begin + 1024, pixels.size());
              for (size_t i = begin; i < end; i += 4) {
                const float r = pixels[i] * candidate.scale[0];
                const float g = pixels[i + 1] * candidate.scale[1];
                const float b = pixels[i + 2] * candidate.scale[2];
                outside |= unsigned(r < 0) | unsigned(r > 1) |
                           unsigned(g < 0) | unsigned(g > 1) |
                           unsigned(b < 0) | unsigned(b > 1);
              }
            }
          }
        }
        // Removing an inactive clamp preserves the baked samples. Interpolation
        // of bounded samples also remains bounded. Otherwise bake the clamp.
        if (!outside) {
          for (unsigned c = 0; c < 3; ++c) {
            if (candidate.pixels().empty())
              candidate.constant[c] *= factor[c];
            else
              candidate.scale[c] *= factor[c];
          }
          return candidate;
        }
      }
      if (step.kind == ColorBakeStep::Factor) {
        for (unsigned c = 0; c < 3; ++c)
          factor[c] *= step.factor[c];
        path = step.child;
        continue;
      }
      if (step.kind == ColorBakeStep::Convert) {
        path = step.child;
        continue;
      }
      break;
    }
    auto result = value(path);
    if (result.pixels().empty())
      for (unsigned c = 0; c < 3; ++c)
        result.constant[c] *= factor[c];
    else
      result.scale = factor;
    return result;
  }
  void set(Channel channel, const std::string &path) {
    if (options.baseColorOpacityOnly && channel != Channel::BaseColor &&
        channel != Channel::Opacity)
      return;
    result.values[unsigned(channel)] =
        channel == Channel::BaseColor ? colorValue(path)
                                      : value(path, channel == Channel::Normal);
  }
  void defaults() {
    result.values[unsigned(Channel::BaseColor)].constant = {0, 0, 0, 1};
    result.values[unsigned(Channel::Normal)].constant = {0, 0, 1, 1};
    result.values[unsigned(Channel::Roughness)].constant = {.5f, .5f, .5f, 1};
    result.values[unsigned(Channel::Opacity)].constant = {1, 1, 1, 1};
    result.values[unsigned(Channel::Specular)].constant = {0, 0, 0, 1};
    result.values[unsigned(Channel::CoatRoughness)].constant = {.1f, .1f, .1f,
                                                                1};
  }
  void surface() {
    const auto plan = planSurface(transaction, material,
        options.baseColorOpacityOnly ? MaterialProfile::FastDiffuse
                                    : MaterialProfile::GeneralRaster);
    if (plan.metallicDefault != 0)
      result.values[unsigned(Channel::Metallic)].constant =
          {plan.metallicDefault, plan.metallicDefault, plan.metallicDefault, 1};
    for (const auto &[channel, path] : plan.channels) set(channel, path);
    if (!options.baseColorOpacityOnly && !plan.coatNormalPath.empty()) {
      const auto &coat = result.values[unsigned(Channel::Coat)];
      // The distiller can retain a disabled layer. Its normal has no effect.
      if (!coat.pixels().empty() || coat.constant[0] != 0) {
        const auto coatNormal = value(plan.coatNormalPath, true);
        const auto &baseNormal = result.values[unsigned(Channel::Normal)];
        auto equal = [](float a, float b) { return std::abs(a - b) <= 1e-5f; };
        const bool same = coatNormal.width == baseNormal.width &&
                          coatNormal.height == baseNormal.height &&
                          (coatNormal.pixels().empty()
                               ? std::equal(coatNormal.constant.begin(),
                                            coatNormal.constant.begin() + 3,
                                            baseNormal.constant.begin(), equal)
                               : std::equal(coatNormal.pixels().begin(),
                                            coatNormal.pixels().end(),
                                            baseNormal.pixels().begin(),
                                            baseNormal.pixels().end(), equal));
        // A coat with its own normal map (vMaterials brushed brass, silicone)
        // keeps the base normal for both lobes rather than losing the whole
        // material. OVR_MDL_APPROXIMATE=0 rejects it as before.
        static const bool approximate = [] {
          const char *value = std::getenv("OVR_MDL_APPROXIMATE");
          return !(value && *value == '0');
        }();
        if (!same && !approximate)
          throw std::runtime_error("Separate MDL clearcoat normals are "
                                   "unsupported by the PBR profile");
        if (!same)
          result.diagnostics.push_back(
              "Approximated MDL clearcoat normal (the coat uses the base normal)");
      }
    }
  }
  void emission() {
    auto intensity = colorValue("surface.emission.intensity");
    if (intensity.pixels().empty() && intensity.constant[0] == 0 &&
        intensity.constant[1] == 0 && intensity.constant[2] == 0)
      return;
    if (semantic("surface.emission.emission") !=
        IFunction_definition::DS_INTRINSIC_DF_DIFFUSE_EDF)
      throw std::runtime_error(
          "Only diffuse MDL emission is supported by the PBR profile");
    Handle<const IExpression_constant> mode(
        material->lookup_sub_expression<IExpression_constant>(
            "surface.emission.mode"));
    Handle<const IValue_enum> modeValue(mode ? mode->get_value<IValue_enum>()
                                             : nullptr);
    if (!modeValue || modeValue->get_value() != 0)
      throw std::runtime_error(
          "MDL power emission requires emitting surface area");
    // Diffuse EDF intensity is radiant exitance (W/m^2), not radiance.
    // Integral of cosine over the hemisphere is pi.
    for (unsigned c = 0; c < 3; ++c) {
      if (intensity.pixels().empty())
        intensity.constant[c] /= 3.14159265358979323846f;
      else
        intensity.scale[c] /= 3.14159265358979323846f;
    }
    result.values[unsigned(Channel::Emission)] = std::move(intensity);
  }
};
} // namespace
std::array<std::string, 2> minimalChannelPaths(ITransaction *transaction,
                                               const ICompiled_material *material) {
  const auto plan = planSurface(transaction, material, MaterialProfile::FastDiffuse);
  std::array<std::string, 2> result;
  for (const auto &[channel, path] : plan.channels)
    result[channel == Channel::BaseColor ? 0 : 1] = path;
  return result;
}
bool minimalNeedsTexturePixels(ITransaction *transaction,
                               const ICompiled_material *material) {
  for (const auto &path : minimalChannelPaths(transaction, material)) {
    if (path.empty()) continue;
    Handle<const IExpression> expression(material->lookup_sub_expression(path.c_str()));
    if (!expression)
      throw std::runtime_error("Missing distilled MDL path: " + path);
    if (expression->get_kind() != IExpression::EK_CONSTANT)
      return true;
  }
  return false;
}
bool bakeHasUnsupportedLiveState(INeuray *neuray, ITransaction *transaction,
                                 const ICompiled_material *material,
                                 const BakeOptions &options) {
  BakeCache probeCache;
  auto distiller = api<IMdl_distiller_api>(neuray);
  Baker probe{neuray, transaction, material, options, std::move(distiller),
              {}, probeCache, false, true};
  const auto plan = planSurface(transaction, material,
      options.baseColorOpacityOnly ? MaterialProfile::FastDiffuse
                                  : MaterialProfile::GeneralRaster);
  try {
    for (const auto &[channel, path] : plan.channels) {
      // colorValue can avoid a base-color subexpression, so auditing that
      // path directly could wrongly reject a successful bake. All other
      // planned channels call value(path) unconditionally in Baker::surface.
      if (channel != Channel::BaseColor && !path.empty())
        (void)probe.value(path, channel == Channel::Normal);
    }
  } catch (const UnsupportedBakeState &) {
    return true;
  }
  return false;
}
MaterialArtifact bake(INeuray *neuray, ITransaction *transaction,
                      const ICompiled_material *compiled,
                      const BakeOptions &options, BakeCache &cache) {
  auto distiller = api<IMdl_distiller_api>(neuray);
  mi::Sint32 status{};
  Handle<const ICompiled_material> distilled(
      distiller->distill_material(compiled, "ue4", nullptr, &status));
  if (!distilled || status)
    throw std::runtime_error("MDL ue4 distillation failed: " +
                             std::to_string(status));
  return bakeDistilled(neuray, transaction, distilled.get(), options, cache);
}
MaterialArtifact bakeDistilled(INeuray *neuray, ITransaction *transaction,
                               const ICompiled_material *distilled,
                               const BakeOptions &options, BakeCache &cache,
                               bool texturesPrepared, const BakePrograms *programs) {
  auto distiller = api<IMdl_distiller_api>(neuray);
  Baker baker{neuray, transaction, distilled, options, distiller, {}, cache,
              texturesPrepared, false, programs};
  baker.defaults();
  baker.surface();
  if (!options.baseColorOpacityOnly) baker.emission();
  return std::move(baker.result);
}
} // namespace ovr::mdl::detail
