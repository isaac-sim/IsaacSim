// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/bake_programs.h"
#include "detail/compact.h"
#include "detail/color_bake.h"
#include "detail/runtime.h"
#include "detail/surface_plan.h"
#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>

namespace ovr::mdl::detail {
std::string bakeValueKey(const ICompiled_material *material,
                         const std::string &path, const BakeOptions &options,
                         bool normal) {
  const auto id = material->get_sub_expression_hash(path.c_str());
  std::string key;
  for (auto part : {id.m_id1, id.m_id2, id.m_id3, id.m_id4})
    key += std::to_string(part) + ":";
  return key + std::to_string(options.resolution) + ":" +
         std::to_string(options.samples) + ":" +
         std::to_string(std::bit_cast<uint32_t>(options.metersPerSceneUnit)) +
         ":" + std::to_string(normal) + ":" +
         std::to_string(options.allowStaticState) + ":" +
         std::to_string(std::bit_cast<uint32_t>(options.animationTime));
}

BakePrograms
prepareBakePrograms(INeuray *neuray, ITransaction *transaction,
                    std::span<const ICompiled_material *const> materials,
                    const BakeOptions &options, const BakeCache &cache) {
  BakePrograms result;
  // A small transaction cannot amortize link-unit setup. Individual requests
  // and unsupported expressions retain the SDK's ordinary demand-driven baker.
  if (std::getenv("OVR_MDL_FORCE_INDIVIDUAL_BAKERS") || materials.size() < 4)
    return result;
  const auto began = std::chrono::steady_clock::now();
  auto factory = api<IMdl_factory>(neuray);
  Handle<IMdl_execution_context> context(factory->create_execution_context());
  context->set_option("fold_meters_per_scene_unit", true);
  context->set_option("meters_per_scene_unit", options.metersPerSceneUnit);
  auto backendApi = api<IMdl_backend_api>(neuray);
  Handle<IMdl_backend> backend(
      backendApi->get_backend(IMdl_backend_api::MB_NATIVE));
  if (!backend || backend->set_option("num_texture_spaces", "16") != 0 ||
      backend->set_option("use_builtin_resource_handler", "on") != 0)
    return {};
  Handle<ILink_unit> unit(
      backend->create_link_unit(transaction, context.get()));
  if (!unit)
    return {};
  for (auto material : materials) {
    if (material->get_parameter_count())
      continue;
    const auto plan = planSurface(transaction, material,
                                  options.baseColorOpacityOnly
                                      ? MaterialProfile::FastDiffuse
                                      : MaterialProfile::GeneralRaster);
    std::vector<std::pair<std::string, bool>> inputs;
    const auto colorInputs = [&](const std::string &path) {
      for (auto &input : colorBakeInputs(transaction, material, path))
        inputs.emplace_back(std::move(input), false);
    };
    for (const auto &[channel, path] : plan.channels)
      if (channel == Channel::BaseColor)
        colorInputs(path);
      else
        inputs.emplace_back(path, channel == Channel::Normal);
    if (!options.baseColorOpacityOnly)
      colorInputs("surface.emission.intensity");
    for (const auto &[path, normal] : inputs) {
      const auto key =
          bakeValueKey(material, path, options, normal);
      if (cache.values.count(key) || result.functions.count(key))
        continue;
      Handle<const IExpression> expression(
          material->lookup_sub_expression(path.c_str()));
      if (!expression || expression->get_kind() == IExpression::EK_CONSTANT)
        continue;
      Handle<const IType> type(expression->get_type());
      type = type->skip_all_type_aliases();
      if (type->get_kind() != IType::TK_FLOAT &&
          type->get_kind() != IType::TK_COLOR) {
        Handle<const IType_vector> vector(type->get_interface<IType_vector>());
        Handle<const IType> element(vector ? vector->get_element_type()
                                           : nullptr);
        if (!vector || vector->get_size() != 3 ||
            element->get_kind() != IType::TK_FLOAT)
          continue;
      }
      const auto proof =
          lowerCompact(transaction, material, path,
                       normal
                           ? CompactStateProfile::CanonicalTangentNormal
                           : CompactStateProfile::UvOnly);
      if (!proof.unsupported.empty() || proof.nodes.empty())
        continue;
      const auto width = proof.nodes.at(proof.output).components;
      if (width != 1 && width != 3)
        continue;
      const auto index = result.functions.size();
      const auto name = "ovr_bake_" + std::to_string(index);
      if (unit->add_material_expression(material, path.c_str(), name.c_str(),
                                        context.get()) != 0)
        return {};
      result.functions.emplace(key, index);
    }
  }
  if (result.functions.empty())
    return result;
  result.code = backend->translate_link_unit(unit.get(), context.get());
  if (!result.code ||
      result.code->get_callable_function_count() != result.functions.size())
    return {};
  if (std::getenv("OVR_MDL_PROFILE"))
    std::fprintf(stderr, "OVR MDL native-bake-build functions=%zu ms=%.3f\n",
                 result.functions.size(),
                 std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - began)
                     .count());
  return result;
}

bool BakePrograms::evaluate(const std::string &key, const BakeOptions &options,
                            std::vector<float> &data, unsigned &size) const {
  const auto found = functions.find(key);
  if (!code || found == functions.end())
    return false;
  const auto index = found->second;
  const auto usage = code->get_callable_function_render_state_usage(index);
  size =
      usage & (ITarget_code::SU_TEXTURE_COORDINATE | ITarget_code::SU_POSITION)
          ? options.resolution
          : 1;
  data.resize(size_t(size) * size * 4);
  const float step = 1.f / float(size),
              invSamples = 1.f / float(options.samples);
  std::array<float, 64> offsetU{}, offsetV{};
  for (unsigned i = 0; i < options.samples; ++i) {
    uint32_t bits = i;
    bits = (bits << 16) | (bits >> 16);
    bits = ((bits & 0x00ff00ffu) << 8) | ((bits & 0xff00ff00u) >> 8);
    bits = ((bits & 0x0f0f0f0fu) << 4) | ((bits & 0xf0f0f0f0u) >> 4);
    bits = ((bits & 0x33333333u) << 2) | ((bits & 0xccccccccu) >> 2);
    bits = ((bits & 0x55555555u) << 1) | ((bits & 0xaaaaaaaau) >> 1);
    const float u = float(i) * invSamples + .5f;
    const float v = float(bits >> 8) * 0x1p-24f + .5f;
    offsetU[i] = u - std::floor(u);
    offsetV[i] = v - std::floor(v);
  }
  std::atomic<unsigned> row{};
  std::atomic<bool> failed{};
  const auto work = [&] {
    std::array<mi::Float32_3, 16> coordinates{}, tangentU{}, tangentV{};
    for (unsigned i = 0; i < 16; ++i) {
      tangentU[i] = mi::Float32_3(1, 0, 0);
      tangentV[i] = mi::Float32_3(0, 1, 0);
    }
    const tct_float4_a16 identity[] = {
        {1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}};
    Shading_state_material state{};
    state.normal = state.geom_normal = mi::Float32_3(0, 0, 1);
    state.animation_time = options.animationTime;
    state.text_coords = coordinates.data();
    state.tangent_u = tangentU.data();
    state.tangent_v = tangentV.data();
    state.world_to_object = state.object_to_world = identity;
    state.meters_per_scene_unit = 1.f;
    for (unsigned y; (y = row.fetch_add(1)) < size;) {
      for (unsigned x = 0; x < size; ++x) {
        std::array<float, 4> sum{};
        for (unsigned sample = 0; sample < options.samples; ++sample) {
          state.position =
              mi::Float32_3((float(x) + offsetU[sample]) * step,
                            (float(y) + offsetV[sample]) * step, 0);
          coordinates.fill(state.position);
          std::array<float, 4> value{0, 0, 0, 1};
          if (code->execute(index, state, nullptr, nullptr, value.data()) !=
              0) {
            failed = true;
            return;
          }
          for (unsigned c = 0; c < 4; ++c)
            sum[c] += std::isnan(value[c]) ? 0.f : value[c];
        }
        for (unsigned c = 0; c < 4; ++c)
          data[(size_t(y) * size + x) * 4 + c] =
              sum[c] / float(options.samples);
      }
    }
  };
  {
    std::vector<std::jthread> workers;
    const unsigned count = std::min(
        {16u, size, std::max(1u, std::thread::hardware_concurrency())});
    for (unsigned i = 1; i < count; ++i)
      workers.emplace_back(work);
    work();
  }
  if (failed)
    throw std::runtime_error("Native MDL bake execution failed");
  return true;
}
} // namespace ovr::mdl::detail
