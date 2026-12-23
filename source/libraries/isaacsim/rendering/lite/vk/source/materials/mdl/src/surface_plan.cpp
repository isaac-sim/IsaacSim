// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/compact.h"
#include "detail/runtime.h"
#include "detail/surface_plan.h"

namespace ovr::mdl::detail {
namespace {
using Semantic = IFunction_definition::Semantics;
Semantic semantic(ITransaction *transaction, const ICompiled_material *material,
                  const std::string &path) {
  Handle<const IExpression> expression(
      material->lookup_sub_expression(path.c_str()));
  for (unsigned depth = 0;
       expression && expression->get_kind() == IExpression::EK_TEMPORARY &&
       depth < 64; ++depth) {
    Handle<const IExpression_temporary> temporary(
        expression->get_interface<IExpression_temporary>());
    expression = material->get_temporary(temporary->get_index());
  }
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
} // namespace
SurfacePlan planSurface(ITransaction *transaction,
                        const ICompiled_material *material,
                        MaterialProfile profile) {
  SurfacePlan result;
  const bool minimal = profile == MaterialProfile::FastDiffuse;
  auto set = [&](Channel channel, const std::string &path) {
    if (!minimal || channel == Channel::BaseColor ||
        channel == Channel::Opacity)
      result.channels.emplace_back(channel, path);
  };
  std::string path = "surface.scattering";

  auto current = semantic(transaction, material, path);
  if (minimal && current == IFunction_definition::DS_INTRINSIC_DF_NORMALIZED_MIX) {
    // A common authored MDL surface mixes metallic GGX and a coated diffuse
    // lobe. When both lobes use the exact same tint expression, Fast Diffuse
    // can evaluate that tint directly without distilling the BSDF graph.
    const std::string metal = path + ".components.value0.component";
    const std::string coat = path + ".components.value1.component";
    const std::string diffuse = coat + ".base";
    const std::string metalTint = metal + ".tint";
    const std::string diffuseTint = diffuse + ".tint";
    Handle<const IExpression> thirdComponent(material->lookup_sub_expression(
        (path + ".components.value2.component").c_str()));
    if (!thirdComponent && semantic(transaction, material, metal) ==
            IFunction_definition::DS_INTRINSIC_DF_MICROFACET_GGX_SMITH_BSDF &&
        semantic(transaction, material, coat) ==
            IFunction_definition::DS_INTRINSIC_DF_CUSTOM_CURVE_LAYER &&
        semantic(transaction, material, diffuse) ==
            IFunction_definition::DS_INTRINSIC_DF_DIFFUSE_REFLECTION_BSDF) {
      const auto a = material->get_sub_expression_hash(metalTint.c_str());
      const auto b = material->get_sub_expression_hash(diffuseTint.c_str());
      if ((a.m_id1 || a.m_id2 || a.m_id3 || a.m_id4) &&
          a.m_id1 == b.m_id1 && a.m_id2 == b.m_id2 &&
          a.m_id3 == b.m_id3 && a.m_id4 == b.m_id4) {
        set(Channel::BaseColor, diffuseTint);
        set(Channel::Opacity, "geometry.cutout_opacity");
        return result;
      }
    }
  }
  if (current == IFunction_definition::DS_INTRINSIC_DF_CUSTOM_CURVE_LAYER) {
    // A curve layer over the (normal-mapped) diffuse alone is the dielectric's specular, not a
    // coat: OmniPBR distils to it when its metal layer drops out (metalness 0). As a coat it shaded
    // with F0 .04 * weight instead of .08 * weight and a separate lobe.
    const std::string base = path + ".base";
    const auto baseSemantic = semantic(transaction, material, base);
    const std::string inner = baseSemantic == IFunction_definition::DS_INTRINSIC_DF_WEIGHTED_LAYER
                                  ? base + ".layer"
                                  : base;
    if (!minimal &&
        semantic(transaction, material, inner) ==
            IFunction_definition::DS_INTRINSIC_DF_DIFFUSE_REFLECTION_BSDF &&
        semantic(transaction, material, path + ".layer") != IFunction_definition::DS_UNKNOWN) {
      set(Channel::Specular, path + ".weight");
      set(Channel::Roughness, path + ".layer.roughness_u");
      if (baseSemantic == IFunction_definition::DS_INTRINSIC_DF_WEIGHTED_LAYER)
        set(Channel::Normal, base + ".normal");
      else
        set(Channel::Normal, "geometry.normal");
      set(Channel::BaseColor, inner + ".tint");
      set(Channel::Opacity, "geometry.cutout_opacity");
      return result;
    }
    set(Channel::Coat, path + ".weight");
    set(Channel::CoatRoughness, path + ".layer.roughness_u");
    result.coatNormalPath = path + ".normal";
    path += ".base";
    current = semantic(transaction, material, path);
  }
  if (current == IFunction_definition::DS_INTRINSIC_DF_WEIGHTED_LAYER) {
    set(Channel::Normal, path + ".normal");
    path += ".layer";
    current = semantic(transaction, material, path);
  } else
    set(Channel::Normal, "geometry.normal");
  bool metal = false, rough = false, color = false;
  if (current == IFunction_definition::DS_INTRINSIC_DF_NORMALIZED_MIX) {
    set(Channel::Metallic, path + ".components.value1.weight");
    metal = true;
    set(Channel::Roughness, path + ".components.value1.component.roughness_u");
    rough = true;
    set(Channel::BaseColor, path + ".components.value1.component.tint");
    color = true;
    path += ".components.value0.component";
    current = semantic(transaction, material, path);
  }
  if (current == IFunction_definition::DS_INTRINSIC_DF_CUSTOM_CURVE_LAYER) {
    set(Channel::Specular, path + ".weight");
    set(Channel::Roughness, path + ".layer.roughness_u");
    rough = true;
    path += ".base";
    current = semantic(transaction, material, path);
  }
  if (current ==
      IFunction_definition::DS_INTRINSIC_DF_MICROFACET_GGX_VCAVITIES_BSDF) {
    if (!metal && !minimal)
      result.metallicDefault = 1;
    if (!rough)
      set(Channel::Roughness, path + ".roughness_u");
    if (!color)
      set(Channel::BaseColor, path + ".tint");
  } else if (current ==
             IFunction_definition::DS_INTRINSIC_DF_DIFFUSE_REFLECTION_BSDF) {
    if (!color)
      set(Channel::BaseColor, path + ".tint");
  } else if (current != IFunction_definition::DS_UNKNOWN) {
    throw std::runtime_error("Unrecognized distilled MDL surface");
  }
  set(Channel::Opacity, "geometry.cutout_opacity");
  if (minimal)
    result.coatNormalPath.clear();
  return result;
}
bool supportsSourceDiffuse(ITransaction *transaction,
                           const ICompiled_material *material) {
  try {
    const auto root = semantic(transaction, material, "surface.scattering");
    if (root != IFunction_definition::DS_INTRINSIC_DF_DIFFUSE_REFLECTION_BSDF &&
        root != IFunction_definition::DS_INTRINSIC_DF_NORMALIZED_MIX)
      return false;
    const auto plan = planSurface(transaction, material,
                                  MaterialProfile::FastDiffuse);
    bool hasBaseColor = false;
    for (const auto &[channel, path] : plan.channels) {
      if (channel == Channel::BaseColor) {
        hasBaseColor = true;
        if (root == IFunction_definition::DS_INTRINSIC_DF_NORMALIZED_MIX &&
            path != "surface.scattering.components.value1.component.base.tint")
          return false;
      }
      if (channel != Channel::BaseColor && channel != Channel::Opacity)
        return false;
      Handle<const IExpression> expression(
          material->lookup_sub_expression(path.c_str()));
      if (!expression) return false;
      const auto graph = lowerCompact(transaction, material, path);
      const unsigned width = channel == Channel::Opacity ? 1u : 3u;
      if (!graph.unsupported.empty() || graph.nodes.empty() ||
          graph.output >= graph.nodes.size() ||
          graph.nodes[graph.output].components != width)
        return false;
    }
    return hasBaseColor;
  } catch (const std::runtime_error &) {
    return false;
  }
}
} // namespace ovr::mdl::detail
