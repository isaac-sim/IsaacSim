// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/profile.h"
#include "detail/runtime.h"
#include <algorithm>
#include <unordered_set>
namespace ovr::mdl::detail {
namespace {
bool zero(const IValue *value) {
  if (value->get_kind() == IValue::VK_FLOAT) {
    Handle<const IValue_float> scalar(value->get_interface<IValue_float>());
    return scalar->get_value() == 0;
  }
  Handle<const IValue_compound> compound(
      value->get_interface<IValue_compound>());
  if (!compound)
    return false;
  for (mi::Size i = 0; i < compound->get_size(); ++i) {
    Handle<const IValue> item(compound->get_value(i));
    if (!zero(item.get()))
      return false;
  }
  return true;
}
struct Audit {
  ITransaction *transaction;
  const ICompiled_material *material;
  std::vector<std::string> *approximated;
  std::unordered_set<mi::Size> temporaries;
  // Unsupported but droppable: record once, or throw without approximation.
  void drop(const std::string &feature, const std::string &error) {
    if (!approximated) throw std::runtime_error(error);
    if (std::find(approximated->begin(), approximated->end(), feature) == approximated->end())
      approximated->push_back(feature);
  }
  Handle<const IExpression> resolve(Handle<const IExpression> expression) {
    while (expression && expression->get_kind() == IExpression::EK_TEMPORARY) {
      Handle<const IExpression_temporary> temporary(
          expression->get_interface<IExpression_temporary>());
      expression = material->get_temporary(temporary->get_index());
    }
    return expression;
  }
  void empty(const char *path, bool df = false, const char *droppable = nullptr) {
    auto expression = resolve(
        Handle<const IExpression>(material->lookup_sub_expression(path)));
    Handle<const IExpression_constant> constant(
        expression ? expression->get_interface<IExpression_constant>()
                   : nullptr);
    Handle<const IValue> value(constant ? constant->get_value() : nullptr);
    if (!value ||
        (df ? value->get_kind() != IValue::VK_INVALID_DF : !zero(value.get()))) {
      const auto error = std::string("MDL PBR profile does not support ") + path;
      if (droppable) drop(droppable, error);
      else throw std::runtime_error(error);
    }
  }
  void visit(const IExpression *expression) {
    if (expression->get_kind() == IExpression::EK_TEMPORARY) {
      Handle<const IExpression_temporary> temporary(
          expression->get_interface<IExpression_temporary>());
      if (!temporaries.insert(temporary->get_index()).second)
        return;
      Handle<const IExpression> resolved(
          material->get_temporary(temporary->get_index()));
      visit(resolved.get());
      return;
    }
    Handle<const IExpression_direct_call> call(
        expression->get_interface<IExpression_direct_call>());
    if (!call)
      return;
    Handle<const IFunction_definition> definition(
        transaction->access<IFunction_definition>(call->get_definition()));
    Handle<const IExpression_list> args(call->get_arguments());
    const auto semantic = definition->get_semantic();
    if (semantic ==
        IFunction_definition::DS_INTRINSIC_DF_DIFFUSE_TRANSMISSION_BSDF)
      drop("transmission", "MDL transmission requires a transmissive rendering profile");
    Handle<const IType> type(definition->get_return_type());
    if (type->get_kind() == IType::TK_BSDF) {
      auto mode =
          resolve(Handle<const IExpression>(args->get_expression("mode")));
      if (mode) {
        Handle<const IExpression_constant> constant(
            mode->get_interface<IExpression_constant>());
        Handle<const IValue_enum> value(
            constant ? constant->get_value<IValue_enum>() : nullptr);
        if (!value || value->get_value() != 0)
          drop("transmission", "MDL transmission requires a transmissive rendering profile");
      }
    }
    if (semantic ==
            IFunction_definition::DS_INTRINSIC_STATE_TEXTURE_COORDINATE ||
        semantic ==
            IFunction_definition::DS_INTRINSIC_STATE_TEXTURE_TANGENT_U ||
        semantic ==
            IFunction_definition::DS_INTRINSIC_STATE_TEXTURE_TANGENT_V) {
      auto space =
          resolve(Handle<const IExpression>(args->get_expression("index")));
      Handle<const IExpression_constant> constant(
          space ? space->get_interface<IExpression_constant>() : nullptr);
      Handle<const IValue_int> index(
          constant ? constant->get_value<IValue_int>() : nullptr);
      if (!index || index->get_value() != 0)
        throw std::runtime_error(
            "MDL PBR profile supports texture coordinate set zero only");
    }
    for (mi::Size i = 0; i < args->get_size(); ++i) {
      Handle<const IExpression> argument(args->get_expression(i));
      visit(argument.get());
    }
  }
};
} // namespace
void validateProfile(ITransaction *transaction,
                     const ICompiled_material *material,
                     std::vector<std::string> *approximated,
                     bool scattering) {
  if (material->depends_on_state_object_id() ||
      material->depends_on_uniform_scene_data() ||
      material->depends_on_global_distribution())
    throw std::runtime_error("MDL PBR profile cannot freeze per-object scene "
                             "data or global distributions");
  Audit audit{transaction, material, approximated, {}};
  audit.empty("geometry.displacement", false, "displacement");
  audit.empty("volume.absorption_coefficient", false, "volume");
  audit.empty("volume.emission_intensity");
  // Subsurface scattering: dropping it sends OmniSurface into a ue4
  // distillation that did not finish in 20 minutes on DSX, so the caller
  // allows it (`scattering`) only for other modules (vMaterials translucent
  // plastics, automotive paints: 2,663 DSX materials).
  audit.empty("volume.scattering", true, scattering ? "subsurface scattering" : nullptr);
  Handle<const IExpression_direct_call> body(material->get_body());
  audit.visit(body.get());
  for (mi::Size i = 0; i < material->get_resources_count(); ++i) {
    Handle<const IValue_resource> resource(material->get_resource(i));
    if (resource->get_kind() != IValue::VK_TEXTURE || !resource->get_value())
      continue;
    Handle<const ITexture> texture(
        transaction->access<ITexture>(resource->get_value()));
    Handle<const IImage> image(
        texture && texture->get_image()
            ? transaction->access<IImage>(texture->get_image())
            : nullptr);
    if (image && (image->is_animated() || image->is_uvtile()))
      throw std::runtime_error("Animated and tiled MDL images require a "
                               "tiled/time-aware bake profile");
  }
}
} // namespace ovr::mdl::detail
