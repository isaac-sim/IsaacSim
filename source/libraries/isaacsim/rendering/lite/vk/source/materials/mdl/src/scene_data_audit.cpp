// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "detail/scene_data_audit.h"
#include "detail/runtime.h"
#include <set>
#include <unordered_set>

namespace ovr::mdl::detail {
namespace {
struct SceneDataAudit {
  ITransaction* transaction;
  const ICompiled_material* material;
  const std::string& path;
  std::set<std::pair<std::string, mi::Size>> temporaries;
  std::unordered_set<std::string> functions;

  void visit(const IExpression* expression, const IFunction_definition* owner = nullptr,
             const std::string& ownerName = {}) {
    if (!expression) throw std::runtime_error("Missing MDL scene-data audit expression");
    if (expression->get_kind() == IExpression::EK_TEMPORARY) {
      Handle<const IExpression_temporary> temporary(
          expression->get_interface<IExpression_temporary>());
      const auto index = temporary->get_index();
      if (!temporaries.emplace(ownerName, index).second) return;
      Handle<const IExpression> value(owner ? owner->get_temporary(index) :
                                             material->get_temporary(index));
      visit(value.get(), owner, ownerName);
      return;
    }
    Handle<const IExpression_direct_call> call(
        expression->get_interface<IExpression_direct_call>());
    if (!call) return;
    Handle<const IFunction_definition> definition(
        transaction->access<IFunction_definition>(call->get_definition()));
    if (!definition) throw std::runtime_error("Missing MDL scene-data audit definition");
    const auto semantic = definition->get_semantic();
    if (semantic >= IFunction_definition::DS_INTRINSIC_SCENE_FIRST &&
        semantic <= IFunction_definition::DS_INTRINSIC_SCENE_LAST)
      throw UnsupportedSceneData(
          "MDL expression requires unsupported per-object scene data: " + path);
    Handle<const IExpression_list> arguments(call->get_arguments());
    for (mi::Size i = 0; i < arguments->get_size(); ++i) {
      Handle<const IExpression> value(arguments->get_expression(i));
      visit(value.get(), owner, ownerName);
    }
    if (semantic == IFunction_definition::DS_UNKNOWN &&
        functions.insert(call->get_definition()).second) {
      Handle<const IExpression> body(definition->get_body());
      if (body) visit(body.get(), definition.get(), call->get_definition());
      else if (material->get_referenced_scene_data_count())
        throw UnsupportedSceneData(
            "MDL expression cannot establish scene data independence of opaque function: " + path);
    }
  }
};
} // namespace

void auditSceneData(ITransaction* transaction,
                           const ICompiled_material* material,
                           const std::string& path) {
  // The SDK render-state mask does not include scene-data callbacks. Audit
  // only the selected expression, not unrelated channels of the material.
  Handle<const IExpression> expression(material->lookup_sub_expression(path.c_str()));
  SceneDataAudit audit{transaction, material, path, {}, {}};
  audit.visit(expression.get());
}
} // namespace ovr::mdl::detail
