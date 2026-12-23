// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/color_bake.h"
#include "detail/runtime.h"

namespace ovr::mdl::detail {
namespace {
bool constantFactor(const IExpression *expression,
                    std::array<float, 4> &factor) {
  Handle<const IExpression_constant> constant(
      expression->get_interface<IExpression_constant>());
  if (!constant)
    return false;
  Handle<const IValue> value(constant->get_value());
  if (value->get_kind() == IValue::VK_FLOAT) {
    Handle<const IValue_float> scalar(value->get_interface<IValue_float>());
    factor = {scalar->get_value(), scalar->get_value(), scalar->get_value(), 1};
    return true;
  }
  Handle<const IValue_compound> compound(
      value->get_interface<IValue_compound>());
  if (!compound || compound->get_size() != 3)
    return false;
  factor[3] = 1;
  for (mi::Size i = 0; i < 3; ++i) {
    Handle<const IValue_float> component(compound->get_value<IValue_float>(i));
    if (!component)
      return false;
    factor[i] = component->get_value();
  }
  return true;
}
IFunction_definition::Semantics semantic(ITransaction *transaction,
                                         const ICompiled_material *material,
                                         const std::string &path) {
  Handle<const IExpression_direct_call> call(
      material->lookup_sub_expression<IExpression_direct_call>(path.c_str()));
  Handle<const IFunction_definition> definition(
      call ? transaction->access<IFunction_definition>(call->get_definition())
           : nullptr);
  return definition ? definition->get_semantic()
                    : IFunction_definition::DS_UNKNOWN;
}
bool complementary(ITransaction *transaction,
                   const ICompiled_material *material,
                   const std::string &path) {
  if (semantic(transaction, material, path + ".w1") !=
          IFunction_definition::DS_INTRINSIC_MATH_SATURATE ||
      semantic(transaction, material, path + ".w2") !=
          IFunction_definition::DS_MINUS)
    return false;
  Handle<const IExpression_constant> one(
      material->lookup_sub_expression<IExpression_constant>(
          (path + ".w2.x").c_str()));
  Handle<const IValue_float> scalar(one ? one->get_value<IValue_float>()
                                        : nullptr);
  Handle<const IExpression> operand(
      material->lookup_sub_expression((path + ".w2.y").c_str()));
  return scalar && scalar->get_value() == 1.f && operand &&
         material->get_sub_expression_hash((path + ".w1").c_str()) ==
             material->get_sub_expression_hash((path + ".w2.y").c_str());
}
void collect(ITransaction *transaction, const ICompiled_material *material,
             std::string path, std::vector<std::string> &paths,
             unsigned depth) {
  for (; depth < 64; ++depth) {
    const auto step = colorBakeStep(transaction, material, path);
    if (step.kind == ColorBakeStep::Value)
      break;
    if (step.kind == ColorBakeStep::Average) {
      collect(transaction, material, step.child, paths, depth + 1);
      paths.push_back(path + ".w1");
      if (!step.complementaryWeights)
        paths.push_back(path + ".w2");
      return;
    }
    // A clamp always evaluates its child first. Whether its own callable is
    // needed depends on those samples; leave that conditional SDK fallback
    // lazy.
    path = step.child;
  }
  paths.push_back(std::move(path));
}
} // namespace

ColorBakeStep colorBakeStep(ITransaction *transaction,
                            const ICompiled_material *material,
                            const std::string &path) {
  Handle<const IExpression> expression(
      material->lookup_sub_expression(path.c_str()));
  while (expression && expression->get_kind() == IExpression::EK_TEMPORARY) {
    Handle<const IExpression_temporary> temp(
        expression->get_interface<IExpression_temporary>());
    expression = material->get_temporary(temp->get_index());
  }
  Handle<const IExpression_direct_call> call(
      expression ? expression->get_interface<IExpression_direct_call>()
                 : nullptr);
  if (!call)
    return {};
  Handle<const IFunction_definition> definition(
      transaction->access<IFunction_definition>(call->get_definition()));
  Handle<const IExpression_list> args(call->get_arguments());
  const auto sem = definition->get_semantic();
  const std::string function = definition->get_mdl_name();
  if (function ==
          "::nvidia::distilling_support::average(float,color,float,color)" &&
      material->get_sub_expression_hash((path + ".r1").c_str()) ==
          material->get_sub_expression_hash((path + ".r2").c_str()))
    return {ColorBakeStep::Average,
            path + ".r1",
            {1, 1, 1, 1},
            complementary(transaction, material, path)};
  if (sem == IFunction_definition::DS_INTRINSIC_MATH_SATURATE &&
      args->get_size() == 1)
    return {ColorBakeStep::Saturate, path + "." + args->get_name(0)};
  if (sem == IFunction_definition::DS_MULTIPLY && args->get_size() == 2) {
    for (mi::Size i = 0; i < 2; ++i) {
      Handle<const IExpression> argument(args->get_expression(i));
      ColorBakeStep result;
      if (constantFactor(argument.get(), result.factor)) {
        result.kind = ColorBakeStep::Factor;
        result.child = path + "." + args->get_name(1 - i);
        return result;
      }
    }
  }
  if (sem == IFunction_definition::DS_CONV_CONSTRUCTOR &&
      args->get_size() == 1) {
    Handle<const IType> type(definition->get_return_type());
    Handle<const IExpression> input(args->get_expression(mi::Size(0)));
    Handle<const IType_vector> inputType(input->get_type<IType_vector>());
    if (type->get_kind() == IType::TK_COLOR && inputType &&
        inputType->get_size() == 3)
      return {ColorBakeStep::Convert, path + "." + args->get_name(0)};
  }
  return {};
}
std::vector<std::string> colorBakeInputs(ITransaction *transaction,
                                         const ICompiled_material *material,
                                         const std::string &path) {
  std::vector<std::string> result;
  collect(transaction, material, path, result, 0);
  return result;
}
} // namespace ovr::mdl::detail
