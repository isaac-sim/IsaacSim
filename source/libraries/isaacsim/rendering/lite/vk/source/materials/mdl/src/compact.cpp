// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/compact.h"
#include "detail/runtime.h"
#include <cmath>
#include <string_view>
#include <unordered_map>
namespace ovr::mdl::detail {
namespace {
struct Unsupported {
  std::string reason;
};
struct Lowerer {
  ITransaction *transaction;
  const ICompiled_material *material;
  CompactStateProfile stateProfile;
  CompactGraph graph;
  std::unordered_map<mi::Size, unsigned> temporaries;
  [[noreturn]] void reject(std::string reason) {
    throw Unsupported{std::move(reason)};
  }
  std::string parameterName(mi::Size index) {
    const char *name = material->get_parameter_name(index);
    if (!name || !*name)
      reject("missing class parameter name");
    return name;
  }
  unsigned width(const IExpression *e) {
    Handle<const IType> t(e->get_type());
    t = t->skip_all_type_aliases();
    if (t->get_kind() == IType::TK_FLOAT || t->get_kind() == IType::TK_BOOL)
      return 1;
    if (t->get_kind() == IType::TK_COLOR)
      return 3;
    Handle<const IType_vector> v(t->get_interface<IType_vector>());
    if (v && v->get_size() >= 2 && v->get_size() <= 4) {
      Handle<const IType> element(v->get_element_type());
      if (element->get_kind() == IType::TK_FLOAT)
        return unsigned(v->get_size());
    }
    reject("unsupported value type");
  }
  Handle<const IValue> uniform(const IExpression *e, unsigned depth = 0,
                               bool staticUse = true) {
    if (!e || depth > 64)
      reject("invalid or deep uniform expression");
    if (e->get_kind() == IExpression::EK_CONSTANT) {
      Handle<const IExpression_constant> c(
          e->get_interface<IExpression_constant>());
      return Handle<const IValue>(c->get_value());
    }
    if (e->get_kind() == IExpression::EK_PARAMETER) {
      Handle<const IExpression_parameter> p(
          e->get_interface<IExpression_parameter>());
      if (staticUse)
        graph.staticParameters.push_back(parameterName(p->get_index()));
      return Handle<const IValue>(material->get_argument(p->get_index()));
    }
    if (e->get_kind() == IExpression::EK_TEMPORARY) {
      Handle<const IExpression_temporary> t(
          e->get_interface<IExpression_temporary>());
      Handle<const IExpression> x(material->get_temporary(t->get_index()));
      return uniform(x.get(), depth + 1, staticUse);
    }
    reject("sampling parameter is not a bound constant");
  }
  float scalar(const IValue *v) {
    Handle<const IValue_bool> b(v ? v->get_interface<IValue_bool>() : nullptr);
    if (b)
      return b->get_value() ? 1.f : 0.f;
    Handle<const IValue_float> f(v ? v->get_interface<IValue_float>()
                                   : nullptr);
    if (!f || !std::isfinite(f->get_value()))
      reject("non-finite or non-float constant");
    return f->get_value();
  }
  int integer(const IExpression *e) {
    auto v = uniform(e);
    Handle<const IValue_int> i(v ? v->get_interface<IValue_int>() : nullptr);
    if (i)
      return i->get_value();
    Handle<const IValue_enum> n(v ? v->get_interface<IValue_enum>() : nullptr);
    if (n)
      return n->get_value();
    reject("expected integer or enum constant");
  }
  std::array<float, 2> crop(const IExpression *e) {
    auto v = uniform(e);
    Handle<const IValue_compound> c(v ? v->get_interface<IValue_compound>()
                                      : nullptr);
    if (!c || c->get_size() != 2)
      reject("expected float2 crop");
    Handle<const IValue> a(c->get_value(0)), b(c->get_value(1));
    return {scalar(a.get()), scalar(b.get())};
  }
  unsigned push(CompactNode node) {
    if (graph.nodes.size() >= 128)
      reject("node budget exceeded");
    graph.nodes.push_back(node);
    return unsigned(graph.nodes.size() - 1);
  }
  unsigned lower(const IExpression *e, unsigned depth = 0) {
    if (!e || depth > 64)
      reject("invalid or deep expression");
    if (e->get_kind() == IExpression::EK_TEMPORARY) {
      Handle<const IExpression_temporary> t(
          e->get_interface<IExpression_temporary>());
      if (auto it = temporaries.find(t->get_index()); it != temporaries.end())
        return it->second;
      Handle<const IExpression> x(material->get_temporary(t->get_index()));
      const auto result = lower(x.get(), depth + 1);
      temporaries.emplace(t->get_index(), result);
      return result;
    }
    CompactNode node;
    node.components = width(e);
    if (e->get_kind() == IExpression::EK_CONSTANT ||
        e->get_kind() == IExpression::EK_PARAMETER) {
      auto v = uniform(e, 0, false);
      node.op = CompactOp::Constant;
      if (node.components == 1)
        node.value[0] = scalar(v.get());
      else {
        Handle<const IValue_compound> c(v ? v->get_interface<IValue_compound>()
                                          : nullptr);
        if (!c || c->get_size() != node.components)
          reject("constant width mismatch");
        for (unsigned i = 0; i < node.components; ++i) {
          Handle<const IValue> x(c->get_value(i));
          node.value[i] = scalar(x.get());
        }
      }
      const auto index = push(node);
      if (e->get_kind() == IExpression::EK_PARAMETER) {
        Handle<const IExpression_parameter> parameter(
            e->get_interface<IExpression_parameter>());
        graph.parameters.push_back({index, parameterName(parameter->get_index())});
      }
      return index;
    }
    Handle<const IExpression_direct_call> call(
        e->get_interface<IExpression_direct_call>());
    if (!call)
      reject("unsupported expression kind");
    Handle<const IFunction_definition> def(
        transaction->access<IFunction_definition>(call->get_definition()));
    if (!def)
      reject("missing function definition");
    Handle<const IExpression_list> args(call->get_arguments());
    const auto sem = def->get_semantic();
    using F = IFunction_definition;
    auto argument = [&](unsigned i) {
      return Handle<const IExpression>(args->get_expression(mi::Size(i)));
    };
    auto named = [&](const char *name) {
      return Handle<const IExpression>(args->get_expression(name));
    };
    if (sem == F::DS_LOGICAL_AND || sem == F::DS_LOGICAL_OR ||
        sem == F::DS_LOGICAL_NOT) {
      const unsigned count = sem == F::DS_LOGICAL_NOT ? 1 : 2;
      if (node.components != 1 || args->get_size() != count)
        reject("unsupported logical expression shape");
      const auto lhs = lower(argument(0).get(), depth + 1);
      const auto rhs = count == 2 ? lower(argument(1).get(), depth + 1) : lhs;
      if (graph.nodes[lhs].components != 1 || graph.nodes[rhs].components != 1)
        reject("unsupported logical operand shape");
      // MDL boolean values are represented as exact scalar zero/one. Reuse
      // selection rather than floating-point arithmetic so unselected values
      // cannot contaminate the result. Compact graphs are pure expressions;
      // their existing evaluator may still compute both operands.
      const auto zero = push({CompactOp::Constant, 1, {}, {0}});
      const auto one = push({CompactOp::Constant, 1, {}, {1}});
      node.op = CompactOp::Select;
      node.inputs = sem == F::DS_LOGICAL_AND ? std::array<uint32_t,4>{lhs,rhs,zero}
                  : sem == F::DS_LOGICAL_OR ? std::array<uint32_t,4>{lhs,one,rhs}
                                           : std::array<uint32_t,4>{lhs,zero,one};
      return push(node);
    }
    if (sem == F::DS_TERNARY) {
      if (args->get_size() != 3)
        reject("invalid conditional expression");
      node.op = CompactOp::Select;
      for (unsigned i = 0; i < 3; ++i)
        node.inputs[i] = lower(argument(i).get(), depth + 1);
      if (graph.nodes[node.inputs[0]].components != 1 ||
          graph.nodes[node.inputs[1]].components != node.components ||
          graph.nodes[node.inputs[2]].components != node.components)
        reject("conditional result width mismatch");
      return push(node);
    }
    if (sem == F::DS_INTRINSIC_STATE_TEXTURE_COORDINATE) {
      if (args->get_size() != 1 || integer(argument(0).get()) != 0)
        reject("unsupported texture coordinate space");
      node.op = CompactOp::Coordinate;
      return push(node);
    }
    if (sem == F::DS_ARRAY_INDEX) {
      if (args->get_size() != 2)
        reject("invalid component access");
      node.op = CompactOp::Component;
      node.inputs[0] = lower(argument(0).get(), depth + 1);
      const int index = integer(argument(1).get());
      if (index < 0 ||
          unsigned(index) >= graph.nodes[node.inputs[0]].components)
        reject("component out of bounds");
      node.auxiliary = unsigned(index);
      return push(node);
    }
    if (sem == F::DS_INTRINSIC_TEX_LOOKUP_FLOAT ||
        sem == F::DS_INTRINSIC_TEX_LOOKUP_FLOAT2 ||
        sem == F::DS_INTRINSIC_TEX_LOOKUP_FLOAT3 ||
        sem == F::DS_INTRINSIC_TEX_LOOKUP_FLOAT4 ||
        sem == F::DS_INTRINSIC_TEX_LOOKUP_COLOR) {
      auto tex = uniform(named("tex").get());
      Handle<const IValue_texture> t(tex ? tex->get_interface<IValue_texture>()
                                         : nullptr);
      if (!t || !t->get_value() || !*t->get_value())
        reject("invalid texture reference");
      Handle<const IType_texture> type(t->get_type());
      if (!type || type->get_shape() != IType_texture::TS_2D)
        reject("non-2D texture");
      if (scalar(uniform(named("frame").get()).get()) != 0)
        reject("nonzero texture frame");
      CompactTexture sample;
      sample.name = t->get_value();
      Handle<const ITexture> texture(
          transaction->access<ITexture>(sample.name.c_str()));
      if (!texture || !texture->get_image())
        reject("missing texture image");
      Handle<const IImage> image(
          transaction->access<IImage>(texture->get_image()));
      if (!image || image->is_animated() || image->is_uvtile())
        reject("animated or tiled texture");
      sample.gamma = texture->get_effective_gamma(0, 0);
      if (!std::isfinite(sample.gamma) || sample.gamma <= 0)
        reject("invalid texture gamma");
      const int u = integer(named("wrap_u").get()),
                v = integer(named("wrap_v").get());
      if (u < 0 || u > 3 || v < 0 || v > 3)
        reject("unknown wrap mode");
      sample.wrapU = unsigned(u);
      sample.wrapV = unsigned(v);
      sample.cropU = crop(named("crop_u").get());
      sample.cropV = crop(named("crop_v").get());
      node.inputs[0] = lower(named("coord").get(), depth + 1);
      if (graph.nodes[node.inputs[0]].components != 2)
        reject("non-float2 coordinates");
      if (graph.textures.size() >= 16)
        reject("texture sample budget exceeded");
      node.op = CompactOp::Texture;
      node.auxiliary = unsigned(graph.textures.size());
      graph.textures.push_back(std::move(sample));
      return push(node);
    }
    // Public helper emitted by this SDK's ue4 distiller. Its exact signature
    // denotes saturate(w1/w2), then (w1*r1+w2*r2)/(w1+w2), or zero when
    // the sum is <= 1e-5. Do not simplify away the zero-weight case.
    const std::string_view function = def->get_mdl_name();
    if (stateProfile == CompactStateProfile::CanonicalTangentNormal) {
      if (function == "::state::normal()") {
        if (node.components != 3 || args->get_size() != 0)
          reject("invalid normal state");
        node.op = CompactOp::Constant;
        node.value = {0, 0, 1, 0};
        return push(node);
      }
      if (function == "::state::texture_tangent_u(int)" ||
          function == "::state::texture_tangent_v(int)") {
        if (node.components != 3 || args->get_size() != 1 ||
            integer(argument(0).get()) != 0)
          reject("unsupported tangent coordinate space");
        node.op = CompactOp::Constant;
        node.value = function == "::state::texture_tangent_u(int)"
            ? std::array<float, 4>{1, 0, 0, 0}
            : std::array<float, 4>{0, 1, 0, 0};
        return push(node);
      }
    }
    if (function ==
            "::nvidia::distilling_support::average(float,color,float,color)" ||
        function ==
            "::nvidia::distilling_support::average(float,float,float,float)") {
      const unsigned valueWidth = function ==
              "::nvidia::distilling_support::average(float,float,float,float)"
          ? 1u : 3u;
      if (args->get_size() != 4 || node.components != valueWidth)
        reject("invalid weighted average");
      node.op = CompactOp::NormalizedAverage;
      for (unsigned i = 0; i < 4; ++i) {
        node.inputs[i] = lower(argument(i).get(), depth + 1);
        if (graph.nodes[node.inputs[i]].components !=
            (i % 2 ? valueWidth : 1u))
          reject("weighted average operand type mismatch");
      }
      return push(node);
    }
    // The distiller defines this as r1 > r2 ? r2 : r1 for finite roughness.
    // Both arguments and the result are scalar, so the existing minimum op
    // represents it without a material-specific shader path.
    if (function ==
        "::nvidia::distilling_support::combine_anisotropic_roughness(float,float)") {
      if (args->get_size() != 2 || node.components != 1)
        reject("invalid anisotropic roughness combination");
      node.op = CompactOp::Minimum;
      for (unsigned i = 0; i < 2; ++i) {
        node.inputs[i] = lower(argument(i).get(), depth + 1);
        if (graph.nodes[node.inputs[i]].components != 1)
          reject("anisotropic roughness operand type mismatch");
      }
      return push(node);
    }
    unsigned count = 0;
    switch (sem) {
    case F::DS_PLUS:
      node.op = CompactOp::Add;
      count = 2;
      break;
    case F::DS_MINUS:
      node.op = CompactOp::Subtract;
      count = 2;
      break;
    case F::DS_MULTIPLY:
      node.op = CompactOp::Multiply;
      count = 2;
      break;
    case F::DS_DIVIDE:
      node.op = CompactOp::Divide;
      count = 2;
      break;
    case F::DS_INTRINSIC_MATH_DOT:
      node.op = CompactOp::Dot;
      count = 2;
      break;
    case F::DS_LESS:
      node.op = CompactOp::Less;
      count = 2;
      break;
    case F::DS_LESS_OR_EQUAL:
      node.op = CompactOp::LessEqual;
      count = 2;
      break;
    case F::DS_GREATER:
      node.op = CompactOp::Greater;
      count = 2;
      break;
    case F::DS_GREATER_OR_EQUAL:
      node.op = CompactOp::GreaterEqual;
      count = 2;
      break;
    case F::DS_EQUAL:
      node.op = CompactOp::Equal;
      count = 2;
      break;
    case F::DS_NOT_EQUAL:
      node.op = CompactOp::NotEqual;
      count = 2;
      break;
    case F::DS_INTRINSIC_MATH_MIN:
      node.op = CompactOp::Minimum;
      count = 2;
      break;
    case F::DS_INTRINSIC_MATH_MAX:
      node.op = CompactOp::Maximum;
      count = 2;
      break;
    case F::DS_INTRINSIC_MATH_LERP:
      node.op = CompactOp::Lerp;
      count = 3;
      break;
    case F::DS_INTRINSIC_MATH_SATURATE:
      node.op = CompactOp::Saturate;
      count = 1;
      break;
    case F::DS_INTRINSIC_MATH_NORMALIZE:
      node.op = CompactOp::Normalize3;
      count = 1;
      break;
    case F::DS_INTRINSIC_MATH_SQRT:
      node.op = CompactOp::SquareRoot;
      count = 1;
      break;
    case F::DS_CONV_CONSTRUCTOR:
    case F::DS_ELEM_CONSTRUCTOR:
      node.op = CompactOp::Construct;
      count = unsigned(args->get_size());
      break;
    default:
      reject(std::string("unsupported function: ") + def->get_mdl_name());
    }
    if (!count || count > 4 || args->get_size() != count)
      reject("unsupported arity");
    for (unsigned i = 0; i < count; ++i)
      node.inputs[i] = lower(argument(i).get(), depth + 1);
    if (node.op == CompactOp::Less || node.op == CompactOp::LessEqual ||
        node.op == CompactOp::Greater || node.op == CompactOp::GreaterEqual ||
        node.op == CompactOp::Equal || node.op == CompactOp::NotEqual) {
      if (node.components != 1 || graph.nodes[node.inputs[0]].components != 1 ||
          graph.nodes[node.inputs[1]].components != 1)
        reject("unsupported scalar comparison");
    } else if (node.op == CompactOp::Dot) {
      const auto n = graph.nodes[node.inputs[0]].components;
      if (node.components != 1 || n < 2 ||
          n != graph.nodes[node.inputs[1]].components)
        reject("dot product shape mismatch");
    } else if (node.op == CompactOp::Normalize3) {
      if (node.components != 3 || graph.nodes[node.inputs[0]].components != 3)
        reject("unsupported normalization width");
    } else if (node.op == CompactOp::Construct) {
      if (count == 1) {
        const auto n = graph.nodes[node.inputs[0]].components;
        if (n != 1 && n != node.components)
          reject("unsupported conversion");
      } else {
        if (count != node.components)
          reject("constructor width mismatch");
        for (unsigned i = 0; i < count; ++i)
          if (graph.nodes[node.inputs[i]].components != 1)
            reject("non-scalar constructor operand");
      }
      node.auxiliary = count;
    } else
      for (unsigned i = 0; i < count; ++i) {
        const auto n = graph.nodes[node.inputs[i]].components;
        if (n != 1 && n != node.components)
          reject("arithmetic width mismatch");
      }
    return push(node);
  }
};
} // namespace
CompactGraph lowerCompact(ITransaction *transaction,
                          const ICompiled_material *material,
                          const std::string &path,
                          CompactStateProfile stateProfile) {
  if (stateProfile == CompactStateProfile::CanonicalTangentNormal &&
      !std::string_view(path).ends_with(".normal")) {
    CompactGraph result;
    result.unsupported = "canonical tangent state requires a normal output";
    return result;
  }
  Lowerer lowerer{transaction, material, stateProfile, {}, {}};
  try {
    Handle<const IExpression> e(material->lookup_sub_expression(path.c_str()));
    lowerer.graph.output = lowerer.lower(e.get());
    return std::move(lowerer.graph);
  } catch (const Unsupported &failure) {
    CompactGraph result;
    result.unsupported = failure.reason;
    return result;
  }
}
} // namespace ovr::mdl::detail
