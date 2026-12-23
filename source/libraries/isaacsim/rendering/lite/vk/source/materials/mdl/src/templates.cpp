// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/runtime.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>

namespace ovr::mdl::detail {
namespace {
struct TemplateProfile {
  bool enabled = std::getenv("OVR_MDL_PROFILE") != nullptr;
  bool hit{}, success{};
  unsigned phase{};
  double elapsed[3]{};
  double now() const {
    return enabled ? std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now().time_since_epoch()).count() : 0.;
  }
  double last = now();
  void next() {
    if (enabled) {
      const auto end = now();
      elapsed[phase] += end - last;
      last = end;
    }
    ++phase;
  }
  ~TemplateProfile() {
    if (!enabled) return;
    elapsed[phase] += now() - last;
    std::fprintf(stderr, "OVR MDL template hit=%d success=%d class=%.3f "
                 "lookup-build=%.3f bind-compile=%.3f ms\n",
                 int(hit), int(success), elapsed[0], elapsed[1], elapsed[2]);
  }
};
void retireModule(ITransaction *transaction, const std::string &name) {
  if (name.empty())
    return;
  std::vector<std::string> definitions;
  {
    Handle<const IModule> module(transaction->access<IModule>(name.c_str()));
    if (module) {
      for (mi::Size i = 0; i < module->get_material_count(); ++i)
        definitions.emplace_back(module->get_material(i));
      for (mi::Size i = 0; i < module->get_function_count(); ++i)
        definitions.emplace_back(module->get_function(i));
    }
  }
  for (const auto &definition : definitions)
    transaction->remove(definition.c_str());
  transaction->remove(name.c_str());
}
bool exportable(ITransaction *transaction, const IExpression *expression) {
  Handle<const IExpression_direct_call> call(
      expression->get_interface<IExpression_direct_call>());
  if (!call)
    return true;
  Handle<const IFunction_definition> definition(
      transaction->access<IFunction_definition>(call->get_definition()));
  if (!definition || !definition->is_exported())
    return false;
  Handle<const IExpression_list> arguments(call->get_arguments());
  for (mi::Size i = 0; i < arguments->get_size(); ++i) {
    Handle<const IExpression> argument(arguments->get_expression(i));
    if (!exportable(transaction, argument.get()))
      return false;
  }
  return true;
}
// Project the channels selected by Baker::surface into a material before SDK
// evaluator construction. Keep the original expressions (including tint
// weights), parameters and temporaries; SDK compilation removes unreachable
// outputs. Unsupported surface shapes retain the existing instance-distillation
// fallback.
Handle<const IExpression_direct_call> projectMinimalMaterial(
    INeuray *neuray, ITransaction *transaction,
    const ICompiled_material *distilled, IExpression_factory *expressions,
    IMdl_execution_context *context, DistillationCache &cache) {
  auto resolve = [&](const std::string &path) {
    Handle<const IExpression> value(
        distilled->lookup_sub_expression(path.c_str()));
    while (value && value->get_kind() == IExpression::EK_TEMPORARY) {
      Handle<const IExpression_temporary> temp(
          value->get_interface<IExpression_temporary>());
      value = distilled->get_temporary(temp->get_index());
    }
    return value;
  };
  auto semantic = [&](const std::string &path) {
    auto expression = resolve(path);
    Handle<const IExpression_direct_call> call(
        expression ? expression->get_interface<IExpression_direct_call>()
                   : nullptr);
    Handle<const IFunction_definition> definition(
        call ? transaction->access<IFunction_definition>(call->get_definition())
             : nullptr);
    return definition ? definition->get_semantic()
                      : IFunction_definition::DS_UNKNOWN;
  };
  std::string path = "surface.scattering", tint;
  if (semantic(path) ==
      IFunction_definition::DS_INTRINSIC_DF_CUSTOM_CURVE_LAYER)
    path += ".base";
  if (semantic(path) == IFunction_definition::DS_INTRINSIC_DF_WEIGHTED_LAYER)
    path += ".layer";
  if (semantic(path) == IFunction_definition::DS_INTRINSIC_DF_NORMALIZED_MIX) {
    tint = path + ".components.value1.component.tint";
    path += ".components.value0.component";
  }
  if (semantic(path) ==
      IFunction_definition::DS_INTRINSIC_DF_CUSTOM_CURVE_LAYER)
    path += ".base";
  if (tint.empty())
    tint = path + ".tint";
  auto color = resolve(tint), opacity = resolve("geometry.cutout_opacity");
  if (!color || !opacity) {
    return {};
  }
  if (cache.minimalModule.empty()) {
    for (;;) {
      auto name =
          "mdl::ovr_minimal_projection_" + std::to_string(++cache.nextId);
      Handle<const mi::base::IInterface> existing(
          transaction->access(name.c_str()));
      if (!existing) {
        cache.minimalModule = std::move(name);
        break;
      }
    }
  }
  Handle<const IModule> helper(
      transaction->access<IModule>(cache.minimalModule.c_str()));
  if (!helper) {
    auto imports = api<IMdl_impexp_api>(neuray);
    constexpr const char *source = R"(mdl 1.3;
import df::*;
export material project(color tint, float opacity) = material(
  surface: material_surface(scattering: df::diffuse_reflection_bsdf(tint: tint)),
  geometry: material_geometry(cutout_opacity: opacity));
)";
    if (imports->load_module_from_string(transaction,
                                         cache.minimalModule.substr(3).c_str(),
                                         source, context) < 0)
      fail("Cannot load minimal material projection", context);
    helper = transaction->access<IModule>(cache.minimalModule.c_str());
    if (!helper || helper->get_material_count() != 1)
      throw std::runtime_error("Minimal projection module is unavailable");
  }
  Handle<IExpression_list> args(expressions->create_expression_list());
  args->add_expression("tint", color.get());
  args->add_expression("opacity", opacity.get());
  mi::Sint32 status = 0;
  Handle<const IExpression_direct_call> body;
  body = expressions->create_direct_call(helper->get_material(0), args.get(),
                                         &status);
  if (!body || status) {
    return {};
  }
  return body;
}
} // namespace
void retireDistilledTemplates(ITransaction *transaction, DistillationCache &cache) {
  for (const auto &name : cache.retired)
    retireModule(transaction, name);
  cache.retired.clear();
}
Handle<const ICompiled_material>
prepareDistilledTemplate(INeuray *neuray, ITransaction *transaction,
                         const IMaterial_instance *instance,
                         IMdl_execution_context *context,
                         DistillationCache &cache, bool minimal,
                         bool classResult,
                         std::unordered_map<std::string, std::string> *parameterNames) {
  TemplateProfile profile;
  if (!cache.deferRetirement)
    retireDistilledTemplates(transaction, cache);
  Handle<const ICompiled_material> compiled(instance->create_compiled_material(
      IMaterial_instance::CLASS_COMPILATION, context));
  if (!compiled || context->get_error_messages_count())
    return {};
  profile.next();
  std::string key = (minimal ? "minimal:" : "full:") + hash(compiled.get());
  // Names need not participate in the semantic hash. Include them so the
  // distilled-to-source parameter mapping stays valid across source graphs.
  for (mi::Size i = 0; i < compiled->get_parameter_count(); ++i) {
    std::string name = compiled->get_parameter_name(i);
    key += ":" + std::to_string(name.size()) + ":" + name;
  }
  auto factory = api<IMdl_factory>(neuray);
  Handle<IExpression_factory> expressions(
      factory->create_expression_factory(transaction));
  auto found = cache.entries.find(key);
  profile.hit = found != cache.entries.end();
  auto remember = [&](DistillationCache::Entry entry) {
    if (cache.entries.size() >= 64) {
      auto oldest = std::min_element(cache.entries.begin(), cache.entries.end(),
                                     [](const auto &a, const auto &b) {
                                       return a.second.used < b.second.used;
                                     });
      if (cache.deferRetirement)
        cache.retired.push_back(oldest->second.module);
      else
        retireModule(transaction, oldest->second.module);
      cache.entries.erase(oldest);
    }
    entry.used = ++cache.clock;
    return cache.entries.emplace(key, std::move(entry)).first;
  };
  if (found == cache.entries.end()) {
    auto distiller = api<IMdl_distiller_api>(neuray);
    mi::Sint32 status{};
    Handle<const ICompiled_material> distilled(
        distiller->distill_material(compiled.get(), "ue4", nullptr, &status));
    if (!distilled || status) {
      remember({});
      return {};
    }
    DistillationCache::Entry entry;
    // Private helper calls are legal in a compiled graph but cannot be
    // exported through a new module. Keep ordinary instance distillation.
    Handle<const IExpression_direct_call> body(distilled->get_body());
    if (minimal) {
      body = projectMinimalMaterial(neuray, transaction, distilled.get(),
                                    expressions.get(), context, cache);
      if (!body) {
        remember({});
        return {};
      }
    }
    bool canExport = exportable(transaction, body.get());
    for (mi::Size i = 0; canExport && i < distilled->get_temporary_count();
         ++i) {
      Handle<const IExpression> expression(distilled->get_temporary(i));
      canExport = exportable(transaction, expression.get());
    }
    if (!canExport) {
      remember({});
      return {};
    }
    for (;;) {
      entry.module = "mdl::ovr_distilled_" + std::to_string(++cache.nextId);
      Handle<const mi::base::IInterface> existing(
          transaction->access(entry.module.c_str()));
      if (!existing)
        break;
    }
    Handle<IType_factory> types(factory->create_type_factory(transaction));
    Handle<IType_list> parameters(types->create_type_list());
    Handle<IExpression_list> defaults(expressions->create_expression_list());
    Handle<IExpression_list> temporaries(expressions->create_expression_list());
    for (mi::Size i = 0; i < distilled->get_parameter_count(); ++i) {
      const std::string sourceName = distilled->get_parameter_name(i);
      mi::Size sourceIndex = 0;
      for (; sourceIndex < compiled->get_parameter_count(); ++sourceIndex)
        if (sourceName == compiled->get_parameter_name(sourceIndex))
          break;
      if (sourceIndex == compiled->get_parameter_count()) {
        remember({});
        return {};
      }
      entry.arguments.push_back(sourceIndex);
      const auto name = "p" + std::to_string(i);
      Handle<const IValue> value(distilled->get_argument(i));
      Handle<const IType> type(value->get_type());
      Handle<const IType_alias> uniform(
          types->create_alias(type.get(), IType::MK_UNIFORM, nullptr));
      Handle<const IExpression_constant> expression(
          expressions->create_constant(value.get()));
      if (!uniform || !expression ||
          parameters->add_type(name.c_str(), uniform.get()) != 0 ||
          defaults->add_expression(name.c_str(), expression.get()) != 0)
        throw std::runtime_error("Cannot describe distilled MDL parameter");
    }
    for (mi::Size i = 0; i < distilled->get_temporary_count(); ++i) {
      Handle<const IExpression> expression(distilled->get_temporary(i));
      if (temporaries->add_expression(("t" + std::to_string(i)).c_str(),
                                      expression.get()) != 0)
        throw std::runtime_error("Cannot describe distilled MDL temporary");
    }
    Handle<IMdl_module_builder> builder(factory->create_module_builder(
        transaction, entry.module.c_str(), MDL_VERSION_1_3, MDL_VERSION_LATEST,
        context));
    if (!builder ||
        builder->add_function("prepared", body.get(), temporaries.get(),
                              parameters.get(), defaults.get(), nullptr,
                              nullptr, nullptr, true, true, IType::MK_NONE,
                              context) != 0 ||
        context->get_error_messages_count()) {
      builder = nullptr;
      retireModule(transaction, entry.module);
      remember({});
      return {};
    }
    builder = nullptr;
    found = remember(std::move(entry));
  }
  profile.next();
  auto &entry = found->second;
  entry.used = ++cache.clock;
  if (entry.module.empty())
    return {};
  Handle<const IModule> module(
      transaction->access<IModule>(entry.module.c_str()));
  if (!module || module->get_material_count() != 1)
    throw std::runtime_error("Distilled MDL template is unavailable");
  Handle<const IFunction_definition> definition(
      transaction->access<IFunction_definition>(module->get_material(0)));
  Handle<IExpression_list> arguments(expressions->create_expression_list());
  for (size_t i = 0; i < entry.arguments.size(); ++i) {
    Handle<const IValue> value(compiled->get_argument(entry.arguments[i]));
    Handle<const IExpression_constant> expression(
        expressions->create_constant(value.get()));
    if (!expression ||
        arguments->add_expression(("p" + std::to_string(i)).c_str(),
                                  expression.get()) != 0)
      throw std::runtime_error("Cannot bind distilled MDL parameter");
  }
  mi::Sint32 status{};
  Handle<IFunction_call> call(
      definition->create_function_call(arguments.get(), &status));
  if (!call || status)
    return {};
  Handle<const IMaterial_instance> prepared(
      call->get_interface<IMaterial_instance>());
  Handle<const ICompiled_material> result(prepared->create_compiled_material(
      classResult ? IMaterial_instance::CLASS_COMPILATION
                  : IMaterial_instance::DEFAULT_OPTIONS, context));
  if (!result || context->get_error_messages_count())
    return {};
  if (parameterNames) {
    parameterNames->clear();
    for (size_t i = 0; i < entry.arguments.size(); ++i) {
      const char *sourceName = compiled->get_parameter_name(entry.arguments[i]);
      if (!sourceName || !*sourceName)
        throw std::runtime_error("Missing source MDL parameter name");
      parameterNames->emplace("p" + std::to_string(i), sourceName);
    }
  }
  profile.success = true;
  return result;
}
} // namespace ovr::mdl::detail
