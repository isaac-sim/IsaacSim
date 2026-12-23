// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <cctype>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <algorithm>
#include "detail/compact.h"
#include "detail/baker.h"
#include "detail/bake_programs.h"
#include "detail/images.h"
#include "detail/profile.h"
#include "detail/program.h"
#include "detail/runtime.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <type_traits>
#include <variant>
#if defined(_WIN32)
#include <process.h>
#else
#include <unistd.h>
#endif

namespace ovr::mdl {
namespace {
// An image whose bytes disagree with its extension, as a symlink (or copy)
// named for the content in the alias cache; empty if the content is not a
// recognized format or already matches. OVR_MDL_TEXTURE_ALIAS_DIR overrides
// $XDG_CACHE_HOME/ovr/texture-alias (default ~/.cache/ovr/texture-alias).
std::filesystem::path contentNamedAlias(const std::filesystem::path &path) {
  unsigned char magic[8]{};
  {
    std::ifstream file(path, std::ios::binary);
    if (!file.read(reinterpret_cast<char *>(magic), sizeof(magic))) return {};
  }
  const char *format = nullptr;
  if (magic[0] == 0x89 && magic[1] == 'P' && magic[2] == 'N' && magic[3] == 'G') format = ".png";
  else if (magic[0] == 0xff && magic[1] == 0xd8 && magic[2] == 0xff) format = ".jpg";
  else if (magic[0] == 0x76 && magic[1] == 0x2f && magic[2] == 0x31 && magic[3] == 0x01) format = ".exr";
  else if ((magic[0] == 'I' && magic[1] == 'I' && magic[2] == 42 && magic[3] == 0) ||
           (magic[0] == 'M' && magic[1] == 'M' && magic[2] == 0 && magic[3] == 42)) format = ".tif";
  if (!format) return {};
  std::string extension = path.extension().string();
  for (auto &c : extension) c = char(std::tolower(static_cast<unsigned char>(c)));
  if (extension == format || (std::string(format) == ".jpg" && extension == ".jpeg") ||
      (std::string(format) == ".tif" && extension == ".tiff"))
    return {};
  std::filesystem::path directory;
  if (const char *configured = std::getenv("OVR_MDL_TEXTURE_ALIAS_DIR"); configured && *configured)
    directory = configured;
  else if (const char *cache = std::getenv("XDG_CACHE_HOME"); cache && *cache)
    directory = std::filesystem::path(cache) / "ovr" / "texture-alias";
  else if (const char *home = std::getenv("HOME"); home && *home)
    directory = std::filesystem::path(home) / ".cache" / "ovr" / "texture-alias";
  else
    return {};
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  const auto alias = directory / (std::to_string(std::hash<std::string>{}(path.string())) + format);
  if (std::filesystem::exists(alias, error)) return alias;
#if defined(_WIN32)
  const auto staging = alias.string() + "." + std::to_string(::_getpid());
#else
  const auto staging = alias.string() + "." + std::to_string(::getpid());
#endif
  std::filesystem::create_symlink(path, staging, error);
  if (error) {
    error.clear();
    std::filesystem::copy_file(path, staging, std::filesystem::copy_options::overwrite_existing, error);
    if (error) return {};
  }
  std::filesystem::rename(staging, alias, error);
  if (error) { std::filesystem::remove(staging, error); return std::filesystem::exists(alias) ? alias : std::filesystem::path{}; }
  return alias;
}

void addModulePath(IMdl_configuration *config,
                   const std::filesystem::path &path) {
  const auto name = path.string();
  // The SDK appends duplicates. Re-registering the same directory for every
  // material makes module-name resolution scan a steadily growing path list.
  // Consult the SDK's existing configuration rather than retain another cache.
  for (mi::Size i = 0; i < config->get_mdl_paths_length(); ++i) {
    Handle<const mi::IString> existing(config->get_mdl_path(i));
    if (existing && name == existing->get_c_str())
      return;
  }
  if (config->add_mdl_path(name.c_str()) != 0)
    throw std::runtime_error("Cannot add MDL search path: " + name);
}
Handle<const IFunction_definition> definition(INeuray *neuray,
                                              ITransaction *transaction,
                                              const MaterialSource &source,
                                              IMdl_execution_context *context,
                                              Dependencies &dependencies) {
  auto factory = api<IMdl_factory>(neuray);
  auto impexp = api<IMdl_impexp_api>(neuray);
  std::string name = source.module;
  std::filesystem::path filename;
  if (name.rfind("::", 0) != 0) {
    filename = std::filesystem::canonical(name);
    auto config = api<IMdl_configuration>(neuray);
    addModulePath(config.get(), filename.parent_path());
    addModulePath(config.get(), filename.root_path());
    Handle<const mi::IString> moduleName(impexp->get_mdl_module_name(
        filename.string().c_str(),
        IMdl_impexp_api::SEARCH_OPTION_USE_SHORTEST));
    if (!moduleName)
      throw std::runtime_error("Cannot name MDL module: " + filename.string());
    name = moduleName->get_c_str();
  }
  if (impexp->load_module(transaction, name.c_str(), context) < 0 ||
      context->get_error_messages_count())
    fail("Cannot load MDL module: " + name, context);
  Handle<const mi::IString> dbName(factory->get_db_module_name(name.c_str()));
  if (dbName &&
      dependencies.roots[dbName->get_c_str()] != dependencies.revision) {
    Handle<IModule> reload(transaction->edit<IModule>(dbName->get_c_str()));
    if (!reload || reload->reload(true, context) != 0 ||
        context->get_error_messages_count())
      fail("Cannot reload MDL module: " + name, context);
    dependencies.roots[dbName->get_c_str()] = dependencies.revision;
  }
  Handle<const IModule> module(
      dbName ? transaction->access<IModule>(dbName->get_c_str()) : nullptr);
  if (!module)
    fail("Cannot access MDL module: " + name, context);
  if (!filename.empty() &&
      (!module->get_filename() ||
       std::filesystem::canonical(module->get_filename()) != filename))
    throw std::runtime_error("MDL module name collision: " + filename.string() +
                             " resolves as " + name);
  Handle<const IFunction_definition> result;
  for (mi::Size i = 0;
       i < module->get_material_count() + module->get_function_count(); ++i) {
    const char *entry =
        i < module->get_material_count()
            ? module->get_material(i)
            : module->get_function(i - module->get_material_count());
    Handle<const IFunction_definition> candidate(
        transaction->access<IFunction_definition>(entry));
    if (candidate && (source.definition == candidate->get_mdl_simple_name() ||
                      source.definition == candidate->get_mdl_name())) {
      if (result)
        throw std::runtime_error("Ambiguous MDL definition: " +
                                 source.definition);
      result = candidate;
    }
  }
  if (!result) {
    // USD may name the definition by its signature without the module,
    // "OmniPBR(color,texture_2d,...)" (DSX: 2,237 shaders), possibly from an
    // older version of the module whose parameter list differs. Match the
    // unqualified signature, else the simple name when it is unique.
    const auto paren = source.definition.find('(');
    const std::string simple = source.definition.substr(0, paren);
    Handle<const IFunction_definition> bySimple;
    size_t simpleMatches = 0;
    for (mi::Size i = 0;
         i < module->get_material_count() + module->get_function_count(); ++i) {
      const char *entry =
          i < module->get_material_count()
              ? module->get_material(i)
              : module->get_function(i - module->get_material_count());
      Handle<const IFunction_definition> candidate(
          transaction->access<IFunction_definition>(entry));
      if (!candidate) continue;
      const std::string full = candidate->get_mdl_name() ? candidate->get_mdl_name() : "";
      const auto open = full.find('(');
      const auto qualifier = full.rfind("::", open);
      const std::string unqualified =
          qualifier == std::string::npos ? full : full.substr(qualifier + 2);
      if (paren != std::string::npos && unqualified == source.definition) {
        result = candidate;
        break;
      }
      if (candidate->get_mdl_simple_name() && simple == candidate->get_mdl_simple_name()) {
        bySimple = candidate;
        ++simpleMatches;
      }
    }
    if (!result && simpleMatches == 1) result = bySimple;
  }
  if (!result)
    throw std::runtime_error("MDL material not found: " + source.definition);
  std::unordered_set<std::string> seen;
  dependencies.record(transaction, dbName->get_c_str(), seen);
  dependencies.roots[dbName->get_c_str()] = dependencies.revision;
  return result;
}
Parameter parameter(const char *name, const IType *original) {
  Handle<const IType> type(original->skip_all_type_aliases());
  Parameter result;
  result.name = name;
  switch (type->get_kind()) {
  case IType::TK_BOOL:
    result.kind = ValueKind::Boolean;
    break;
  case IType::TK_INT:
    result.kind = ValueKind::Integer;
    break;
  case IType::TK_FLOAT:
    result.kind = ValueKind::Float;
    break;
  case IType::TK_DOUBLE:
    result.kind = ValueKind::Double;
    break;
  case IType::TK_STRING:
    result.kind = ValueKind::String;
    break;
  case IType::TK_COLOR:
    result.kind = ValueKind::Color;
    result.components = 3;
    break;
  case IType::TK_VECTOR: {
    Handle<const IType_vector> vector(type->get_interface<IType_vector>());
    Handle<const IType_atomic> element(vector->get_element_type());
    if (element->get_kind() == IType::TK_FLOAT ||
        element->get_kind() == IType::TK_DOUBLE) {
      result.kind = ValueKind::Vector;
      result.components = unsigned(vector->get_size());
    }
    break;
  }
  case IType::TK_TEXTURE:
    result.kind = ValueKind::Texture;
    break;
  case IType::TK_ENUM: {
    result.kind = ValueKind::Enum;
    Handle<const IType_enum> enumeration(type->get_interface<IType_enum>());
    for (mi::Size i = 0; i < enumeration->get_size(); ++i)
      result.enumValues.emplace_back(enumeration->get_value_name(i));
    break;
  }
  default:
    break;
  }
  return result;
}
void setNumeric(IValue *value, double number) {
  if (!std::isfinite(number))
    throw std::runtime_error("Non-finite MDL argument");
  switch (value->get_kind()) {
  case IValue::VK_BOOL: {
    if (number != 0 && number != 1)
      throw std::runtime_error("Invalid MDL Boolean argument");
    Handle<IValue_bool> v(value->get_interface<IValue_bool>());
    v->set_value(number != 0);
    break;
  }
  case IValue::VK_INT: {
    if (number != std::trunc(number) ||
        number < std::numeric_limits<int>::min() ||
        number > std::numeric_limits<int>::max())
      throw std::runtime_error("MDL integer argument out of range");
    Handle<IValue_int> v(value->get_interface<IValue_int>());
    v->set_value(int(number));
    break;
  }
  case IValue::VK_FLOAT: {
    if (std::abs(number) > std::numeric_limits<float>::max())
      throw std::runtime_error("MDL float argument out of range");
    Handle<IValue_float> v(value->get_interface<IValue_float>());
    v->set_value(float(number));
    break;
  }
  case IValue::VK_DOUBLE: {
    Handle<IValue_double> v(value->get_interface<IValue_double>());
    v->set_value(number);
    break;
  }
  default:
    throw std::runtime_error("Unsupported MDL numeric argument");
  }
}
void arguments(INeuray *neuray, ITransaction *transaction, IFunction_call *call,
               const MaterialSource &source,
               std::vector<std::string> &resources, Dependencies &dependencies,
               unsigned depth = 0) {
  if (depth > 64)
    throw std::runtime_error(
        "MDL connection graph exceeds depth limit (possible cycle)");
  auto factory = api<IMdl_factory>(neuray);
  Handle<IValue_factory> values(factory->create_value_factory(transaction));
  Handle<IExpression_factory> expressions(
      factory->create_expression_factory(transaction));
  Handle<const IType_list> types(call->get_parameter_types());
  for (const auto &[name, argument] : source.arguments) {
    Handle<const IType> type(types->get_type(name.c_str()));
    if (!type)
      throw std::runtime_error("Unknown MDL argument: " + name);
    if (argument.call) {
      Handle<IMdl_execution_context> context(
          factory->create_execution_context());
      auto def = definition(neuray, transaction, *argument.call, context.get(),
                            dependencies);
      mi::Sint32 status{};
      Handle<IFunction_call> nested(
          def->create_function_call(nullptr, &status));
      if (!nested || status)
        fail("Cannot instantiate MDL function connection: " + name,
             context.get());
      arguments(neuray, transaction, nested.get(), *argument.call, resources,
                dependencies, depth + 1);
      auto callName = "ovr::call::" + std::to_string(resources.size());
      if (transaction->store(nested.get(), callName.c_str()) != 0)
        throw std::runtime_error("Cannot store MDL connection");
      resources.push_back(callName);
      Handle<IExpression_call> expression(
          expressions->create_call(callName.c_str()));
      if (!expression ||
          call->set_argument(name.c_str(), expression.get()) != 0)
        throw std::runtime_error("MDL connection has incompatible type: " +
                                 name);
      continue;
    }
    auto descriptor = parameter(name.c_str(), type.get());
    if (descriptor.kind == ValueKind::Unsupported ||
        descriptor.kind != argument.kind)
      throw std::runtime_error("Unsupported or mismatched MDL argument type: " +
                               name);
    Handle<IValue> value(values->create(type.get()));
    if (argument.kind == ValueKind::Texture) {
      if (!std::isfinite(argument.gamma) || argument.gamma < 0)
        throw std::runtime_error("Invalid MDL texture gamma: " + name);
      Handle<IValue_texture> textureValue(
          value->get_interface<IValue_texture>());
      if (!argument.text.empty()) {
        auto path = std::filesystem::canonical(argument.text);
        float gamma = argument.gamma;
        if (gamma == 0) {
          Handle<const IExpression_list> defaults(call->get_arguments());
          Handle<const IExpression_constant> original(
              defaults->get_expression<IExpression_constant>(name.c_str()));
          Handle<const IValue_texture> originalValue(
              original ? original->get_value<IValue_texture>() : nullptr);
          Handle<const ITexture> originalTexture(
              originalValue && originalValue->get_value()
                  ? transaction->access<ITexture>(originalValue->get_value())
                  : nullptr);
          if (originalTexture)
            gamma = originalTexture->get_gamma();
        }
        const std::string key = path.string() + ":" + std::to_string(gamma);
        auto found = dependencies.textures.find(key);
        std::string textureName;
        Handle<const ITexture> existing(
            found != dependencies.textures.end()
                ? transaction->access<ITexture>(found->second.c_str())
                : nullptr);
        if (existing) {
          textureName = found->second;
          dependencies.refreshImage(transaction, existing->get_image());
        } else {
          Handle<IImage> image(transaction->create<IImage>("Image"));
          if (image->reset_file(path.string().c_str()) != 0) {
            // The image plugin picks its decoder by extension. DSX's cooling
            // arrows are PNG files named .jpg (528 materials), which RTX
            // renders: retry through an alias named for the content.
            const auto alias = contentNamedAlias(path);
            if (alias.empty() || image->reset_file(alias.string().c_str()) != 0)
              throw std::runtime_error("Cannot load MDL texture: " +
                                       path.string());
          }
          if (image->is_animated() || image->is_uvtile())
            throw std::runtime_error(
                "Animated and tiled MDL textures need a tiled bake profile: " +
                path.string());
          std::string imageName =
              "ovr::image::" + std::to_string(dependencies.textures.size());
          if (transaction->store(image.get(), imageName.c_str()) != 0)
            throw std::runtime_error("Cannot store MDL image");
          Handle<ITexture> texture(transaction->create<ITexture>("Texture"));
          texture->set_image(imageName.c_str());
          texture->set_gamma(gamma);
          textureName =
              "ovr::texture::" + std::to_string(dependencies.textures.size());
          if (transaction->store(texture.get(), textureName.c_str()) != 0)
            throw std::runtime_error("Cannot store MDL texture");
          dependencies.textures[key] = textureName;
          dependencies.images[imageName] = {path.string(), stamp(path)};
        }
        if (textureValue->set_value(textureName.c_str()) != 0)
          throw std::runtime_error("Cannot bind MDL texture");
      }
    } else if (argument.kind == ValueKind::String ||
               argument.kind == ValueKind::Enum) {
      int status = 0;
      if (argument.kind == ValueKind::Enum && !argument.numbers.empty()) {
        const double number = argument.numbers.front();
        if (argument.numbers.size() != 1 || !std::isfinite(number) ||
            number != std::trunc(number) ||
            number < std::numeric_limits<int>::min() ||
            number > std::numeric_limits<int>::max())
          throw std::runtime_error("Invalid MDL enum integer: " + name);
        status = set_value(value.get(), int(number));
      } else
        status = set_value(value.get(), argument.text.c_str());
      if (status != 0)
        throw std::runtime_error("Invalid MDL string/enum: " + name);
    } else {
      if (argument.numbers.size() != descriptor.components)
        throw std::runtime_error("Wrong MDL argument component count: " + name);
      if (descriptor.components == 1)
        setNumeric(value.get(), argument.numbers[0]);
      else {
        Handle<IValue_compound> compound(
            value->get_interface<IValue_compound>());
        for (mi::Size i = 0; i < descriptor.components; ++i) {
          Handle<IValue> element(compound->get_value(i));
          setNumeric(element.get(), argument.numbers[i]);
        }
      }
    }
    Handle<IExpression_constant> expression(
        expressions->create_constant(value.get()));
    if (call->set_argument(name.c_str(), expression.get()) != 0)
      throw std::runtime_error("Cannot set MDL argument: " + name);
  }
}
} // namespace
MaterialInfo Runtime::inspectDefaultMaterial(const std::string &moduleName,
                                             const std::string &materialName,
                                             const std::string &target) {
  std::lock_guard lock(impl_->mutex);
  auto *neuray = impl_->session.neuray.get();
  auto database = api<IDatabase>(neuray);
  Transaction transaction(database.get());
  auto dependencies = impl_->dependencies;
  auto result = [&] {
    auto factory = api<IMdl_factory>(neuray);
    Handle<IMdl_execution_context> context(factory->create_execution_context());
    auto def =
        definition(neuray, transaction.value.get(),
                   {moduleName, materialName, {}}, context.get(), dependencies);
    mi::Sint32 status{};
    Handle<IFunction_call> call(def->create_function_call(nullptr, &status));
    if (!call || status)
      fail("Cannot instantiate MDL material", context.get());
    Handle<const IMaterial_instance> instance(
        call->get_interface<IMaterial_instance>());
    if (!instance)
      fail("Definition is not an MDL material", context.get());
    Handle<ICompiled_material> compiled(instance->create_compiled_material(
        IMaterial_instance::DEFAULT_OPTIONS, context.get()));
    if (!compiled || context->get_error_messages_count())
      fail("Cannot compile MDL material", context.get());
    MaterialInfo result;
    result.definition = def->get_mdl_name();
    result.parameterCount = def->get_parameter_count();
    result.compiledHash = hash(compiled.get());
    if (!target.empty()) {
      auto distiller = api<IMdl_distiller_api>(neuray);
      Handle<const ICompiled_material> distilled(distiller->distill_material(
          compiled.get(), target.c_str(), nullptr, &status));
      if (!distilled || status)
        fail("Cannot distill MDL material to " + target, context.get());
      result.distilledHash = hash(distilled.get());
    }
    result.diagnostics = messages(context.get());
    return result;
  }();
  if (transaction.value->commit() != 0)
    throw std::runtime_error("MDL inspection transaction commit failed");
  impl_->dependencies = std::move(dependencies);
  return result;
}
std::vector<Parameter> Runtime::parameters(const MaterialSource &source) {
  std::lock_guard lock(impl_->mutex);
  auto *neuray = impl_->session.neuray.get();
  auto database = api<IDatabase>(neuray);
  Transaction transaction(database.get());
  auto dependencies = impl_->dependencies;
  auto result = [&] {
    auto factory = api<IMdl_factory>(neuray);
    Handle<IMdl_execution_context> context(factory->create_execution_context());
    auto def = definition(neuray, transaction.value.get(), source,
                          context.get(), dependencies);
    Handle<const IType_list> types(def->get_parameter_types());
    std::vector<Parameter> result;
    for (mi::Size i = 0; i < types->get_size(); ++i) {
      Handle<const IType> type(types->get_type(i));
      result.push_back(parameter(types->get_name(i), type.get()));
    }
    return result;
  }();
  if (transaction.value->commit() != 0)
    throw std::runtime_error("MDL parameter transaction commit failed");
  impl_->dependencies = std::move(dependencies);
  return result;
}
MaterialArtifact Runtime::compile(const MaterialSource &source,
                                  const BakeOptions &options) {
  auto result = compileBatch(std::span<const MaterialSource>(&source, 1), options);
  return std::move(result.front());
}
struct Runtime::PreparedOutput {
  std::variant<MaterialArtifact, DiffuseProgram, RasterProgram, std::string> value;
  bool uvBakeImpossible{};
};
std::vector<MaterialArtifact>
Runtime::compileBatch(std::span<const MaterialSource> sources,
                      const BakeOptions &options) {
  auto prepared = compileBatchImpl(sources, options, false);
  std::vector<MaterialArtifact> results;
  results.reserve(prepared.size());
  for (auto &item : prepared)
    results.push_back(std::move(std::get<MaterialArtifact>(item.value)));
  return results;
}
std::vector<DiffuseProgram>
Runtime::compileDiffusePrograms(std::span<const MaterialSource> sources,
                                float metersPerSceneUnit, ProgramTranslation translation,
                                uint32_t maxImageDimension) {
  BakeOptions options;
  options.baseColorOpacityOnly = true;
  options.metersPerSceneUnit = metersPerSceneUnit;
  auto prepared = compileBatchImpl(sources, options, true,
      translation == ProgramTranslation::CompactPreferred,maxImageDimension);
  std::vector<DiffuseProgram> results;
  results.reserve(prepared.size());
  for (auto &item : prepared)
    results.push_back(std::move(std::get<DiffuseProgram>(item.value)));
  return results;
}
std::vector<DiffuseProgramResult>
Runtime::compileDiffuseProgramsPartial(std::span<const MaterialSource> sources,
                                       float metersPerSceneUnit,
                                       uint32_t maxImageDimension,
                                       ImageCompletion completion) {
  BakeOptions options;
  options.baseColorOpacityOnly = true;
  options.metersPerSceneUnit = metersPerSceneUnit;
  auto prepared = compileBatchImpl(sources, options, true, true,
                                   maxImageDimension, false, true,
                                   completion == ImageCompletion::DeferFileCopies);
  std::vector<DiffuseProgramResult> results;
  results.reserve(prepared.size());
  for (auto &item : prepared) {
    DiffuseProgramResult result;
    if (auto *program = std::get_if<DiffuseProgram>(&item.value))
      result.program.emplace(std::move(*program));
    else
      result.unsupportedReason = std::move(std::get<std::string>(item.value));
    results.push_back(std::move(result));
  }
  return results;
}
std::vector<RasterProgram>
Runtime::compileRasterPrograms(std::span<const MaterialSource> sources,
                               float metersPerSceneUnit,
                               uint32_t maxImageDimension) {
  BakeOptions options;
  options.metersPerSceneUnit = metersPerSceneUnit;
  auto prepared = compileBatchImpl(sources, options, true, true,
                                   maxImageDimension, true);
  std::vector<RasterProgram> results;
  results.reserve(prepared.size());
  for (auto &item : prepared)
    results.push_back(std::move(std::get<RasterProgram>(item.value)));
  return results;
}
std::vector<RasterProgramResult>
Runtime::compileRasterProgramsPartial(std::span<const MaterialSource> sources,
                                      float metersPerSceneUnit,
                                      uint32_t maxImageDimension,
                                      ImageCompletion completion) {
  BakeOptions options;
  options.metersPerSceneUnit = metersPerSceneUnit;
  auto prepared = compileBatchImpl(sources, options, true, true,
                                   maxImageDimension, true, true,
                                   completion == ImageCompletion::DeferFileCopies);
  std::vector<RasterProgramResult> results;
  results.reserve(prepared.size());
  for (auto &item : prepared) {
    RasterProgramResult result;
    if (auto *program = std::get_if<RasterProgram>(&item.value))
      result.program.emplace(std::move(*program));
    else
      result.unsupportedReason = std::move(std::get<std::string>(item.value));
    result.uvBakeImpossible = item.uvBakeImpossible;
    results.push_back(std::move(result));
  }
  return results;
}
std::vector<Runtime::PreparedOutput>
Runtime::compileBatchImpl(std::span<const MaterialSource> sources,
                          const BakeOptions &options, bool programs, bool compact,
                          uint32_t maxImageDimension, bool raster,
                          bool isolateUnsupportedProgram,
                          bool deferStreamPng) {
  if (isolateUnsupportedProgram && (!programs || !compact))
    throw std::logic_error("Partial preparation requires compact programs");
  if (deferStreamPng && (!programs || !compact || !maxImageDimension))
    throw std::logic_error("Deferred PNG copies require bounded compact programs");
  if (sources.size() > 64)
    throw std::runtime_error("MDL compile batch exceeds 64 materials");
  if (options.resolution == 0 || options.resolution > 4096 ||
      options.samples == 0 || options.samples > 64 ||
      !std::isfinite(options.metersPerSceneUnit) ||
      options.metersPerSceneUnit <= 0 || !std::isfinite(options.animationTime))
    throw std::runtime_error("Invalid MDL bake options");
  if (sources.empty())
    return {};
  const bool profile = std::getenv("OVR_MDL_PROFILE") != nullptr;
  const auto batchStarted = std::chrono::steady_clock::now();
  auto lastPhase = batchStarted;
  auto batchPhase = [&](const char *name) {
    if (!profile) return;
    const auto current = std::chrono::steady_clock::now();
    std::fprintf(stderr, "OVR MDL batch-phase count=%zu phase=%s ms=%.3f\n",
                 sources.size(), name,
                 std::chrono::duration<double, std::milli>(current - lastPhase).count());
    lastPhase = current;
  };
  std::lock_guard lock(impl_->mutex);
  auto *neuray = impl_->session.neuray.get();
  auto database = api<IDatabase>(neuray);
  Transaction transaction(database.get());
  auto dependencies = impl_->dependencies;
  auto templates = impl_->distillationCache;
  ProgramResources programResources;
  if (programs) {
    programResources = impl_->programResources;
    programResources.prune();
  }
  // Prepared compiled materials can refer to templates that a later material
  // evicts. Keep those modules until every compiled interface has been released.
  templates.deferRetirement = true;
  struct CacheGuard {
    BakeCache &cache;
    bool committed{};
    ~CacheGuard() {
      if (!committed)
        cache.clear();
    }
  } guard{impl_->bakeCache};
  std::vector<std::string> resources;
  batchPhase("session-setup");
  std::deque<std::future<void>> pendingPngCopies;
  auto results = [&] {
    auto now = [profile] {
      return profile ? std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now().time_since_epoch()).count() : 0.;
    };
    struct Prepared {
      Handle<const ICompiled_material> distilled;
      std::string hash;
      std::vector<std::string> diagnostics;
      std::unordered_map<std::string, std::string> sourceParameterNames;
      double prepareMs{}, validateMs{}, distillMs{};
    };
    std::vector<Prepared> prepared;
    prepared.reserve(sources.size());
    auto factory = api<IMdl_factory>(neuray);
    auto distiller = api<IMdl_distiller_api>(neuray);
    for (const auto &source : sources) {
      const auto begin = now();
      Handle<IMdl_execution_context> context(factory->create_execution_context());
      context->set_option("meters_per_scene_unit", options.metersPerSceneUnit);
      context->set_option("ignore_noinline", true);
      auto def = definition(neuray, transaction.value.get(), source,
                            context.get(), dependencies);
      mi::Sint32 status{};
      Handle<IFunction_call> call(def->create_function_call(nullptr, &status));
      if (!call || status)
        fail("Cannot instantiate MDL material", context.get());
      arguments(neuray, transaction.value.get(), call.get(), source, resources,
                dependencies);
      const auto instantiated = now();
      Handle<const IMaterial_instance> instance(call->get_interface<IMaterial_instance>());
      if (!instance)
        throw std::runtime_error("MDL root definition is not a material");
      Handle<ICompiled_material> compiled(instance->create_compiled_material(
          IMaterial_instance::DEFAULT_OPTIONS, context.get()));
      if (!compiled || context->get_error_messages_count())
        fail("Cannot compile MDL material", context.get());
      // Transmission, volume absorption and displacement have no place in
      // the baked PBR profile; the ue4 distillation keeps the reflective
      // surface. Approximate them (DSX: vMaterials rubber and plastics with a
      // thin transmissive layer) rather than dropping the whole material to
      // display colour. OVR_MDL_APPROXIMATE=0 rejects them as before.
      static const bool approximate = [] {
        const char *value = std::getenv("OVR_MDL_APPROXIMATE");
        return !(value && *value == '0');
      }();
      // Glass is the transmission: dropping it leaves an opaque mirror. Keep
      // rejecting glass (OmniGlass, Glass_Clear_01, Frosted_Glass), which the
      // general approximation renders see-through.
      const auto glass = [&] {
        std::string name = source.module + " " + source.definition;
        std::transform(name.begin(), name.end(), name.begin(),
                       [](unsigned char c) { return char(std::tolower(c)); });
        return name.find("glass") != std::string::npos;
      }();
      // OVR_MDL_APPROXIMATE_SCATTERING=1 (opt-in) drops scattering for
      // everything but OmniSurface, whose ue4 distillation stalled without
      // it. On DSX interior it compiles 2,640 more materials (vMaterials
      // translucent plastics, automotive paints: approximated 3,688 -> 1,048)
      // but changes 0.1% of the pixels and adds ~180 s of warm-up.
      static const bool approximateScattering = [] {
        const char *value = std::getenv("OVR_MDL_APPROXIMATE_SCATTERING");
        return value && *value == '1';
      }();
      const auto omniSurface = [&] {
        std::string name = source.module + " " + source.definition;
        std::transform(name.begin(), name.end(), name.begin(),
                       [](unsigned char c) { return char(std::tolower(c)); });
        return name.find("omnisurface") != std::string::npos;
      }();
      std::vector<std::string> approximated;
      validateProfile(transaction.value.get(), compiled.get(),
                      approximate && !glass ? &approximated : nullptr,
                      approximateScattering && !omniSurface);
      const auto validated = now();
      Handle<const ICompiled_material> distilled;
      std::unordered_map<std::string, std::string> sourceParameterNames;
      if (options.baseColorOpacityOnly && programs && compact) {
        // Fast Diffuse can consume a supported authored class graph directly.
        // Keep the ordinary distillation path for any graph we cannot lower in
        // full; a separate context isolates rejected source-graph diagnostics.
        Handle<IMdl_execution_context> sourceContext(factory->create_execution_context());
        sourceContext->set_option("meters_per_scene_unit", options.metersPerSceneUnit);
        sourceContext->set_option("ignore_noinline", true);
        Handle<const ICompiled_material> sourceClass(
            instance->create_compiled_material(
                IMaterial_instance::CLASS_COMPILATION, sourceContext.get()));
        if (sourceClass && !sourceContext->get_error_messages_count() &&
            detail::supportsSourceDiffuse(transaction.value.get(), sourceClass.get())) {
          bool validNames = true;
          for (mi::Size i = 0; i < sourceClass->get_parameter_count(); ++i) {
            const char *name = sourceClass->get_parameter_name(i);
            if (!name || !*name ||
                !sourceParameterNames.emplace(name, name).second) {
              validNames = false;
              break;
            }
          }
          if (validNames)
            distilled = sourceClass;
          else
            sourceParameterNames.clear();
        }
      }
      const auto templateSetting = std::getenv("OVR_MDL_TEMPLATES");
      if (!distilled && (!templateSetting || std::string(templateSetting) != "0")) {
        Handle<IMdl_execution_context> templateContext(factory->create_execution_context());
        templateContext->set_option("meters_per_scene_unit", options.metersPerSceneUnit);
        templateContext->set_option("ignore_noinline", true);
        distilled = prepareDistilledTemplate(neuray, transaction.value.get(), instance.get(),
                        templateContext.get(), templates, options.baseColorOpacityOnly,
                        programs, &sourceParameterNames);
      }
      if (!distilled) {
        distilled = distiller->distill_material(compiled.get(), "ue4", nullptr, &status);
        if (!distilled || status)
          throw std::runtime_error("MDL ue4 distillation failed: " + std::to_string(status));
      }
      auto diagnostics = messages(context.get());
      // The ue4 distillation folds dropped transmission into opacity: a
      // translucent rubber or plastic would then render blended (DSX: 5,596
      // blended draws, a 204 ms colour pass). A surface whose authored
      // cutout opacity is a constant 1 stays opaque.
      if (!approximated.empty()) {
        Handle<const IExpression> cutout(
            compiled->lookup_sub_expression("geometry.cutout_opacity"));
        Handle<const IExpression_constant> constant(
            cutout ? cutout->get_interface<IExpression_constant>() : nullptr);
        Handle<const IValue_float> value(constant ? constant->get_value<IValue_float>() : nullptr);
        if (value && value->get_value() >= 1.f)
          diagnostics.push_back(std::string(kOpaqueAfterApproximation) + ": " +
                                source.module + "::" + source.definition);
      }
      for (const auto &feature : approximated)
        diagnostics.push_back("Approximated MDL " + feature + " (dropped by the PBR profile): " +
                              source.module + "::" + source.definition);
      prepared.push_back({std::move(distilled), detail::hash(compiled.get()),
                          std::move(diagnostics), std::move(sourceParameterNames),
                          instantiated - begin, validated - instantiated, now() - validated});
    }
    batchPhase("material-preparation");
    // Mutating SDK preparation is complete. Decode through const image
    // interfaces, joining every worker before evaluation or transaction commit.
    // Inspect only minimal surface channels before admitting a material's
    // images. Constant diffuse materials keep lighting-only textures lazy.
    const bool texturesPrepared = prepared.size() > 1;
    if (texturesPrepared) {
      std::vector<const ICompiled_material *> materials;
      materials.reserve(prepared.size());
      for (const auto &input : prepared)
        if (!options.baseColorOpacityOnly ||
            detail::minimalNeedsTexturePixels(transaction.value.get(), input.distilled.get()))
          materials.push_back(input.distilled.get());
      detail::loadReferencedTexturePixels(transaction.value.get(), materials,
          options.baseColorOpacityOnly ? MaterialProfile::FastDiffuse
                                      : MaterialProfile::GeneralRaster,
          programs && compact ? &dependencies : nullptr,
          programs && compact ? maxImageDimension : 0);
    }
    batchPhase("texture-preparation");
    BakePrograms bakePrograms;
    if (!programs) {
      std::vector<const ICompiled_material *> materials;
      for (const auto &input : prepared) materials.push_back(input.distilled.get());
      try {
        bakePrograms = prepareBakePrograms(neuray, transaction.value.get(), materials,
                                            options, impl_->bakeCache);
      } catch (const std::bad_alloc &) {
        throw;
      } catch (const std::exception &) {
        // The ordinary SDK baker remains the authority for unsupported graphs.
      }
    }
    batchPhase("native-bake-build");
    ProgramBatch programBatch{programResources, dependencies, compact,maxImageDimension};
    programBatch.deferStreamPng = deferStreamPng;
    std::vector<PreparedOutput> results;
    results.reserve(prepared.size());
    for (size_t i = 0; i < prepared.size(); ++i) {
      const auto begin = now();
      auto &input = prepared[i];
      if (std::getenv("OVR_MDL_PROFILE_COMPACT")) {
        const auto paths=detail::minimalChannelPaths(transaction.value.get(), input.distilled.get());
        for(unsigned channel=0;channel<paths.size();++channel) if(!paths[channel].empty()) {
          const auto graph=detail::lowerCompact(transaction.value.get(),input.distilled.get(),paths[channel]);
          std::fprintf(stderr,"OVR MDL compact material=%s channel=%s nodes=%zu samples=%zu status=%s reason=%s\n",
              sources[i].definition.c_str(),channel ? "opacity" : "color",graph.nodes.size(),graph.textures.size(),
              graph.unsupported.empty() ? "recognized" : "fallback",graph.unsupported.c_str());
        }
      }
      PreparedOutput output;
      try {
        if (raster)
          output.value = detail::rasterProgram(neuray, transaction.value.get(),
                                              input.distilled.get(), programBatch,
                                              input.sourceParameterNames);
        else if (programs)
          output.value = detail::diffuseProgram(neuray, transaction.value.get(),
                                               input.distilled.get(), programBatch,
                                               input.sourceParameterNames);
        else
          output.value = detail::bakeDistilled(neuray, transaction.value.get(),
                         input.distilled.get(), options, impl_->bakeCache, texturesPrepared,
                         &bakePrograms);
      } catch (const detail::UnsupportedRasterProgram &error) {
        if (!isolateUnsupportedProgram) throw;
        bool uvBakeImpossible = false;
        if (raster) {
          try {
            uvBakeImpossible = detail::bakeHasUnsupportedLiveState(
                neuray, transaction.value.get(), input.distilled.get(), options);
          } catch (const std::bad_alloc &) {
            throw;
          } catch (const std::exception &) {
            // An inconclusive probe must keep the ordinary fallback path.
          }
        }
        results.push_back({std::string(error.what()), uvBakeImpossible});
        continue;
      } catch (const detail::UnsupportedUvProgramState &error) {
        if (!isolateUnsupportedProgram) throw;
        results.push_back({std::string(error.what())});
        continue;
      }
      if (profile) {
        const double evaluateMs = now() - begin;
        std::fprintf(stderr,
            "OVR MDL material-detail mode=%s distill=%.3f evaluate=%.3f ms\n",
            programs ? "program" : "bake", input.distillMs, evaluateMs);
        std::fprintf(stderr,
            "OVR MDL material %s hash=%s prepare=%.3f compile-validate=%.3f distill-%s=%.3f ms\n",
            sources[i].definition.c_str(), input.hash.c_str(), input.prepareMs,
            input.validateMs, programs ? "program" : "bake", input.distillMs + evaluateMs);
      }
      static std::atomic<uint64_t> generation{0};
      std::visit([&](auto &result) {
        using T=std::decay_t<decltype(result)>;
        if constexpr (!std::is_same_v<T,std::string>) {
          result.compiledHash = std::move(input.hash);
          result.generation = ++generation;
          result.diagnostics.insert(result.diagnostics.end(), input.diagnostics.begin(),
                                    input.diagnostics.end());
          const bool opaque = std::any_of(
              input.diagnostics.begin(), input.diagnostics.end(), [](const std::string &d) {
                return d.rfind(detail::kOpaqueAfterApproximation, 0) == 0;
              });
          if (opaque) {
            if constexpr (std::is_same_v<T, MaterialArtifact>) {
              auto &opacity = result.values[static_cast<unsigned>(Channel::Opacity)];
              opacity = BakedValue{};
              opacity.constant = {1, 1, 1, 1};
            } else {
              result.opacity = ProgramValue{1, {1, 0, 0, 1}, {}, {}};
            }
          }
        }
      }, output.value);
      results.push_back(std::move(output));
    }
    batchPhase("material-evaluation");
    if (programs) programBatch.drainImageCopies();
    if (deferStreamPng)
      pendingPngCopies.swap(programBatch.deferredPngCopies);
    batchPhase("image-copy-drain");
    return results;
  }(); // All prepared SDK interfaces die before module retirement or commit.
  batchPhase("prepared-destruction");
  retireDistilledTemplates(transaction.value.get(), templates);
  templates.deferRetirement = false;
  for (const auto &resource : resources)
    transaction.value->remove(resource.c_str());
  batchPhase("resource-retirement");
  if (transaction.value->commit() != 0)
    throw std::runtime_error("MDL compile transaction commit failed");
  batchPhase("transaction-commit");
  impl_->dependencies = std::move(dependencies);
  impl_->distillationCache = std::move(templates);
  if (programs) impl_->programResources = std::move(programResources);
  guard.committed = true;
  while (!pendingPngCopies.empty()) {
    if (impl_->pendingPngCopies.size() >= 32) {
      auto oldest = std::move(impl_->pendingPngCopies.front());
      impl_->pendingPngCopies.pop_front();
      oldest.get();
    }
    impl_->pendingPngCopies.push_back(std::move(pendingPngCopies.front()));
    pendingPngCopies.pop_front();
  }
  return results;
}
} // namespace ovr::mdl

namespace ovr::mdl {
bool Runtime::refresh() {
  std::lock_guard lock(impl_->mutex);
  bool changed = false, modulesChanged = false;
  // Observe every known dependency, but reload only when a material uses it.
  // Deleting an old scene must not prevent an unrelated scene from loading.
  for (auto &[name, dependency] : impl_->dependencies.modules) {
    auto current = stamp(dependency.filename);
    if (current != dependency.file) {
      dependency.file = current;
      modulesChanged = changed = true;
    }
  }
  if (modulesChanged)
    ++impl_->dependencies.revision;
  for (auto &[name, dependency] : impl_->dependencies.images) {
    auto current = stamp(dependency.filename);
    if (current != dependency.file) {
      dependency.file = current;
      impl_->dependencies.dirtyImages.insert(name);
      changed = true;
    }
  }
  if (changed) {
    impl_->bakeCache.clear();
    impl_->distillationCache.clear();
  }
  return changed;
}
} // namespace ovr::mdl
