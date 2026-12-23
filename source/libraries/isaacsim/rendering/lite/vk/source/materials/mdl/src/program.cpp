// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "detail/program.h"
#include "detail/scene_data_audit.h"
#include "detail/compact.h"
#include "detail/baker.h"
#include "detail/surface_plan.h"
#include "detail/png_initial_level.h"
#include "detail/runtime.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string_view>
#include <thread>

namespace ovr::mdl::detail {
namespace {
void auditUvState(INeuray *neuray, ITransaction *transaction,
                  const ICompiled_material *material, const std::string &path) {
  try { auditSceneData(transaction, material, path); }
  catch (const UnsupportedSceneData& error) {
    throw UnsupportedUvProgramState(error.what());
  }
  // The pinned SDK's GLSL callable-state mask is not reliable (including
  // inconsistent bits for identical UV-only output). Use the LLVM metadata
  // route established by the baker; do not infer state usage from shader text.
  auto apiBackend = api<IMdl_backend_api>(neuray);
  Handle<IMdl_backend> backend(
      apiBackend->get_backend(IMdl_backend_api::MB_LLVM_IR));
  if (!backend || backend->set_option("opt_level", "0") != 0 ||
      backend->set_option("write_bitcode", "on") != 0 ||
      backend->set_option("inline_aggressively", "on") != 0 ||
      backend->set_option("eval_dag_ternary_strictly", "off") != 0)
    throw std::runtime_error("Cannot configure MDL program state audit");
  auto factory = api<IMdl_factory>(neuray);
  Handle<IMdl_execution_context> context(factory->create_execution_context());
  auto usage = [&] {
    Handle<const ITarget_code> target(backend->translate_material_expression(
        transaction, material, path.c_str(), "ovr_program_audit",
        context.get()));
    if (!target || context->get_error_messages_count())
      fail("Cannot audit MDL program state: " + path, context.get());
    if (target->get_callable_function_count() != 1)
      throw std::runtime_error("Unexpected MDL program audit entry points");
    return target->get_callable_function_render_state_usage(0);
  };
  auto state = usage();
  constexpr auto allowed = mi::Uint32(ITarget_code::SU_TEXTURE_COORDINATE);
  if ((state & ~allowed) == ITarget_code::SU_TEXTURE_TANGENTS) {
    if (backend->set_option("opt_level", "2") != 0)
      throw std::runtime_error("Cannot refine MDL program state audit");
    state = usage();
  }
  if (state & ~allowed)
    throw UnsupportedUvProgramState(
        "MDL program requires unsupported live shading state (usage " +
        std::to_string(state) + "): " + path);
}
std::shared_ptr<const ProgramTexture> snapshot(INeuray *neuray,
                                               ITransaction *transaction,
                                               const char *name,
                                               ProgramBatch &batch) {
  auto &textures = batch.textures;
  if (!name || !*name)
    throw std::runtime_error("Missing MDL program texture");
  if (auto found = textures.find(name); found != textures.end())
    return found->second;
  Handle<const ITexture> texture(transaction->access<ITexture>(name));
  if (!texture || !texture->get_image())
    throw std::runtime_error("Missing MDL program texture image");
  Handle<const IImage> image(transaction->access<IImage>(texture->get_image()));
  if (!image || image->is_animated() || image->is_uvtile())
    throw std::runtime_error(
        "MDL programs require static, non-tiled 2D images");
  const float gamma = texture->get_effective_gamma(0, 0);
  if (!std::isfinite(gamma) || gamma <= 0)
    throw std::runtime_error("Invalid MDL program image gamma");
  std::string resourceKey, imageKey;
  const auto dependency = batch.dependencies.images.find(texture->get_image());
  const char *filename = image->get_filename(0, 0);
  if (filename && dependency != batch.dependencies.images.end() &&
      dependency->second.filename == filename &&
      dependency->second.file.exists) {
    // Use the dependency's loaded revision, never a fresh filesystem sample:
    // compilation can reload images automatically even without refresh().
    const auto &file = dependency->second.file;
    const std::string selector =
        image->get_selector() ? image->get_selector() : "";
    imageKey = std::to_string(std::strlen(filename)) + ":" + filename + ":" +
                  std::to_string(selector.size()) + ":" + selector + ":" +
                  std::to_string(file.modified.time_since_epoch().count()) +
                  ":" + std::to_string(file.size);
    if (batch.maxImageDimension)
      imageKey += ":initial=" + std::to_string(batch.maxImageDimension) +
                  ":gamma=" + std::to_string(std::bit_cast<uint32_t>(gamma));
    resourceKey = imageKey + ":" + std::to_string(std::bit_cast<uint32_t>(gamma));
    auto found = batch.resources.textures.find(resourceKey);
    if (found != batch.resources.textures.end())
      if (auto shared = found->second.lock()) {
        textures.emplace(name, shared);
        return shared;
      }
  }
  std::string localKey = imageKey.empty() ? std::string("database:") + texture->get_image() : "file:" + imageKey;
  if (imageKey.empty() && batch.maxImageDimension)
    localKey += ":initial=" + std::to_string(batch.maxImageDimension) +
                ":gamma=" + std::to_string(std::bit_cast<uint32_t>(gamma));
  auto publish = [&](std::shared_ptr<const ProgramImage> pixels) {
    auto result = std::make_shared<ProgramTexture>();
    result->image = std::move(pixels);
    result->gamma = gamma;
    batch.images[localKey] = result->image;
    textures.emplace(name, result);
    if (!resourceKey.empty()) {
      batch.resources.textures[resourceKey] = result;
      batch.resources.images[imageKey] = result->image;
    }
    return std::shared_ptr<const ProgramTexture>(std::move(result));
  };
  if (auto found = batch.images.find(localKey); found != batch.images.end())
    return publish(found->second);
  if (!imageKey.empty()) {
    auto found = batch.resources.images.find(imageKey);
    if (found != batch.resources.images.end())
      if (auto shared = found->second.lock()) return publish(std::move(shared));
  }
  if (streamPngEligible(image.get(), texture->get_image(), batch.dependencies,
                        batch.maxImageDimension)) {
    const uint32_t sourceWidth = image->resolution_x(0, 0, 0);
    const uint32_t sourceHeight = image->resolution_y(0, 0, 0);
    uint32_t divisor = 1;
    while (sourceWidth / divisor > batch.maxImageDimension ||
           sourceHeight / divisor > batch.maxImageDimension)
      divisor *= 2;
    auto result = std::make_shared<ProgramImage>();
    result->width = sourceWidth / divisor;
    result->height = sourceHeight / divisor;
    result->format = ProgramTextureFormat::Rgba8Unorm;
    const auto path = std::string(filename);
    const auto expected = dependency->second.file;
    batch.submitStreamPngCopy([path, sourceWidth, sourceHeight, gamma,
                           limit = batch.maxImageDimension, expected, result] {
      streamPngInitialLevel(path, sourceWidth, sourceHeight, gamma, limit, *result);
      if (stamp(path) != expected)
        throw std::runtime_error("MDL PNG source changed during preparation: " + path);
    });
    return publish(std::move(result));
  }
  const bool profile = std::getenv("OVR_MDL_PROFILE") != nullptr;
  auto now = [profile] {
    return profile ? std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now().time_since_epoch()).count() : 0.;
  };
  const double started = now();
  Handle<const ICanvas> original(image->get_canvas(0, 0, 0));
  if (!original || original->get_layers_size() != 1)
    throw std::runtime_error("Invalid MDL program image canvas");
  auto result = std::make_shared<ProgramImage>();
  // Preserve 8-bit input precision without expanding ordinary PNG/JPEG textures
  // fourfold. All other source formats use float RGBA to avoid quantization.
  const std::string type = original->get_type();
  const bool bytes = type == "Rgb" || type == "Rgba";
  const double canvasReady = now();
  // IImage_api::convert copies even when the format already matches. Borrow
  // the const canvas until our owned snapshot is complete in that case.
  const char *target = bytes ? "Rgba" : "Color";
  Handle<const ICanvas> converted = original;
  if (type != target) {
    auto images = api<IImage_api>(neuray);
    converted = Handle<const ICanvas>(images->convert(original.get(), target));
  }
  if (!converted)
    throw std::runtime_error("Cannot convert MDL program texture");
  const double formatReady = now();
  const uint32_t sourceWidth=converted->get_resolution_x();
  const uint32_t sourceHeight=converted->get_resolution_y();
  const size_t stride = bytes ? 4 : 16;
  if (!sourceWidth || !sourceHeight ||
      size_t(sourceWidth) >
          std::numeric_limits<size_t>::max() / stride / sourceHeight)
    throw std::runtime_error("Invalid MDL program texture extent");
  Handle<const ITile> tile(converted->get_tile());
  const void *data = tile ? tile->get_data() : nullptr;
  if (!data)
    throw std::runtime_error("Cannot read MDL program texture");
  const double convertedReady = now();
  const size_t count = size_t(sourceWidth) * sourceHeight;
  if (!bytes) {
    const auto *values = static_cast<const float *>(data);
    for (size_t i = 0; i < count * 4; ++i)
      if (!std::isfinite(values[i]))
        throw std::runtime_error("Non-finite MDL program texture");
  }
  const double validated = now();
  result->format = bytes ? ProgramTextureFormat::Rgba8Unorm
                         : ProgramTextureFormat::Rgba32Float;
  // Keep only the bounded initial level needed by compact raster profiles.
  // Box filtering occurs before GPU upload and is linear-light for gamma RGB; alpha
  // stays linear. The cache key includes this level and sampler gamma.
  const auto *first = static_cast<const uint8_t *>(data);
  size_t divisor=1;
  if (batch.maxImageDimension)
    while ((uint64_t(sourceWidth)+divisor-1)/divisor>batch.maxImageDimension ||
           (uint64_t(sourceHeight)+divisor-1)/divisor>batch.maxImageDimension)
      divisor*=2;
  result->width=uint32_t((uint64_t(sourceWidth)+divisor-1)/divisor);
  result->height=uint32_t((uint64_t(sourceHeight)+divisor-1)/divisor);
  const bool parallelImage=count>=size_t(1024)*1024 &&
      batch.imageWorkerLimit()>1;
  auto copyPixels=[=] {
    const double copyStarted=now();
    if (divisor==1) {
      // Construct from the source range rather than zero-initializing the
      // entire destination and immediately overwriting it.
      result->pixels.assign(first, first + count * stride);
    } else {
      result->pixels.resize(size_t(result->width)*result->height*stride);
      std::array<float,256> decode{};
      if (bytes) for(unsigned i=0;i<decode.size();++i)
        decode[i]=gamma==1.f ? float(i)/255.f :
            std::pow(float(i)/255.f,gamma);
      std::array<uint8_t,65536> encode{};
      if(bytes && gamma!=1.f) for(unsigned i=0;i<encode.size();++i)
        encode[i]=uint8_t(std::lround(std::pow(float(i)/65535.f,1.f/gamma)*255.f));
      const auto* floats=bytes ? nullptr : static_cast<const float*>(data);
      std::atomic<uint32_t> nextRow{};
      auto filterRows=[&] {
        uint32_t y;
        while((y=nextRow.fetch_add(1,std::memory_order_relaxed))<result->height) {
          for(uint32_t x=0;x<result->width;++x) {
            const size_t y0=size_t(y)*divisor,x0=size_t(x)*divisor;
            const size_t y1=std::min<size_t>(sourceHeight,y0+divisor);
            const size_t x1=std::min<size_t>(sourceWidth,x0+divisor);
            float sum[4]{};
            for(size_t sy=y0;sy<y1;++sy) for(size_t sx=x0;sx<x1;++sx) {
              const size_t index=(sy*sourceWidth+sx)*4;
              for(unsigned c=0;c<4;++c) {
                const float value=bytes ? (c==3 ? float(first[index+c])/255.f :
                    decode[first[index+c]]) : floats[index+c];
                sum[c]+=!bytes && c<3 && gamma!=1.f ?
                    std::pow(std::max(value,0.f),gamma) : value;
              }
            }
            const float weight=1.f/float((y1-y0)*(x1-x0));
            const size_t output=(size_t(y)*result->width+x)*4;
            for(unsigned c=0;c<4;++c) {
              const float linear=sum[c]*weight;
              if(bytes) {
                const float normalized=std::clamp(linear,0.f,1.f);
                result->pixels[output+c]=c<3 && gamma!=1.f ?
                    encode[uint32_t(std::lround(normalized*65535.f))] :
                    uint8_t(std::lround(normalized*255.f));
              } else {
                const float encoded=c<3 && gamma!=1.f ?
                    std::pow(std::max(linear,0.f),1.f/gamma) : linear;
                std::memcpy(result->pixels.data()+(output+c)*sizeof(float),
                            &encoded,sizeof(float));
              }
            }
          }
        }
      };
      // Independent images already occupy the bounded image worker pool.
      const unsigned workers=parallelImage ? 1u :
          (count>=size_t(2048)*2048 ? 4u : 1u);
      if(workers>1) {
        std::vector<std::jthread> threads;
        threads.reserve(workers-1);
        for(unsigned i=1;i<workers;++i) threads.emplace_back(filterRows);
        filterRows();
      } else filterRows();
    }
    if (profile)
      std::fprintf(stderr, "OVR MDL snapshot type=%s source=%ux%u width=%u height=%u bytes=%zu canvas=%.3f format=%.3f tile=%.3f validate=%.3f copy=%.3f ms\n",
          type.c_str(), sourceWidth,sourceHeight,result->width, result->height,
          result->pixels.size(), canvasReady-started, formatReady-canvasReady,
          convertedReady-formatReady, validated-convertedReady,
          now()-copyStarted);
  };
  if (parallelImage) {
    batch.sourceCanvases.push_back(converted);
    batch.sourceTiles.push_back(tile);
    batch.submitImageCopy(std::move(copyPixels));
  } else copyPixels();
  return publish(std::move(result));
}
ProgramValue value(INeuray *neuray, ITransaction *transaction,
                   const ICompiled_material *material, const std::string &path,
                   unsigned components, bool &dynamic) {
  Handle<const IExpression> expression(
      material->lookup_sub_expression(path.c_str()));
  while (expression && expression->get_kind() == IExpression::EK_TEMPORARY) {
    Handle<const IExpression_temporary> temporary(
        expression->get_interface<IExpression_temporary>());
    expression = material->get_temporary(temporary->get_index());
  }
  if (!expression)
    throw std::runtime_error("Missing MDL program channel: " + path);
  ProgramValue result;
  result.components = components;
  Handle<const IType> type(expression->get_type());
  type = type->skip_all_type_aliases();
  Handle<const IType_vector> vector(type->get_interface<IType_vector>());
  if ((components == 1 && type->get_kind() != IType::TK_FLOAT) ||
      (components == 3 && type->get_kind() != IType::TK_COLOR &&
       (!vector || vector->get_size() != 3)))
    throw std::runtime_error("Unexpected MDL program channel type: " + path);
  Handle<const IExpression_constant> constant(
      expression->get_interface<IExpression_constant>());
  dynamic = !constant;
  if (constant) {
    Handle<const IValue> input(constant->get_value());
    if (components == 1) {
      Handle<const IValue_float> scalar(input->get_interface<IValue_float>());
      if (!scalar)
        throw std::runtime_error("Invalid MDL scalar constant");
      result.constant[0] = scalar->get_value();
    } else {
      Handle<const IValue_compound> compound(
          input->get_interface<IValue_compound>());
      if (!compound || compound->get_size() != 3)
        throw std::runtime_error("Invalid MDL color constant");
      for (mi::Size i = 0; i < 3; ++i) {
        Handle<const IValue_float> scalar(compound->get_value<IValue_float>(i));
        if (!scalar)
          throw std::runtime_error("Invalid MDL color component");
        result.constant[i] = scalar->get_value();
      }
    }
    for (float c : result.constant)
      if (!std::isfinite(c))
        throw std::runtime_error("Non-finite MDL program constant");
    return result;
  }
  return result;
}
} // namespace
void bindCompactValue(INeuray *neuray, ITransaction *transaction,
                      CompactGraph &candidate, ProgramValue &value,
                      ProgramBindings &bindings, ProgramBatch &batch,
                      const std::unordered_map<std::string, std::string> &sourceNames,
                      uint32_t channel, bool &parameterizationSafe,
                      std::vector<ProgramParameter> &parameters,
                      std::vector<std::string> &staticParameters) {
  if (candidate.nodes.empty()) return;
  auto recordName = [&](const std::string &compiledName) -> std::string {
    const auto found = sourceNames.find(compiledName);
    if (found == sourceNames.end()) {
      parameterizationSafe = false;
      return {};
    }
    return found->second;
  };
  for (const auto &name : candidate.staticParameters)
    staticParameters.push_back(recordName(name));
  const auto firstParameter = parameters.size();
  for (const auto &binding : candidate.parameters)
    parameters.push_back({recordName(binding.name), channel, binding.node});
  if (candidate.nodes.size() == 1 &&
      candidate.nodes[0].op == CompactOp::Constant) {
    value.constant = candidate.nodes[0].value;
    for (size_t i = firstParameter; i < parameters.size(); ++i)
      if (parameters[i].node == 0) parameters[i].node = UINT32_MAX;
    return;
  }
  auto compact = std::make_shared<CompactExpression>();
  compact->nodes = std::move(candidate.nodes);
  compact->output = candidate.output;
  if (bindings.textures.empty()) bindings.textures.resize(1);
  for (const auto &sample : candidate.textures) {
    const auto texture = snapshot(neuray, transaction, sample.name.c_str(), batch);
    auto found = std::find(bindings.textures.begin(), bindings.textures.end(), texture);
    const auto index = uint32_t(found - bindings.textures.begin());
    if (found == bindings.textures.end()) bindings.textures.push_back(texture);
    compact->samples.push_back(
        {index, sample.wrapU, sample.wrapV, sample.cropU, sample.cropV});
  }
  (void)packCompact(*compact, bindings.textures.size());
  value.compact = std::move(compact);
}
DiffuseProgram diffuseProgram(INeuray *neuray, ITransaction *transaction,
                              const ICompiled_material *material,
                              ProgramBatch &batch,
                              const std::unordered_map<std::string, std::string> &sourceNames) {
  const auto paths = minimalChannelPaths(transaction, material);
  // Hashes include resources/gamma but exclude class arguments. Keep reuse
  // transaction-local and restricted to fully bound expressions.
  std::string key;
  if (material->get_parameter_count() == 0) {
    bool valid = true;
    for (const auto &path : paths) {
      if (path.empty()) {
        key += "default:";
        continue;
      }
      const auto id = material->get_sub_expression_hash(path.c_str());
      valid &= bool(id.m_id1 || id.m_id2 || id.m_id3 || id.m_id4);
      for (auto part : {id.m_id1, id.m_id2, id.m_id3, id.m_id4})
        key += std::to_string(part) + ":";
    }
    if (!valid)
      key.clear();
    if (!key.empty())
      if (auto found = batch.programs.find(key); found != batch.programs.end())
        return found->second;
  }
  DiffuseProgram result;
  ProgramValue *values[] = {&result.baseColor, &result.opacity};
  bool dynamic[2]{};
  for (unsigned i = 0; i < 2; ++i)
    if (!paths[i].empty())
      *values[i] =
          value(neuray, transaction, material, paths[i], i ? 1 : 3, dynamic[i]);
  CompactGraph candidates[2];
  if (batch.preferCompact) for(unsigned i=0;i<2;++i) if(dynamic[i]) {
    candidates[i]=lowerCompact(transaction,material,paths[i]);
    if(candidates[i].unsupported.empty()) dynamic[i]=false;
    else result.diagnostics.push_back("Generated expression fallback for "+paths[i]+": "+candidates[i].unsupported);
  }
  result.parameterizationSafe = batch.preferCompact;
  auto bindCompact=[&] {
    for (unsigned i = 0; i < 2; ++i)
      bindCompactValue(neuray, transaction, candidates[i], *values[i],
                       result.bindings, batch, sourceNames, i,
                       result.parameterizationSafe, result.parameters,
                       result.staticParameters);
  };
  if (!dynamic[0] && !dynamic[1]) {
    bindCompact();
    if (!key.empty()) batch.programs.emplace(std::move(key),result);
    return result;
  }
  result.parameterizationSafe = false; // Generated fallback cannot be rebound.
  for (unsigned i = 0; i < 2; ++i)
    if (dynamic[i])
      auditUvState(neuray, transaction, material, paths[i]);
  auto backendApi = api<IMdl_backend_api>(neuray);
  Handle<IMdl_backend> backend(
      backendApi->get_backend(IMdl_backend_api::MB_GLSL));
  if (!backend || backend->set_option("glsl_version", "450") != 0 ||
      backend->set_option("num_texture_spaces", "1") != 0 ||
      backend->set_option("fast_math", "off") != 0)
    throw std::runtime_error("Cannot configure MDL GLSL backend");
  auto factory = api<IMdl_factory>(neuray);
  Handle<IMdl_execution_context> context(factory->create_execution_context());
  Handle<ILink_unit> unit(
      backend->create_link_unit(transaction, context.get()));
  if (!unit)
    fail("Cannot create MDL material link unit", context.get());
  const char *names[] = {"ovr_base_color", "ovr_opacity"};
  unsigned count = 0;
  for (unsigned i = 0; i < 2; ++i)
    if (dynamic[i]) {
      if (unit->add_material_expression(material, paths[i].c_str(), names[i],
                                        context.get()) != 0)
        fail("Cannot link MDL material expression: " + paths[i], context.get());
      ++count;
    }
  Handle<const ITarget_code> code(
      backend->translate_link_unit(unit.get(), context.get()));
  if (!code || context->get_error_messages_count())
    fail("Cannot generate linked MDL GLSL material", context.get());
  if (code->get_callable_function_count() != count)
    throw std::runtime_error("Unexpected linked MDL GLSL entry points");
  if (code->get_ro_data_segment_count() ||
      code->get_argument_block_count() > 2 ||
      code->get_light_profile_count() > 1 ||
      code->get_bsdf_measurement_count() > 1)
    throw std::runtime_error(
        "MDL program requires unsupported auxiliary resources");
  if (!code->get_code() || !*code->get_code())
    throw std::runtime_error("Missing linked MDL GLSL source");
  const std::string_view source(code->get_code());
  const size_t sourceHash = std::hash<std::string_view>{}(source);
  const auto [begin, end] = batch.resources.modules.equal_range(sourceHash);
  std::shared_ptr<const GlslModule> module;
  for (auto item = begin; item != end; ++item)
    if (auto candidate = item->second.lock();
        candidate && std::string_view(candidate->source) == source) {
      module = std::move(candidate);
      break;
    }
  if (!module) {
    auto created = std::make_shared<GlslModule>();
    created->source = source;
    module = std::move(created);
    batch.resources.modules.emplace(sourceHash, module);
  }
  result.bindings.textures.resize(
      std::max(size_t(1), size_t(code->get_texture_count())));
  for (mi::Size i = 1; i < code->get_texture_count(); ++i) {
    if (code->get_texture_shape(i) != ITarget_code::Texture_shape_2d)
      throw std::runtime_error("MDL program requires a non-2D texture");
    result.bindings.textures[i] =
        snapshot(neuray, transaction, code->get_texture(i), batch);
  }
  std::vector<uint32_t> offsets;
  std::vector<size_t> sizes;
  for (mi::Size i = 0; i < code->get_argument_block_count(); ++i) {
    Handle<const ITarget_argument_block> block(code->get_argument_block(i));
    if (!block || (block->get_size() && !block->get_data()))
      throw std::runtime_error("Missing MDL class argument data");
    const auto *bytes = reinterpret_cast<const uint8_t *>(block->get_data());
    const size_t size = block->get_size();
    auto &arguments = result.bindings.arguments;
    size_t match = 0;
    for (; match < sizes.size(); ++match)
      if (sizes[match] == size &&
          (!size ||
           std::memcmp(arguments.data() + offsets[match], bytes, size) == 0))
        break;
    if (match < sizes.size()) {
      offsets.push_back(offsets[match]);
    } else {
      constexpr size_t limit = size_t(std::numeric_limits<int32_t>::max());
      if (size > limit || arguments.size() > limit - size ||
          limit - size - arguments.size() < 19)
        throw std::runtime_error("MDL arguments exceed shader offset range");
      const size_t offset = (arguments.size() + 15) & ~size_t(15);
      arguments.resize(offset + ((size + 3) & ~size_t(3)), 0);
      if (size)
        std::memcpy(arguments.data() + offset, bytes, size);
      offsets.push_back(uint32_t(offset));
    }
    sizes.push_back(size);
  }
  unsigned function = 0;
  for (unsigned i = 0; i < 2; ++i)
    if (dynamic[i]) {
      const auto blockIndex =
          code->get_callable_function_argument_block_index(function);
      if (blockIndex != mi::Size(-1) && blockIndex >= offsets.size())
        throw std::runtime_error("Unsupported MDL callable argument block");
      const char *name = code->get_callable_function(function++);
      if (!name || !*name)
        throw std::runtime_error("Missing linked MDL entry point");
      auto expression = std::make_shared<GlslExpression>();
      expression->module = module;
      expression->entryPoint = name;
      expression->argumentOffset =
          blockIndex == mi::Size(-1) ? 0 : offsets[blockIndex];
      values[i]->expression = std::move(expression);
    }
  bindCompact();
  if (!key.empty())
    batch.programs.emplace(std::move(key), result);
  return result;
}

RasterProgram rasterProgram(
    INeuray *neuray, ITransaction *transaction,
    const ICompiled_material *material, ProgramBatch &batch,
    const std::unordered_map<std::string, std::string> &sourceNames) {
  const bool profile = std::getenv("OVR_MDL_PROFILE") != nullptr;
  const auto started = std::chrono::steady_clock::now();
  const auto milliseconds = [](auto begin, auto end) {
    return std::chrono::duration<double, std::milli>(end - begin).count();
  };
  double valueMs = 0, lowerMs = 0, bindMs = 0;
  if (!batch.preferCompact)
    throw std::logic_error("Raster programs require compact translation");
  RasterProgram result;
  try {
    static_cast<DiffuseProgram &>(result) =
        diffuseProgram(neuray, transaction, material, batch, sourceNames);
  } catch (const UnsupportedUvProgramState &error) {
    // This is a raster-model limitation of one material, not an SDK or
    // resource failure that should discard its valid batch neighbors.
    throw UnsupportedRasterProgram(error.what());
  }
  const auto diffuseReady = std::chrono::steady_clock::now();
  if (result.baseColor.expression || result.opacity.expression)
    throw UnsupportedRasterProgram(
        "Raster program requires compact base color and opacity");

  const auto plan = planSurface(transaction, material,
                                MaterialProfile::GeneralRaster);
  result.metallic.constant[0] = plan.metallicDefault;
  // The surface planner can visit a channel more than once while descending
  // layered BSDFs. Its last path wins in the baked translator as well; select
  // that path before snapshotting images or recording class parameters.
  std::array<std::string, unsigned(Channel::Count)> finalPaths;
  for (const auto &[channel, path] : plan.channels)
    finalPaths[unsigned(channel)] = path;
  const auto planReady = std::chrono::steady_clock::now();
  for (unsigned index = 0; index < finalPaths.size(); ++index) {
    const auto channel = Channel(index);
    const auto &path = finalPaths[index];
    if (path.empty()) continue;
    if (channel == Channel::BaseColor || channel == Channel::Opacity)
      continue; // Already compiled through the shared diffuse translator.
    auto &output = result.channel(channel);
    const unsigned width = channel == Channel::Normal ? 3u : 1u;
    bool dynamic{};
    const auto valueStart = std::chrono::steady_clock::now();
    output = value(neuray, transaction, material, path, width, dynamic);
    const auto valueReady = std::chrono::steady_clock::now();
    valueMs += milliseconds(valueStart, valueReady);
    const uint32_t parameterChannel = 2u + unsigned(channel);
    if (!dynamic) continue;
    const auto lowerStart = std::chrono::steady_clock::now();
    auto graph = lowerCompact(
        transaction, material, path,
        channel == Channel::Normal
            ? CompactStateProfile::CanonicalTangentNormal
            : CompactStateProfile::UvOnly);
    const auto lowerReady = std::chrono::steady_clock::now();
    lowerMs += milliseconds(lowerStart, lowerReady);
    if (!graph.unsupported.empty())
      throw UnsupportedRasterProgram("Unsupported compact raster output " + path +
                               ": " + graph.unsupported);
    bindCompactValue(neuray, transaction, graph, output, result.bindings,
                     batch, sourceNames, parameterChannel,
                     result.parameterizationSafe, result.parameters,
                     result.staticParameters);
    bindMs += milliseconds(lowerReady, std::chrono::steady_clock::now());
  }
  const auto channelsReady = std::chrono::steady_clock::now();
  if (!plan.coatNormalPath.empty() &&
      (result.coat.compact || result.coat.constant[0] != 0))
    throw UnsupportedRasterProgram(
        "Separate MDL clearcoat normals need the raster fallback");

  bool dynamic{};
  result.emission = value(neuray, transaction, material,
                          "surface.emission.intensity", 3, dynamic);
  if (dynamic) {
    auto graph = lowerCompact(transaction, material,
                              "surface.emission.intensity");
    if (!graph.unsupported.empty())
      throw UnsupportedRasterProgram("Unsupported compact raster emission: " +
                               graph.unsupported);
    bindCompactValue(neuray, transaction, graph, result.emission,
                     result.bindings, batch, sourceNames,
                     2u + unsigned(Channel::Emission),
                     result.parameterizationSafe, result.parameters,
                     result.staticParameters);
  }
  const bool emits = result.emission.compact ||
      std::any_of(result.emission.constant.begin(),
                  result.emission.constant.begin() + 3,
                  [](float x) { return x != 0; });
  if (emits) {
    Handle<const IExpression_direct_call> edf(
        material->lookup_sub_expression<IExpression_direct_call>(
            "surface.emission.emission"));
    Handle<const IFunction_definition> definition(
        edf ? transaction->access<IFunction_definition>(edf->get_definition())
            : nullptr);
    if (!definition || definition->get_semantic() !=
                           IFunction_definition::DS_INTRINSIC_DF_DIFFUSE_EDF)
      throw UnsupportedRasterProgram("Only diffuse MDL emission is supported");
    Handle<const IExpression_constant> mode(
        material->lookup_sub_expression<IExpression_constant>(
            "surface.emission.mode"));
    Handle<const IValue_enum> modeValue(
        mode ? mode->get_value<IValue_enum>() : nullptr);
    if (!modeValue || modeValue->get_value() != 0)
      throw UnsupportedRasterProgram(
          "MDL power emission requires emitting surface area");
  }
  if (profile) {
    const auto finished = std::chrono::steady_clock::now();
    std::fprintf(stderr,
                 "OVR MDL raster-evaluate diffuse=%.3f plan=%.3f "
                 "channel-value=%.3f channel-lower=%.3f channel-bind=%.3f "
                 "emission=%.3f total=%.3f ms\n",
                 milliseconds(started, diffuseReady),
                 milliseconds(diffuseReady, planReady), valueMs, lowerMs,
                 bindMs, milliseconds(channelsReady, finished),
                 milliseconds(started, finished));
  }
  return result;
}
} // namespace ovr::mdl::detail

namespace ovr::mdl {
ProgramValue &RasterProgram::channel(Channel channel) {
  switch (channel) {
  case Channel::BaseColor: return baseColor;
  case Channel::Normal: return normal;
  case Channel::Roughness: return roughness;
  case Channel::Metallic: return metallic;
  case Channel::Emission: return emission;
  case Channel::Opacity: return opacity;
  case Channel::Specular: return specular;
  case Channel::Coat: return coat;
  case Channel::CoatRoughness: return coatRoughness;
  case Channel::Count: break;
  }
  throw std::out_of_range("Invalid raster material channel");
}
const ProgramValue &RasterProgram::channel(Channel channel) const {
  return const_cast<RasterProgram *>(this)->channel(channel);
}
} // namespace ovr::mdl
