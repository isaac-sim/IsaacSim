// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "material_compiler.h"
#include <ovr/shader/compiler.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <thread>
namespace ovr::detail {
std::span<const shader::IncludeSource> materialPassSources();
namespace {
std::string composeVulkanMaterialPass(std::string_view material,
                                      std::string_view pass,
                                      std::string_view bindings) {
  // SDK modules may omit #version or place comments before it. Keep an
  // authored directive first; otherwise use the compiler's existing 450 default.
  size_t first=0;
  for (;;) {
    first=material.find_first_not_of(" \t\r\n",first);
    if(first==material.npos)break;
    if(material.substr(first).starts_with("//")) {
      first=material.find('\n',first+2);
      if(first==material.npos)break;
    } else if(material.substr(first).starts_with("/*")) {
      const auto end=material.find("*/",first+2);
      if(end==material.npos)throw std::runtime_error("Unterminated material comment");
      first=end+2;
    } else break;
  }
  const auto directive=first!=material.npos && material[first]=='#'
      ? material.find_first_not_of(" \t",first+1) : material.npos;
  const bool version=directive!=material.npos &&
      material.substr(directive).starts_with("version") &&
      material.size()>directive+7 &&
      (material[directive+7]==' ' || material[directive+7]=='\t');
  std::string configured(material);
  size_t insertion=0;
  if(version) {
    insertion=configured.find('\n',directive);
    if(insertion==configured.npos) {configured+='\n';insertion=configured.size()-1;}
    ++insertion;
  } else {
    constexpr std::string_view defaultVersion="#version 450\n";
    configured.insert(0,defaultVersion);insertion=defaultVersion.size();
  }
  configured.insert(insertion,
      "#extension GL_GOOGLE_include_directive : require\n"
      "#define OVR_COMMON_NATIVE_SAMPLE ovrMaterialImageSample\n"
      "#define OVR_COMMON_COORDINATES ovrMaterialCoordinates\n");
  return shader::composeMaterialPass(configured,pass,bindings);
}
} // namespace

std::vector<MaterialProgramCode> CompiledMaterialPrograms::views() const {
  std::vector<MaterialProgramCode> result;
  result.reserve(fragments.size());
  if ((!selectionFragments.empty() && selectionFragments.size()!=fragments.size()) ||
      (selectionVertex.empty()!=selectionFragments.empty()))
    throw std::logic_error("Incomplete material selection modules");
  if ((!depthFragments.empty() && depthFragments.size()!=fragments.size()) ||
      (depthVertex.empty()!=depthFragments.empty()))
    throw std::logic_error("Incomplete material depth modules");
  if (!rasterCaptureFragments.empty() && rasterCaptureFragments.size()!=fragments.size())
    throw std::logic_error("Incomplete raster material capture modules");
  if ((!diffusePrepareFragments.empty() && diffusePrepareFragments.size()!=fragments.size()) ||
      diffusePrepareVertex.empty() != diffusePrepareFragments.empty())
    throw std::logic_error("Incomplete diffuse preparation modules");
  if (!diffusePrepareGeometryVertex.empty() && diffusePrepareVertex.empty())
    throw std::logic_error("Geometry-pulling diffuse module has no matrix companion");
  if ((!aoFragments.empty() && aoFragments.size()!=fragments.size()) ||
      aoVertex.empty()!=aoFragments.empty())
    throw std::logic_error("Incomplete material AO modules");
  for (size_t i=0;i<fragments.size();++i) {
    result.push_back({vertex,fragments[i],selectionVertex,
        selectionFragments.empty()?std::span<const uint32_t>{}:selectionFragments[i],
        depthVertex,depthFragments.empty()?std::span<const uint32_t>{}:depthFragments[i],
        rasterCaptureFragments.empty()?std::span<const uint32_t>{}:rasterCaptureFragments[i]});
    result.back().standardMeshVertex = true;
    result.back().aoVertex = aoVertex;
    result.back().aoFragment = aoFragments.empty()
        ? std::span<const uint32_t>{} : aoFragments[i];
    if(!diffusePrepareFragments.empty()) {
      result.back().diffusePrepareFragment=diffusePrepareFragments[i];
      result.back().diffusePrepareCanSkipOpacity=true;
      result.back().diffusePrepareVertex = diffusePrepareVertex;
      result.back().diffusePrepareGeometryVertex = diffusePrepareGeometryVertex;
    }
  }
  return result;
}
CompiledMaterialPrograms compileForwardMaterialPrograms(
    std::span<const std::string> classes, bool includeSelection,
    bool includeDepth, std::span<const uint8_t> rasterCaptureClasses,
    bool includeDiffusePrepare, bool includeAo) {
  if (classes.empty() || classes.size() > UINT32_MAX)
    throw std::invalid_argument("Invalid material class count");
  if(!rasterCaptureClasses.empty() && rasterCaptureClasses.size()!=classes.size())
    throw std::invalid_argument("Raster capture class mask size differs");
  const bool profile=std::getenv("OVR_PROFILE_LOAD")!=nullptr;
  auto now=[profile] {
    return profile ? std::chrono::duration<double,std::milli>(
        std::chrono::steady_clock::now().time_since_epoch()).count() : 0.;
  };
  const auto library = materialPassSources();
  auto source = [&](std::string_view name) -> std::string_view {
    for (const auto &file : library) if (file.name == name) return file.source;
    throw std::logic_error("Missing embedded renderer material source");
  };
  constexpr auto vertexName = "src/backends/vulkan/shaders/mesh.vert";
  constexpr auto fragmentName = "src/backends/vulkan/shaders/mesh_minimal.frag";
  constexpr auto rasterCaptureName =
      "src/backends/vulkan/shaders/mesh_material_prepare.frag";
  std::string vertex(source(vertexName));
  const auto line = vertex.find('\n');
  if (!vertex.starts_with("#version ") || line == vertex.npos)
    throw std::logic_error("Renderer vertex version preamble missing");
  vertex.insert(line + 1, "#define OVR_MATERIAL_INSTANCE_BINDINGS 1\n");
  CompiledMaterialPrograms result;
  result.vertex = shader::compileMaterial(vertex, shader::Stage::Vertex,
                                          library, vertexName);
  if (includeDiffusePrepare) {
    std::string pulledVertex = vertex;
    pulledVertex.insert(line + 1, "#define OVR_PULL_INSTANCE_TRANSFORM 1\n");
    result.diffusePrepareVertex = shader::compileMaterial(
        pulledVertex, shader::Stage::Vertex, library, vertexName);
    pulledVertex.insert(line + 1, "#define OVR_PULL_DIFFUSE_GEOMETRY 1\n");
    result.diffusePrepareGeometryVertex = shader::compileMaterial(
        pulledVertex, shader::Stage::Vertex, library, vertexName);
  }
  result.fragments.reserve(classes.size());
  if(!rasterCaptureClasses.empty())
    result.rasterCaptureFragments.reserve(classes.size());
  constexpr auto selectionVertexName="src/backends/vulkan/shaders/surface_id.vert";
  constexpr auto selectionFragmentName="src/backends/vulkan/shaders/surface_id.frag";
  std::string selectionFragment;
  if(includeSelection) {
    std::string configured(source(selectionVertexName));
    configured.insert(configured.find('\n')+1,"#define OVR_MATERIAL_INSTANCE_BINDINGS 1\n");
    result.selectionVertex=shader::compileMaterial(configured,shader::Stage::Vertex,library,selectionVertexName);
    selectionFragment=source(selectionFragmentName);
    selectionFragment.insert(selectionFragment.find('\n')+1,"#define OVR_SELECTION_ID 1\n");
    result.selectionFragments.reserve(classes.size());
  }
  constexpr auto depthVertexName="src/backends/vulkan/shaders/depth.vert";
  constexpr auto depthFragmentName="src/backends/vulkan/shaders/shadow.frag";
  if(includeDepth) {
    std::string configured(source(depthVertexName));
    configured.insert(configured.find('\n')+1,"#define OVR_MATERIAL_INSTANCE_BINDINGS 1\n");
    result.depthVertex=shader::compileMaterial(configured,shader::Stage::Vertex,library,depthVertexName);
    result.depthFragments.reserve(classes.size());
  }
  struct ClassModules {
    std::vector<uint32_t> forward,selection,depth,rasterCapture,diffusePrepare;
    double forwardMs{},auxiliaryMs{};
  };
  std::vector<ClassModules> modules(classes.size());
  std::atomic<size_t> nextClass{};
  std::exception_ptr firstFailure;
  std::mutex failureMutex;
  auto compileClasses=[&] {
    try {
      size_t index;
      while((index=nextClass.fetch_add(1,std::memory_order_relaxed))<classes.size()) {
        const auto &material=classes[index];
        auto &output=modules[index];
        const double begin=now();
        const auto composed=composeVulkanMaterialPass(material,source(fragmentName),
            source("src/backends/vulkan/shaders/material_program.glsl"));
        output.forward=shader::compileMaterial(composed,shader::Stage::Fragment,
            library,fragmentName);
        const double forward=now();
        if(includeSelection) {
          const auto coverage=composeVulkanMaterialPass(material,selectionFragment,
              source("src/backends/vulkan/shaders/material_program.glsl"));
          output.selection=shader::compileMaterial(coverage,shader::Stage::Fragment,
              library,selectionFragmentName);
        }
        if(includeDepth) {
          const auto coverage=composeVulkanMaterialPass(material,source(depthFragmentName),
              source("src/backends/vulkan/shaders/material_program.glsl"));
          output.depth=shader::compileMaterial(coverage,shader::Stage::Fragment,
              library,depthFragmentName);
        }
        if(!rasterCaptureClasses.empty() && rasterCaptureClasses[index]) {
          const auto capture=composeVulkanMaterialPass(material,
              source(rasterCaptureName),
              source("src/backends/vulkan/shaders/material_program.glsl"));
          output.rasterCapture=shader::compileMaterial(capture,
              shader::Stage::Fragment,library,rasterCaptureName);
        }
        if(includeDiffusePrepare) {
          constexpr auto name="src/backends/vulkan/shaders/mesh_diffuse_prepare.frag";
          output.diffusePrepare=shader::compileMaterial(
              composeVulkanMaterialPass(material,source(name),
                  source("src/backends/vulkan/shaders/material_program.glsl")),
              shader::Stage::Fragment,library,name);
        }
        output.forwardMs=forward-begin;
        output.auxiliaryMs=now()-forward;
      }
    } catch(...) {
      std::lock_guard lock(failureMutex);
      if(!firstFailure) firstFailure=std::current_exception();
    }
  };
  // glslang's process is initialized by the shared vertex compilation above.
  // Class fragments are independent and the shader compiler tests exercise
  // concurrent compilation, including their virtual include trees.
  const unsigned workers=std::min<size_t>(classes.size(),4);
  {
    std::vector<std::jthread> threads;
    threads.reserve(workers-1);
    for(unsigned i=1;i<workers;++i) threads.emplace_back(compileClasses);
    compileClasses();
  }
  if(firstFailure) std::rethrow_exception(firstFailure);
  for(size_t index=0;index<classes.size();++index) {
    if(profile) std::fprintf(stderr,
        "OVR material-class index=%zu source-bytes=%zu forward=%.3f auxiliary=%.3f ms\n",
        index,classes[index].size(),modules[index].forwardMs,
        modules[index].auxiliaryMs);
    result.fragments.push_back(std::move(modules[index].forward));
    if(includeDiffusePrepare)
      result.diffusePrepareFragments.push_back(std::move(modules[index].diffusePrepare));
    if(includeSelection)
      result.selectionFragments.push_back(std::move(modules[index].selection));
    if(includeDepth)
      result.depthFragments.push_back(std::move(modules[index].depth));
    if(!rasterCaptureClasses.empty())
      result.rasterCaptureFragments.push_back(
          std::move(modules[index].rasterCapture));
  }
  if (includeAo) {
    auto ao = compileMaterialAoPrograms(classes);
    result.aoVertex = std::move(ao.vertex);
    result.aoFragments = std::move(ao.fragments);
  }
  return result;
}

CompiledMaterialAoPrograms compileMaterialAoPrograms(
    std::span<const std::string> classes, bool rasterDispatch) {
  const bool profile=std::getenv("OVR_PROFILE_LOAD")!=nullptr;
  const auto began=profile ? std::chrono::steady_clock::now()
                           : std::chrono::steady_clock::time_point{};
  if (classes.empty() || classes.size() > UINT32_MAX)
    throw std::invalid_argument("Invalid AO material class count");
  const auto library = materialPassSources();
  const auto source = [&](std::string_view name) -> std::string_view {
    for (const auto &file : library) if (file.name == name) return file.source;
    throw std::logic_error("Missing embedded renderer AO source");
  };
  constexpr auto vertexName = "src/backends/vulkan/shaders/ao.vert";
  constexpr auto fragmentName = "src/backends/vulkan/shaders/ao.frag";
  std::string vertex(source(vertexName)), fragment(source(fragmentName));
  vertex.insert(vertex.find('\n')+1,"#define OVR_MATERIAL_INSTANCE_BINDINGS 1\n");
  if (rasterDispatch)
    fragment.insert(fragment.find('\n')+1,"#define OVR_RASTER_MATERIAL_DISPATCH 1\n");
  CompiledMaterialAoPrograms result;
  result.vertex = shader::compileMaterial(vertex, shader::Stage::Vertex, library, vertexName);
  result.fragments.resize(classes.size());
  std::atomic<size_t> next{};
  std::exception_ptr failure;
  std::mutex failureMutex;
  const auto compile = [&] {
    try {
      for (size_t i; (i=next.fetch_add(1,std::memory_order_relaxed))<classes.size();) {
        result.fragments[i] = shader::compileMaterial(
            composeVulkanMaterialPass(classes[i], fragment,
                source("src/backends/vulkan/shaders/material_program.glsl")),
            shader::Stage::Fragment, library, fragmentName);
      }
    } catch (...) {
      std::lock_guard lock(failureMutex);
      if (!failure) failure=std::current_exception();
    }
  };
  {
    std::vector<std::jthread> workers;
    for (size_t i=1;i<std::min<size_t>(classes.size(),4);++i) workers.emplace_back(compile);
    compile();
  }
  if (failure) std::rethrow_exception(failure);
  if (profile)
    std::fprintf(stderr,"OVR material-ao-compile classes=%zu dispatch=%u total=%.3f ms\n",
        classes.size(),unsigned(rasterDispatch),
        std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count());
  return result;
}

namespace {
std::vector<uint32_t> compileRasterLitProgram(
    std::string_view dispatchSource,
    std::span<const std::string_view> featureDefines, bool surfaceResolve,
    bool multisample = false, bool cachedVisibility = false) {
  constexpr std::string_view passName =
      "src/backends/vulkan/shaders/mesh.frag";
  constexpr std::string_view bindingsName =
      "src/backends/vulkan/shaders/material_program.glsl";
  const auto library = materialPassSources();
  auto source = [&](std::string_view name) -> std::string_view {
    for (const auto &file : library)
      if (file.name == name) return file.source;
    throw std::logic_error("Missing embedded renderer material source");
  };
  // Admit only features backed by the existing Lit fragment pass. Runtime
  // binding and image tests are still required before selecting a variant.
  constexpr std::string_view allowed[] = {
      "OVR_HDR_SCENE_COLOR", "OVR_DIFFUSE_IRRADIANCE",
      "OVR_REFLECTION_GUIDES", "OVR_SURFACE_VISIBILITY_RECONSTRUCT",
      "OVR_ENVIRONMENT_PROBES", "OVR_ENVIRONMENT_PROBE_RADIANCE"};
  std::string pass(source(passName));
  const auto newline = pass.find('\n');
  if (!pass.starts_with("#version ") || newline == pass.npos)
    throw std::logic_error("Renderer Lit pass has no version directive");
  std::string defines;
  if (surfaceResolve) defines = "#define OVR_SURFACE_RESOLVE 1\n";
  if (multisample) {
    if (!surfaceResolve)
      throw std::invalid_argument("Grouped multisample shading requires surface resolve");
    defines += "#define OVR_SURFACE_MSAA 1\n";
  }
  if (cachedVisibility) {
    if (!multisample)
      throw std::invalid_argument("Multisample cached visibility requires grouped resolve");
    defines += "#define OVR_VISIBILITY_MSAA 1\n";
  }
  defines += "#define OVR_RASTER_MATERIAL_DISPATCH 1\n";
  for (size_t i = 0; i < featureDefines.size(); ++i) {
    const auto feature = featureDefines[i];
    if (std::find(std::begin(allowed), std::end(allowed), feature) ==
            std::end(allowed) ||
        std::find(featureDefines.begin(), featureDefines.begin() + i, feature) !=
            featureDefines.begin() + i)
      throw std::invalid_argument("Invalid or repeated raster Lit feature");
    defines += "#define ";
    defines += feature;
    defines += " 1\n";
  }
  const auto has=[&](std::string_view feature) {
    return std::find(featureDefines.begin(),featureDefines.end(),feature)!=featureDefines.end();
  };
  if (has("OVR_HDR_SCENE_COLOR") != has("OVR_DIFFUSE_IRRADIANCE") ||
      (has("OVR_REFLECTION_GUIDES") && !has("OVR_HDR_SCENE_COLOR")))
    throw std::invalid_argument("Raster Lit GI and reflection features require HDR/GI");
  if (!surfaceResolve && has("OVR_SURFACE_VISIBILITY_RECONSTRUCT"))
    throw std::invalid_argument("Raster Lit forward pass cannot reconstruct surface visibility");
  if (!surfaceResolve && has("OVR_REFLECTION_GUIDES"))
    throw std::invalid_argument("Raster Lit forward pass has no reflection guide buffer");
  if (multisample && (has("OVR_SURFACE_VISIBILITY_RECONSTRUCT") ||
                     has("OVR_REFLECTION_GUIDES")))
    throw std::invalid_argument("Single-pixel visibility and reflection caches require 1x resolve");
  if (has("OVR_ENVIRONMENT_PROBE_RADIANCE") && !has("OVR_ENVIRONMENT_PROBES"))
    throw std::invalid_argument("Probe radiance requires environment probes");
  pass.insert(newline + 1, defines);
  return shader::compileMaterial(
      composeVulkanMaterialPass(dispatchSource, pass, source(bindingsName)),
      shader::Stage::Fragment, library, passName);
}
} // namespace

std::vector<uint32_t> compileRasterLitResolveProgram(
    std::string_view dispatchSource,
    std::span<const std::string_view> featureDefines, bool multisample,
    bool cachedVisibility) {
  return compileRasterLitProgram(dispatchSource,featureDefines,true,multisample,cachedVisibility);
}

std::vector<uint32_t> compileRasterLitForwardProgram(
    std::string_view dispatchSource,
    std::span<const std::string_view> featureDefines) {
  return compileRasterLitProgram(dispatchSource,featureDefines,false);
}

CompiledRasterLitCoverage compileRasterLitCoverageProgram(
    std::string_view dispatchSource) {
  constexpr std::string_view passName =
      "src/backends/vulkan/shaders/surface_id.frag";
  constexpr std::string_view vertexName =
      "src/backends/vulkan/shaders/surface_id.vert";
  constexpr std::string_view bindingsName =
      "src/backends/vulkan/shaders/material_program.glsl";
  const auto library = materialPassSources();
  auto source = [&](std::string_view name) -> std::string_view {
    for (const auto &file : library)
      if (file.name == name) return file.source;
    throw std::logic_error("Missing embedded renderer material source");
  };
  std::string pass(source(passName));
  const auto newline=pass.find('\n');
  if (!pass.starts_with("#version ") || newline==pass.npos)
    throw std::logic_error("Renderer coverage pass has no version directive");
  pass.insert(newline+1,"#define OVR_RASTER_MATERIAL_DISPATCH 1\n");
  CompiledRasterLitCoverage compiled;
  std::string vertex(source(vertexName));
  const auto vertexNewline=vertex.find('\n');
  if (!vertex.starts_with("#version ") || vertexNewline==vertex.npos)
    throw std::logic_error("Renderer coverage vertex has no version directive");
  vertex.insert(vertexNewline+1,"#define OVR_MATERIAL_INSTANCE_BINDINGS 1\n");
  compiled.directVertex=shader::compileMaterial(vertex,shader::Stage::Vertex,
                                                library,vertexName);
  vertex.insert(vertexNewline+1,"#define OVR_GPU_CAMERA_CULL 1\n");
  compiled.gpuVertex=shader::compileMaterial(vertex,shader::Stage::Vertex,
                                             library,vertexName);
  compiled.fragment=shader::compileMaterial(
      composeVulkanMaterialPass(dispatchSource,pass,source(bindingsName)),
      shader::Stage::Fragment,library,passName);
  pass.insert(newline+1,"#define OVR_SELECTION_ID 1\n");
  compiled.selectionFragment=shader::compileMaterial(
      composeVulkanMaterialPass(dispatchSource,pass,source(bindingsName)),
      shader::Stage::Fragment,library,passName);
  return compiled;
}

CompiledRasterLitDepth compileRasterLitDepthProgram(
    std::string_view dispatchSource, bool includeShadowCapture) {
  constexpr std::string_view vertexName=
      "src/backends/vulkan/shaders/depth.vert";
  constexpr std::string_view shadowVertexName=
      "src/backends/vulkan/shaders/shadow.vert";
  constexpr std::string_view captureVertexName=
      "src/backends/vulkan/shaders/shadow_capture.vert";
  constexpr std::string_view captureFragmentName=
      "src/backends/vulkan/shaders/capture.frag";
  constexpr std::string_view fragmentName=
      "src/backends/vulkan/shaders/shadow.frag";
  constexpr std::string_view bindingsName=
      "src/backends/vulkan/shaders/material_program.glsl";
  const auto library=materialPassSources();
  auto source=[&](std::string_view name)->std::string_view {
    for(const auto &file:library) if(file.name==name)return file.source;
    throw std::logic_error("Missing embedded renderer material source");
  };
  auto configure=[](std::string_view input,std::string_view define) {
    std::string result(input);
    const auto newline=result.find('\n');
    if(!result.starts_with("#version ") || newline==result.npos)
      throw std::logic_error("Renderer depth pass has no version directive");
    result.insert(newline+1,define);
    return result;
  };
  CompiledRasterLitDepth compiled;
  compiled.vertex=shader::compileMaterial(
      configure(source(vertexName),"#define OVR_MATERIAL_INSTANCE_BINDINGS 1\n"),
      shader::Stage::Vertex,library,vertexName);
  const auto fragment=configure(source(fragmentName),
      "#define OVR_RASTER_MATERIAL_DISPATCH 1\n");
  compiled.fragment=shader::compileMaterial(
      composeVulkanMaterialPass(dispatchSource,fragment,source(bindingsName)),
      shader::Stage::Fragment,library,fragmentName);
  if(includeShadowCapture) {
    compiled.shadowVertex=shader::compileMaterial(
        configure(source(shadowVertexName),"#define OVR_MATERIAL_INSTANCE_BINDINGS 1\n"),
        shader::Stage::Vertex,library,shadowVertexName);
    compiled.shadowCaptureVertex=shader::compileMaterial(
        configure(source(captureVertexName),"#define OVR_MATERIAL_INSTANCE_BINDINGS 1\n"),
        shader::Stage::Vertex,library,captureVertexName);
    const auto captureFragment=configure(source(captureFragmentName),
        "#define OVR_RASTER_MATERIAL_DISPATCH 1\n");
    compiled.shadowCaptureFragment=shader::compileMaterial(
        composeVulkanMaterialPass(dispatchSource,captureFragment,source(bindingsName)),
        shader::Stage::Fragment,library,captureFragmentName);
  }
  return compiled;
}

std::vector<uint32_t> compileRasterLitForwardVertex() {
  constexpr std::string_view name="src/backends/vulkan/shaders/mesh.vert";
  const auto library=materialPassSources();
  for(const auto &file:library) if(file.name==name) {
    std::string source(file.source);
    const auto newline=source.find('\n');
    if(!source.starts_with("#version ") || newline==source.npos)
      throw std::logic_error("Renderer forward vertex has no version directive");
    source.insert(newline+1,"#define OVR_MATERIAL_INSTANCE_BINDINGS 1\n");
    return shader::compileMaterial(source,shader::Stage::Vertex,library,name);
  }
  throw std::logic_error("Missing embedded renderer forward vertex");
}
std::vector<uint32_t> compileRasterLitResolveVertex() {
  constexpr std::string_view name=
      "src/backends/vulkan/shaders/material_resolve.vert";
  const auto library=materialPassSources();
  for(const auto &file:library)
    if(file.name==name)
      return shader::compileMaterial(file.source,shader::Stage::Vertex,
                                     library,name);
  throw std::logic_error("Missing embedded renderer resolve vertex");
}
CompiledRasterLitPrograms
compileRasterLitSimplePrograms(std::string_view dispatchSource, bool shadows,
                              bool multisample, bool includeAo) {
  const bool profile = std::getenv("OVR_PROFILE_LOAD") != nullptr;
  const auto now = [profile] {
    return profile ? std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now().time_since_epoch())
                         .count()
                   : 0.;
  };
  const double began = now();
  CompiledRasterLitPrograms result;
  result.forwardVertex = compileRasterLitForwardVertex();
  result.resolveVertex = compileRasterLitResolveVertex();
  const double vertexReady = now();
  std::array<double, 4> passMilliseconds{};
  std::exception_ptr firstFailure;
  std::mutex failureMutex;
  const auto compilePass = [&](unsigned pass) {
    try {
      const double started = now();
      switch (pass) {
      case 0:
        result.forwardFragment = compileRasterLitForwardProgram(dispatchSource);
        break;
      case 1:
        result.coverage = compileRasterLitCoverageProgram(dispatchSource);
        break;
      case 2:
        result.depth = compileRasterLitDepthProgram(dispatchSource, shadows);
        break;
      case 3:
        result.resolveFragment = compileRasterLitResolveProgram(dispatchSource);
        if (multisample)
          result.resolveMsaaFragment = compileRasterLitResolveProgram(dispatchSource,{},true);
        if (multisample && shadows)
          result.resolveMsaaCachedFragment = compileRasterLitResolveProgram(dispatchSource,{},true,true);
        break;
      }
      passMilliseconds[pass] = now() - started;
    } catch (...) {
      std::lock_guard lock(failureMutex);
      if (!firstFailure)
        firstFailure = std::current_exception();
    }
  };
  // The two vertex passes initialize glslang before independent fragment
  // modules compile. Each worker owns one output field; join before publishing.
  {
    std::vector<std::jthread> workers;
    workers.reserve(3);
    for (unsigned pass = 1; pass < 4; ++pass)
      workers.emplace_back(compilePass, pass);
    compilePass(0);
  }
  if (firstFailure)
    std::rethrow_exception(firstFailure);
  if (includeAo) {
    const std::string dispatch(dispatchSource);
    auto ao=compileMaterialAoPrograms(std::span(&dispatch,1),true);
    result.aoVertex=std::move(ao.vertex);
    result.aoFragment=std::move(ao.fragments.front());
  }
  if (profile)
    std::fprintf(stderr,
                 "OVR raster-lit-compile vertex=%.3f forward=%.3f "
                 "coverage=%.3f depth=%.3f resolve=%.3f total=%.3f ms\n",
                 vertexReady - began, passMilliseconds[0], passMilliseconds[1],
                 passMilliseconds[2], passMilliseconds[3], now() - began);
  return result;
}
} // namespace ovr::detail
