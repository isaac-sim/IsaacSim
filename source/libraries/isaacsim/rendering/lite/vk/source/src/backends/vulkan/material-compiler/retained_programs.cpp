// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "retained_programs.h"
#include <algorithm>

namespace ovr::detail {
std::shared_ptr<const CompiledMaterialPrograms> RetainedMaterialPrograms::forward(
    std::span<const std::string> classes,bool selection,bool depth,
    std::span<const uint8_t> rasterCaptureClasses,bool diffusePrepare,bool ao) {
  std::lock_guard lock(mutex_);
  if(forward_) {
    const auto& request=forward_->request;
    if(request.diffusePrepare==diffusePrepare &&
       std::equal(classes.begin(),classes.end(),request.classes.begin(),request.classes.end()) &&
       std::equal(rasterCaptureClasses.begin(),rasterCaptureClasses.end(),
                  request.rasterCaptureClasses.begin(),request.rasterCaptureClasses.end())) {
      if((!selection || request.selection) && (!depth || request.depth)) {
        if (!ao || request.ao) return forward_->programs;
        auto upgraded=std::make_shared<CompiledMaterialPrograms>(*forward_->programs);
        auto modules=compileMaterialAoPrograms(classes);
        upgraded->aoVertex=std::move(modules.vertex);
        upgraded->aoFragments=std::move(modules.fragments);
        forward_->programs=std::move(upgraded);
        forward_->request.ao=true;
        return forward_->programs;
      }
      // Coverage modules do not alter the color program. Preserve previously
      // requested passes so an authoring view cannot alternate compile variants.
      selection|=request.selection;
      depth|=request.depth;
      ao|=request.ao;
    }
  }
  ForwardRequest request{{classes.begin(),classes.end()},selection,depth,
      diffusePrepare,ao,{rasterCaptureClasses.begin(),rasterCaptureClasses.end()}};
  auto programs=std::make_shared<const CompiledMaterialPrograms>(
      compileForwardMaterialPrograms(classes,selection,depth,rasterCaptureClasses,diffusePrepare,ao));
  forward_=std::make_unique<Forward>(std::move(request),programs);
  return programs;
}
std::shared_ptr<const CompiledRasterLitPrograms> RetainedMaterialPrograms::rasterLit(
    std::string_view dispatch,bool shadows,bool multisample,bool ao) {
  std::lock_guard lock(mutex_);
  std::shared_ptr<const CompiledRasterLitPrograms> programs;
  if(lit_ && lit_->dispatch==dispatch) {
    if((!shadows || lit_->shadows) && (!multisample || lit_->multisample) && (!ao || lit_->ao))
      return lit_->programs;
    auto upgraded=std::make_shared<CompiledRasterLitPrograms>(*lit_->programs);
    if(shadows && !lit_->shadows)
      upgraded->depth=compileRasterLitDepthProgram(dispatch,true);
    if(multisample && !lit_->multisample)
      upgraded->resolveMsaaFragment=compileRasterLitResolveProgram(dispatch,{},true);
    if (ao && !lit_->ao) {
      const std::string source(dispatch);
      auto modules=compileMaterialAoPrograms(std::span(&source,1),true);
      upgraded->aoVertex=std::move(modules.vertex);
      upgraded->aoFragment=std::move(modules.fragments.front());
    }
    shadows|=lit_->shadows;
    multisample|=lit_->multisample;
    ao|=lit_->ao;
    if(shadows && multisample && upgraded->resolveMsaaCachedFragment.empty())
      upgraded->resolveMsaaCachedFragment=compileRasterLitResolveProgram(dispatch,{},true,true);
    programs=std::move(upgraded);
  } else {
    programs=std::make_shared<const CompiledRasterLitPrograms>(
        compileRasterLitSimplePrograms(dispatch,shadows,multisample,ao));
  }
  lit_=std::make_unique<Lit>(std::string(dispatch),shadows,multisample,ao,programs);
  return programs;
}
} // namespace ovr::detail
