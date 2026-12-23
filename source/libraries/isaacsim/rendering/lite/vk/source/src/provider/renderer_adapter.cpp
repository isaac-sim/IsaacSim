// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "adapter/renderer_state.h"
#include "ovgl_subtree_path_set.h"
#include <ovr/detail/instance_changes.h>
#include <ovr/detail/render_effects.h>
#include "../core/wall_profile.h"
#include <set>

extern "C" const char* ovr_scene_transform_source(const Scene*, const char*);

std::shared_ptr<ovr::ImmutableByteAllocator> ovr_scene_byte_allocator(ovgl_renderer_t* renderer) {
  if (!renderer || !renderer->gpu) return {};
  auto* storage=renderer->gpu->backendInterface<ovr::HostByteStorage>();
  return storage?storage->hostByteAllocator():std::shared_ptr<ovr::ImmutableByteAllocator>{};
}


namespace {
ovr::RendererOptions backendOptions(const ovgl_renderer_t& renderer, int width, int height) {
  const char* samples = std::getenv("OVR_SAMPLES");
  if (samples && std::strcmp(samples, "1") && std::strcmp(samples, "4"))
    throw std::invalid_argument("OVR_SAMPLES must be 1 or 4");
  const auto preset = ovr::resolveRasterPreset();
  const uint32_t sampleCount = samples ? (!std::strcmp(samples, "1") ? 1 : 4)
      : renderer.requestedSamples ? renderer.requestedSamples
      : preset == ovr::RasterPreset::Fast || renderer.screenSpaceReflections ||
        ovr::usesSceneProbes(renderer.indirectLighting.mode) ||
        renderer.areaShadows.mode != ovr::AreaShadowMode::Raster ||
        renderer.filterableAreaShadows.resources.enabled ? 1 : 4;
  ovr::RendererOptions options{static_cast<uint32_t>(width), static_cast<uint32_t>(height), false, sampleCount};
  options.preset = preset;
  options.indirectLighting = renderer.indirectLighting;
  options.screenSpaceReflections = renderer.screenSpaceReflections;
  options.areaShadows = renderer.areaShadows;
  options.filterableAreaShadows = renderer.filterableAreaShadows.resources;
  options.giVisibilityReuse = renderer.giVisibilityReuse.resources;
  options.largeScene = renderer.largeScene;
  if (const char* scale = std::getenv("OVR_RENDER_SCALE_PERCENT")) {
    unsigned value = 0;
    if (!*scale)
      throw std::invalid_argument("OVR_RENDER_SCALE_PERCENT must be 1..100");
    for (const char* at = scale; *at; ++at) {
      if (*at < '0' || *at > '9' || value > 100)
        throw std::invalid_argument("OVR_RENDER_SCALE_PERCENT must be 1..100");
      value = value * 10 + unsigned(*at - '0');
    }
    if (!value || value > 100)
      throw std::invalid_argument("OVR_RENDER_SCALE_PERCENT must be 1..100");
    options.renderScalePercent = value;
  }
  return options;
}
} // namespace

extern "C" bool ovr_needs_backend_preparation(const ovgl_renderer_t* renderer) noexcept {
  if (!renderer || renderer->gpu || renderer->backendPreparation) return false;
  const char* overlap = std::getenv("OVR_ASYNC_BACKEND_INIT");
  return !overlap || std::strcmp(overlap, "0") != 0;
}

extern "C" bool ovr_backend_preparation_matches(
    const ovr_backend_preparation* preparation, int width, int height) noexcept {
  return preparation && preparation->width == width && preparation->height == height;
}

extern "C" ovr_backend_preparation* ovr_prepare_backend(
    ovgl_renderer_t* renderer, int width, int height) noexcept {
  if (!ovr_needs_backend_preparation(renderer) || width <= 0 || height <= 0)
    return nullptr;
  try {
    const auto options = backendOptions(*renderer, width, height);
    auto preparation = std::make_unique<ovr_backend_preparation>();
    preparation->owner = renderer;
    preparation->width = width;
    preparation->height = height;
    preparation->future = std::async(std::launch::async, [options] {
      return std::make_unique<ovr::Renderer>(options);
    });
    renderer->backendPreparation = preparation.get();
    return preparation.release();
  } catch (...) {
    // The ordinary render path retains responsibility for initialization
    // errors. A refused speculative start changes no renderer state.
    return nullptr;
  }
}

extern "C" void ovr_release_backend_preparation(ovr_backend_preparation* preparation) noexcept {
  if (!preparation) return;
  if (preparation->owner->backendPreparation == preparation)
    preparation->owner->backendPreparation = nullptr;
  // A future that renderFrame did not consume joins here. The worker owns
  // only copied options, so early source/admission failures can retire safely.
  delete preparation;
}

int ovgl_internal_release_context(ovgl_renderer_t *) { return 0; }
ovgl_result_t ovr::lighting::setExposure(ovgl_renderer_t* r, float scale) {
  if(!r || !std::isfinite(scale) || scale<0)
    return fail("Invalid camera exposure scale");
  r->cameraExposure=scale;
  return {0};
}

void ovr_release_material_session(ovgl_renderer* renderer) {
  if (!renderer) return;
  std::lock_guard lock(sceneMutex);
#ifdef OVR_BUILD_MDL
  if(renderer->backgroundPreparer) {
    renderer->backgroundPreparer->cancel(++renderer->assetGeneration);
    renderer->backgroundPreparer->releaseSession();
  }
  renderer->backgroundPreparationActive=false;
  renderer->backgroundPreparationPending=0;
#endif
  renderer->materialSession.reset();
}

ovgl_result_t ovr_retain_render_products(
    ovgl_renderer_t* r, std::span<const std::string_view> products) {
  if (!r) return fail("Null renderer");
  try {
    const auto epoch = ++r->productViewEpoch;
    for (const auto product : products) {
      auto found = r->productViews.find(product);
      if (found == r->productViews.end()) {
        if (!r->nextProductView) throw std::overflow_error("Render view identities exhausted");
        found = r->productViews.emplace(product,
            ovgl_renderer::ProductView{r->nextProductView++, epoch}).first;
      }
      found->second.seen = epoch;
    }
    for (auto it = r->productViews.begin(); it != r->productViews.end();) {
      if (it->second.seen == epoch) { ++it; continue; }
      if (r->gpu && r->gpu->capabilities().retainedViews)
        r->gpu->releaseView(it->second.identity);
      it = r->productViews.erase(it);
    }
    return {0};
  } catch (const std::exception& e) { return fail(e.what()); }
}

extern "C" {
ovx_string_t ovgl_get_last_error() { return {error.c_str(), error.size()}; }
ovgl_result_t ovgl_create_renderer(const ovgl_renderer_desc_t *desc,
                                   ovgl_renderer_t **out) {
  if (!out)
    return fail("Null renderer output");
  *out = nullptr;
  if (desc && desc->gpu_device_id < 0)
    return fail("gpu_device_id must be non-negative");
  // The OVGL ID is an EGL enumeration index, not a Vulkan device identity.
  // Inventing an index mapping here could silently render on another GPU.
  if (desc && desc->gpu_device_id > 0)
    return fail("OVGL EGL device indices cannot select Vulkan devices; use OVR_VULKAN_DEVICE_UUID");
  if (desc && desc->samples_per_pixel != 0 &&
      desc->samples_per_pixel != 1 && desc->samples_per_pixel != 4)
    return fail("Raster samples_per_pixel must be 0 (automatic), 1, or 4");
  try {
    *out = new ovgl_renderer;
    if (desc) (*out)->requestedSamples=uint32_t(desc->samples_per_pixel);
    // Lit renders with scene-probe GI by default (Vulkan, 1x): it passes the
    // most usd-render-harness fixtures and its sequences match fresh renders.
    // OVR_INDIRECT_LIGHTING=environment|scene_probes|scene_probes_fast picks
    // another default; the indirect-lighting extension still sets it per
    // renderer before the first render. 4x MSAA keeps environment lighting,
    // and WebGPU runs scene_probes as scene_probes_fast, its only GI mode.
    {
      const char *setting = std::getenv("OVR_INDIRECT_LIGHTING");
      auto mode = ovr::IndirectLightingMode::SceneProbes;
      if (setting && !std::strcmp(setting, "environment"))
        mode = ovr::IndirectLightingMode::Environment;
      else if (setting && !std::strcmp(setting, "scene_probes_fast"))
        mode = ovr::IndirectLightingMode::SceneProbesFast;
      else if (setting && *setting && std::strcmp(setting, "scene_probes"))
        throw std::invalid_argument("OVR_INDIRECT_LIGHTING must be environment, scene_probes or scene_probes_fast");
      const auto backend = ovr::defaultBackend();
      if ((backend != ovr::BackendKind::Vulkan && backend != ovr::BackendKind::WebGPU) ||
          (*out)->requestedSamples == 4)
        mode = ovr::IndirectLightingMode::Environment;
      else if (backend == ovr::BackendKind::WebGPU &&
               mode == ovr::IndirectLightingMode::SceneProbes)
        mode = ovr::IndirectLightingMode::SceneProbesFast;
      (*out)->indirectLighting.mode = mode;
      // OVR_SCREEN_REFLECTIONS=1 selects screen-space reflection resources
      // by default (Vulkan, 1x), so smooth surfaces reflect the visible scene
      // instead of only the dome (core/materials/metallic_sweep). The
      // screen-reflection extension still sets it per renderer.
      if (const char *ssr = std::getenv("OVR_SCREEN_REFLECTIONS");
          ssr && !std::strcmp(ssr, "1") && ovr::defaultBackend() == ovr::BackendKind::Vulkan &&
          (*out)->requestedSamples != 4)
        (*out)->screenSpaceReflections = true;
      // OVR_TONE_CURVE=aces|none: the initial display tone curve (ovr::ToneCurve; the display-transfer
      // extension still sets it per renderer). none matches linear references such as RTX frames
      // rendered without a tone curve, for hosts that cannot reach the extension.
      if (const char *curve = std::getenv("OVR_TONE_CURVE"); curve && *curve) {
        if (!std::strcmp(curve, "none"))
          (*out)->renderEffects.toneCurve = ovr::ToneCurve::None;
        else if (std::strcmp(curve, "aces"))
          throw std::invalid_argument("OVR_TONE_CURVE must be aces or none");
      }
      // OVR_GI_PROBE_AXIS: longest probe-grid axis (4..32, default 16). A finer grid resolves
      // openings smaller than a cell for about 22 KB of GPU memory per probe (32: 32,768 probes,
      // ~730 MB).
      if (const char *axis = std::getenv("OVR_GI_PROBE_AXIS")) {
        char *end = nullptr;
        const unsigned long value = std::strtoul(axis, &end, 10);
        if (!*axis || *end || value < 4 || value > 32)
          throw std::invalid_argument("OVR_GI_PROBE_AXIS must be 4..32");
        (*out)->indirectLighting.probeAxis = uint32_t(value);
        (*out)->indirectLighting.probeUpdates =
            std::min((*out)->indirectLighting.probeUpdates, uint32_t(value * value * value));
      }
    }
    return {0};
  } catch (const std::exception &e) {
    return fail(e.what());
  }
}
ovgl_result_t ovgl_destroy_renderer(ovgl_renderer_t *r) {
  delete r;
  return {0};
}
bool ovr_materials_pending(const ovgl_renderer_t* r) {
  if (!r) return false;
#ifdef OVR_BUILD_MDL
  if (r->backgroundPreparationActive) return true;
#endif
  return r->provisionalFrame;
}
ovr::provider::SceneInputs ovr_set_scene_inputs(
    ovgl_renderer_t* renderer, ovr::provider::SceneInputs inputs) {
  return std::exchange(renderer->sourceInputs, inputs);
}

void ovr_set_viewport_read_ordinal(ovgl_renderer_t* renderer, ovstage_ordinal_t ordinal) {
  if (renderer) renderer->viewportReadOrdinal = ordinal;
}

ovgl_result_t ovgl_attach_ovstage(ovgl_renderer_t *r,
                                  ovstage_instance_t *stage) {
  if (!r)
    return fail("Null renderer");
  if (auto result = ovr_retain_render_products(r, {}); result.status != 0)
    return result;
  r->stage = stage;
  r->viewportReadOrdinal.reset();
  ++r->motionAssetGeneration;
  r->sceneResetPending = true;
  r->shadowHalf = 0;
  r->surfaceIdentities.clear();
  r->built = false;
  return {0};
}
ovgl_result_t ovgl_set_camera(ovgl_renderer_t *r, const ovgl_camera_t *camera) {
  if (!r || !camera || camera->image_width <= 0 || camera->image_height <= 0)
    return fail("Invalid camera");
  try {
    cameraMatrix(*camera, r->projection);
    r->camera = *camera;
    r->cameraExposure = 1;
    return {0};
  } catch (const std::exception &e) {
    return fail(e.what());
  }
}
ovgl_result_t ovgl_set_projection(ovgl_renderer_t *r,
                                  const ovgl_projection_t *projection) {
  if (!r || !projection || (projection->type != 0 && projection->type != 1))
    return fail("Invalid projection");
  try {
    cameraMatrix(r->camera, *projection);
    r->projection = *projection;
    return {0};
  } catch (const std::exception &e) {
    return fail(e.what());
  }
}
static ovgl_result_t renderFrame(ovgl_renderer_t *r, ovstage_ordinal_t ordinal,
                                 void *output, int width, int height,
                                 ovr::ColorBuffer *retained,
                                 bool depthOnly = false, const char* product = nullptr) {
  if (!r || !r->stage || (!depthOnly && !output) ||
      width <= 0 || height <= 0)
    return fail("Invalid Raster render request");
  r->depthValid = false;
  try {
    const bool profileFirstFrame = !r->gpu && std::getenv("OVR_PROFILE_LOAD");
#ifdef OVR_BUILD_MDL
    const bool profileShadowTransition=r->directLitMaterials &&
        r->renderEffects.shadows && !r->directLitShadows &&
        std::getenv("OVR_PROFILE_SHADOW_TRANSITION");
#else
    const bool profileShadowTransition=false;
#endif
    auto now = [profileFirstFrame,profileShadowTransition] {
      return profileFirstFrame || profileShadowTransition ? std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now().time_since_epoch()).count() : 0.;
    };
    const double started = now();
    // A local future joins on every exit, including scene collection failure.
    std::future<std::unique_ptr<ovr::Renderer>> initializing;
    if (!r->gpu) {
      const auto options = backendOptions(*r, width, height);
      const char *overlap = std::getenv("OVR_ASYNC_BACKEND_INIT");
      if (!overlap || std::strcmp(overlap, "0") != 0) {
        auto* preparation = r->backendPreparation;
        if (ovr_backend_preparation_matches(preparation, width, height))
          initializing = std::move(preparation->future);
        if (!initializing.valid())
          initializing = std::async(std::launch::async, [options] {
            return std::make_unique<ovr::Renderer>(options);
          });
      } else {
        r->gpu = std::make_unique<ovr::Renderer>(options);
      }
      r->width = width;
      r->height = height;
      r->built = false;
    }
    r->width = width;
    r->height = height;
    bool directLit=false;
#ifdef OVR_BUILD_MDL
    const char* directLitSetting=std::getenv("OVR_EXPERIMENTAL_DIRECT_RASTER_LIT");
    const bool simpleLitRequested = directLitSetting &&
        std::strcmp(directLitSetting,"1")==0 &&
        !r->backgroundBakeRequested &&
        ovr::defaultBackend()==ovr::BackendKind::Vulkan &&
        r->renderEffects.shading==ovr::ShadingMode::Lit &&
        !r->renderEffects.globalIllumination &&
        !r->renderEffects.reflections && !r->renderEffects.screenSpaceReflections &&
        !r->screenSpaceReflections &&
        !ovr::usesSceneProbes(r->indirectLighting.mode) &&
        r->areaShadows.mode==ovr::AreaShadowMode::Raster &&
        !r->filterableAreaShadows.resources.enabled;
    if(simpleLitRequested) {
      // The backend's construction-time pipeline choices are authoritative.
      // Only this candidate joins initialization early; richer Lit and minimal
      // modes retain their existing collection/backend overlap.
      if(initializing.valid()) r->gpu=initializing.get();
      const auto* backend=r->gpu->backendInterface<ovr::detail::MaterialProgramBackend>();
      directLit=backend && backend->supportsRasterLitSimple();
    }
#endif
    bool materialModeChanged=
        r->minimalMaterials != (r->renderEffects.shading != ovr::ShadingMode::Lit);
#ifdef OVR_BUILD_MDL
    materialModeChanged|=r->directLitMaterials!=directLit;
#endif
    const bool rebuildScene = !r->built || r->ordinal != ordinal || materialModeChanged;
    if (rebuildScene)
      r->rebuild(ordinal, initializing, directLit);
#ifdef OVR_BUILD_MDL
    else if (directLit && r->renderEffects.shadows && !r->directLitShadows)
      r->ensureLitShadowPrograms();
    if(r->backgroundPreparationActive) {
      if(r->backgroundPreparationFirstFrame) r->backgroundPreparationFirstFrame=false;
      else r->publishBackgroundMaterials();
    }
#endif
    // A rebuild has uploaded the lights with the current policy already.
    if (r->lightPolicyDirty && !rebuildScene) {
      std::lock_guard lock(sceneMutex);
      r->reapplyLightShadowPolicy();
    }
    r->lightPolicyDirty = false;
    {
      ovr::detail::WallProfile viewProfile("renderer-view", ordinal);
      if (r->gpu->capabilities().retainedViews) {
        const auto view = product ? r->productViews.find(product) : r->productViews.end();
        if (product && view == r->productViews.end())
          throw std::logic_error("Render product has no registered view");
        const uint64_t identity = product ? view->second.identity : 0;
        r->gpu->activateView(identity, width, height);
      } else {
        r->gpu->resize(width, height);
      }
      if (!depthOnly)
        r->gpu->setPresentationTarget(product ? std::string_view(product) : std::string_view());
      viewProfile.mark("activate");
    }
    const double rebuilt = now();
    if (r->directTransforms && r->directVisibility && directSceneEnabled() &&
        !r->hasPointInstances && !r->scene.ngaussian_fields &&
        (!std::getenv("OVR_COMPARE_DIRECT_RENDER") || r->directPublished))
      r->seedDirectInstances();
#ifdef OVR_BUILD_MDL
    if(r->directMaterialScene && !depthOnly)
      r->ensureMaterialPrograms(r->selectionState.enabled &&
          !r->selectionState.groups.empty(),false);
#endif
    auto camera = r->camera;
    camera.image_width = width;
    camera.image_height = height;
    // Explicit zero-count draw prevents the core's default whole-buffer
    // draw when every resident mesh is hidden.
    const ovr::Draw empty{};
    std::span<const ovr::Draw> draws =
        r->draws.empty() ? std::span(&empty, 1) : std::span(r->draws);
    const bool compareDirect =
        !depthOnly && r->directTransforms && r->directVisibility &&
        std::getenv("OVR_COMPARE_DIRECT_RENDER") && !r->directPublished;
    const float shadowSeed = r->shadowHalf;
    const auto lighting =
        depthOnly ? ovr::Lighting{} : r->frameLighting(camera);
    ovr::FrameRequest request;
    request.viewProjection = cameraMatrix(camera, r->projection);
    request.instances = r->instances;
    request.retainedInstances = &r->instances;
    request.instanceTransformSource = &r->instanceTransforms;
    // An empty scene uses the backend's implicit identity instance, for which
    // no scene correspondence is asserted.
    request.instanceKeys = r->instanceMotionKeys;
    request.resetHistory = r->submittedMotionAssetGeneration != r->motionAssetGeneration;
    request.resetScene = r->sceneResetPending;
#ifdef OVR_BUILD_MDL
    request.prepareOpacityPipelines = r->backgroundPreparationActive && !r->backgroundDiffuseMode;
    request.allowProvisionalPipeline = true;
#endif
    request.draws = draws;
    if (!r->draws.empty()) request.drawsIdentity = r->drawsIdentity;
    request.lighting = lighting;
    request.effects = r->renderEffects;
    request.strictTransformPrecision = r->strictTransformPrecision;
    if (!depthOnly) {
      request.debugLines = r->debugLines; request.wireframe = r->wireframe;
      if (r->meshEdgeSettings.style.enabled) {
        r->prepareMeshEdges();
        request.meshEdges={r->meshEdgeDraws,r->meshEdgeSettings.style,
          r->meshEdgeSettings.mode,r->meshEdgeSettings.creaseDegrees};
      }
    }
    if (!depthOnly && r->selectionState.enabled && !r->selectionState.groups.empty()) {
      if (r->outlineGroupsDirty) {
        std::vector<uint32_t> groups;
        groups.reserve(r->instanceMeshes.size());
        for (auto selected : r->instanceIdentities) {
          const auto& identity = r->selectionIdentities.at(selected);
          // An authored Xform selection owns its visible descendants. Walk
          // complete path components so /World/Part never selects /World/Part2;
          // the closest selected ancestor wins over a broader assembly group.
          std::string_view path = identity.ownerPath;
          uint32_t group = 0;
          while (!path.empty()) {
            const auto found = r->selectionState.groups.find(path);
            if (found != r->selectionState.groups.end()) {
              group = found->second;
              break;
            }
            if (path == "/") break;
            const auto slash = path.rfind('/');
            if (slash == std::string::npos) break;
            path = path.substr(0, slash == 0 ? 1 : slash);
          }
          groups.push_back(group);
        }
        r->outlineGroups = std::move(groups);
        r->outlineGroupsDirty = false;
      }
      request.selection.groups = r->outlineGroups;
      request.selection.styles = r->selectionState.styles;
      request.selection.width = r->selectionState.width;
      request.selection.fillMode = r->selectionState.fillMode;
    }
    request.indirectUpdateBudget=ovr::usesSceneProbes(r->indirectLighting.mode) ? r->indirectLighting.probeUpdates : 0;
    request.areaShadowUpdateBudget=r->areaShadows.freshConnectionsPerFrame;
    request.areaShadowVisibilityUncertainty=r->areaShadows.maxVisibilityUncertainty;
    request.filterableAreaShadows=r->filterableAreaShadows.evaluation;
    request.giVisibilityReuse=r->giVisibilityReuse.evaluation;
    request.colorReadback = !depthOnly && (!retained || compareDirect);
    request.depthReadback = r->captureDepth;
    request.gpuCapture = retained != nullptr;
    request.dmaBufCapture = request.gpuCapture && r->dmaBufOutput &&
                            r->gpu->capabilities().dmaBufCapture;
    request.depthOnly = depthOnly;
#ifdef OVR_BUILD_MDL
    if (depthOnly && r->directMaterialScene) {
      r->ensureMaterialPrograms(false,true);
      const std::array<std::array<float,16>,1> views{request.viewProjection};
      const ovr::DepthCaptureRequest capture{uint32_t(width),uint32_t(height),
          std::span<const std::array<float,16>>(views),request.instances,request.draws,
          {},request.instanceTransformSource};
      auto captured=r->gpu->captureDepth(capture);
      auto &frame=r->frame;
      frame.gpuMilliseconds=captured.gpuMilliseconds;
      std::vector<float> depth(size_t(width)*height);
      captured.copyToHost(depth);
      const double near=float(r->projection.clipping_near > 0 ? r->projection.clipping_near : .02);
      const double far=float(r->projection.clipping_far > 0 ? r->projection.clipping_far : 10000);
      frame.depth.resize(depth.size());
      for(size_t i=0;i<depth.size();++i)
        frame.depth[i]=ovr::linearDepth(depth[i],near,far,
            r->projection.type==OVGL_PROJECTION_ORTHOGRAPHIC);
      r->depthValid=true;
      r->provisionalFrame=false;
      return {0};
    }
#endif
    if (!depthOnly && ovr::detail::environmentVisibilityEnabled(r->renderEffects) &&
        lighting.environmentControl[3]>0) {
      // Hidden/empty geometry has no receiver bounds. Do not submit an
      // environment visibility volume for the explicit zero-count draw.
      // Backends without environment visibility (WebGPU) light with the
      // environment unoccluded instead of failing the frame.
      if (r->environmentVisibilityEnabled && r->gpu->capabilities().environmentVisibility &&
          std::any_of(draws.begin(), draws.end(), [](const ovr::Draw& draw) {
            return draw.indexCount != 0 && draw.instanceCount != 0;
          })) {
        r->resolveSceneBounds();
        request.environmentVisibility.enabled=true;
        for (unsigned c=0;c<3;++c) {
          const float span=std::max(r->scene.bounds_max[c]-r->scene.bounds_min[c],.01f);
          request.environmentVisibility.minimum[c]=r->scene.bounds_min[c]-.02f*span;
          request.environmentVisibility.maximum[c]=r->scene.bounds_max[c]+.02f*span;
        }
      }
    }
    const double requestReady = now();
    auto token = r->gpu->submit(request);
    // Progressive work (pipelines, scene-probe GI) reports not converged.
    r->provisionalFrame = token.provisional || token.converging;
    const double submitted = now();
    r->submittedMotionAssetGeneration = r->motionAssetGeneration;
    r->sceneResetPending = false;
    if (retained && !compareDirect && !r->captureDepth && ovr_allow_deferred_frame() &&
        !r->frameDiagnostics) {
      *retained = r->gpu->retainColorDeferred(token);
      r->frame.gpuMilliseconds = 0;
      if (profileFirstFrame)
        std::fprintf(stderr,
            "OVR first-frame rebuild=%.3f prepare=%.3f submit=%.3f retain-deferred=%.3f ms\n",
            rebuilt-started, requestReady-rebuilt, submitted-requestReady,
            now()-submitted);
      if(profileShadowTransition)
        std::fprintf(stderr,
            "OVR shadow-transition upgrade=%.3f prepare=%.3f submit=%.3f retain-deferred=%.3f ms\n",
            rebuilt-started,requestReady-rebuilt,submitted-requestReady,now()-submitted);
      return {0};
    }
    auto captured = r->gpu->waitView(token);
    const double capturedAt = now();
    if (retained)
      *retained = r->gpu->retainColor(token);
    auto &frame = r->frame;
    frame.gpuMilliseconds = captured.gpuMilliseconds;
    if (std::getenv("OVR_PROFILE_GPU"))
      std::fprintf(stderr, "OVRGPU ordinal=%llu milliseconds=%.6f\n",
                   static_cast<unsigned long long>(ordinal), captured.gpuMilliseconds);
    if (r->captureDepth) {
      // Match the float precision of the planes in cameraMatrix.
      double near = float(
          r->projection.clipping_near > 0 ? r->projection.clipping_near : .02);
      double far = float(
          r->projection.clipping_far > 0 ? r->projection.clipping_far : 10000);
      frame.depth.resize(captured.depth.size());
      for (size_t i = 0; i < captured.depth.size(); ++i)
        frame.depth[i] = ovr::linearDepth(captured.depth[i], near, far,
                                          r->projection.type ==
                                              OVGL_PROJECTION_ORTHOGRAPHIC);
      r->depthValid = true;
    }
    if (!captured.rgba.empty())
      std::memcpy(output, captured.rgba.data(), captured.rgba.size());
    if (compareDirect) {
      ovr::FrameResult reference{captured.gpuMilliseconds,
          {captured.rgba.begin(), captured.rgba.end()}, {captured.depth.begin(), captured.depth.end()}};
      r->compareDirectFrame(camera, lighting, reference, shadowSeed);
    }
    if (profileFirstFrame)
      std::fprintf(stderr,
          "OVR first-frame rebuild=%.3f prepare=%.3f submit=%.3f wait=%.3f finish=%.3f ms\n",
          rebuilt-started, requestReady-rebuilt, submitted-requestReady,
          capturedAt-submitted, now()-capturedAt);
    if(profileShadowTransition)
      std::fprintf(stderr,
          "OVR shadow-transition upgrade=%.3f prepare=%.3f submit=%.3f wait=%.3f finish=%.3f ms\n",
          rebuilt-started,requestReady-rebuilt,submitted-requestReady,
          capturedAt-submitted,now()-capturedAt);
    return {0};
  } catch (const std::exception &e) {
    r->built = false;
    return fail(e.what());
  }
}
ovgl_result_t ovgl_render_frame(ovgl_renderer_t *r, ovstage_ordinal_t ordinal,
                                void *output, int width, int height) {
  return renderFrame(r, ordinal, output, width, height, nullptr);
}
ovgl_result_t ovr_render_depth_frame(ovgl_renderer_t *r,
                                     ovstage_ordinal_t ordinal, int width,
                                     int height, const char* product) {
  if (!r || !r->captureDepth)
    return fail("Depth capture is not armed");
  return renderFrame(r, ordinal, nullptr, width, height, nullptr, true, product);
}
ovgl_result_t ovr_render_frame(ovgl_renderer_t *r, ovstage_ordinal_t ordinal,
                               ovrtx_ovgl_detail::FrameBuffer *output,
                               int width, int height, const char* product) {
  const char *setting = std::getenv("OVR_GPU_OUTPUT");
  if (setting && std::strcmp(setting, "1") != 0)
    return renderFrame(r, ordinal, output->data(), width, height, nullptr, false, product);
  try {
    ovr::ColorBuffer retained;
    auto result =
        renderFrame(r, ordinal, output->data(), width, height, &retained, false, product);
    if (result.status != 0)
      return result;
    output->gpu = std::move(retained);
    output->hostReady = false;
    return {0};
  } catch (const std::exception &error) {
    return fail(error.what());
  }
}
extern "C" void ovr_set_dma_buf_output(ovgl_renderer_t *r, bool enabled) {
  if (r) r->dmaBufOutput = enabled;
}
extern "C" void ovr_set_large_scene(ovgl_renderer_t *r, bool enabled) {
  if (r) r->largeScene = enabled;
}
static ovgl_result_t refreshTransforms(ovgl_renderer_t *r,
                                      ovstage_ordinal_t ordinal,
                                      bool refreshLights,
                                      const char *const *boundedRoots = nullptr,
                                      size_t boundedRootCount = 0) {
  if (!r || !r->built || !r->stage)
    return fail("Scene is not built");
  try {
    std::lock_guard lock(sceneMutex);
    if (r->scene.ngaussian_fields)
      return {0};
    const bool profile = std::getenv("OVR_PROFILE_REFRESH") != nullptr;
    const auto now = [profile] {
      return profile ? std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now().time_since_epoch()).count()
                     : 0.0;
    };
    const double start = now();
    const ovr::source::SceneReadContext viewportContext(r->stage, r->viewportReadOrdinal.value_or(ordinal));
    const auto& readContext = r->sourceInputs.context ? *r->sourceInputs.context : viewportContext;
    bool transformsChanged = false;
    // This selects input publication policy, not a promise that every draw can
    // run on the GPU. Backend fallback/strict consumers validate raw snapshots
    // explicitly before using CPU numerical guarantees.
    const bool rawPoseInputs = r->gpu && r->gpu->backendKind() == ovr::BackendKind::Vulkan &&
        ovr::detail::cameraOnlyRenderEffects(r->renderEffects) &&
        !(r->renderEffects.shading == ovr::ShadingMode::Lit &&
          r->renderEffects.globalIllumination &&
          ovr::usesSceneProbes(r->indirectLighting.mode)) &&
        !r->strictTransformPrecision;
    if (!ovr_scene_refresh_xforms(readContext, &r->scene,
            r->hasPointInstances ? &r->selectionIdentities : nullptr,
            r->hasPointInstances ? &r->pointTransforms : nullptr, &transformsChanged,
            &r->transformChanges, true, true, rawPoseInputs, rawPoseInputs,
            boundedRoots, boundedRootCount))
      throw std::runtime_error(ovgl_scene_last_error());
    const double transformed = now();
    if (refreshLights) {
      if (!ovr_scene_refresh_lights(readContext, &viewportContext) ||
          !ovr_scene_refresh_dome(readContext, &r->scene))
        throw std::runtime_error(ovgl_scene_last_error());
      r->updateEnvironment(ovr::lighting::sceneDomes());
      r->snapshotLights();
    }
    const double lit = now();
    // Ownership/provenance can change even when all resolved worlds compare
    // equal. Every successful packet must reach the authoritative source.
    const size_t published = r->refreshInstanceTransforms(&r->transformChanges);
    if (profile) {
      const auto point = r->pointTransforms.stats();
      std::fprintf(stderr, "OVRREFRESH ordinal=%llu read_ms=%.6f lights_ms=%.6f "
          "publish_ms=%.6f changed=%u instancers=%zu prototypes=%zu composed=%zu local_composed=%zu point_changed=%zu decoded=%zu reused=%zu publish_checked=%zu bounds_placements=%zu bounds_blocks=%zu deferred_worlds=%zu\n",
          static_cast<unsigned long long>(ordinal), transformed-start, lit-transformed,
          now()-lit, unsigned(transformsChanged), point.instancers, point.prototypes,
          point.composed, point.localComposed, point.changed, point.decoded, point.reused, published,
          point.boundsPlacements, point.boundsBlocks, point.deferredWorlds);
    }
    r->directBoundsRefreshed = true;
    r->ordinal = ordinal;

    return {0};
  } catch (const std::exception &e) {
    r->built = false;
    return fail(e.what());
  }
}
ovgl_result_t ovgl_refresh_mesh_transforms(ovgl_renderer_t *r,
                                           ovstage_ordinal_t ordinal) {
  return refreshTransforms(r, ordinal, true);
}
ovgl_result_t ovgl_refresh_transforms(ovgl_renderer_t *r,
                                      ovstage_ordinal_t ordinal) {
  return ovgl_refresh_mesh_transforms(r, ordinal);
}
static bool partialRefreshLights(ovgl_renderer_t *r, const char *const *paths,
                                 size_t count);
ovgl_result_t ovgl_refresh_transforms_bounded(ovgl_renderer_t *r,
                                              ovstage_ordinal_t ordinal,
                                              const char *const *paths, size_t count) {
  if (!r || (!paths && count))
    return fail("Invalid bounded transform refresh");
  static const char *const noRoots[] = {nullptr};
  const char *setting = std::getenv("OVR_BOUNDED_MESH_REFRESH");
  if (setting && std::strcmp(setting, "0") == 0)
    return refreshTransforms(r, ordinal, partialRefreshLights(r, paths, count));
  return refreshTransforms(r, ordinal, partialRefreshLights(r, paths, count),
                           paths ? paths : noRoots, count);
}
ovgl_result_t ovgl_refresh_transforms_partial(ovgl_renderer_t *r,
                                              ovstage_ordinal_t ordinal,
                                              const char *const *paths, size_t count) {
  if (!r || (!paths && count))
    return fail("Invalid partial transform refresh");
  return refreshTransforms(r, ordinal, partialRefreshLights(r, paths, count));
}
static bool partialRefreshLights(ovgl_renderer_t *r, const char *const *paths,
                                 size_t count) {
  const char *setting = std::getenv("OVR_TARGETED_LIGHT_REFRESH");
  bool refreshLights = (setting && std::strcmp(setting, "0") == 0) || r->lightPaths.empty();
  // The change window treats paths as subtree roots. Candidates include native
  // viewport lights and authored domes. Camera motion still rotates the native
  // pair's camera-local directions in frameLighting without re-reading domes.
  // Same subtree-cover rule as ovgl_scene_path_covers, but probing each
  // light's ancestors in an index of the window instead of comparing every
  // window path with every light (a complete proxy refresh can list ~1M paths).
  if (refreshLights || !count) return refreshLights;
  const ovgl::detail::SubtreePathSet roots(paths, count);
  for (const auto &light : r->lightPaths)
    if (roots.contains(light.c_str())) return true;
  return false;
}
bool ovgl_is_scene_light(ovgl_renderer_t *r, const char *path) {
  if (!r || !r->built || !path) return false;
  for (const auto &light : r->lightPaths)
    if (light == path) return true;
  for (const auto &dome : r->domes)
    if (dome.path == path) return true;
  return false;
}
ovgl_result_t ovgl_refresh_materials(ovgl_renderer_t *r, ovstage_ordinal_t) {
  if (r)
    r->built = false;
  return fail("Raster material refresh requires a scene rebuild");
}
int32_t ovgl_get_mesh_count(ovgl_renderer_t *r) {
  return r && r->built ? r->scene.nmeshes : -1;
}
ovgl_result_t ovgl_get_stats(ovgl_renderer_t *r, ovgl_stats_t *out) {
  if (!r || !out)
    return fail("Invalid stats request");
  try {
    std::lock_guard lock(sceneMutex);
    r->resolveSceneBounds();
    *out = {};
    out->mesh_count = r->scene.nmeshes;
    out->triangle_count = r->residentIndexCount / 3;
    out->last_render_ordinal = r->ordinal;
    out->bounds_valid = r->built && r->scene.nmeshes > 0;
    out->up_axis = r->scene.up_axis;
    std::copy_n(r->scene.bounds_min, 3, out->bounds_min);
    std::copy_n(r->scene.bounds_max, 3, out->bounds_max);
    return {0};
  } catch (const std::exception &e) {
    return fail(e.what());
  }
}
ovgl_result_t ovgl_pick_rect_gpu(ovgl_renderer_t *r, double left, double top,
                                 double right, double bottom,
                                 const ovgl_pick_result_t **out, size_t *count) {
  if(out)*out=nullptr;
  if(count)*count=0;
  if(!r || !out || !count || !r->stage)
    return fail("Invalid Raster selection request");
  r->pickResults.clear();
  r->pickIds.clear();
  try {
    if(!std::isfinite(left) || !std::isfinite(top) || !std::isfinite(right) || !std::isfinite(bottom) ||
       left<0 || top<0 || right>1 || bottom>1 || left>right || top>bottom)
      throw std::invalid_argument("Selection rectangle must be ordered and inside [0,1]");
    if(!r->gpu || !r->built || left==right || top==bottom)return {0};
#ifdef OVR_BUILD_MDL
    r->ensureMaterialPrograms(true,false);
#endif
    if(r->instanceMeshes.size()!=r->instances.size() || r->instanceIdentities.size()!=r->instances.size())
      throw std::runtime_error("Selection instance identity is out of date");
    ovr::SelectionRequest query;query.width=uint32_t(r->width);query.height=uint32_t(r->height);
    const auto x=uint32_t(std::floor(left*r->width)),y=uint32_t(std::floor(top*r->height));
    const auto endX=std::min(query.width,uint32_t(std::ceil(right*r->width)));
    const auto endY=std::min(query.height,uint32_t(std::ceil(bottom*r->height)));
    query.rectangle={x,y,endX-x,endY-y};
    auto camera=r->camera;camera.image_width=r->width;camera.image_height=r->height;
    query.viewProjection=cameraMatrix(camera,r->projection);query.instances=r->instances;
    query.instanceTransformSource=&r->instanceTransforms;
    const ovr::Draw empty{};query.draws=r->draws.empty()?std::span(&empty,1):std::span(r->draws);
    const auto hits=r->gpu->select(query);
#ifdef OVR_BUILD_MDL
    if (std::getenv("OVR_PROFILE_VISIBLE_MATERIALS") &&
        left == 0 && top == 0 && right == 1 && bottom == 1) {
      std::unordered_set<uint32_t> visibleMaterials, frustumMaterials;
      std::unordered_set<uint32_t> frustumInstances;
      std::unordered_set<uintptr_t> sceneRecipes, visibleRecipes, frustumRecipes;
      std::unordered_set<uintptr_t> visibleImages, frustumImages;
      for (uintptr_t recipe : r->materialRecipeIds)
        if (recipe) sceneRecipes.insert(recipe);
      auto markMaterial = [&](uint32_t instance,
                              std::unordered_set<uint32_t>& materials,
                              std::unordered_set<uintptr_t>& recipes,
                              std::unordered_set<uintptr_t>& images) {
        const auto mesh=r->instanceMeshes.at(instance);
        const auto material=uint32_t(r->scene.meshes[mesh].material_index);
        materials.insert(material);
        if (material < r->materialRecipeIds.size()) {
          const uintptr_t recipe=r->materialRecipeIds[material];
          if (recipe) recipes.insert(recipe);
          for (uintptr_t image : r->materialImageIds[material])
            images.insert(image);
        }
      };
      for (const auto& hit : hits)
        markMaterial(hit.instance,visibleMaterials,visibleRecipes,visibleImages);
      const ovr::detail::Frustum cameraFrustum(query.viewProjection);
      for (const auto& draw : query.draws)
        for (uint32_t j=0;j<draw.instanceCount;++j) {
          const auto instance=draw.firstInstance+j;
          if (cameraFrustum.outside(ovr::detail::WorldBounds(draw,r->instanceTransforms.at(instance).matrix)))
            continue;
          if (frustumInstances.insert(instance).second)
            markMaterial(instance,frustumMaterials,frustumRecipes,frustumImages);
        }
      size_t frustumMisses=0;
      for (const auto& hit : hits)
        frustumMisses+=!frustumInstances.contains(hit.instance);
      auto imageBytes = [&](const std::unordered_set<uintptr_t>& images) {
        size_t bytes=0;
        for (uintptr_t image : images) bytes+=r->materialImageBytes.at(image);
        return bytes;
      };
      size_t sceneImageBytes=0;
      for (const auto& entry : r->materialImageBytes) sceneImageBytes+=entry.second;
      std::fprintf(stderr,
          "OVR frustum-materials candidate-instances=%zu candidate-materials=%zu "
          "candidate-recipes=%zu candidate-images=%zu candidate-image-bytes=%zu "
          "visible-misses=%zu\n",
          frustumInstances.size(),frustumMaterials.size(),frustumRecipes.size(),
          frustumImages.size(),imageBytes(frustumImages),frustumMisses);
      std::fprintf(stderr,
          "OVR visible-materials instances=%zu visible-instances=%zu scene-materials=%zu "
          "visible-materials=%zu scene-recipes=%zu visible-recipes=%zu "
          "scene-images=%zu visible-images=%zu scene-image-bytes=%zu visible-image-bytes=%zu\n",
          r->instances.size(),hits.size(),r->materials.size(),
          visibleMaterials.size(),sceneRecipes.size(),visibleRecipes.size(),
          r->materialImageBytes.size(),visibleImages.size(),
          sceneImageBytes,imageBytes(visibleImages));
    }
#endif
    std::unordered_map<std::string,size_t> paths;
    const auto forward=normalize(sub(Vec{camera.target[0],camera.target[1],camera.target[2]},Vec{camera.eye[0],camera.eye[1],camera.eye[2]}));
    for(const auto& hit:hits){
      const auto mesh=r->instanceMeshes.at(hit.instance);
      if(mesh>=uint32_t(r->scene.nmeshes))throw std::runtime_error("Invalid selection mesh identity");
      const auto selected=r->instanceIdentities.at(hit.instance);
      const char* path=r->selectionIdentities.at(selected).ownerPath.c_str();
      if(!path || !*path)continue;
      if(std::strlen(path)>=sizeof(ovgl_pick_result_t{}.path))
        throw std::runtime_error("Selection prim path exceeds bridge capacity");
      if(!paths.emplace(path,paths.size()).second)continue;
      ovgl_pick_result_t result{};result.hit=1;std::strcpy(result.path,path);
      Vec delta{};for(unsigned c=0;c<3;++c){result.world_pos[c]=hit.position[c];delta[c]=hit.position[c]-camera.eye[c];}
      result.distance=r->projection.type==OVGL_PROJECTION_ORTHOGRAPHIC?dot(delta,forward):std::sqrt(dot(delta,delta));
      r->pickIds.push_back(r->selectionIds.at(selected));
      r->pickResults.push_back(result);
    }
    *out=r->pickResults.data();*count=r->pickResults.size();return {0};
  }catch(const std::exception& e){r->pickResults.clear();r->pickIds.clear();return fail(e.what());}
}
uint64_t ovr_selection_geometry_id(const ovgl_renderer* r, size_t hit) {
  return r && hit < r->pickIds.size() ? r->pickIds[hit] : 0;
}
ovgl_result_t ovgl_pick(ovgl_renderer_t *r, double ndcX, double ndcY,
                        ovgl_pick_result_t *out) {
  if(out)*out={};
  if(!r || !out || !std::isfinite(ndcX) || !std::isfinite(ndcY) ||
     ndcX < -1 || ndcX > 1 || ndcY < -1 || ndcY > 1)
    return fail("Invalid Raster point selection request");
  if(r->width<=0 || r->height<=0)return r->stage?ovgl_result_t{0}:fail("Selection requires an attached stage");
  const auto x=std::min(r->width-1,int(std::floor((ndcX*.5+.5)*r->width)));
  const auto y=std::min(r->height-1,int(std::floor((.5-ndcY*.5)*r->height)));
  const ovgl_pick_result_t* hits=nullptr;size_t count=0;
  // Interior edges preserve exactly one pixel through floor/ceil conversion;
  // normalized integer edges can round onto an adjacent pixel.
  const auto status=ovgl_pick_rect_gpu(r,(x+.25)/r->width,(y+.25)/r->height,
                                    (x+.75)/r->width,(y+.75)/r->height,&hits,&count);
  if(status.status==0 && count)*out=hits[0];
  return status;
}
int ovr_set_selection(ovgl_renderer* r, const ovr::ProviderSelection* state) {
  if (!r || !state) return fail("Invalid selection state").status;
  try {
    auto next = *state;
    r->selectionState = std::move(next);
    r->outlineGroupsDirty = true;
    return 0;
  } catch (const std::exception& e) { return fail(e.what()).status; }
}
void ovgl_renderer::prepareMeshEdges() {
  meshEdgeDraws.clear();
  std::vector<ovr::GeometryChunk> geometry;
  for (const auto &draw:draws) {
    if (!draw.indexCount || !draw.instanceCount) continue;
    const auto key=std::pair(draw.firstIndex,draw.indexCount);
    auto found=meshEdgeCache.find(key);
    if (found==meshEdgeCache.end()) {
      if (geometry.empty()) {
        if (residentChunks.empty()) geometry.push_back({vertices,indices});
        else for (const auto &chunk:residentChunks) geometry.push_back(ovr::GeometryChunk::retained(chunk));
      }
      auto topology=std::make_shared<const ovr::geometry::EdgeTopology>(
        ovr::provider::prepareMeshEdgeTopology(geometry,draw.firstIndex,draw.indexCount,meshEdgeSettings.weldPositions));
      found=meshEdgeCache.emplace(key,std::move(topology)).first;
      if (std::getenv("OVR_PROFILE_CULL")) {
        // Preparation-only diagnostics: no per-frame scans or temporary edge
        // lists. Count the same retained predicate used by the GPU shader.
        const auto records=found->second->records();
        const float cosine=float(std::cos(double(meshEdgeSettings.creaseDegrees)*3.14159265358979323846/180));
        size_t selected=0,forced=0;
        for (const auto &record:records) {
          forced+=record.forced!=0;
          selected+=meshEdgeSettings.mode==ovr::geometry::EdgeMode::Unique ||
              record.forced || record.creaseCosine<=cosine;
        }
        std::fprintf(stderr,"OVREDGEPREP first=%u indices=%u records=%zu selected=%zu forced=%zu\n",
          draw.firstIndex,draw.indexCount,records.size(),selected,forced);
      }
    }
    meshEdgeDraws.push_back({found->second,draw.firstInstance,draw.instanceCount,draw.boundsMin,draw.boundsMax});
  }
}
void ovr_set_mesh_edges(ovgl_renderer* r,const OvrMeshEdgeSettings& settings) {
  if (!r) throw std::invalid_argument("Invalid mesh edge renderer");
  if (r->meshEdgeSettings.weldPositions!=settings.weldPositions) r->meshEdgeCache.clear();
  r->meshEdgeSettings=settings;
}
OvrMeshEdgeSettings ovr_get_mesh_edges(const ovgl_renderer* r) {
  if (!r) throw std::invalid_argument("Invalid mesh edge renderer");
  return r->meshEdgeSettings;
}
void ovr_set_wireframe(ovgl_renderer* r, const ovr::Wireframe& settings) {
  if (!r) throw std::invalid_argument("Invalid wireframe renderer");
  r->wireframe=settings;
}
ovr::Wireframe ovr_get_wireframe(const ovgl_renderer* r) {
  if (!r) throw std::invalid_argument("Invalid wireframe renderer");
  return r->wireframe;
}
void ovr_replace_debug_lines(ovgl_renderer* r, std::vector<ovr::DebugLine>&& next) {
  if (!r) throw std::invalid_argument("Invalid debug-line renderer");
  r->debugLines.swap(next);
}
uint32_t ovr_debug_line_count(const ovgl_renderer* r) {
  if (!r) throw std::invalid_argument("Invalid debug-line renderer");
  return uint32_t(r->debugLines.size());
}
void ovr_set_render_effects(ovgl_renderer *r, const ovr::RenderEffects &effects) {
  if (!r) throw std::invalid_argument("Null renderer");
  // Uploaded lights carry the shadow policy (applyLightShadowPolicy): a change
  // in whether shadows render needs the lights, and their far field, again.
  // Upload them again rather than rebuild the scene: an attached stage's step
  // offers only its incremental snapshot, from which a rebuild fails.
  const auto renders = [](const ovr::RenderEffects &e) {
    return e.shadows && e.shading != ovr::ShadingMode::Diffuse &&
           e.shading != ovr::ShadingMode::FlatDiffuse;
  };
  if (renders(r->renderEffects) != renders(effects)) r->lightPolicyDirty = true;
  r->renderEffects = effects;
}
ovr::RenderEffects ovr_get_render_effects(const ovgl_renderer *r) {
  if (!r) throw std::invalid_argument("Null renderer");
  return r->renderEffects;
}
void ovr_set_transform_precision(ovgl_renderer *r, bool strict) {
  if (!r) throw std::invalid_argument("Null renderer");
  r->strictTransformPrecision = strict;
}
bool ovr_get_transform_precision(const ovgl_renderer *r) {
  if (!r) throw std::invalid_argument("Null renderer");
  return r->strictTransformPrecision;
}
void ovr_set_indirect_lighting(ovgl_renderer *r, const ovr::IndirectLightingOptions &options) {
  if(!r)throw std::invalid_argument("Null renderer");
  ovr::detail::validateIndirectLighting(options);
  if(r->giVisibilityReuse.resources.enabled && options.mode!=ovr::IndirectLightingMode::SceneProbes)
    throw std::invalid_argument("Disable GI visibility reuse before leaving SceneProbes mode");
  if(ovr::usesSceneProbes(options.mode) && ovr::defaultBackend()!=ovr::BackendKind::Vulkan)
    throw std::invalid_argument("Scene probe GI is not implemented by this backend");
  if(r->gpu && (options.mode!=r->indirectLighting.mode || options.probeAxis!=r->indirectLighting.probeAxis))
    throw std::invalid_argument("Select indirect mode and grid axis before the first native render");
  r->indirectLighting=options;
}
ovr::IndirectLightingOptions ovr_get_indirect_lighting(const ovgl_renderer *r) {
  if(!r)throw std::invalid_argument("Null renderer");
  return r->indirectLighting;
}
void ovr_set_gi_visibility_reuse(ovgl_renderer *r,const ovr::GiVisibilityReuseSettings& settings) {
  if(!r)throw std::invalid_argument("Null renderer");
  ovr::detail::validateGiVisibilityReuse(settings.evaluation);
  if(settings.resources.enabled && (ovr::defaultBackend()!=ovr::BackendKind::Vulkan ||
      r->indirectLighting.mode!=ovr::IndirectLightingMode::SceneProbes))
    throw std::invalid_argument("GI visibility reuse requires Vulkan SceneProbes resources");
  if(r->gpu && settings.resources!=r->giVisibilityReuse.resources)
    throw std::invalid_argument("Select GI visibility reuse resources before first native render");
  r->giVisibilityReuse=settings;
}
ovr::GiVisibilityReuseSettings ovr_get_gi_visibility_reuse(const ovgl_renderer *r) {
  if(!r)throw std::invalid_argument("Null renderer");
  return r->giVisibilityReuse;
}
void ovr_set_screen_reflections(ovgl_renderer *r, bool enabled) {
  if(!r)throw std::invalid_argument("Null renderer");
  if(enabled && ovr::defaultBackend()!=ovr::BackendKind::Vulkan)
    throw std::invalid_argument("Screen reflections are not implemented by this backend");
  if(r->gpu && enabled!=r->screenSpaceReflections)
    throw std::invalid_argument("Select screen reflection resources before the first native render");
  r->screenSpaceReflections=enabled;
}
bool ovr_get_screen_reflections(const ovgl_renderer *r) {
  if(!r)throw std::invalid_argument("Null renderer");
  return r->screenSpaceReflections;
}
void ovr_set_area_shadows(ovgl_renderer *r, const ovr::AreaShadowOptions &options) {
  if(!r)throw std::invalid_argument("Null renderer");
  ovr::detail::validateAreaShadows(options);
  if(options.mode!=ovr::AreaShadowMode::Raster && r->filterableAreaShadows.resources.enabled)
    throw std::invalid_argument("Retained and filterable area-shadow resources are mutually exclusive");
  if(options.mode!=ovr::AreaShadowMode::Raster && ovr::defaultBackend()!=ovr::BackendKind::Vulkan)
    throw std::invalid_argument("Retained area shadows are not implemented by this backend");
  const auto &current=r->areaShadows;
  if(r->gpu && (options.mode!=current.mode || options.entries!=current.entries ||
      options.samplesPerPatch!=current.samplesPerPatch || options.samplesPerUpdate!=current.samplesPerUpdate ||
      options.patchSize!=current.patchSize))
    throw std::invalid_argument("Select area shadow resources before first native render");
  r->areaShadows=options;
}
ovr::AreaShadowOptions ovr_get_area_shadows(const ovgl_renderer *r) {
  if(!r)throw std::invalid_argument("Null renderer");
  return r->areaShadows;
}
void ovr_set_filterable_area_shadows(ovgl_renderer *r,const ovr::FilterableAreaShadowSettings& settings) {
  if(!r)throw std::invalid_argument("Null renderer");
  ovr::detail::validateFilterableAreaShadows(settings.resources);
  ovr::detail::validateFilterableAreaShadowEvaluation(settings.evaluation);
  if(settings.resources.enabled && (ovr::defaultBackend()!=ovr::BackendKind::Vulkan ||
     r->areaShadows.mode!=ovr::AreaShadowMode::Raster))
    throw std::invalid_argument("Filterable area shadows require Vulkan raster resources");
  if(r->gpu && settings.resources!=r->filterableAreaShadows.resources)
    throw std::invalid_argument("Select filterable area-shadow resources before first native render");
  r->filterableAreaShadows=settings;
}
ovr::FilterableAreaShadowSettings ovr_get_filterable_area_shadows(const ovgl_renderer *r) {
  if(!r)throw std::invalid_argument("Null renderer");
  return r->filterableAreaShadows;
}
ovgl_result_t ovgl_set_ao_settings(ovgl_renderer_t *r, int enabled, float radius,
                                   float bias, float intensity, float strength) {
  if (!r) return fail("Null renderer");
  if (enabled >= 0) r->aoEnabled = enabled != 0;
  // Match the GL adapter contract: negative/non-finite values leave a slider
  // unchanged, while finite nonnegative values clamp to the supported range.
  auto take = [](float value, float &target, float lower, float upper) {
    if (value >= 0 && std::isfinite(value)) target = std::clamp(value, lower, upper);
  };
  take(radius, r->aoSettings[0], 1e-4f, 1e4f);
  take(bias, r->aoSettings[1], 0, 1);
  take(intensity, r->aoSettings[2], 0, 8);
  take(strength, r->aoSettings[3], 0, 1);
  return {0};
}
ovgl_result_t ovgl_get_ao_settings(ovgl_renderer_t *r, int *enabled,
                                   float *radius, float *bias, float *intensity,
                                   float *strength) {
  if (!r) return fail("Null renderer");
  if (enabled)
    *enabled = r->effectiveAoEnabled();
  if (radius)
    *radius = r->aoSettings[0];
  if (bias)
    *bias = r->aoSettings[1];
  if (intensity)
    *intensity = r->aoSettings[2];
  if (strength)
    *strength = r->aoSettings[3];
  return {0};
}
ovgl_result_t ovgl_set_depth_capture(ovgl_renderer_t *r, int enabled) {
  if (!r)
    return fail("Null renderer");
  r->captureDepth = enabled != 0;
  if (!r->captureDepth)
    r->depthValid = false;
  return {0};
}
ovgl_result_t ovgl_get_depth_view(ovgl_renderer_t *r, const float **out,
                                  int *width, int *height) {
  if (out)
    *out = nullptr;
  if (width)
    *width = 0;
  if (height)
    *height = 0;
  if (!r || !out || !width || !height || !r->depthValid)
    return fail("No depth captured for the last frame");
  *out = r->frame.depth.data();
  *width = r->width;
  *height = r->height;
  return {0};
}
ovgl_result_t ovgl_set_point_cloud(ovgl_renderer_t *, int32_t,
                                   const ovgl_point_cloud_t *) {
  return fail("Raster point clouds are not implemented yet");
}
ovgl_result_t ovgl_set_point_cloud_visible(ovgl_renderer_t *, int32_t, int) {
  return fail("Raster point clouds are not implemented yet");
}
ovgl_result_t ovgl_clear_point_clouds(ovgl_renderer_t *) { return {0}; }
}

extern "C" const char* ovr_scene_transform_source(const Scene*, const char*);
extern "C" int ovr_visit_scene_transforms(ovgl_renderer_t* r,
        void (*visit)(void*, const char*, const double*, const float*, const float*, const float*, const float*, bool), void* user) {
    if (!r || !r->built) return 0;
    std::lock_guard lock(sceneMutex);
    for (int i = 0; i < r->scene.nmeshes; ++i) {
        const auto& mesh = r->scene.meshes[i];
        if (mesh.path) visit(user, ovr_scene_transform_source(&r->scene, mesh.path), mesh.world_xform, mesh.local_bounds_min, mesh.local_bounds_max, mesh.bounds_min, mesh.bounds_max, r->directBoundsRefreshed);
    }
    return 1;
}

// Exact retained geometry/light consumers. Product cameras are added by the
// source adapter for the current step, including products with no due frame.
extern "C" uint64_t ovr_world_consumer_revision(ovgl_renderer_t* r) {
    if (!r || !r->built || r->hasPointInstances || r->scene.ngaussian_fields) return 0;
    return r->worldConsumerRevision;
}

extern "C" bool ovr_visit_world_consumers(ovgl_renderer_t* r,
        void (*visit)(void*, const char*), void* user) {
    if (!r || !r->built || r->hasPointInstances || r->scene.ngaussian_fields) return false;
    std::lock_guard lock(sceneMutex);
    for (int i=0;i<r->scene.nmeshes;++i) {
        const auto* path=r->scene.meshes[i].path;
        if (!path) return false;
        visit(user,ovr_scene_transform_source(&r->scene,path));
    }
    for (const auto& light:r->lightDefinitions) visit(user,light.path.c_str());
    for (const auto& dome:r->domes) visit(user,dome.path.c_str());
    return true;
}

extern "C" uint64_t ovr_prototype_local_consumer_revision(ovgl_renderer_t* r) {
    if (!r || !r->built || !r->hasPointInstances ||
        !r->pointTransforms.prototypeLocalPathsReady(r->scene)) return 0;
    // Ordinary-only scenes retain their existing direct-publication protocol.
    // Successful retained updates preserve prototype/mesh membership. Rebuild
    // advances this generation before replacing the scene; failed refreshes
    // revoke tracker readiness (and the adapter marks the scene unbuilt).
    return r->assetGeneration;
}

extern "C" bool ovr_visit_prototype_local_consumers(ovgl_renderer_t* r,
        void (*visit)(void*, const char*), void* user) {
    if (!r || !visit || !r->built) return false;
    std::lock_guard lock(sceneMutex);
    std::vector<std::string> paths;
    if (!r->pointTransforms.prototypeLocalPaths(r->scene,paths)) return false;
    for (const auto& path:paths) visit(user,path.c_str());
    return true;
}

extern "C" uint64_t ovr_retained_world_consumer_revision(ovgl_renderer_t* r) {
    if (!r || !r->built || r->scene.ngaussian_fields ||
        !r->pointTransforms.prototypeLocalPathsReady(r->scene)) return 0;
    return r->worldConsumerRevision;
}

extern "C" bool ovr_visit_retained_world_consumers(ovgl_renderer_t* r,
        void (*visit)(void*, const char*), void* user) {
    if (!r || !visit || !r->built || r->scene.ngaussian_fields) return false;
    std::lock_guard lock(sceneMutex);
    std::vector<std::string> pointPaths;
    if (!r->pointTransforms.instancerWorldPaths(r->scene,pointPaths)) return false;
    std::set<std::string> paths(pointPaths.begin(),pointPaths.end());
    const auto add=[&](const char* path) {
        if (!path || !*path) return false;
        paths.emplace(path);
        return true;
    };
    for (int i=0;i<r->scene.nmeshes;++i) {
        const auto* path=r->scene.meshes[i].path;
        if (!path || !add(ovr_scene_transform_source(&r->scene,path))) return false;
    }
    for (const auto& light:r->lightDefinitions) if (!add(light.path.c_str())) return false;
    for (const auto& dome:r->domes) if (!add(dome.path.c_str())) return false;
    // Gather and validate everything before callbacks: refusal never reports a
    // partial dependency set that could be mistaken for complete coverage.
    for (const auto& path:paths) visit(user,path.c_str());
    return true;
}

extern "C" void ovr_set_direct_scene(ovgl_renderer_t* r,
    const ovr::scene::TransformState* transforms, const ovr::scene::VisibilityState* visibility,
    const uint32_t* changedNodes, size_t changedCount, bool changesComplete) {
  if (r) {
    r->directTransforms = transforms;
    r->directVisibility = visibility;
    r->directChangedNodes = {changedNodes, changedCount};
    r->directChangedValid = changesComplete;
  }
}

void ovgl_renderer::compareDirectFrame(const ovgl_camera_t& camera,
        const ovr::Lighting& originalLighting, const ovr::FrameResult& original, float shadowSeed) {
  if (hasPointInstances || scene.ngaussian_fields) {
    std::fprintf(stderr, "OVRDIRECTIMAGE refused reason=instance-or-gaussian-batches\n");
    return;
  }
  resolveSceneBounds();
  const bool seeded = seedDirectInstances();
  directInstances.update(*directTransforms, *directVisibility, directBoundsRefreshed);
  if (directInstances.records.size() != size_t(scene.nmeshes)) throw std::runtime_error("Direct instance membership mismatch");
  for (size_t i = 0; i < directInstances.records.size(); ++i) {
    const auto& record = directInstances.records[i];
    const auto& mesh = scene.meshes[i];
    if (record.visible != bool(mesh.visible)) throw std::runtime_error(std::string("Direct visibility mismatch: ") + mesh.path);
    if (!std::equal(record.world.min.begin(), record.world.min.end(), mesh.bounds_min) ||
        !std::equal(record.world.max.begin(), record.world.max.end(), mesh.bounds_max))
      throw std::runtime_error(std::string("Direct instance bounds mismatch: ") + mesh.path);
  }
  if (!std::equal(directInstances.bounds.min.begin(), directInstances.bounds.min.end(), scene.bounds_min) ||
      !std::equal(directInstances.bounds.max.begin(), directInstances.bounds.max.end(), scene.bounds_max))
    throw std::runtime_error("Direct aggregate bounds mismatch");
  if (directInstances.draws.size() != draws.size()) throw std::runtime_error("Direct draw count mismatch");
  for (size_t i = 0; i < draws.size(); ++i) {
    const auto& candidate = directInstances.draws[i];
    if (candidate.firstIndex != draws[i].firstIndex || candidate.indexCount != draws[i].indexCount ||
        directInstances.gpu.at(candidate.firstInstance).transform != instanceTransforms.at(draws[i].firstInstance).matrix)
      throw std::runtime_error("Direct instance transform/range mismatch");
  }
  std::array<GpuLight, 2> ownedLights{};
  for (size_t i = 0; i < ownedLights.size(); ++i) {
    constexpr double radians = 3.14159265358979323846 / 180.0;
    const double azimuth = (i == 0 ? -45.0 : 45.0) * radians;
    const double elevation = (i == 0 ? 30.0 : 15.0) * radians;
    const double z[3]{std::sin(azimuth)*std::cos(elevation), std::sin(elevation), std::cos(azimuth)*std::cos(elevation)};
    const double norm = std::sqrt(z[0]*z[0]+z[1]*z[1]+z[2]*z[2]);
    auto& light = ownedLights[i];
    light.kind = 1; light.intensity = i == 0 ? 6.f : .36f; light.angle_deg = .53f;
    const float color[2][3]{{1.f,.82f,.62f},{.7f,.8f,1.f}};
    for (size_t c = 0; c < 3; ++c) {
      light.normal[c] = static_cast<float>(-z[c]/norm); light.color[c] = color[i][c];
      if (light.normal[c] != lights[i].normal[c] || light.color[c] != lights[i].color[c])
        throw std::runtime_error("Direct viewport light vector mismatch");
    }
    if (light.kind != lights[i].kind || light.intensity != lights[i].intensity || light.angle_deg != lights[i].angle_deg)
      throw std::runtime_error("Direct viewport light radiance mismatch");
  }
  struct Restore {
    ovgl_renderer& r;
    std::vector<SceneMesh> meshes;
    ovr::scene::Bounds bounds;
    std::array<GpuLight,2> lights;
    float shadowHalf;
    ~Restore() {
      std::copy(meshes.begin(), meshes.end(), r.scene.meshes);
      std::copy(bounds.min.begin(), bounds.min.end(), r.scene.bounds_min);
      std::copy(bounds.max.begin(), bounds.max.end(), r.scene.bounds_max);
      r.lights = lights; r.shadowHalf = shadowHalf;
    }
  };
  std::vector<SceneMesh> priorMeshes;
  if (scene.nmeshes) priorMeshes.assign(scene.meshes, scene.meshes+scene.nmeshes);
  ovr::scene::Bounds priorBounds;
  std::copy_n(scene.bounds_min, 3, priorBounds.min.begin());
  std::copy_n(scene.bounds_max, 3, priorBounds.max.begin());
  Restore restore{*this, std::move(priorMeshes), priorBounds, lights, shadowHalf};
  for (size_t i = 0; i < directInstances.records.size(); ++i) {
    const auto& record = directInstances.records[i];
    std::copy(record.world.min.begin(), record.world.min.end(), scene.meshes[i].bounds_min);
    std::copy(record.world.max.begin(), record.world.max.end(), scene.meshes[i].bounds_max);
    scene.meshes[i].visible = record.visible;
  }
  std::copy(directInstances.bounds.min.begin(), directInstances.bounds.min.end(), scene.bounds_min);
  std::copy(directInstances.bounds.max.begin(), directInstances.bounds.max.end(), scene.bounds_max);
  lights = ownedLights; shadowHalf = shadowSeed;
  const auto candidateLighting = frameLighting(camera);
#define OVR_COMPARE_LIGHT(field) if (candidateLighting.field != originalLighting.field) throw std::runtime_error("Direct lighting mismatch: " #field)
  OVR_COMPARE_LIGHT(eye); OVR_COMPARE_LIGHT(keyDirection); OVR_COMPARE_LIGHT(keyRadiance);
  OVR_COMPARE_LIGHT(fillDirection); OVR_COMPARE_LIGHT(fillRadiance); OVR_COMPARE_LIGHT(display);
  OVR_COMPARE_LIGHT(background); OVR_COMPARE_LIGHT(shadowMatrix); OVR_COMPARE_LIGHT(shadowParams);
  OVR_COMPARE_LIGHT(ambient); OVR_COMPARE_LIGHT(ssao);
#undef OVR_COMPARE_LIGHT
  const ovr::Draw empty{};
  const std::span<const ovr::Draw> candidateDraws = directInstances.draws.empty() ? std::span(&empty,1) : std::span(directInstances.draws);
  auto frame = gpu->submit(cameraMatrix(camera, projection), true, directInstances.gpu,
      candidateDraws, captureDepth, candidateLighting, false);
  const auto candidate = gpu->wait(frame);
  if (candidate.rgba != original.rgba || candidate.depth != original.depth)
    throw std::runtime_error("Direct rendered color/depth mismatch");
  std::fprintf(stderr, "OVRDIRECTIMAGE ordinal=%llu instances=%zu draws=%zu seeded=%d color-bytes=%zu depth-values=%zu visibility=equal bounds=equal lights=equal color=equal depth=equal\n",
      static_cast<unsigned long long>(ordinal), directInstances.records.size(), directInstances.draws.size(), int(seeded), candidate.rgba.size(), candidate.depth.size());
}

bool ovgl_renderer::seedDirectInstances() {
  const bool seeded = directAssetGeneration != assetGeneration ||
      directInstances.generation() != directTransforms->generation();
  if (seeded) {
    std::vector<ovr::scene::InstanceSeed> seeds;
    for (int i = 0; i < scene.nmeshes; ++i) {
      const auto& mesh = scene.meshes[i];
      if (!mesh.path) throw std::runtime_error("Direct mesh has no source path");
      ovr::scene::InstanceSeed seed;
      seed.node = directTransforms->id(ovr_scene_transform_source(&scene, mesh.path));
      if (seed.node == ovr::scene::TransformState::noParent) throw std::runtime_error("Direct instance node missing");
      std::copy_n(mesh.local_bounds_min, 3, seed.local.min.begin());
      std::copy_n(mesh.local_bounds_max, 3, seed.local.max.begin());
      std::copy_n(mesh.bounds_min, 3, seed.world.min.begin());
      std::copy_n(mesh.bounds_max, 3, seed.world.max.begin());
      seed.draw = meshRanges.at(i);
      seed.hasVertices = mesh.nvertices > 0;
      seed.prototypeOnly = mesh.is_proto_only;
      if (seed.draw.indexCount && !seed.prototypeOnly) applyMaterial(seed.material, i);
      seeds.push_back(std::move(seed));
    }
    directInstances.seed(seeds, directTransforms->generation(), directTransforms->size());
    directAssetGeneration = assetGeneration;
  }
  if (seeded || !directPublished) {
    directLightGeneration = 0;
    directLightWorlds.clear();
    for (size_t i=0;i<lightDefinitions.size()+domes.size();++i) {
      const bool dome=i>=lightDefinitions.size();
      const size_t index=dome?i-lightDefinitions.size():i;
      const auto& path=dome?domes[index].path:lightDefinitions[index].path;
      const auto node=directTransforms->id(path);
      if (node == ovr::scene::TransformState::noParent) return seeded;
      directLightWorlds.push_back({node,directTransforms->world(node),index,dome});
    }
    directLightGeneration = directTransforms->generation();
  }
  return seeded;
}

extern "C" bool ovr_direct_lights_ready(ovgl_renderer_t* r,
                                            const ovr::scene::TransformState* transforms) {
  if (!r || !transforms || r->directLightGeneration != transforms->generation()) return false;
  const char* setting=std::getenv("OVR_DIRECT_LIGHT_TRANSFORMS");
  if (setting && std::strcmp(setting,"0")==0)
    for (const auto& binding : r->directLightWorlds)
      if (transforms->world(binding.node) != binding.world) return false;
  return true;
}

void ovgl_renderer::updateDirectLights() {
  bool lightsChanged=false,domesChanged=false;
  for (const auto& binding:directLightWorlds)
    if (directTransforms->world(binding.node)!=binding.world)
      (binding.dome?domesChanged:lightsChanged)=true;
  if (!lightsChanged && !domesChanged) return;
  auto nextLights=lightsChanged?directLights:std::vector<ovr::Light>{};
  auto nextDomes=domesChanged?domes:std::vector<ovr::lighting::Dome>{};
  for (const auto& binding:directLightWorlds) {
    const auto& world=directTransforms->world(binding.node);
    if (world==binding.world) continue;
    if (binding.dome) ovr::lighting::transformDome(nextDomes.at(binding.index),world.data());
    else {
      auto& light=nextLights.at(binding.index);
      light=ovr::lighting::transformLight(lightDefinitions.at(binding.index),world.data());
    }
  }
  if (lightsChanged) applyLightShadowPolicy(nextLights);
  // Validate all transformed records before publishing resources. Any failed
  // upload invalidates the resident scene in the caller; its next step rebuilds.
  if (domesChanged) updateEnvironment(nextDomes);
  if (lightsChanged) gpu->uploadLights(nextLights);
  if (lightsChanged) directLights=std::move(nextLights);
  if (domesChanged) domes=std::move(nextDomes);
  for (auto& binding:directLightWorlds) binding.world=directTransforms->world(binding.node);
}

extern "C" bool ovr_direct_scene_ready(ovgl_renderer_t* r, uint64_t generation) {
  return r && r->built && !r->hasPointInstances && !r->scene.ngaussian_fields &&
      r->directAssetGeneration == r->assetGeneration &&
      r->directInstances.generation() == generation;
}
extern "C" int ovr_publish_direct_scene(ovgl_renderer_t* r, ovstage_ordinal_t ordinal, bool refreshBounds) {
  if (!r || !r->directTransforms || !r->directVisibility ||
      !ovr_direct_scene_ready(r, r->directTransforms->generation())) return 1;
  try {
    std::lock_guard lock(sceneMutex);
    if (r->directInstances.records.size() != size_t(r->scene.nmeshes))
      throw std::runtime_error("Direct instance membership mismatch");
    const char* sparse = std::getenv("OVR_SPARSE_INSTANCES");
    if (r->directChangedValid && (!sparse || std::strcmp(sparse, "0") != 0))
      r->directInstances.updateChanged(*r->directTransforms, *r->directVisibility,
                                      refreshBounds, r->directChangedNodes);
    else
      r->directInstances.update(*r->directTransforms, *r->directVisibility, refreshBounds);
    r->updateDirectLights();
    const bool reset = !r->directPublished || r->instances.size() != r->directInstances.gpu.size() ||
        r->instanceTransforms.size() != r->instances.size() || r->instanceTransforms.factors();
    const bool replaceDraws = reset || r->directInstances.drawsChanged;
    // Allocate only when membership changes, before publishing collector data.
    // Stable ticks retain all arrays and copy just changed instance records.
    auto nextInstances = reset ? r->directInstances.gpu : std::vector<ovr::Instance>{};
    std::vector<ovr::InstanceTransform> nextTransforms;
    if (reset) {
      nextTransforms.reserve(nextInstances.size());
      for (const auto& instance : nextInstances) nextTransforms.push_back({instance.transform});
    }
    auto nextInstanceMeshes = reset ? std::vector<uint32_t>(nextInstances.size()) : std::vector<uint32_t>{};
    if(reset)std::iota(nextInstanceMeshes.begin(),nextInstanceMeshes.end(),0u);
    auto nextMotionKeys = reset ? r->meshMotionKeys : std::vector<uint64_t>{};
    auto nextDraws = replaceDraws ? r->directInstances.draws : std::vector<ovr::Draw>{};
    auto publish = [&](size_t i, bool transform, bool bounds, bool visibility) {
      const auto &record = r->directInstances.records[i];
      auto &mesh = r->scene.meshes[i];
      if (transform) {
        const auto &world = r->directTransforms->world(record.node);
        std::copy(world.begin(), world.end(), mesh.world_xform);
        if (!reset) ovr::detail::updateInstanceTransform(r->instanceTransforms,i,r->directInstances.gpu[i].transform);
      }
      if (bounds) {
        std::copy(record.world.min.begin(), record.world.min.end(), mesh.bounds_min);
        std::copy(record.world.max.begin(), record.world.max.end(), mesh.bounds_max);
      }
      if (visibility) mesh.visible = record.visible;
    };
    if (reset) {
      for (size_t i = 0; i < r->directInstances.records.size(); ++i) publish(i, true, true, true);
      r->instances = std::move(nextInstances);
      r->instanceTransforms.replace(std::move(nextTransforms));
      r->ordinaryInstanceCount=r->instances.size();
      r->pointInstancePlacements.clear();
      r->instanceMeshes = std::move(nextInstanceMeshes);
      r->instanceIdentities = r->instanceMeshes;
      r->rebuildInstanceSlots();
      r->outlineGroupsDirty = true;
      r->instanceMotionKeys = std::move(nextMotionKeys);
    } else for (const auto &change : r->directInstances.changes)
      publish(change.index, change.transform, change.bounds, change.visibility);
    if (replaceDraws) {
      r->draws = std::move(nextDraws);
      r->drawsIdentity = std::make_shared<const unsigned char>(0);
    }
#ifdef OVR_BUILD_MDL
    if (reset) r->publishMaterialRecords();
#endif
    std::copy(r->directInstances.bounds.min.begin(), r->directInstances.bounds.min.end(), r->scene.bounds_min);
    std::copy(r->directInstances.bounds.max.begin(), r->directInstances.bounds.max.end(), r->scene.bounds_max);
    r->scene.bounds_dirty = 0;
    r->ordinal = ordinal;
    r->directPublished = true;
    r->directBoundsRefreshed |= refreshBounds;
    return 0;
  } catch (const std::exception& error) {
    r->built = false;
    std::fprintf(stderr, "OVRDIRECT publication-failed reason=%s\n", error.what());
    return 1;
  }
}
