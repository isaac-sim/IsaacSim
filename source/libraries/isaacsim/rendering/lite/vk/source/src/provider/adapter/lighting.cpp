// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"

auto ovgl_renderer::effectiveAoEnabled() const -> bool {
    if (aoEnabled >= 0) return aoEnabled != 0;
    const char *setting = std::getenv("OVR_SSAO");
    return !setting || std::strcmp(setting, "0") != 0;
  }

auto ovgl_renderer::snapshotLights() -> void {
    // World consumers are mesh, light and dome paths
    // (ovr_visit_world_consumers). A light refresh that keeps every path (an
    // animated sun, an intensity edit) leaves the set unchanged; advancing the
    // revision anyway made the attached adapter re-walk every snapshot record
    // (prototype_worlds.cpp rebind: 4.9 ms per step on Moore Lane).
    auto consumerPaths=[this] {
      std::vector<std::string> paths;
      for(const auto& light:lightDefinitions)paths.push_back(light.path);
      for(const auto& dome:domes)paths.push_back("dome:"+dome.path);
      return paths;
    };
    const auto previousConsumers=consumerPaths();
    directLightGeneration = 0;
    const GpuLight *data = nullptr;
    if (ovgl_scene_lights(&data) != 2 || !data)
      throw std::runtime_error("Expected native viewport key and fill lights");
    std::copy_n(data, 2, lights.begin());
    lightPaths = ovgl_scene_light_prim_paths();
    auto direct=ovr::lighting::sceneDirectLights();
    applyLightShadowPolicy(direct);
    updateLightFieldRegion();
    gpu->uploadLights(direct);
    authoredDirect=!direct.empty();
    authoredDome=!ovr::lighting::sceneDomes().empty();
    directLights=std::move(direct);
    lightDefinitions=ovr::lighting::sceneLightDefinitions();
    domes=ovr::lighting::sceneDomes();
    if(lightDefinitions.size()!=directLights.size())
      throw std::runtime_error("Light definition coverage mismatch");
    if(consumerPaths()!=previousConsumers || worldConsumerRevision==1)
      ++worldConsumerRevision;
  }

auto ovgl_renderer::updateLightFieldRegion() -> void {
    // Receivers of the far-field light grid: the scene's bounds.
    bool valid=true;
    std::array<float,3> lo{},hi{};
    for(int c=0;c<3;++c) {
      lo[c]=scene.bounds_min[c];hi[c]=scene.bounds_max[c];
      valid&=std::isfinite(lo[c]) && std::isfinite(hi[c]) && lo[c]<=hi[c];
    }
    if(valid)gpu->setLightFieldRegion(lo,hi);
  }

auto ovgl_renderer::reapplyLightShadowPolicy() -> void {
    // This renderer's lights at their current poses: rebuilds, refreshes and
    // direct light updates keep them so. The collector's scratch holds the
    // lights of whichever renderer, on whichever stage, read lights last.
    // Restore each light's authored shadow flag, then apply the new policy.
    auto next=directLights;
    for(size_t i=0;i<next.size();++i)next[i].castShadows=lightDefinitions.at(i).light.castShadows;
    applyLightShadowPolicy(next);
    updateLightFieldRegion();
    gpu->uploadLights(next);
    directLights=std::move(next);
  }

auto ovgl_renderer::applyLightShadowPolicy(std::vector<ovr::Light>& lights) const -> void {
    const char* shadows=std::getenv("OVR_SHADOWS");
    const bool simpleDiffuse=renderEffects.shading==ovr::ShadingMode::Diffuse ||
                             renderEffects.shading==ovr::ShadingMode::FlatDiffuse;
    if(simpleDiffuse || !renderEffects.shadows || (shadows && std::strcmp(shadows,"0")==0))
      for(auto& light:lights)light.castShadows=false;
    // Camera-visible emitters: scene texture index to renderer texture index.
    for(auto& light:lights) {
      const int source=light.cameraTextureSource;
      light.cameraTexture=source>=0 && size_t(source)<textureRemap.size()?textureRemap[size_t(source)]:-1;
    }
  }

auto ovgl_renderer::updateEnvironment(const std::vector<ovr::lighting::Dome>& current) -> void {
    if (!ovr::detail::usesEnvironmentLighting(renderEffects)) {
      environmentDirty = true;
      return;
    }
    auto candidate=environment;
    candidate.prepare(current,false,scene.up_axis,environmentVisibilityEnabled);
    auto textures=residentTextures;
    candidate.replaceReserved(textures);
    bool changed=textures.size()!=residentTextures.size();
    if(!changed) {
      for(size_t i=0;i<textures.size();++i) {
          if (!sameTexture(textures[i], residentIdentities[i], residentTextures[i],
                           residentIdentities[i])) {
              changed = true;
              break;
          }
      }
    }
    if(changed) {
        uploadChangedTextures(*gpu, textures,
                              textureReuseSources(textures, residentIdentities, residentTextures,
                                                  residentIdentities));
#ifdef OVR_BUILD_MDL
      // Material snapshots retain image descriptors for queued frames. A new
      // environment table needs a new current snapshot even with stable IDs.
      if(directMaterialScene) {
        publishedMaterialIndices.clear();
        publishMaterialRecords();
      }
#endif
    }
    residentTextures=std::move(textures);
    environment=std::move(candidate);
    environmentDirty = false;
  }

auto ovgl_renderer::resolveSceneBounds() -> void {
    ovr_scene_resolve_bounds(&scene, &pointTransforms);
  }

auto ovgl_renderer::fitKeyShadow(ovr::Lighting &lighting) -> void {
    resolveSceneBounds();
    // Match the GL viewport fit: exclude meshes over 12x the median diagonal,
    // grow the resulting caster box 3x, and use the whole scene for depth.
    auto valid = [](const float *lo, const float *hi) {
      for (int c = 0; c < 3; ++c)
        if (!std::isfinite(lo[c]) || !std::isfinite(hi[c]) || lo[c] > hi[c])
          return false;
      return true;
    };
    if (!valid(scene.bounds_min, scene.bounds_max))
      return;
    struct Caster {
      int mesh;
      float diagonal;
    };
    std::vector<Caster> casters;
    std::vector<float> diagonals;
    for (int i = 0; i < scene.nmeshes; ++i) {
      const auto &m = scene.meshes[i];
      if (!m.visible || m.is_proto_only || m.nvertices <= 0 ||
          !valid(m.bounds_min, m.bounds_max))
        continue;
      const auto &material = materials.at(m.material_index);
      if (material.opacity <= 0 || material.base_color[3] <= 0)
        continue;
      float d2 = 0;
      for (int c = 0; c < 3; ++c) {
        float d = m.bounds_max[c] - m.bounds_min[c];
        d2 += d * d;
      }
      casters.push_back({i, std::sqrt(d2)});
      diagonals.push_back(std::sqrt(d2));
    }
    float limit = std::numeric_limits<float>::max();
    if (!diagonals.empty()) {
      auto mid = diagonals.begin() + diagonals.size() / 2;
      std::nth_element(diagonals.begin(), mid, diagonals.end());
      if (*mid > 0)
        limit = *mid * 12;
    }
    float lo[3], hi[3];
    std::fill_n(lo, 3, std::numeric_limits<float>::max());
    std::fill_n(hi, 3, -std::numeric_limits<float>::max());
    for (auto caster : casters) {
      if (caster.diagonal > limit)
        continue;
      const auto &m = scene.meshes[caster.mesh];
      for (int c = 0; c < 3; ++c) {
        lo[c] = std::min(lo[c], m.bounds_min[c]);
        hi[c] = std::max(hi[c], m.bounds_max[c]);
      }
    }
    if (!valid(lo, hi)) {
      std::copy_n(scene.bounds_min, 3, lo);
      std::copy_n(scene.bounds_max, 3, hi);
    }
    Vec center{};
    double diagonal2 = 0;
    for (int c = 0; c < 3; ++c) {
      float mid = .5f * (lo[c] + hi[c]), half = 1.5f * (hi[c] - lo[c]);
      lo[c] = std::max(mid - half, scene.bounds_min[c]);
      hi[c] = std::min(mid + half, scene.bounds_max[c]);
      if (!(hi[c] > lo[c])) {
        lo[c] = mid - .001f;
        hi[c] = mid + .001f;
      }
      center[c] = .5 * (double(lo[c]) + hi[c]);
      double d = double(scene.bounds_max[c]) - scene.bounds_min[c];
      diagonal2 += d * d;
    }
    double diagonal = std::sqrt(diagonal2);
    if (!(diagonal > 1e-5))
      diagonal = 1;
    Vec f = normalize({-lighting.keyDirection[0], -lighting.keyDirection[1],
                       -lighting.keyDirection[2]});
    Vec up = std::abs(f[2]) > .95 ? Vec{0, 1, 0} : Vec{0, 0, 1};
    Vec s = normalize(cross(f, up)), u = cross(s, f), eye{};
    for (int c = 0; c < 3; ++c)
      eye[c] = center[c] - f[c] * diagonal;
    Matrix view{
        float(s[0]),         float(u[0]),         float(-f[0]),       0,
        float(s[1]),         float(u[1]),         float(-f[1]),       0,
        float(s[2]),         float(u[2]),         float(-f[2]),       0,
        float(-dot(s, eye)), float(-dot(u, eye)), float(dot(f, eye)), 1};
    float minx = INFINITY, miny = INFINITY, near = INFINITY;
    float maxx = -INFINITY, maxy = -INFINITY, far = -INFINITY;
    auto accumulate = [&](const float *lower, const float *upper,
                          bool lateral) {
      for (int corner = 0; corner < 8; ++corner) {
        float p[3];
        for (int c = 0; c < 3; ++c)
          p[c] = (corner & (1 << c)) ? upper[c] : lower[c];
        float x = view[0] * p[0] + view[4] * p[1] + view[8] * p[2] + view[12];
        float y = view[1] * p[0] + view[5] * p[1] + view[9] * p[2] + view[13];
        float d =
            -(view[2] * p[0] + view[6] * p[1] + view[10] * p[2] + view[14]);
        near = std::min(near, d);
        far = std::max(far, d);
        if (lateral) {
          minx = std::min(minx, x);
          maxx = std::max(maxx, x);
          miny = std::min(miny, y);
          maxy = std::max(maxy, y);
        }
      }
    };
    accumulate(lo, hi, true);
    accumulate(scene.bounds_min, scene.bounds_max, false);
    if (!(maxx > minx && maxy > miny && far > near))
      return;
    constexpr int tile = 2048;
    float half = std::max(1e-6f, ovr::lighting::stableShadowHalf(
                                     .5f * std::max(maxx - minx, maxy - miny),
                                     shadowHalf, tile));
    float texel = 2 * half / tile;
    float x = float(ovr::lighting::stableShadowCenter(
        .5f * (minx + maxx), view[12], texel));
    float y = float(ovr::lighting::stableShadowCenter(
        .5f * (miny + maxy), view[13], texel));
    float margin = std::max(.01f * (far - near), .001f);
    near -= margin;
    far += margin;
    if (!(near > 0))
      near = std::max(far * 1e-5f, 1e-4f);
    Matrix projection{};
    projection[0] = projection[5] = 1 / half;
    projection[10] = 1 / (near - far);
    projection[12] = -x / half;
    projection[13] = -y / half;
    projection[14] = near / (near - far);
    projection[15] = 1;
    auto matrix = multiply(projection, view);
    for (float value : matrix)
      if (!std::isfinite(value))
        return;
    lighting.shadowMatrix = matrix;
    lighting.shadowParams = {2 * texel / (far - near), half / tile, 1, 1};
    shadowHalf = half;
  }

auto ovgl_renderer::frameLighting(const ovgl_camera_t &cam) -> ovr::Lighting {
    ovr::Lighting result;
    const bool simpleDiffuse = renderEffects.shading == ovr::ShadingMode::Diffuse ||
                               renderEffects.shading == ovr::ShadingMode::FlatDiffuse;
    // Preserve authored radiance and camera exposure through ACES + sRGB.
    // Scene bounds must not introduce unrequested atmospheric attenuation.
    result.display = {cameraExposure, 0, 0, 1};
    result.background = {0, 0, 0, 1};
    if (ovr::detail::usesEnvironmentLighting(renderEffects)) {
      if (environmentDirty) updateEnvironment(domes);
      environment.apply(result);
      // Hydra's domeLightCameraVisibility defaults on: draw authored domes as
      // the background. OVR_DOME_CAMERA_VISIBLE=0 keeps the black clear.
      const char* visible=std::getenv("OVR_DOME_CAMERA_VISIBLE");
      if(!domes.empty() && !(visible && !std::strcmp(visible,"0")))
        result.environmentDiffuseRadiance[3]=1;
    } else {
      result.environmentControl[3] = 0;
      result.environmentTint = {};
      if (simpleDiffuse) {
        // A constant-radiance dome gives Lambertian base * radiance. Use its
        // authored tint/strength as a cheap approximation even when the dome
        // has a texture; diffuse mode must not decode/filter that texture.
        std::array<double, 3> fill{};
        for (const auto &dome : domes) {
          if (!dome.enabled) continue;
          for (int c = 0; c < 3; ++c) {
            const double radiance = double(dome.tint[c]) * dome.diffuse;
            if (!std::isfinite(radiance) || radiance < 0)
              throw std::runtime_error("Invalid diffuse dome radiance: " + dome.path);
            fill[c] += radiance;
          }
        }
        for (int c = 0; c < 3; ++c) {
          if (!std::isfinite(fill[c]) || fill[c] > std::numeric_limits<float>::max())
            throw std::runtime_error("Combined diffuse dome radiance exceeds float range");
          result.environmentTint[c] = float(fill[c]);
        }
        result.environmentTint[3] = 1;
        // A textured dome's tint alone misses its directional radiance (a sky
        // brighter overhead, a sun in the map). Its order-2 SH costs nine
        // multiply-adds per channel per pixel (lighting.glsl diffuseDomeRadiance);
        // alpha 2 selects it. OVR_DIFFUSE_DOME_SH=0 keeps the tint.
        const char* domeSH=std::getenv("OVR_DIFFUSE_DOME_SH");
        if(!(domeSH && std::strcmp(domeSH,"0")==0) &&
           std::any_of(domes.begin(),domes.end(),[](const auto& dome) {
             return dome.enabled && !dome.texture.empty();
           })) {
          result.environmentSH=ovr::lighting::diffuseDomeSH(domes);
          result.environmentTint[3] = 2;
        }
        // OVR_DIFFUSE_DOME_BACKGROUND=1 draws a textured dome as the
        // background (dome_background.frag). Fast Diffuse otherwise never
        // decodes or filters dome textures, so this costs load time: opt-in.
        // Only the source index, rotation and tint are used; environment
        // lighting stays off (applyRenderEffects zeroes environmentControl.w).
        const char* background=std::getenv("OVR_DIFFUSE_DOME_BACKGROUND");
        const char* visible=std::getenv("OVR_DOME_CAMERA_VISIBLE");
        if(background && std::strcmp(background,"1")==0 &&
           !domes.empty() && !(visible && !std::strcmp(visible,"0"))) {
          if (environmentDirty) updateEnvironment(domes);
          ovr::Lighting prepared;
          environment.apply(prepared);
          result.environmentControl[0]=prepared.environmentControl[0];
          result.environmentRotation=prepared.environmentRotation;
          for (int c = 0; c < 3; ++c) result.ambient[1 + c] = prepared.environmentTint[c];
          result.environmentDiffuseRadiance[3]=1;
        }
      }
    }
    if (effectiveAoEnabled()) result.ssao = aoSettings;
    for (int c = 0; c < 3; ++c)
      result.eye[c] = float(cam.eye[c]);
    // Authored lighting replaces the camera-relative key and fill in every
    // mode, so Fast Diffuse keeps the scene's photometry: with the pair on,
    // its exposure-compensated key (intensity 6) clipped 92% of a sun-and-dome
    // fixture's pixels. OVR_DIFFUSE_SHAPE_LIGHTS=1 keeps the pair in the
    // simplified modes as a shape cue. Unlit scenes keep it in every mode.
    const char* shapeLights=std::getenv("OVR_DIFFUSE_SHAPE_LIGHTS");
    const bool keepShapeLights=simpleDiffuse && shapeLights && std::strcmp(shapeLights,"0")!=0;
    if((authoredDirect || authoredDome) && !keepShapeLights) {
      result.keyRadiance={}; result.fillRadiance={};
      if(!authoredDome) {result.environmentTint={};result.environmentControl[3]=0;}
      return result;
    }
    // The camera-relative lights are a shape cue in the simplified profiles.
    // Keep their displayed strength stable when an authored camera uses a
    // small physical exposure for much brighter scene lights. Bound the
    // compensation so the half-float HDR scene target remains useful even
    // under extreme exposure settings.
    const float cameraLightScale = simpleDiffuse && cameraExposure > 0
        ? 1.f / std::max(cameraExposure, 1e-4f) : 1.f;
    for (int i = 0; i < 2; ++i) {
      float direction[3];
      if (!ovr::lighting::cameraLocalDirection(cam.eye, cam.target, cam.up,
                                               lights[i].normal, direction))
        throw std::runtime_error("Invalid native light direction");
      auto &dst = i ? result.fillDirection : result.keyDirection;
      auto &radiance = i ? result.fillRadiance : result.keyRadiance;
      for (int c = 0; c < 3; ++c) {
        dst[c] = -direction[c];
        radiance[c] = lights[i].color[c] * lights[i].intensity * cameraLightScale;
      }
    }
    const char *shadows = std::getenv("OVR_SHADOWS");
    if (renderEffects.shading == ovr::ShadingMode::Lit && renderEffects.shadows &&
        (!shadows || std::strcmp(shadows, "0")))
      fitKeyShadow(result);
    return result;
  }
