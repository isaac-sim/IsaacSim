# WebGPU backend (`lite.wgpu`)

`renderer.cpp` implements the shared `RenderBackend` contract with WebGPU. It
builds natively against [Dawn](https://dawn.googlesource.com/dawn) and for the
browser with Emscripten's `emdawnwebgpu` port. One source tree produces both.
The pass structure, bindings and shaders follow the Vulkan backend's forward
path. Where WebGPU has no equivalent, the backend substitutes the closest
WebGPU mechanism (listed below). The [backend contract](../../../docs/backend-interface.md)
describes frame ownership and coordinate conventions.

Supported:
- Lit, Diffuse, FlatDiffuse and Unlit shading.
- Textures and mips, with supplied or generated mip chains.
- RGBA8, RGBA16F and RGBA32F images, plus texture-table reuse. A reused image may arrive without its bytes: it
  copies from its previous bucket layer, or resamples from it on the GPU when its bucket extent changed.
- Streamed texture tables: an entry without bytes or a reuse source is pending. The upload allocates its layer and
  `writeTextures` fills it later, so the provider uploads the planned table first and then its images a window at a
  time.
- Key-light shadows and the clustered point, spot, rectangle and directional light list.
- Shadow-bounded light ranges, as on Vulkan (`shadow_range.comp`, `OVR_SHADOW_RANGES=0` disables them): the local
  views a slot redraws, and any it holds no range for, are measured at the start of its next frame, before its cluster pass, and the farthest blocker
  bounds where `clusters.comp` assigns the light, as does each cluster cell the light's maps show wholly occluded
  (`OVR_SHADOW_CELLS=0` keeps those). Light updates that keep the light count and photometry rewrite only the records, so measured
  ranges survive them.
- Atlas shadows with static/dynamic view caching. Casters are tested against every view the frame redraws on up to
  four host threads (`core/parallel_ranges`), which also resolve the camera's draws, joined in draw order. Without
  moving casters, a view's runs visit only the casters it draws: the casters between two of them extend the run
  exactly when they continue its chain of one mesh range and adjacent instances.
- Rectangle shadows: Fast-preset PCF quadrature or Quality PCSS (`OVR_AREA_SHADOW_FILTER`).
- SSAO and environment lighting. With SSAO, `OVR_SCREEN_SPECULAR_OCCLUSION=1` traces each surface's mirror
  reflection a few metres through the camera depth (a contact term, fading with the hit's distance) (binding 2; after a normal-writing prepass the renderer copies the prepass depth
  there) and scales environment specular by what it finds unblocked, and a rectangle light's when the hit comes
  before the reflection reaches the light's plane (`AREA_SPECULAR_VISIBILITY` in `area_light.h`).
- Scene-probe GI in its fast mode (`IndirectLightingMode::SceneProbesFast`; the provider runs `scene_probes` as
  `scene_probes_fast`), with up to three bounces (`diffuse_gi.cpp`). The Vulkan backend's shaders run unchanged in
  meaning: the GPU-built software ray scene (`software_scene_build.comp`), the fused probe update
  (`diffuse_irradiance_update.comp`) and the gather in `mesh.frag` (`OVR_DIFFUSE_IRRADIANCE`), scheduled by the host
  code both backends share (`lighting/diffuse_probe_schedule`, `geometry/software_scene_records`). The software scene
  reads its own copy of the instances in Vulkan's packed table layout. The full mode's connectivity cells, the staged
  update and field profiling are not built (see Shaders). The software scene's geometry (`DiffuseGi::proxyDraws`)
  takes each draw's coarsest camera LOD level within `OVR_GI_GEOMETRY_ERROR` world units (default 2e-4 of the
  scene's diagonal) and, while its arena would exceed `OVR_GI_GEOMETRY_MIB` (default 1024, at most the adapter's
  storage binding size), leaves out the draws of the smallest meshes; LOD levels are adopted once they have held
  for 90 frames, since each new selection rebuilds the scene and restarts the probes. Instances whose records change leave it too,
  so the probes converge while they move (`OVR_GI_DYNAMIC=1` keeps them); they still receive GI. `OVR_GI_CONNECTIVITY=5` makes the gather
  trust the probes' filtered distances alone, without its per-pixel connection queries (DDGI's Chebyshev test).
  Without Vulkan's environment visibility, the probes also occlude environment reflections (`OVR_DIFFUSE_REFLECTION`
  in `diffuse_irradiance.glsl`): the gather reads each probe's distance moments toward the reflection's dominant
  direction as the fraction of its rays that escaped, which keeps the environment's radiance, and gives the rest the
  probes' incoming radiance from that direction (DDGI's glossy fallback). The renderer also passes the clear transmissive instances'
  world boxes as sky portals (`DiffuseGi::skyPortals`, grouped by wall plane): a reflection whose mirror ray passes
  no pane before the screen trace's hit sees no sky, whatever the probes estimate (`OVR_SKY_PORTALS=0` disables).
- Visible depth, as on Vulkan: after the colour pass `visible_depth.comp` finds the farthest covered camera depth
  (from the AO prepass depth when SSAO runs, else the colour pass's, one sample of it with 4x MSAA). The result caps
  the sun cascades where the view sees a small part of the scene and fits the scene-probe grid to the camera's
  surroundings (`OVR_SHADOW_VISIBLE_DEPTH=0` disables both).
- The camera-visible dome as the background, and camera-visible rectangle lights, textured or not
  (`dome_background.frag`, the Vulkan backend's shader on the bucketed texture table). The renderer draws them in the
  main colour pass as fullscreen triangles: the dome first without depth, so surfaces cover it and blended ones show it
  through; the rectangle lights after the opaque surfaces, depth-tested and writing their depth.
- IES profiles of local lights (`photometric_light.glsl`), read from the light buffer's tail as the Vulkan backend
  writes it (`lighting/light_buffer.h`).
- Opacity cutouts and sorted transparency. Blended surfaces draw their back faces before their front
  faces (`OVR_BLEND_BACK_FACES=0` draws each once) and cast hashed shadows from local lights.
- Normal maps in Lit and Diffuse (not FlatDiffuse), and the diffuse layer weight of the Vulkan backend.
- Whole-range camera LOD with the Vulkan backend's candidates and policy (`ovr/detail/camera_lod.h`), selected per
  instance on the CPU (`camera_lod.cpp`). Draw ranges of at least 384 indices are simplified in the background, most
  instanced triangles first, and their level chains are appended to the index buffer, which reserves a quarter of the
  scene's indices for them. Each frame an instance draws the coarsest level whose error projects within
  `OVR_GEOMETRY_LOD_PIXELS`; unlike Vulkan, without hysteresis. LOD is on for large scenes and from the first frame
  that draws 16 million instanced triangles; `OVR_GEOMETRY_LOD=0` or `1` forces it off or on. Depth-only frames
  draw the source geometry.
- A depth prepass before the colour pass, as the Vulkan backend's color depth prepass: its depth is biased away from
  the camera, and the colour pass's strict Greater test then shades each pixel's nearest opaque surface once. Unlike
  Vulkan's, it is on by default; `OVR_COLOR_DEPTH_PREPASS=0` disables it.
- Two-phase occlusion culling of the camera's opaque draws (`occlusion_cull.comp`). The depth prepass first draws
  the instances in the frustum that were visible in the previous frame. The Vulkan backend's depth hierarchy
  (`camera_depth_reduce.comp`) of that depth and its conservative bounds test (`camera_depth_test.glsl`) then decide
  each instance's visibility: the visible instances the first phase did not draw complete the prepass, and the AO and
  colour passes draw all visible ones. Each phase copies a draw run's kept instances, in order, to an instance buffer
  and writes the run's indirect draw, so the history only decides how much the first phase draws, never what the
  frame shows. Runs then need no depth order, and instances outside the frustum bridge them at any LOD level. A
  draw without LOD levels or translucent instances needs no per-instance work on the CPU: it draws as its segments,
  runs of instances with one winding and opacity state, which are found again only when the draws or instances
  change. Runs are split into pieces of at most 256 instances, one workgroup each. Culling needs the
  `indirect-first-instance` feature and instances that fit one storage binding; `OVR_CAMERA_OCCLUSION=0` disables it.
- Edge-aware anti-aliasing of the final color, as the Vulkan backend applies it (`OVR_EDGE_AA=0` turns it
  off in both).
- 1x and 4x MSAA, and render scale.
- Host color and depth readback, retained color, and layered depth capture. Retained color can complete
  after submission returns (`retainColorDeferred`), so the caller overlaps its own work with the GPU and
  the readback mapping.
- GPU timestamps.
- Canvas presentation in the browser: with `OVR_WEBGPU_CANVAS` set to a canvas, by CSS selector or
  `Module.specialHTMLTargets` key, each color frame is also copied into that canvas's current texture, which the
  browser presents without a readback. The canvas takes the render size. `product=canvas;product=canvas` entries
  instead give each render product its own canvas (the provider names the product with `setPresentationTarget`), so
  one step presents several viewports; a product without an entry is not presented.
- Selection queries: `select()` renders each instance's identity, draw and depth for the queried rectangle into an
  integer target and reads that rectangle back.
- Selection outlines: selected instances write their group into a mask, depth-tested against the frame, and a
  fullscreen pass draws each group's outline and fill over the frame. With 4x MSAA the mask is not depth-tested,
  so occluded selections are outlined as x-ray.

`capabilities()` does not advertise the following, and requests for them fail
at submission:
- Debug lines, wireframe and mesh edges.
- Environment visibility (with scene-probe GI, the probes occlude reflections instead), the full scene-probe GI
  mode and screen reflections.
- Motion readback, retained views and DMA-BUF/CUDA interop.

## Shaders

The Vulkan GLSL is the source. `tools/webgpu_shader.py` preprocesses it,
compiles SPIR-V with glslang and translates it to WGSL with Tint at build time.
`tools/embed_wgsl.py` then embeds the WGSL in the library. These Vulkan
shaders compile unchanged: `depth.vert`, `shadow.vert`/`.frag`, `ao.vert`/`.frag`,
`ssao.comp`, `ao_blur.comp`, `visible_depth.comp`, `camera_depth_reduce.comp` and the `clusters*.comp` passes.
Under `OVR_WGSL`, `camera_depth_reduce.comp` takes its scale from a define per variant instead of push constants, and
`camera_depth_test.glsl` reads the including shader's `cameraHierarchy` instead of a sampler argument. `visible_depth.comp` reads its
extent from the texture under `OVR_WGSL` (no push constants in a plain compute layout) and the multisampled depth
under `OVR_MULTISAMPLE_DEPTH`.

The GI update shader translates under `OVR_WGSL`, which `tools/webgpu_shader.py` defines: WGSL atomics act only
on scalar storage and WebGPU forbids aliasing a writable buffer, so the change counter has its own buffer (binding
41) and profiling counters compile out; barriers must sit in workgroup-uniform control flow, which the connectivity
cell builders and the staged ray queues cannot satisfy without `workgroupUniformLoad`, so those compile out too.

Vulkan's `mesh.frag` carries every Vulkan-only feature behind specialization
constants and aliased bindings, and WGSL cannot express those. `shaders/mesh.frag`
is its forward subset instead. It reuses the Vulkan functions verbatim and the
shared `src/shaders` lighting, shadow and environment headers. `mesh.vert`
differs from Vulkan's only in packing its varyings.

## WebGPU substitutions

| Vulkan | WebGPU |
| --- | --- |
| Bindless `textures[]` (descriptor indexing) | Ten `texture_2d_array` buckets keyed by format and extent, plus a table of bucket, layer and size (`shaders/webgpu_textures.glsl`). More extents than buckets resample to power-of-two classes, and if those still need more buckets, classes of one format merge into their enclosing extent, the pair adding the fewest texels first. Textures marked `exactTexels` (environment, DFG, irradiance) keep their extents; more layers than the device limit split into further buckets. |
| Combined image samplers | Separate texture at the Vulkan binding, sampler at binding + 100 |
| Push constants | 256-byte records in a uniform buffer bound with dynamic offsets (group 2) |
| Specialization constants | WGSL `override` constants, same ids |
| Dynamic cull mode / front face | Cached pipeline variants |
| Positive-height shadow viewports | Clip Y negated in shadow passes, front face reversed. Shadow images match Vulkan's, so the shared lookups are unchanged. |
| `vkCmdClearAttachments` / per-tile image copies of the atlas | Viewport-limited depth draws (`tile_clear.frag`, `tile_copy.frag`). WebGPU clears whole attachments and copies depth only as whole subresources. |
| `vkCmdBlitImage` mip generation | Linear-filtered draws per level (`mip_blit.frag`) |
| `VK_RESOLVE_MODE_MAX_BIT` depth resolve | Maximum of samples in the readback resolve (`spatial_resolve.comp`) |
| Host-visible visible-depth word read after the slot's fence | Mapped copy polled with a zero-timeout `WaitAny`, newest frame kept. A browser delivers the mapping only while the module waits for the GPU, so results arrive with the renderer's fence and readback waits; the copy maps before the frame's readbacks so that a readback wait delivers it. Only the first result is waited for. A slot whose mapping is pending skips the reduction. |
| Host-visible image copies | Packed readback through `spatial_resolve.comp` (WebGPU buffer copies need 256-byte rows) |
| `VkPipelineCache` file | Dawn blob cache in `ov-raster-engine/webgpu` (`blob_cache.cpp`). `OVR_WEBGPU_PIPELINE_CACHE=0` disables it; `OVR_WEBGPU_PIPELINE_CACHE_DIR` overrides the location. |
| `write-only` storage buffers | Read-write storage buffers |

`OVR_WEBGPU_PROFILE_PIPELINES=1` prints each pipeline's creation time. A cold
mesh pipeline takes about 1.7 s on an RTX A6000, mostly driver compilation.
With a warm cache, startup is 0.2 s and the first frame 50 ms.

The device requests `float32-filterable`, `timestamp-query` and `indirect-first-instance` when the
adapter offers them. Without `float32-filterable`, RGBA32F textures upload as
RGBA16F and screen-space occlusion is sampled with a nearest filter.

## Native build (Dawn)

Build and install Dawn with its Vulkan backend and the Tint command-line tool.
Use a recent `chromium/*` branch; this was validated with `chromium/7999`.

```sh
cmake -S dawn -B dawn/out -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DDAWN_FETCH_DEPENDENCIES=ON -DDAWN_ENABLE_INSTALL=ON -DCMAKE_INSTALL_PREFIX=$DAWN \
  -DDAWN_BUILD_SAMPLES=OFF -DDAWN_BUILD_TESTS=OFF -DTINT_BUILD_TESTS=OFF \
  -DDAWN_USE_X11=OFF -DDAWN_USE_WAYLAND=OFF -DDAWN_USE_GLFW=OFF \
  -DDAWN_ENABLE_DESKTOP_GL=OFF -DDAWN_ENABLE_OPENGLES=OFF \
  -DTINT_BUILD_CMD_TOOLS=ON -DTINT_BUILD_SPV_READER=ON -DTINT_BUILD_WGSL_WRITER=ON
cmake --build dawn/out && cmake --install dawn/out && cp dawn/out/tint $DAWN/bin/

cmake -S . -B build-webgpu -G Ninja -DOVR_BACKEND=lite.wgpu -DDawn_DIR=$DAWN/lib/cmake/Dawn
cmake --build build-webgpu && ctest --test-dir build-webgpu
```

`OVR_TINT` names the Tint executable when it is not in `$DAWN/bin`. Dawn may
log `maxDynamic*BuffersPerPipelineLayout artificially reduced` on NVIDIA
adapters; that is Dawn reporting its own limit clamp.

## WebAssembly build (Emscripten)

```sh
source emsdk/emsdk_env.sh
emcmake cmake -S . -B build-wasm -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DOVR_BACKEND=lite.wgpu -DOVR_TINT=$DAWN/bin/tint -DOVR_INSTALL_NATIVE=ON \
  -DCMAKE_INSTALL_PREFIX=$PREFIX
cmake --build build-wasm
cmake --install build-wasm --component Native
```

The installed `OVRaster` package works with a consumer's `emcmake` project.
`examples/native-viewport` builds and runs unchanged.

- **Synchronous waits.** The contract waits synchronously (`waitView`, readback,
  device creation). In the browser these waits suspend the WebAssembly stack
  with JSPI, or with Asyncify when `OVR_WASM_SUSPEND=ASYNCIFY`.
- **Exceptions.** All targets and consumers use native WebAssembly exceptions
  (`-fwasm-exceptions`, exported through `ovr::contract`). Asyncify builds use
  `-fexceptions` instead, because Asyncify cannot unwind native exceptions.
- **Threads.** Builds without pthreads keep CPU preparation on the calling
  thread (`ovr/detail/host_concurrency.h`).

## Validation

`tools/backend_parity` renders nine scenes:
- Lit, Unlit, Diffuse and FlatDiffuse shading.
- Clustered and shadowed local lights, under both the Fast and Quality presets.
- Environment lighting.
- 4x MSAA and 50% render scale.

It writes raw color and depth, and `tools/backend_parity.py` compares two
backends built from the same tree:

```sh
build-vulkan/backend_parity out/vulkan && build-webgpu/backend_parity out/webgpu
python3 tools/backend_parity.py out/vulkan out/webgpu --images out/png
```

Results on an RTX A6000:
- **Native WebGPU vs Vulkan:** depth is identical; color differs by at most 3/255,
  except in the two local-light cases: there the translucent sphere's hashed
  shadow differs, by up to 23/255 on 0.01% of pixels, because WebGPU has no
  primitive index to hash.
- **Both backends on Mesa lavapipe:** within 1/255, with the same exception.
  Lavapipe's Vulkan backend cannot run the 4x MSAA case.

`tools/webgpu_wasm_runner.py` runs a WebAssembly tool in headless Chromium and
copies its output files back:

```sh
python3 tools/webgpu_wasm_runner.py --browser chrome --module build-wasm/backend_parity.js \
  --fetch /out --output out/wasm -- /out
```

Headless Chromium on Linux may offer only SwiftShader:
- **Browser WebGPU (SwiftShader) vs native Vulkan:** mean difference 0.4–1.0/255;
  0.02–0.05% of pixels differ by more than 16/255.
- **Device baseline:** the Vulkan backend itself, NVIDIA vs lavapipe, differs by
  1.0–1.6/255 mean; 0.4–0.9% of pixels differ by more than 16/255.

The registered checks pass on this backend.
