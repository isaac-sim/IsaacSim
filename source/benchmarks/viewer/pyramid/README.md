# Viewer pyramid benchmark

Measure physics, rendering, and display together in the pyramid scene that comes with
`sim_viewer`. The benchmark uses `isaacsim.performance.benchmarking`. By default, it opens
Electron, runs physics on the GPU, and displays OpenGL frames through native GPU textures.
It limits the run to 60 Hz in real time.

## Scene

To see the benchmark scene in `sim_viewer`, open `scenes/pyramid.usda` instead of the default
`falling_cube.usda`. The benchmark uses the original file from the viewer host
(`source/applications/apps/sim_viewer/host/scenes/pyramid.usda`).

The CLI makes the host package available through the `applications.sim_viewer.host` dependency.
The benchmark locates the file without importing the package. If you run the benchmark manually,
add the host directory to `PYTHONPATH`, as in the agent HTTP benchmark.

The scene has 14 square layers (1,015 half-meter blocks), a ground, a dome and a key light, a
projectile that starts at y = -20 m with 90 m/s along +Y and carries the camera
`/World/Projectile/Camera`, and a kinematic sphere, `/World/AnimatedProjectile`, animated with USD
time samples. Its PhysX scene enables GPU dynamics and the GPU broadphase. Its render product,
`/Render/Product`, orders four RenderVars, LdrColor, DistanceToCameraSD, DepthSD and NormalSD, at
1280 by 720 from the projectile's camera.

Each block has a PhysX rest offset of -0.1 mm so the touching layers settle without scattering
before impact on the GPU. Compare PhysX results from runs that use the same scene revision.

The options override the opened scene on a root layer over the file, without changing the file. By
default the run leaves out three parts of the scene, each of which an option turns back on:

- `--chase-camera`: by default `/World/Projectile/Camera` and `/Render/Product` are deactivated, and
  the benchmark defines a fixed camera, `/Viewer/Camera`, whose product,
  `/Viewer/Camera/RenderProduct`, outputs LdrColor alone, as the scene built in code before
  2026-12-11 did: a 1.8147562 focal length, about 60 degrees across, and a viewer navigation eye at
  (12, -18, 10) looking at (0, 0, 2.1). With the option, the file's product renders from the camera
  on the projectile, and the viewer shows it without navigation, so the view rides with the
  projectile; the root layer overrides the product's `orderedVars` to LdrColor alone.
- `--kinematic-sphere`: by default `/World/AnimatedProjectile` is deactivated. With the option, the
  kinematic sphere stays in the scene, at its authored start pose unless the animation plays.
- `--usd-animation`: by default the scene's USD animation does not play. With the option, the
  `isaacsim.usd.ovstage` animation participant plays it, as in sim_viewer: at the physics rate,
  before physics, from the scene's start time, and suspended with physics. The animation moves the
  sphere, so it requires `--kinematic-sphere`; the benchmark refuses it alone.

With either camera the benchmark renders RGB only, and validation checks that no other RenderVar
receives a frame. Other options also override the opened scene: `--physics-device cpu` turns off
GPU dynamics and selects the MBP broadphase, and `--width` and `--height` change the rendered
product's resolution. `--layers` remains for the result parameters, but accepts only the file's 14.

From 2026-12-11 the benchmark runs this file. Earlier results measured a scene built in code (an
8 m/s projectile from y = -10 m, one 1280 by 720 LdrColor output from the same fixed camera), so do
not compare them with later results, nor results with different `--chase-camera`,
`--kinematic-sphere` or `--usd-animation` options. With the camera on the projectile or the
kinematic sphere, the renderer reads the complete stage every frame and renders its difference,
rather than taking the faster transform journal path.

To select OVRTX, use `--renderer full.rtx`. For Vulkan, use `--renderer lite.vk` with the optional
`isaacsim-rendering-lite-vk` library and a Vulkan 1.3 driver.
To select Newton, use `--engine newton`. To save the result as JSON, use
`--output PATH`. Only the selected engine is loaded. Newton runs on `cuda:0` with
`--physics-device gpu` and on the CPU with `--physics-device cpu`.

`--renderer none` runs physics alone, and the animation when selected, with scheduled stepping and
the same physics validation: it makes no camera, renderer or viewer, so `--headless`, `--width`,
`--height` and `--view-timeout` do not apply. Its result ID is
`benchmarks.viewer.pyramid.no_renderer`, so it is never compared with a rendered run.

`--hierarchy-computation-model` selects where world transforms are derived from the local transforms
physics writes: `cpu`, `gpu`, or `auto` (the default), which uses GPU evaluation when it is
available. `--physics-device cpu --hierarchy-computation-model cpu` keeps physics and transforms off
the GPU.

The benchmark passes `NewtonConfig(device=...)` through `PhysicsConfig.engine_config`. Its physics
participant owns the Newton registration and releases it during cleanup. Sequential workloads can
run in the same process after cleanup. An existing Newton registration must close first.

## What one frame measures

One sample completes a synchronous `simulation.step`: viewer control, physics integration and
transform publication, and rendering, plus the USD animation with `--usd-animation`. Each is an
explicit participant. Image delivery runs independently. Startup, desktop readiness, and the initial
activation occur in `setup`. Participant timelines align so that every sample runs exactly one
activation of each participant; with `--renderer none`, a sample runs only the physics activation,
and the animation's when selected. The framework owns warmup, timing, resource collection,
validation, and JSON output. The benchmark does not add an explicit pixel reader to desktop runs.

The renderer produces LdrColor only. The benchmark can run with the installed CLI. It reads the
host's scene file but does not import application or example code.

OpenGL desktop runs enable GPU presentation and disable CPU readback, so they do not encode images.
OVRTX desktop runs publish CPU frames, which the viewer encodes as JPEG, with PNG fallback, on its
delivery thread. That work can overlap timed steps and compete for CPU time, but a sample does not
wait for it, and process CPU metrics include it. `--headless` omits Electron and enables CPU pixels
with either renderer; no client requests images. Compare only results with matching engine,
renderer, presentation mode, scene size, resolution, warmup and collector settings, and keep a
separate baseline for each mode.

## Pacing and results

`--uncapped` removes wall-clock pacing but keeps the simulated timestep at 1/60 s. The limiter runs
in the framework's `prepare_sample` hook, outside its stopwatch. Reported `throughput_per_s` and
`simulation_steps_per_s` describe completed-step service throughput: they exclude limiter sleeps and
do not measure displayed FPS. GPU publication does not wait for the monitor to display every
produced frame. Process CPU metrics cover the host process, excluding Electron's separate processes.

The standard result includes raw `duration_ms` samples, percentiles, process CPU and GPU metrics,
simulation throughput and lifecycle times. `--capture-collector` also saves the framework's native
collector observations beside the result. Keep the raw results. Stop other GPU workloads. Repeat
runs in fresh processes.

By default, 60 warmup steps come before 480 measured steps. Physics advances during warmup. To
include the start of motion, select `--warmup-frames 0`. Because later steps can include resting
bodies, use matching frame counts when you compare changes.

Desktop readiness advances neither animation nor physics. Validation makes sure that render metadata
and simulation time advance, that the projectile moved and hit the pyramid (a block moved more than
0.25 m), that physics state is finite, and, with `--kinematic-sphere`, that the sphere moved with
`--usd-animation`, or stayed at its authored start without. The hit check assumes the projectile
reaches the pyramid first, which it does after about 11 steps, well before the animated sphere. A
run of fewer than about 11 steps in total, warmup included, is therefore always invalid. The sphere
check reads its authored translation and, with PhysX, its physics pose; without
`--kinematic-sphere` the sphere is deactivated and not checked. Validation does not render another
frame. With `--engine newton`, the kinematic sphere's physics pose does not follow its animated
translation, so only the translation is checked.

Other options are `--layers`, `--width`, `--height`, `--warmup-frames`, `--num-frames`, and
`--view-timeout`, the desktop readiness deadline (default 180 seconds). Closing the window early
invalidates the run.

## Smoke tests

The `lite_gl`, `lite_gl_chase_camera`, `no_renderer`, `no_renderer_usd_animation`,
`lite_gl_newton`, `lite_gl_newton_after_physx` and `full_rtx` smoke tests use the scene file with
CPU physics, a 160 by 120 product, headless rendering (none for `no_renderer`), 30 warmup steps, so
that the projectile reaches the pyramid, and three measured steps. They examine the standard result
schema, configuration, and sample counts, with no machine-dependent FPS threshold. `no_renderer`
also checks, from the collector, that physics stepped and no renderer ran. `lite_gl_chase_camera`
runs `lite_gl` with `--chase-camera --kinematic-sphere`, and `no_renderer_usd_animation` runs
`no_renderer` with `--kinematic-sphere --usd-animation`.

The `gpu_impact` test runs GPU PhysX without a renderer. It checks that the blocks move less than
5 cm until the cube reaches the stack and that the cube knocks a block more than 25 cm before the
sphere arrives. It also checks one second of settling with the sphere disabled and the cube dropped
at its starting point.

CPU-only tests check the following behavior.

- By default, the benchmark deactivates only the chase camera, its product, and the sphere.
- With both `--chase-camera` and `--kinematic-sphere`, the benchmark changes only the product's
  RenderVars to LdrColor. Both this configuration and the default leave the scene file unchanged.
- The benchmark accepts only `14` for `--layers`. It rejects `--usd-animation` without
  `--kinematic-sphere`.
- Animation runs before physics. Each participant runs once per sample. The tests vary desktop
  startup time and check the activation count with and without animation.

The tests also check pacing and what happens if you close the viewer early.
The `lite_gl_newton_after_physx` test loads OvPhysX in the benchmark process first, so the benchmark
must select Newton as the active engine.
