# Multiprocess viewer pyramid benchmark

Run the viewer pyramid benchmark (`benchmarks.viewer.pyramid`) with physics in a separate
process. The main process owns the stage, simulation, renderer, and viewer. It starts a
`SimulationServer` with a `GrpcListener` from `isaacsim.transport.grpc`.

The main process starts `physics.py` in a second process. A `RemoteContext` from
`isaacsim.context.remote` joins the simulation through a `GrpcConnection` and opens the same
scene. PhysX runs on this second stage. At each step, the main process uses the local transforms
it receives from physics to calculate each body's world matrix.

| File | Process | Work |
| --- | --- | --- |
| `main.py` | Benchmark | The stage, the run, the renderer and the viewer; serves physics and measures each step. |
| `physics.py` | Physics | Joins the run and simulates the pyramid with PhysX. |
| `scene.py` | Both | The simulation's identifier and the stage each process opens over the scene file. |

Both processes open the same `scenes/pyramid.usda` file as `benchmarks.viewer.pyramid`.
They apply the same overrides for `--physics-device cpu`. The main process passes the
following options to `physics.py` so that both processes deactivate the same prims.

- By default, both processes deactivate the projectile camera, its render product, and
  the kinematic sphere. The main process renders RGB from the fixed camera at `/Viewer/Camera`.
- Use `--chase-camera` to render from the projectile camera. The benchmark sets the render
  product's `orderedVars` to LdrColor only.
- Use `--kinematic-sphere` to keep the sphere at its starting pose.

Only the main process defines the fixed camera and sets the render resolution. The
`applications.sim_viewer.host` dependency provides the scene file. For a manual run, add the
host directory to `PYTHONPATH`. The physics process inherits this setting.

This benchmark does not support `--usd-animation`. The physics participant reads only the
inputs its context synchronizes. Synchronizing the sphere's translation does not update
the world matrix in the physics process, so PhysX receives no new kinematic target.

Compare runs only if they use the same `--chase-camera` and `--kinematic-sphere` settings.
With either option, the renderer reads the entire stage each frame and renders the changes.
Otherwise it can use the faster transform journal. Do not compare runs before 2026-12-11
with later runs. Earlier versions built the scene in code instead of loading the file.

Options, pacing, validation and the result match the viewer pyramid benchmark, except that physics
is always PhysX, and `--engine` and `--usd-animation` are not offered. To select OVRTX, use
`--renderer full.rtx`. To save the result as JSON, use `--output PATH`.
`--hierarchy-computation-model` selects how the physics process derives world transforms; the
benchmark process derives them on the CPU, as OVStage does by default.

`--renderer none` runs physics alone, as in the viewer pyramid benchmark: no camera, renderer or
viewer, so each sample waits for the physics process's step and its publication only. Its result ID
is `benchmarks.viewer.pyramid_multiprocess.no_renderer`. The `no_renderer` smoke test checks, from
the collector, that no renderer ran. The `lite_gl` smoke test checks that the default scene takes
the transform journal: every measured frame is a journal step, and no frame after the first journal
step reads the complete stage. The `lite_gl_chase_camera` smoke test runs it with `--chase-camera
--kinematic-sphere`, where any scene update is accepted.

## What one frame measures

One sample completes a synchronous `simulation.step`: viewer control, the physics process's
activation, and rendering, or only the physics process's activation with `--renderer none`.
Besides the physics step, it includes the physics process's activation round trip, collecting
what physics wrote, and sending it to and publishing it in the benchmark process. Frame durations
compare with the viewer pyramid benchmark at matching options; the difference is the cost of
running physics in its own process.

Process CPU time, memory and GPU metrics cover the benchmark process only, not the physics process,
so do not compare them with the single-process benchmark.

If the physics process exits early, the run fails. At teardown, a physics process that does not exit
within 60 s of the run's end is killed, and a nonzero exit invalidates the result.
