# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- As a physics participant, PhysX updates kinematic bodies from scene poses, including animated parents,
  and publishes dynamic body and articulation link poses at the configured output rate.
- A single `rigid-contact` view accepts multiple paths or patterns. C++ callers can read raw contacts and
  net contact forces into CUDA buffers on DirectGPU scenes.
- `get_suppress_readback()` (C++ `isSuppressReadbackEnabled()`) returns the last setting requested from the
  backend. It does not query the attached scene.

### Changed

- Bare `isaacsim-physics-engines` no longer installs PhysX. Install `isaacsim-physics-engines[physx]` or
  `isaacsim-physics-engines-physx`. Import `isaacsim.physics_engines.physx` and select `physx` in place of `ovphysx`.
- In C++, include `isaacsim/physics_engines/physx/Backend.hpp` and use `isaacsim::physics_engines::physx`.
  The CMake package is `isaacsim_physics_engines_physx` and the target is `isaacsim::physics_engines-physx`.
- PhysX reuses cooked colliders across processes by default. Set `ISAACSIM_PHYSX_CACHE_DIR` to an absolute
  path to choose a cache or an empty value to use a temporary cache for each process.
- On DirectGPU scenes with a CUDA tensor device, articulation views return root poses and velocities,
  joint positions and velocities, and position targets in CUDA buffers by default.
- `raw-contact-data` reports nonnegative forces with normals pointing along the force on the body.
  Reads discard records beyond the buffer capacity and report only the records that fit.
- GPU entity views report unknown extents as `-1` instead of `0` when warm-up leaves a selected prim out of the
  scene. A view that matches nothing reports `resolved_prim_paths == []` instead of echoing its first pattern.
  On CPU, an indexed write drops an index outside the view instead of failing, as on GPU.
- Transform publication fails when it cannot resolve the paths of PhysX output bodies, instead of publishing poses
  without the transform journal.
- `disable-simulations` rejects selections that include articulation links. On DirectGPU scenes,
  `put-to-sleep` raises an error and `wake-up` has no effect.
- Invalid joint limits, maximum forces, drive settings or friction values fail with `INVALID_ARGUMENT`
  before any joint in the write changes. A write queued during a run outside a participant fails when physics
  applies it before the next step, after the call has returned.

### Fixed

- At interpreter exit, the importing process calls `shutdown()`. On Linux, each process no longer leaves an
  `ovphysx-cache-*` directory in the temporary directory.
- Writing DOF limits no longer fails while an articulation with a free axis is in the scene. Failed PhysX reads,
  writes and steps report PhysX's reason instead of "One or more tasks failed".
- Raycasts, sweeps and overlaps return collider and rigid body paths. Ray and sweep hits also identify
  the bound material when available.
- Publishing dynamic body poses updates descendants in the same frame and preserves kinematic bodies'
  local transforms.
- Concurrent shutdown no longer invalidates an engine while a scene query or manager call uses it.
  Step callbacks with the same order run in subscription order.

## [7.0.0a1] - 2026-09-16

### Added

- A Kit-independent OvPhysX simulation and tensor backend registers automatically on import under the simulation name
  `ovphysx`. Applications can select it through `PhysicsManager.switch_physics_engine()`.
- The backend publishes standalone rigid-body and articulation-link transforms to its attached OVStage through the
  physics manager's backend-neutral callback.
- A private versioned transform journal accompanies authoritative OVStage transforms so compatible consumers can
  acquire complete physics pose batches without rediscovering changes across the full scene.
- Named tensor factories provide all seven entity-view types through `TensorRegistry.create_entity` and
  `SimulationView.create_*_view`.
- Contact and signed distance field (SDF) views derive their extent from caller-provided tensors on every read. Entity
  views begin with capacity for 1,000 contact records or one SDF query point and can be rebuilt to match a new extent.
- Entity patterns that match nothing report no support. `sdf-shape` accepts exactly one path pattern.
- Native `disable-gravities` tensor operations support rigid bodies and articulation links.
- Read-only `drive-types` values reflect the live engine state in tensor degree-of-freedom order, using `0` for none,
  `1` for force, and `2` for acceleration. Boolean `uint8` tensor values are normalized to `0` or `1`.
- `SimulationView.update_articulations_kinematic()` refreshes articulation-link transforms without advancing the
  simulation.
- The package includes the complete native Windows runtime required to activate the OvPhysX backend in standalone
  applications.

### Changed

- The shared `isaacsim-physics-engines` distribution includes the OvPhysX, Newton, and OVStage providers, depends on
  `isaacsim-physics`, and builds with `scikit-build-core>=1.0.3`.
