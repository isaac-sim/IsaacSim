# Changelog

## [Unreleased]

### Fixed

- Mass, inertia and center-of-mass writes through articulation and rigid-body views now change the motion
  computed by the MuJoCo and Featherstone solvers, not only the values read back.

## [7.0.0a2] - 2026-12-21

### Added

- Newton supports MuJoCo and Featherstone in addition to XPBD. Select a solver with `XPBDSolverConfig`,
  `MuJoCoSolverConfig` or `FeatherstoneSolverConfig`; `SolverType` names the three families. MuJoCo can compute
  contacts itself with `MuJoCoSolverConfig.use_mujoco_contacts`.
- Configure collisions with `CollisionConfig` and `HydroelasticConfig`, joint-limit defaults with
  `NewtonConfig.joint_limit_ke` and `joint_limit_kd`, and solver outputs with `NewtonSolverOutputConfig`. Tensor
  views expose contact forces and joint wrenches when the solver provides them. With MuJoCo, articulation views
  also expose link accelerations and DOF friction.
- Pass `NewtonConfig` to `PhysicsConfig.engine_config` to let a physics participant register and release
  the Newton simulation. Explicit `register()` and `unregister()` remain available.
- Supported solver steps can run as graphs on CPU or CUDA.

### Changed

- Bare `isaacsim-physics-engines` no longer installs Newton. Install `isaacsim-physics-engines[newton]` or
  `isaacsim-physics-engines-newton`, which requires Newton 1.8, MuJoCo and MuJoCo Warp 3.17.0 and OVNewton 0.3.0.
  Import `isaacsim.physics_engines.newton` in place of `isaacsim.physics_engines.ovnewton`.
  The CMake package is `isaacsim_physics_engines_newton`.
- `SolverConfig` is abstract, and its `solver_type` is fixed by the subclass. Set `NewtonConfig.solver` to an
  instance of `XPBDSolverConfig` (the default), `MuJoCoSolverConfig` or `FeatherstoneSolverConfig`.
  The `SolverConfig` keywords `iterations`, `substeps`, `friction_coefficient` and `restitution_coefficient` are
  removed. Use `XPBDSolverConfig(iterations=...)` and `NewtonConfig.num_substeps`; the friction and restitution
  keywords had no effect and have no replacement. XPBD defaults to two position iterations per substep.
- Newton refuses a joint that applies `NewtonJointAPI` and authors MuJoCo damping, armature or friction loss
  without the Newton value. Author `newton:damping`, `newton:armature` or `newton:friction` instead.
- `NewtonStage.simulate_async()` becomes `simulate_asynchronously()`.
- `unregister()` raises and keeps the simulation registered when detaching the stage or removing tensor factories
  fails, so you can retry it.
- Articulation and rigid-body views expand patterns in request order and include each prim only once.
- Body forces and wrenches accumulate until the next integration step. In `raw-contact-data`, the force
  is the nonnegative normal component, excluding friction. Penetration has negative separation for both bodies.

### Removed

- `NewtonStage.list_body_paths()`, `on_reset()`, `force_load_physics_from_usd()` and `reset_simulation()`, with no
  replacement.

### Fixed

- Position targets use the correct coordinates for floating-base robots. Tensor reads follow the current
  simulation state across steps.
- Contact filters apply to every sensor path. When contact buffers fill, the reported ranges cover only
  the records that fit.

## [7.0.0a1] - 2026-09-16

### Added

- A Kit-independent Newton simulation backend attaches to a caller-owned OVStage through
  `ovnewton.attach_ovstage` and registers under the default simulation name `newton`.
- `register(simulation_name=...)` supports multiple named Newton simulations. `create_entity` and
  `create_simulation_view` resolve each simulation by exact name, and `unregister()` removes its tensor factories.
- Tensor views support `articulation`, `rigid-body`, and `rigid-contact` entities through both
  `TensorRegistry.create_entity` and `SimulationView.create_*_view`.
- Articulation view patterns use USD `ArticulationRootAPI` paths.
- Unsupported SDF and deformable entity types, along with patterns that match no entities, report no support.
- `isaacsim.physics_engines.ovnewton` requires generated Python bindings at import time.

### Changed

- The shared `isaacsim-physics-engines` distribution includes the OvPhysX, Newton, and OVStage providers, depends on
  `isaacsim-physics`, and builds with `scikit-build-core>=1.0.3`.
