# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Backends can run as a `PhysicsParticipant` through `SimulationBackend.execution_factory` and an
  `EngineExecutionFactory`, or by implementing `EngineConfig`. An `EngineExecution` can accept or reject transform
  publication and hierarchy settings (`setPublishTransforms()`, `setHierarchyComputationModel()`) and report what
  it writes (`getOutputs()`, `lastOutputWrites()`, `producesPhysicsOutputs()`). Python executions can implement the
  optional `set_publish_transforms()`, `set_hierarchy_computation_model()` and `last_output_writes()` methods.
- `register_entity()` accepts `attributes=` to list the attribute names a factory's views can expose.
  `register_entity_type_resolver()` resolves the entity types of a prim selection, with `schema_rules=` naming
  the API schemas that make each entity type. Pass `takes_simulation_id=True` to either to register a factory
  or resolver that receives the simulation instance it serves.
- Python exports `IEntityView`, the base class of engine entity views. `TensorSpecification.has_uniform_rows`
  declares that a batched read preserves each entity's row.

### Changed

- `Simulation` becomes `SimulationBackend` in C++ and Python. In Python, use `SimulationFunctions`
  and `SceneQueryFunctions` in place of `SimulationFns` and `SceneQueryFns`. The corresponding fields are
  `simulation_functions` and `scene_query_functions`. The asynchronous step callback is `simulate_asynchronously`.
- Python renames `ImplKind`, `TensorSpec` and `get_num_simulations()` to `ImplementationKind`,
  `TensorSpecification` and `get_simulation_count()`. Tensor registry lookups use `simulation_name`
  in place of `engine`.
- Python contact fields `num_contact_data`, `num_friction_anchors_data`, `proto_index0`, `proto_index1` and
  `proto_index` become `contact_data_count`, `friction_anchor_data_count`, `prototype_index0`, `prototype_index1`
  and `prototype_index`.
- `TensorSpecification.dtype` takes a Warp or `array::Dtype` element type, such as `wp.float32`, in place of
  `DType`. `TensorSpecification.device` takes a device such as `"cpu"`, or `None` to let the engine choose, in
  place of `device_kind`.
- C++ tensor registration types move from `isaacsim::physics::tensors` to `isaacsim::physics::registration`.
  Include their headers directly from `isaacsim/physics/registration/`.
- C++ stage identifiers use `int64_t`. `getSimulationIds()` returns a vector, and registry event callbacks
  no longer take a user data pointer.

### Removed

- The profiling and interaction callback tables, which no engine used: `simulator/Benchmark.hpp`,
  `simulator/Interaction.hpp` and `simulator/InteractionTools.hpp`, with the `SimulationBackend` fields
  `benchmarkFunctions` and `interactionFunctions` (Python `benchmark_fns` and `interaction_fns`). No replacement.
- The shape overlap and sweep callbacks `SceneQueryFunctions::overlapShape`, `overlapShapeAny`,
  `sweepShapeClosest`, `sweepShapeAny` and `sweepShapeAll` (Python `overlap_shape` and the others), which no engine
  implemented. Ray, sphere and box queries remain.
- The unused enums `ForceModeType` (Python `ForceMode`), `ObjectType`, `DofMotion` and `DofDriveType`, with no
  replacement. `JointType` and `DofType` remain.
- `tensors/TensorDescription.hpp` with `TensorDescription`, `DType` and `DeviceKind` (Python `TensorDesc`, `DType`
  and `DeviceKind`). Use Warp or `array::Dtype` element types and device strings.

### Fixed

- Concurrent registration and lookup no longer expose partially updated simulations.
- Python callbacks can remain registered at interpreter shutdown without crashing the process.

## [7.0.0a1] - 2026-09-16

### Added

- Free-function APIs register physics simulation backends and tensor factories.
- Shared vocabulary types cover simulation, events, scene queries, interactions, benchmarks, and tensors.
- Python `SimulationFns.initialize` callbacks receive the OVStage address as an `int`, matching
  `physics_manager.initialize`.
- `SimulationFns.publish_transforms_to_stage` lets a backend publish its current simulated transforms to its attached
  stage without advancing simulation.
- `get_active_simulation_id(name)` returns the active simulation registered under a name, matched
  exactly, and raises when more than one active simulation carries that name.
- `TensorRegistry` tracks engines for the lifetime of the process and separately tracks active named simulation
  factories. `list_engines()` reports available engines, while `list_simulations()` reports the names accepted by
  `create_entity` and `create_simulation_view`.
- C++ registration introspection provides `getSimulationCount()`, and identifier types provide `computeHash()`.

### Changed

- The `isaacsim-physics` distribution depends on `isaacsim-common` and supports source builds with
  `scikit-build-core>=1.0.3`.
