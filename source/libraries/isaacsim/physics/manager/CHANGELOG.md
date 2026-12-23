# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `make_physics()` creates a `PhysicsParticipant` that steps one engine at the exact `PhysicsConfig.rate` inside an
  OVStage simulation. Set `PhysicsConfig.engine_config` to backend settings, such as `NewtonConfig`, to let the
  participant own the backend, or leave it `None` to use the loaded engine named by `PhysicsConfig.engine`.
- PhysX and Newton participants can publish transforms less often than they step: pass `output_rate` when you
  attach the participant to the simulation. Set `PhysicsConfig.publish_transforms=False` to skip transform
  publication entirely. Set `hierarchy_computation_model` to select CPU, GPU or automatic evaluation of world
  transforms.
- `PhysicsParticipant.last_output_writes()` and `last_output_wrote_without_range_history()` report what the
  engine's latest output wrote. In C++, `PhysicsManager::getDataTimestamp()` reports the time of an engine's
  entity views in nanoseconds.
- `PhysicsManager.resolve_entity_types()` lists the entity types that match a selection, and
  `EntityView.list_metadata()` names a view's metadata providers. Python backends can pass `resolved_prim_paths`
  to the `EntityView` constructor to identify each tensor row.
- Engines can adapt native tensor buffers to Warp views with `register_native_tensor_adapter()`,
  `unregister_native_tensor_adapter()`, `NativeTensorAdapter`, `attach_warp_dispatch()` and `invalid_fill_value()`.
  `TensorSpecification` accepts Warp `float16` element types.
- Callbacks registered for `PhysicsEvent.PHYSICS_INITIALIZED` and `PHYSICS_INVALIDATED` (C++ `ePhysicsInitialized`
  and `ePhysicsInvalidated`) run after `initialize()` and `invalidate()` succeed.

### Changed

- `create_entity()` moves from `isaacsim.physics.manager.impl.tensors` to `isaacsim.physics.manager` and returns a
  Warp view. Use `simulation_name`, `entity_type` and `device` in place of `engine`, `entity_name` and
  `device_ordinal`. `PhysicsManager.create_entity()` uses `simulation_name` and `entity_type` in place of `engine`
  and `entity`.
- `EntityView.device_ordinal` (an integer) becomes `EntityView.device`, a device string such as `"cpu"` or
  `"cuda:0"`. In C++, use `getDevice()` and `setDevice(array::Device)` in place of `getDeviceOrdinal()` and
  `setDeviceOrdinal()`.
- `EntityView` methods `list_impls()`, `has_impl()`, `get_impl_spec()` and `get_impl_spec_multi()` become
  `list_implementations()`, `has_implementation()`, `get_implementation_specification()` and
  `get_multi_implementation_specifications()`. View dimensions such as `max_dofs` are read-only and return zero
  when unknown.
- In C++, `EntityView` moves from `isaacsim::physics::tensors` to `isaacsim::physics::manager`.
  Include `isaacsim/physics/manager/EntityView.hpp`. `EntityView::registerImplementation()` no longer takes an
  `ImplementationKind`; the callback type selects it. Stage identifiers now use `int64_t`.
- `PhysicsManager::configure()` becomes `setup()`. Python uses `delta_time` in place of `dt`,
  `get_simulated_physics_step_count()` in place of `get_simulated_physics_steps()` and
  `simulate_asynchronously()` in place of `simulate_async()`.
- Python scene queries use `unit_direction` and `report_function` in place of `unit_dir` and `report_fn`.
- Python initialization uses `ovstage` in place of `ovstage_instance`. Contact report subscriptions
  use `on_event` in place of `contact_report_fn`.
- `isaacsim-physics` depends on `isaacsim-usd`. When an imported stage lacks an engine's physics data, direct
  `initialize()` fails. Starting a simulation with a physics participant loads the missing data from USD.
- A backend that runs as a `PhysicsParticipant` must register its OVStage population with
  `isaacsim.usd.ovstage.register_population()`, with an empty description if it reads nothing beyond the stage.
  Otherwise a simulation on a stage imported from USD fails to start it with `NOT_FOUND`.

### Removed

- `isaacsim.physics.manager` no longer re-exports the registration API, including `get_registry`,
  `register_entity`, `ImplementationKind`, `TensorSpecification`, `SimulationBackend` and the tensor and contact
  types. Import all registration names from `isaacsim.physics.registration`.
- The `EntityView` tensor getters, such as `get_dof_positions()` and `get_raw_contact_data()`. Call
  `get_data()` with the getter name without `get_` and with hyphens in place of underscores, for example
  `get_data("dof-positions")`. Use `get_data_multi("raw-contact-data")` for raw contacts and
  `get_data_multi("contact-data")`, PhysX only, for aggregated contacts. The ignored `dt` argument is removed. For
  local articulation mass centers, use `get_data("articulation-mass-center-local")`.
- The raw DLPack `create_entity()` binding. Use the Warp `create_entity()`.
- Features that no engine implemented, with no replacement: shape overlap and sweep queries such as
  `overlap_shape()` and `sweep_shape_closest()`, `handle_raycast()`, `get_prim_debug_data()`, `DebugDataItemType`,
  `subscribe_profile_stats_events()` and `PhysicsProfileStats`. In C++, `PhysicsBenchmark.hpp`,
  `PhysicsInteraction.hpp` and the shape queries in `PhysicsSceneQuery.hpp` are removed. Ray, sphere and box
  queries remain available.

### Fixed

- Simulated time no longer accumulates rounding errors over long runs.
- Lifecycle callbacks can be registered or removed while another thread dispatches events.
  A callback already selected for dispatch can still run after removal.

## [7.0.0a1] - 2026-09-16

### Added

- A backend-neutral simulation manager provides direct lifecycle, callback, scene-query, interaction, and benchmarking
  operations.
- Entity and simulation tensor views support a Warp frontend.
- `publish_transforms_to_stage()` dispatches optional simulation-backend publication of current transforms to the
  attached stage.
- Entity views whose extent is chosen by the caller report shape hints that track the buffers they
  read into, so a subsequent read sizes its allocation from the current extent.
- The C++ API includes `PhysicsManager::configure()`, `PhysicsManager::getSimulatedPhysicsStepCount()`, and full-word
  `EntityView` implementation-registration methods; Python exposes idiomatic snake-case names.

### Changed

- The `isaacsim-physics` distribution depends on `isaacsim-common` and supports source builds with
  `scikit-build-core>=1.0.3`.
