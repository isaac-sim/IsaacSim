# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Create and edit point clouds, tetrahedral meshes, deformable bodies, rigid contacts and visual,
  non-visual and physics materials. Bind materials with `Xform.bind_materials`.
- Read and edit property metadata, relationship targets and custom attributes on selected prims.
- Configure cameras, rendered sensors, contact sensors, IMUs, raycast sensors and joint state sensors.
  Select outputs and channels, set rational frame rates and configure publication on render products.
- Read rigid-body accelerations and articulation link poses. With `update_default_gains=True`,
  `set_dof_gains` records accepted commands immediately, even if physics applies them on the next step.

### Changed

- Prim wrappers moved from `isaacsim.foundation.objects` and `isaacsim.foundation.prims` to
  `isaacsim.client.prims` without a compatibility alias. Link C++ clients against `isaacsim::client-prims`.
  Python classes live in sub-packages that mirror their C++ namespaces, such as
  `isaacsim.client.prims.shapes.Cube`, `lights.DomeLight` and `physics_scenes.PhysxScene`; only `Prim`, `Xform`
  and `Camera` remain at the package root. Import `Mesh` from `meshes`, `GroundPlane` from `composites` and
  rigid bodies, colliders and articulations from `physics`. `Stage` moved to `isaacsim.client.stage`, which
  `Prim.get_stage` now returns.
- Install a context provider alongside `isaacsim-client` and pass an `IContext` to wrappers. Use
  `physics.RigidBody` and `physics.Articulation` with a physics context in place of the former
  `isaacsim.physics.entities` wrappers.
- Typed constructors only wrap existing prims. Create prims with the static `define` method and add rigid-body
  or collision schemas with `apply`. Initialization arguments (`sizes`, `radii`, `colors`, ...) moved from the
  constructors to `define`, and `masses`, `densities` and `approximations` moved to `apply`. The
  `apply_physics_apis`, `apply_collision_apis` and `reset_xform_op_properties` constructor arguments are
  removed; call `reset_xform_op_properties()` explicitly to normalize transform operations. `Xform` and its
  subclasses no longer take `resolve_paths`; `Prim` keeps it.
- Physics scene constructors no longer apply `NewtonSceneAPI`, `PhysxSceneAPI` or `MjcSceneAPI`; `define`
  applies them. Abstract bases such as `Light` and `Shape` cannot define prims: Python raises `TypeError`.
- Rigid bodies and articulations return float32 world poses. Generic `Xform` poses remain float64.
  Articulation methods honor joint, link and tendon selections across contexts.
- Python names match their C++ names: `PhysxGpuCfg` is `PhysxGpuConfiguration` (fields `gpu_maximum_*`),
  `set_dts`/`get_dts` are `set_delta_times`/`get_delta_times`, `*_time_steps_per_seconds` are
  `*_time_steps_per_second`, `Mesh` `*_specs` methods are `*_specifications`, and
  `get_link_incoming_joint_force` is `get_link_incoming_joint_forces`. `NewtonMjcScene` `*_iterations`,
  `*_densities` and `*_viscosities` are `*_max_solver_iterations`, `*_medium_densities` and
  `*_medium_viscosities`. Step frequencies must be positive 32-bit integers.
- Arguments have descriptive names: `DomeLight.define(guide_radii=...)` (formerly `radii`) and
  `Articulation.set_dof_limits(lower_limits, upper_limits)` (formerly `lower`, `upper`).
  `Camera.enforce_square_pixels` takes `(width, height)` resolutions instead of `(height, width)`.
- C++: prim-path parameters are `interfaces::Paths`, wrapper accessors are `const`, and `Articulation`
  counts return `size_t`.

### Removed

- The `isaacsim.physics.entities` generic `get_data` / `set_data` buffer access has no replacement; use the
  typed methods of `physics.RigidBody` and `physics.Articulation`. Enabled flags are returned as booleans.

### Fixed

- On a USD stage, reading unconfigured joint axis friction returns zero without applying `PhysxJointAxisAPI`.

## [7.0.0a1] - 2026-09-16

### Added

- C++ and Python wrappers for common USD objects: `Stage`, `Prim`, `Xform`, `PhysicsScene`, `Camera`,
  `Mesh`, geometry shapes (`Sphere`, `Cube`, `Capsule`, `Cone`, `Cylinder`, `Plane`),
  and lights (`SphereLight`, `DiskLight`, `RectLight`, `CylinderLight`, `DistantLight`, `DomeLight`).
- The alpha C++ API uses descriptive, fully spelled identifiers such as `PhysxGpuConfiguration`, `setDeltaTimes()`,
  and the mesh `*Specifications()` methods; Python bindings use `snake_case` names.
- Installed C++ headers contain the public object and physics-scene interfaces; conversion and validation helpers are
  private implementation details.
