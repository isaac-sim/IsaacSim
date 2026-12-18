# Overview

The isaacsim.physics.newton extension integrates Newton physics simulation into Isaac Sim, providing an alternative physics engine to PhysX with support for advanced solvers including XPBD and MuJoCo backends. This extension enables high-performance physics simulation with CUDA graph capture optimization and tensor-based interfaces for machine learning workflows.

## Key Components

The standard Isaac Sim full and streaming applications load Newton with PhysX selected by default.
With the timeline stopped, select **Newton** in the viewport physics engine selector, or call
`SimulationManager.switch_physics_engine("newton")` to stop playback and switch programmatically.
To select Newton at startup, pass `--/exts/isaacsim.physics.newton/auto_switch_on_startup=true`
to `isaac-sim.sh` or `isaac-sim.streaming.sh` (use the corresponding `.bat` launcher on Windows).

### Physics Engine Management

The extension provides APIs to manage multiple physics engines within Isaac Sim. The {func}`get_available_physics_engines <isaacsim.physics.newton.get_available_physics_engines>` function lists all registered physics engines with their active status, while {func}`get_active_physics_engine <isaacsim.physics.newton.get_active_physics_engine>` returns the currently active engine name. This allows applications to query and switch between different physics backends dynamically.

### Newton Physics Interface

The core physics control is accessed through {func}`acquire_physics_interface <isaacsim.physics.newton.acquire_physics_interface>`, which returns a NewtonPhysicsInterface for controlling simulation parameters and execution. The interface manages simulation stepping, state synchronization, and provides access to the underlying Newton solver systems.

### Stage Management

The {func}`acquire_stage <isaacsim.physics.newton.acquire_stage>` function provides access to the NewtonStage object, which handles the simulation stage and USD integration. This stage object manages the physics scene representation and coordinates with the broader Isaac Sim USD workflow.

`NewtonStage` owns the model, state buffers, substep scheduling, CUDA graphs, and USD/Fabric updates. Internal solver
adapters in `impl/solvers/` handle solver construction, model preprocessing, contact policy, tensor synchronization,
and solved-output export. XPBD uses the default adapter; MuJoCo, VBD, and Kamino specialize only their required hooks.
Adapters receive model and state references without retaining the stage. Native tensor views call `solver_adapter`
directly. Their shared update helper invalidates the stage's CUDA graph and refreshes its solver reference when an
adapter reports a change. Adding solver behavior belongs in an adapter and its registry entry.

### Configuration System

**{class}`NewtonConfig <isaacsim.physics.newton.NewtonConfig>`** serves as the primary configuration class, following IsaacLab's pattern of separating simulation-level parameters from solver-specific settings. Key configuration areas include:

- **Performance Settings**: CUDA graph capture, physics frequency, and substep control
- **USD Integration**: Fabric synchronization, PhysX tracker coordination, and joint processing options  
- **Contact Parameters**: Stiffness, damping, friction coefficients, and restitution settings
- **Joint Settings**: Limit parameters, armature values, and PD controller scaling
- **Solver Outputs**: Contact forces, and articulation joint wrenches with their projected DOF forces

Solver outputs are configured before physics initialization:

```python
from isaacsim.physics.newton import NewtonConfig, NewtonSolverOutputConfig, configure_newton

configure_newton(
    NewtonConfig(
        solver_outputs=NewtonSolverOutputConfig(
            contact_forces=True,
            link_incoming_joint_force=True,
        ),
    )
)
```

Contact forces remain enabled by default for compatibility and can be disabled when contact tensor queries are not
needed. Joint wrench output adds storage and per-step solver work, so Newton computes it only once something reads
it: the first link incoming joint force or projected DOF force tensor query enables it. That query reads zeros, and
later steps report the solver's values. Every consumer goes through these queries, so the joint state and effort
sensors, OmniGraph nodes, and ROS 2 publishers need no configuration. A joint state or effort sensor makes its first
query on its first reading, so that reading reports zero efforts. Set `link_incoming_joint_force=True` to compute the
output from the first step instead. Once enabled, the output stays on when the same stage is reinitialized, for example
by stopping and playing the timeline.

Joint wrench queries require incoming-joint-force support from the configured solver. With VBD, queries fail with a
warning, and `link_incoming_joint_force=True` warns during initialization. Kamino exports tree-joint wrenches through
its adapter. Queries on Kamino loop-connected articulations are rejected; independent trees in the same model remain
supported.

### Solver Configurations

The extension supports multiple solver backends through specialized configuration classes:

**{class}`XPBDSolverConfig <isaacsim.physics.newton.XPBDSolverConfig>`** configures the Extended Position-Based Dynamics solver, an implicit integrator for rigid and soft body simulation. Parameters include iteration counts, relaxation values for different constraint types, and compliance settings for joint behaviors.

**{class}`MuJoCoSolverConfig <isaacsim.physics.newton.MuJoCoSolverConfig>`** provides extensive configuration for the MuJoCo Warp solver backend, including constraint limits, solver type selection, integrator options, and actuator gear mappings. This solver can operate in pure MuJoCo CPU mode or utilize the mujoco_warp GPU acceleration.

**{class}`KaminoSolverConfig <isaacsim.physics.newton.KaminoSolverConfig>`** configures constrained rigid-body dynamics,
including mechanisms with loop-closing joints. Select Kamino on the physics scene before initializing physics:

```python
from isaacsim.core.simulation_manager import NewtonKaminoScene
from isaacsim.physics.newton import KaminoSolverConfig, NewtonConfig, configure_newton

scene = NewtonKaminoScene("/World/PhysicsScene")
scene.set_max_solver_iterations(100)
scene.set_padmm_tolerances(1e-6, 1e-6, 1e-6)
configure_newton(NewtonConfig(solver_cfg=KaminoSolverConfig(), num_substeps=2))
```

The default configuration imports the existing `NewtonKaminoSceneAPI` properties, enables Kamino forward kinematics,
and uses Newton's external collision pipeline. Collision detection runs once per physics step; substeps reuse those
contacts. Solved contact forces are exported after the final substep. Tensor joint-state writes synchronize body state
and reset solver history while preserving queued external forces. For closed-loop mechanisms, Kamino FK reconstructs
passive coordinates from actuated targets. Independent trees use Newton FK, preserving writable passive coordinates.
Tree state setters preserve complete revolutions in submitted joint coordinates. Tensor property edits that change
Kamino's constraint allocation recreate the solver and recapture its graph while preserving native tensor buffers.
SDK gain updates select Kamino PD, velocity, or effort actuation for the edited DOFs.
Requested body accelerations report the velocity change per substep, including gravity. Optional incoming joint
wrenches are reconstructed from Kamino's solved joint reactions for tree articulations.

To configure options beyond the USD schema, supply a complete `newton.solvers.SolverKamino.Config` through
`KaminoSolverConfig(config=...)`. This configuration replaces the USD-derived settings. Enable `use_fk_solver` for
closed-loop joint-state setters. Enabling `use_collision_detector` selects Kamino's internal detector, which runs every
solver substep.

General D6 joints require `use_fk_solver=False`; the default configuration leaves it disabled for tree-only models.

Kamino does not support mimic constraints, tendons, particles, or deformable bodies. Incoming-link joint forces,
projected DOF forces, Jacobians, mass matrices, and compensation queries reject views containing loop-connected
articulations because constrained dynamics tensors are not implemented. Independent tree articulations retain these
queries even when another mechanism in the model has a closed loop.

MuJoCo Warp and Kamino both support preserving the final simulated pose in USD when reset-on-stop is disabled,
subject to the USD writer's existing transform-stack and joint-type restrictions. Gravity and inertial-property tensor
edits notify the active solver while retaining shared buffer addresses.

## Integration

The extension integrates with Isaac Sim's unified physics interface through **omni.physics**, allowing applications to switch between Newton and other physics engines seamlessly. The isaacsim.core.simulation_manager dependency provides coordination with the broader simulation workflow, while usdrt.scenegraph enables direct Fabric integration for high-performance scene graph access.

Performance optimization is achieved through CUDA graph capture, which can be controlled via the `capture_graph_physics_step` setting. The extension can automatically become the active physics engine on startup through the `auto_switch_on_startup` setting.
