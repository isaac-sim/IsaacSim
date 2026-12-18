# Solver and controller contracts

These routes are grounded in Isaac Sim `release/6.3` and its pinned Newton 1.7.0
source. Record the actual dependency versions in a tuning result. An older local
build is not evidence for the release branch's behavior.

## Keep the execution choices independent

Record the asset URL/path and Physics variant; articulation/DOF mapping; rollout
host; physics engine and solver; controller owner and mode per DOF; physics step,
solver substeps, command period and delay; limits, armature, and payload.

- **Host:** normal Isaac Sim stage/tensors, or a SysID-owned direct Newton model
  inside Kit. They are different execution paths even when both use MuJoCo.
- **Engine/solver:** PhysX, or Newton with a specific solver and configuration.
  The stage adapter registry includes `mujoco`, `xpbd`, `vbd`, and `kamino`.
  Registry presence is not proof that an asset or Gain Tuner operation is tested.
  Differentiable Featherstone is a separate SysID bridge, not a stage-adapter
  name to substitute into the regular stage workflow.
- **Controller:** implicit DriveAPI, MuJoCo-native actuator, or an explicit
  Newton actuator/custom effort controller. A Newton actuator can run over
  PhysX: its name does not select the physics engine.

Use `SimulationManager.get_active_physics_engine()` for the running stage,
`newton_solver_type(stage)` where recognized, and the owning configuration when
that helper returns an unknown solver. Do not silently replace an unknown solver
with MuJoCo. For SysID use its compatibility resolver, not the stage UI label.

## Solver-specific routes

| Execution | Initial route | What must be verified |
|---|---|---|
| Isaac Sim + PhysX | Force or acceleration DriveAPI; explicit actuator when authored and running | Drive type, tensor/ USD units, effort saturation, TGS settings and command period |
| Isaac Sim + Newton MuJoCo | Imported joint-target drive, supported Mjc servo, or explicit effort owner | Native MuJoCo CPU vs Warp, integrator, target mode, actuator classification, substeps and contacts |
| Isaac Sim + Newton XPBD/VBD/Kamino | Only the drive/control path actually supported by that stage configuration | Joint topology, solver-specific schema precedence, effort/target support and live update/readback; treat untested cells as unknown |
| SysID direct Newton MuJoCo | `mixed` ownership by default | SysID capability and parameter checks, resampling, mapped vs held joints, independent resets |
| SysID differentiable Featherstone | Contact-free explicit PD rollout | Its narrower parameter contract; no implication of parity with hosted Newton |

### Force and acceleration are different semantics

For force PD use equivalent inertia/mass. For a confirmed acceleration drive
use effective inertia 1. Newton 1.7's single-axis USD import resolution copies
stiffness/damping into target gains and applies angular unit scaling; that path
does not implement an inertia normalization based on USD drive type. Therefore
do not claim PhysX acceleration-drive parity under Newton or transfer the
`I=1` rule just because the USD token says `acceleration`. Require backend-specific
support/readback evidence or choose an explicitly modeled force controller as a
separate, intentional configuration change.

The import option `joint_drive_gains_scaling` and scene opinion
`newton:joint_drive_gains_scaling` can further change loaded gains. Diagnose the
imported values; do not repeatedly apply a 57.3 conversion to compensate for an
unexplained mismatch.

### MuJoCo target modes are not interchangeable

Newton 1.7's USD importer classifies supported fixed-gain, affine-bias,
no-dynamics, unit-gear joint actuators into `JOINT_TARGET`. Position and velocity
shortcuts become their respective target modes; a supported paired actuator
configuration can become `POSITION_VELOCITY`. Other rows retain `CTRL_DIRECT`,
including nontrivial gear/dynamics and tendon/site/body transmissions.

For imported ordinary DriveAPI, positive stiffness normally selects `POSITION`;
positive damping with zero stiffness selects `VELOCITY`. Positive Kp and Kd do
**not** by themselves prove that an independent velocity reference is consumed.
`force_position_velocity_actuation` is an importer option; do not pretend it is
a generic runtime Gain Tuner switch. Test position-only holding and nonzero
velocity-reference tracking separately when the trajectory uses both.

The hosted tensor bridge has a `ctrl_direct_sync` path that writes position
controls and PD-shaped gain/bias coefficients for mapped raw joint actuators.
Its existence is not a generic nonlinear actuator tuning contract. Do not send
`set_dof_gains` to raw-control muscle, motor, geared or dynamic actuators merely
to make them look like a PD servo. Preserve their native control API and model.

Newton 1.7's MuJoCo solver defaults to `implicitfast` unless configured otherwise.
The SysID bridge uses an explicit-stiffness diagnostic involving
`h*sqrt(K/I)` and recommends substeps when it is too large. Treat this as a
path-specific diagnostic, not a guarantee for every integrator/controller.
Record `h` at the solver substep, and keep command update timing distinct.

## Explicit Newton actuator lifecycle

Use `isaacsim.core.experimental.actuators`:

- `add_actuator` with `PDControlConfig` / `PIDControlConfig`, effort clamps and
  `DelayConfig` authors a controller on the asset. Use it only when adding or
  changing controller ownership is intended; ordinary tuning preserves it.
- `ArticulationActuators` discovers USD controllers; `from_actuators` accepts
  Python configurations. The wrapper supplies `delay → drive → clamping` and
  feeds efforts through the articulation's pre-physics callback.
- Covered DOFs have implicit gains zeroed. Uncovered DOFs retain their implicit
  drives. Own each DOF once: do not construct a second wrapper alongside an
  existing OmniGraph/controller owner.
- The runtime exposes `actuated_dof_indices` and `actuators`. An actuator group
  can cover multiple DOFs and robot instances; the lists are not positionally
  aligned. Preserve robot-major and target order when modifying gain arrays.
- Authored USD changes are not guaranteed hot updates of an already-constructed
  actuator. Update the owning drive's parameter arrays through its supported
  API or rebuild the owner from the edited USD and verify the live parameters.
- `reset()` clears PID integrals and delay buffers between trials. Either use
  automatic pre-physics stepping or call `step_actuators(dt)` manually, never
  both. `close()` removes callbacks; it does not promise to restore the implicit
  gains previously zeroed. Restore the baseline explicitly or reload it.

`DrivePD` computes `bias + feedforward + Kp*(q_target-q) + Kd*(qd_target-qd)`
using per-radian/per-meter gains. Those are not stored angular DriveAPI gains.
PID adds integral state and anti-windup limits; effort/DC-motor clamps and delay
must remain part of the test. Do not remove saturation to manufacture a good
tracking score or infer feedforward from total measured torque.

## Implementation evidence

Owning sources, relative to the source checkout (not files to copy into a skill):

- `source/extensions/isaacsim.physics.newton/python/impl/solvers/`: adapter
  registry and MuJoCo drive-slot reservation.
- `source/extensions/isaacsim.physics.newton.tensors/python/impl/ctrl_direct_sync.py`:
  raw-control synchronization behavior and its limits.
- `source/extensions/isaacsim.core.experimental.actuators/python/impl/articulation_actuators.py`:
  lifecycle, coverage and runtime gains; `usd_authoring.py`: authoring APIs.
- Newton 1.7.0: `newton/_src/usd/_resolution_policy.py`,
  `newton/_src/utils/import_usd.py`, `newton/_src/sim/enums.py`,
  `newton/_src/solvers/mujoco/solver_mujoco.py`, and
  `newton/_src/actuators/drives/drive_pd.py`.
