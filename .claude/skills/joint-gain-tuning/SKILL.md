---
name: joint-gain-tuning
description: "Use when asked to tune PD/PID controllers or audit gain changes and save plans in Isaac Sim 6.x: angular units, actuator ownership, runtime readback, and persistence across PhysX and Newton/MuJoCo."
license: Apache-2.0
metadata:
  author: NVIDIA Isaac Sim <isaac-sim@nvidia.com>
---

# Joint Gain Tuning

## Purpose

Diagnose each DOF's control owner and mode, choose a task-appropriate response,
test it on the intended asset/solver, and persist the result. Use the public
`isaacsim.robot_setup.gain_tuner` API; this skill contains workflow guidance and
short usage examples, not a second tuning implementation. Backend conversion
belongs to the importer/Asset Transformer API (see `physx-to-newton-conversion`).

## Choose the route

| Goal | Route |
|---|---|
| Position tracking with an implicit force/acceleration drive | Gain Tuner inertia/frequency sizing, then bounded step and trajectory tests below |
| Velocity tracking (wheels, rollers) | Damping-only tuning and speed ramps/reversals; no added position spring |
| Effort, policy or nonlinear actuator behavior | Preserve the owning controller; inspect effort limits and response instead of adding PD |
| Explicit PD/PID, delay or motor limits | Actuator API and lifecycle in [solver/controller contracts](references/solvers-and-controllers.md) |
| Match recorded hardware/simulator behavior | Existing SysID checks, recipes and job API in [system identification](references/system-identification.md) |

Before edits, record rollout host, engine/solver, controller owner per DOF, drive
mode/type, units, timestep/substeps and command timing. Solver choice does not
identify the controller. Read [solver/controller contracts](references/solvers-and-controllers.md)
when changing backends, using MuJoCo or explicit actuators, or checking an unknown
combination. Use [the asset panel](references/asset-validation.md) for a small,
repeatable cross-asset validation protocol and evidence levels.

For detailed PI/PID, cascaded, feedforward, impedance/admittance, force, mobile-base,
and nonlinear/learned-controller experiments, read
[additional controller tuning](references/controller-tuning.md). It separates
existing APIs from families requiring their own controller implementation.

## Bounded comparison workflow

Keep the requested asset, controller, candidate settings, timestep and sample
count as the experiment contract. Read only the controller reference needed for
that task; an explicit PD comparison does not require a full SysID survey.

Use `GainCandidate`, `JointSample`, and `compare_gains` from
`isaacsim.robot_setup.gain_tuner`. The shared runner reads active parameters,
checks fresh state and physics timing, saves raw CSV, recomputes metrics, retains
failed trials, and completes adapter cleanup before reporting success. Supply a
context-managed adapter for the actual controller; it owns reset, limits and stepping.
The public consumer
`source/standalone_examples/api/isaacsim.robot_setup.gain_tuner/compare_explicit_pd.py`
shows explicit PD with one selected Franka DOF; run that consumer directly for a matching task, and adapt that owner for other tasks rather than
reimplementing reporting in a skill sidecar. Its `--steps 1` mode qualifies startup,
asset loading, parameter readback, a real physics step and teardown before full trials.
When CI already supplies a qualified runtime and root, proceed to the requested
full trial count. Keep the compact `format_gain_report` output visible alongside
raw CSV/JSON: counts per trial/joint, errors/displacements, units, initial/final
readbacks, bounds, cleanup and runtime-only persistence status. A completion
message alone is not the evidence. Keep an executed source copy without copying
read-only file modes, so corrective reruns can update their own artifacts.

1. Resolve the requested asset and verify its loaded articulation, named DOFs,
   units and limits before tuning. Record the resolved layer and asset version.
   Resolve load warnings rather than silently substituting an asset or empty robot.
   Keep a preflight-qualified asset root. If a configured root fails, make one
   bounded retry with the installed storage API's default root for the same asset;
   record both roots and qualify loading and a physics step before continuing.
   Do not treat schema registration or package incompatibility as an asset failure.
2. Complete Kit startup, tensor initialization and reset before measurement. For
   each candidate, restore the same joint state and reset the actuator's internal
   state. Configure only its covered DOFs, preserving the other controllers.
   For coupled robots, retain the initial full articulation state and observe
   unselected joints when assessing whole-robot behavior. Preserved gains alone
   do not establish unchanged joint motion; disclose missing observations.
   In the final recommendation, state any observed unselected-joint regression
   or missing coverage. Lower selected-joint error is not whole-robot validation;
   withhold a whole-robot recommendation until these gaps are resolved.
3. Separate initialization and warm-up from the N measured physics steps. Sample
   after each actual physics advance and verify timestep, consecutive sample indices
   and N rows per selected joint per trial. App updates are not necessarily physics
   advances. Do not import the standalone 7.x scheduler's activation rules here.
4. Let either the actuator's registered physics callback or the caller own stepping;
   never use both. Reopen saved samples and recompute errors, displacement and
   saturation observations before selecting a candidate.
5. Close the actuator owner before shutting down the app, including exceptions,
   using the owning example's lifecycle. Record completed cleanup and partial results
   when a trial fails. For a runtime-only comparison, explicitly report that shared
   assets were unchanged and persistence was not tested. A requested saved result
   additionally needs the clean-reload checks below.

## Prerequisites

- Isaac Sim 6.3 with `isaacsim.robot_setup.gain_tuner` enabled. The core extension
  works without its separate UI extension.
- A loaded robot, known articulation root, active backend/solver, physics
  timestep, joint limits, effort limits, and an intended test trajectory.
- Valid physics tensors before binding the tuner or computing inertia. In a
  standalone program, create `SimulationApp` before importing Kit APIs. For a
  running instance use `isaac-sim-remote`.

## Limitations

- Inertia-based PD sizing is an initial estimate for linear position servos,
  not a stability guarantee for coupled robots, contacts, saturation, latency,
  nonlinear actuators, or every solver/integrator.
- Do not replace velocity, torque, muscle, neural, or custom controllers with
  position servos implicitly. See [actuator types](references/actuator-types.md).
- Examples use one selected revolute/prismatic joint and an existing DriveAPI.
  For D6 joints, retain the entry's axis and obtain an axis-specific equivalent
  inertia; do not reuse a single joint scalar across all DOFs.
- Runtime tensor gains are temporary. Authored gains, composed USD opinions,
  and the active controller must agree after a fresh load.

## 1. Resolve the controller and DOF

Use `GainTuner.get_joint_entries()` and each entry's `joint`, `drive_axis`, and
`dof_index`. Never construct joint paths from DOF names or assume every joint
is revolute. Bind after the physics model is ready; `setup` initializes the
robot's test home/default state, so do this in a controlled test scene.

```python
import omni.usd
from isaacsim.robot_setup import gain_tuner as gt

stage = omni.usd.get_context().get_stage()
tuner = gt.GainTuner()
tuner.setup(ROBOT_PATH)  # existing robot path; physics tensors must be ready
entries = tuner.get_joint_entries()
robot = tuner.get_articulation()
for entry in entries:
    print(entry.dof_index, entry.joint.GetPath(), entry.drive_axis)
entry = next(e for e in entries if str(e.joint.GetPath()) == JOINT_PATH)
```

Resolve the active source **per joint**, including Newton PD/PID actuators and
MuJoCo solver selection, using the example in
[gain sourcing](references/gain-sourcing.md). Actuators elsewhere in the scene
are not evidence that this joint uses one. Static resolution is a diagnostic;
confirm the actual controller/runtime is enabled.

## 2. Compute equivalent inertia and size gains

The tuner owns subtree traversal, link tensors, parallel-axis projection and
series combination. Call `compute_joints_accumulated_inertia()` and
`get_joint_accumulated_inertia(entry.joint)`; do not access private dictionaries
or substitute an arbitrary inertia when computation fails. See
[reflected inertia](references/reflected-inertia.md).

Here `omega` (ω) is angular natural frequency in rad/s, `f_n` is natural
frequency in Hz (`omega = 2*pi*f_n`), and `zeta` (ζ) is damping ratio.

For a force position drive, `K = I*(2*pi*f_n)^2` and
`D = 2*zeta*I*(2*pi*f_n)`. For a backend-confirmed acceleration drive use
effective inertia 1; do not assume the USD acceleration token has the same semantics after Newton import.
The public conversion below returns **stored DriveAPI units**: angular gains
are per degree, linear gains per stage length unit. Tensor gains and actuator
parameters use their own conventions; do not pass stored angular gains straight
to `set_dof_gains`.

```python
import math
from pxr import UsdPhysics

if not (entry.joint.IsA(UsdPhysics.RevoluteJoint) or entry.joint.IsA(UsdPhysics.PrismaticJoint)):
    raise ValueError("Select a revolute or prismatic joint for this example")
tuner.compute_joints_accumulated_inertia()
inertia = tuner.get_joint_accumulated_inertia(entry.joint)
drive_attr = gt.get_joint_drive_type_attr(entry.joint, entry.drive_axis)
if not drive_attr:
    raise ValueError("The selected joint needs an existing DriveAPI")
drive_type = drive_attr.Get()
if drive_type not in ("force", "acceleration"):
    raise ValueError("Unknown drive type")
if drive_type == "force" and (not math.isfinite(inertia) or inertia <= 0):
    raise ValueError("Compute valid equivalent inertia before tuning")
```

Choose `frequency_hz` and `damping_ratio` for the task, both finite and positive.
Start conservatively relative to the physics and control timesteps; sweep upward
while measuring response. Critical damping (`zeta=1`) describes the ideal
continuous second-order model. Higher damping is not a universal cure for
instability. There is no universally safe 200 rad/s default or `omega*dt < 2`
rule across Isaac Sim solvers.

```python
if drive_type == "acceleration" and context.active_backend != "PhysX":
    raise ValueError("Verify acceleration-drive support before tuning this backend")
kp, kd = gt.stiffness_and_damping_from_natural_frequency_position_drive(
    frequency_hz, damping_ratio,
    is_angular=entry.joint.IsA(UsdPhysics.RevoluteJoint),
    use_force_drive=drive_type == "force", m_eq=inertia,
)
```

## 3. Apply to the selected source and test

For the DriveAPI example, use the `resolved` result from the gain-sourcing
reference and require that DriveAPI is active. Author into an explicitly chosen
edit target. This changes the stage in memory; disk persistence is separate.

```python
from pxr import Usd

if resolved.active_source != gt.GainSource.PHYSICS_DRIVE or not resolved.is_active:
    raise ValueError("This example requires an active PhysicsDrive")
if resolved.drive_mode != gt.JointDriveMode.POSITION or gt.is_joint_mimic(entry.joint):
    raise ValueError("Preserve the existing velocity/effort/mimic control mode")
with Usd.EditContext(stage, stage.GetSessionLayer()):
    if not resolved.kp_attr.Set(kp) or not resolved.kd_attr.Set(kd):
        raise RuntimeError("Could not author the selected drive gains")
```

For supported Newton PD/PID actuators, edit the resolved controller attributes
in their native units, retaining Ki unless integral tuning was requested.
Rebuild or explicitly update the existing actuator owner; editing USD alone is
not evidence that its live parameter arrays changed. Reset integral/delay state
between trials and retain effort/DC-motor clamps.
For supported linear MuJoCo servos, the public `author_mjc_gains` API owns
parameter authoring. Validate the actuator pattern first as described in the
reference; it is not a general nonlinear-actuator converter.

When live tensor tuning is supported and no external actuator overrides the
joint, `robot.set_dof_gains` can apply runtime gains to explicitly selected DOF
indices. Convert stored angular gains using `stored_gain_scale(is_angular=True)`
(runtime gain = stored gain / scale). Keep revolute radians and prismatic stage
length units distinct. Verify readback; for backends that do not consume live
USD edits, rebuild the physics model before testing.

Test a small, collision-free, limit-respecting step from the current/home pose,
then the intended trajectory and payloads. Record tracking error, overshoot,
settling time, effort saturation and finite state throughout the motion. Use
the tuner's `StepFunctionTest`, `SinusoidalTest`, or `DiscretizationSweepTest`
when appropriate. The discretization probe targets position DOFs only. For
velocity/effort modes use the corresponding commands and metrics from the asset
protocol. Do not command the same 25-degree target to every DOF.

## 4. Persist and reload

Use `resolve_gain_write_targets` to inspect available layers and
`build_gain_save_plan` / `apply_gain_save_plan` to preserve asset-local paths.
Persist only the selected entries. Do not save the scene root indiscriminately
or enable cross-source mirroring unless it is intended.

For the DriveAPI example, `TARGET_LAYER_IDENTIFIER` is the explicitly selected,
loaded, writable layer. Inspect the plan before applying it:

```python
plan = gt.build_gain_save_plan(
    [entry], stage, drive_target_identifier=TARGET_LAYER_IDENTIFIER,
    articulation_root_path=tuner.get_articulation_root(),
    mirror_enabled=False, mirror_drive_to_mjc=False,
)
if not plan:
    raise RuntimeError("No gain edits resolved for the requested layer")
print({identifier: [str(edit.prop_path) for edit in edits] for identifier, edits in plan.items()})
```

```python
written = gt.apply_gain_save_plan(plan, save=True)
if set(written) != set(plan):
    raise RuntimeError("Not all planned layers were authored")
```

The return value confirms authoring, not successful disk persistence: the API
can skip unsavable layers or catch save failures. Verify the saved layer from
disk in a fresh stage/process. For actuator persistence, use the source-specific
options in [gain sourcing](references/gain-sourcing.md).

For a source-only audit, spell out the proposed verification without claiming it
ran: reopen the saved layer in a fresh process without session overrides, verify
selected paths and composed values, rebuild the actual controller, check runtime
readback in its units, and repeat the bounded trajectory. Say which checks remain
unexecuted; a save plan or successful authoring call is not persistence evidence.

After saving, stop simulation, discard temporary session overrides, reopen the
asset, recreate tensor views, and wait for readiness with a timeout. Check both
stiffness and damping against expected runtime values and repeat the trajectory.
A fixed base should remain fixed; a floating base and contacted objects may
move legitimately. Use task-specific bounds rather than universal immobility
or a 1000-degree explosion threshold.

## Troubleshooting

| Symptom | Check |
|---|---|
| Gain edits have no effect | Resolved active source, selected variant, controller runtime, stronger USD opinions, physics recook |
| Gains differ by about 57.3 | Stored angular per-degree vs runtime per-radian units; linear gains need no angular conversion |
| No usable inertia | Tensor readiness, robot topology, joint axis, mass/inertia validity; never silently use 1 |
| Instability persists | Timestep, saturation, targets, collisions, solver/contact limits, pose and payload dependence |
| Reload loses gains | Save target/path mapping, permissions, disk contents and stale session overrides |
