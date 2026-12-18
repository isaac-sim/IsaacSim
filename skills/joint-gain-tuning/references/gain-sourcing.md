# Resolve and persist the actual gain source

The public Gain Tuner API on `release/6.3` owns source discovery and layer
persistence. Import from `isaacsim.robot_setup.gain_tuner`; do not copy its
implementation into a skill script.

## Per-joint source resolution

With `stage`, `tuner`, and the selected `entry` from the main workflow:

```python
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot_setup import gain_tuner as gt

engine = (SimulationManager.get_active_physics_engine() or "").lower()
if engine not in ("physx", "newton"):
    raise RuntimeError("No supported active physics engine")
backend = "NewtonAPI" if engine == "newton" else "PhysX"
context = gt.GainReadContext(
    viewed_backend=backend, active_backend=backend,
    actuator_map=gt.build_actuator_gain_map(stage, tuner.get_articulation_root()),
    mjc_map=gt.build_mjc_gain_map(stage),
    mujoco_solver_active=gt.newton_mujoco_solver_active(stage),
    solver=gt.newton_solver_type(stage) if gt.newton_backend_selected(backend) else "",
)
resolved = gt.resolve_joint_gains(entry.joint, entry.drive_axis, context)
print(resolved.source_label, resolved.kp, resolved.kd, resolved.is_active)
```

| Source | When it is active | Authoring interface |
|---|---|---|
| Newton PD/PID actuator | Controller runtime is active; can drive PhysX or Newton | `ResolvedGains.kp_attr`, `kd_attr`, optionally `ki_attr` |
| MuJoCo-native actuator | Newton MuJoCo solver, no overriding Newton actuator | `author_mjc_gains(resolved.mjc_source, kp, kd)` for a supported linear servo |
| PhysicsDrive | No active overriding actuator | Resolved DriveAPI gain attributes, with the entry's drive axis |
| None | No usable source | Configure the intended controller explicitly before tuning |

Resolution is a static best-effort view. Inspect actuator targets and confirm
runtime activation. Python-built actuator owners may not appear in USD at all. Inspect the live
owner's coverage as well. Multiple actuators on one joint, neural controllers,
tendon transmissions, and custom control laws require their owning controller API;
a joint-to-single-actuator map is not proof that these cases are supported.

## Units and controller semantics

For angular DriveAPI, the gain-tuner math functions use stored per-degree gains.
`stored_gain_scale(is_angular=True)` is `pi/180`; divide a stored gain by this
scale to obtain a per-radian gain. Linear drives use scale 1. Physical SI labels
assume meter/kilogram stage units. Acceleration-drive gains do not include the
joint's equivalent inertia.

MuJoCo actuator parameters encode the controller in its native coordinates.
A position servo has `gainPrm[0]=kp`, `biasPrm[0]=0`,
`biasPrm[1]=-kp`, and `biasPrm[2]=-kd`. Before using `author_mjc_gains`, verify
fixed gain, affine bias, no activation dynamics, supported joint transmission,
unit gear, finite nonnegative gains, and the full position/velocity pattern.
Checking only `gainType=fixed` and `biasType=affine` is insufficient. The writer
sets linear-servo parameters; it does not certify or preserve nonlinear models.

Do not reinterpret `mjc:stiffness` / `mjc:damping` passive joint properties as
active PD gains. Do not author `mjc:ref` from `targetPosition`: it is the joint
zero reference, not the control target. For backend conversion use the existing
Asset Transformer/importer workflow in `physx-to-newton-conversion`, which also
handles the asset structure. Scalar gain conversion alone does not preserve
targets, force/control limits, gear, or controller dynamics.

## Persistence options

- DriveAPI only: choose `drive_target_identifier`, leave
  `mirror_drive_to_mjc=False`, and set `mirror_enabled=False` when no Newton
  actuator writeback is intended.
- Newton actuator: `mirror_enabled=True` persists its authored controller gains;
  optionally specify `newton_target_identifier`.
- Active MuJoCo source: set `mujoco_solver_active=True` and optionally
  `mjc_target_identifier`. The save planner handles supported linear patterns;
  inspect the plan before authoring it.
- DriveAPI-to-MuJoCo mirroring is explicit (`mirror_drive_to_mjc=True`), not
  ordinary tuning. Check the owning conversion API and unit conventions first.

Build the plan from the selected entries, inspect every layer and property,
then call `apply_gain_save_plan`. It can include authored advanced joint
parameters and DriveAPI opinions as well as active-source gains. Do not assume
it writes only Kp/Kd, preserves arbitrary actuator arrays, or guarantees disk
save success. Verify the persisted values with a clean load after removing
session overrides, and compare runtime gains only where the runtime tensor
actually represents the controller (an application-side actuator may zero them).

For controller lifecycle, mixed ownership, native MuJoCo target modes and
non-default import scaling, read [solver/controller contracts](solvers-and-controllers.md).
In particular, rebuilding an explicit owner is separate from saving its USD
parameters; tensor gains may correctly remain zero on its covered DOFs.
