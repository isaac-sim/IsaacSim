# Controller modes and tuning boundaries

Select the intended controller before sizing gains. Keep implementation in the
Gain Tuner or controller API, and use this reference to choose the workflow.

| Controller | Gain model | Tuning approach |
|---|---|---|
| Force position drive | `K=I*omega^2`, `D=2*zeta*I*omega` | Use equivalent inertia, then test tracking and effort limits |
| Acceleration position drive | `K=omega^2`, `D=2*zeta*omega` | Use effective inertia 1 only on a supporting backend (PhysX); validate Newton import semantics separately |
| Force velocity drive | `K=0`, `D=I*omega` for the ideal first-order model | Tune velocity response; no position hold |
| Direct effort / motor | No position PD | Preserve the torque controller; do not add stiffness automatically |
| Newton PD/PID actuator | Controller-owned Kp/Kd/Ki | Use resolved controller attributes and native units; retain Ki unless tuning it |
| MuJoCo linear position/velocity servo | Fixed gain, affine bias, supported shortcut pattern | Validate the full actuator before using `author_mjc_gains` |
| Muscle, damper, cylinder, integrated velocity, neural or custom controller | Nonlinear, dynamic or model-specific | Use its owning API; do not force a linear PD representation |

A fixed+affine MuJoCo actuator is not necessarily a position servo: check bias
coefficients, activation dynamics, transmission and gear. Two actuators on one
joint may implement independent position and velocity commands; do not collapse
them into a single dictionary entry or overwrite one to tune the other.

Do not use tensor `set_dof_gains` as a workaround for unsupported raw-control
actuators. Confirm that the running solver consumes those tensor gains. Avoid
universal claims about a solver's explicit-spring stability bound: integrator,
substeps, damping, contacts and control sampling all affect the response.

For force velocity control, use effective mass/inertia and the ideal seed
`D=I/tau`, `K=0`; acceleration velocity uses `D=1/tau` only where supported.
Validate speed response under load and direction changes; no position hold is
expected. For position+velocity tracking verify that both references are
consumed, not merely that Kp and Kd are nonzero. See
[solver/controller contracts](solvers-and-controllers.md).

Preserve direct-effort and policy ownership. With an explicit Newton PD pipeline,
zero Kp/Kd plus feedforward can express effort-only control, but do not transform
an existing motor/controller just to use this representation. PID tuning begins
with bounded PD, then adds integral action only for justified residual bias;
include anti-windup, delay, feedforward and saturation in the acceptance test.
For data-backed calibration use [SysID](system-identification.md).

## Live velocity-drive trial through the existing API

With the main workflow's selected `entry`, ready `robot`, computed `inertia`,
and freshly `resolved` source, this example is for an existing **implicit force
velocity drive**. `time_constant_s` is a chosen positive finite response time.
Keep the running physics/tensor backend active during the trial:

```python
import math

if resolved.active_source != gt.GainSource.PHYSICS_DRIVE or resolved.drive_mode != gt.JointDriveMode.VELOCITY:
    raise ValueError("Select an existing implicit velocity drive")
if gt.get_joint_drive_type_attr(entry.joint, entry.drive_axis).Get() != "force":
    raise ValueError("This example sizes a force drive")
if not all(math.isfinite(x) and x > 0 for x in (inertia, time_constant_s)):
    raise ValueError("Positive finite inertia and time constant are required")
robot.set_dof_gains(
    stiffnesses=0.0, dampings=inertia / time_constant_s,
    dof_indices=[entry.dof_index], update_default_gains=False,
)
robot.set_dof_velocity_targets(target_speed, dof_indices=[entry.dof_index])
```

Use radians/s for revolute and stage-length units/s for prismatic targets,
within the selected joint's speed/effort limits. Observe signed ramps, reversals
and load changes. After acceptance, author damping in the selected source's
stored units and use the main persistence workflow; the tensor trial alone does
not save the result. For explicit velocity control, tune the owning actuator's
Kd with Kp zero instead, preserving its delay, feedforward and clamping pipeline.

For integral-state bounds/reset, cascaded-loop ordering, feedforward, impedance,
admittance, and mobile-base workflows, use
[additional controller tuning](controller-tuning.md). These workflows preserve
the controller owner and do not turn every actuator into a joint PD drive.
