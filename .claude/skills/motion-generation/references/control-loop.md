# Control loop (RobotState in, joint targets out)

Controller calls use keyword-only arguments: `t` is required, while `estimated_state`
and `setpoint_state` default to `None`. Supply only what the controller needs:
RMPflow needs measured joint positions during reset and a setpoint during forward;
PINK needs measured positions during both; a trajectory follower needs only time.

## RobotState helpers

Declare one shared `RobotSpec` and pass it to each controller. Build inputs with
`spec.joint_state(...)` and `spec.spatial_state(...)`, using `as_robot_state=True`
for a complete controller input. Combine substates and signals with `spec.state(...)`.
Prefer named signal values, such as `spec.state(tracking_gain=value)`. Declare
caller-created signal keys in `RobotSpec` and pass those keys to the controller's
constructor. Follow the [controller live-input API rules](../SKILL.md#controller-live-input-api-rules)
when designing controllers. Keep `**kwargs` on `forward()` and `reset()` for
BaseController compatibility, but leave them unused; live inputs must use signals.

Use `apply_desired_joint_state` from [`scripts/control_loop.py`](../scripts/control_loop.py)
to apply the returned targets.

Build state by name, not by index assumptions: use `robot.dof_names` for the joint
space and the controller's reported site/tool frames for the site space.

`orientation` is a WXYZ quaternion. Confirm any Euler conversion helper returns WXYZ
before using it. In headless or sandboxed validation, prefer explicit quaternions for
canonical poses; some transform helper paths compile Warp kernels and may fail if the
Warp cache is not writable.

## Step

Use `synchronize_world_binding` from [`scripts/world_binding.py`](../scripts/world_binding.py)
before every `controller.forward(...)`, then apply its result with
`apply_desired_joint_state` from [`scripts/control_loop.py`](../scripts/control_loop.py).

Rules:

- For RMPflow, call `reset(estimated_state=estimated, t=0.0)` before the first
  `forward()` and after an intentional target discontinuity (a phase jump).
- Pass controller *clock time* into `forward(...)`, accumulated by `+= physics_dt`. Do
  not pass `dt`.
- Apply positions, velocities, and efforts from the desired joint state when present.
