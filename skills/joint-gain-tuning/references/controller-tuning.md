# Additional controller tuning in Isaac Sim 6.3

## Available APIs and boundaries

- Use Gain Tuner for supported joint-drive sizing and source-aware persistence;
  it is not a generic optimizer for every controller family below.
- `isaacsim.core.experimental.actuators` provides `PIDControlConfig` for authored
  Newton PID parameters and `ArticulationActuators` for runtime ownership. Its
  `reset()` resets stateful actuator state, including PID integrals and delay
  buffers. `set_dof_feedforward_effort_targets()` routes covered DOFs through the
  controller and clamping pipeline on the next actuator step. See
  `source/extensions/isaacsim.core.experimental.actuators/python/impl/usd_authoring.py`
  and `articulation_actuators.py`; retain the lifecycle described in
  [solver/controller contracts](solvers-and-controllers.md).
- Newton `DrivePID` integrates **position error** and clamps integral state using
  `integral_max`. Select a finite bound deliberately: the authoring config defaults
  to infinity. This is not a built-in velocity PI or saturation-back-calculation
  controller. A velocity PI needs an owner that actually integrates velocity error.
- `isaacsim.robot_motion.controllers` provides `DifferentialDriveController`,
  `AckermannController`, and `HolonomicController` in
  `source/extensions/isaacsim.robot_motion.controllers/isaacsim/robot_motion/controllers/impl`. Use the examples
  under `source/standalone_examples/api/isaacsim.robot_motion.controllers` for Kit
  integration. Their kinematic output still needs wheel/steering servo tracking.
- Cascaded, Cartesian impedance/admittance, force, and policy tuning require the
  selected controller's own implementation and capabilities. Do not interpret
  an effort-command API as a complete implementation of these controllers.
  For data-backed fitting, follow the supported parameter/controller contracts in
  [system identification](system-identification.md); its existence does not imply
  support for every family below.

## Select the controlled quantity

Record the measured quantity, reference, output command, units, controller state,
update period, and actuator owner. Solver choice does not identify the control law.
The workflows below guide an existing controller; they do not add implementations
or imply that every family has a built-in Isaac Sim tuner.

| Family | Tune | Required acceptance test |
|---|---|---|
| Joint position PD / velocity P | Proportional and derivative/velocity gains | Bounded steps, ramps, reversals, load changes, saturation |
| Position PID / velocity PI | Integral gain and bound after proportional behavior is stable | Bias rejection, prolonged saturation, release/reversal, reset |
| Cascaded position–velocity–effort | Inner-loop response before outer-loop gain | Each loop alone, then combined response at actual rates |
| Feedforward plus feedback | Model/scale/sign first, then residual feedback | Several poses, payloads, speeds and both directions |
| Joint or Cartesian impedance | Desired stiffness/damping and equilibrium | Free motion, contact onset/release, bounded disturbance |
| Admittance / force control | Virtual mass, damping, stiffness or force-loop gains | Sensor bias/noise/delay, contact transitions, loss of contact |
| Mobile-base kinematic controller | Geometry, command frame, limits, then wheel/steering servos | Straight/reverse travel, circles, yaw and lateral motion where applicable |
| Nonlinear / learned actuator | Owner-specific dynamics, limits, normalization and state | Held-out commands, delays, payloads, saturation and recurrent reset |

Treat each family as a separate row in the asset/solver validation matrix. Include
controller update rate and state-reset policy alongside physics timestep. Save
controller configuration through its owner; joint-drive USD gains are not a
serialization format for PI state, cascaded loops, Cartesian matrices, or a policy.

## PI/PID and cascaded loops

First stabilize proportional/derivative behavior with the integral term disabled.
Add integral action only for persistent bias that is not explained by clipping,
wrong units, incorrect feedforward, or unreachable targets. Increase it gradually
and test disturbance rejection against overshoot and recovery time.

Confirm **which error is integrated**. A position PID integrates position error;
a velocity PI integrates velocity error. Zeroing position Kp in a position PID
does not make its integral a velocity integral. Record Ki units and the owner's
integration convention; do not absorb timestep into Ki twice. Bound integral
state, test saturation recovery, and reset integrals and delay buffers between
trials and after relevant controller mode changes. Integral clamping alone does
not prove back-calculation or actuator-aware anti-windup is implemented.

For cascaded control, freeze or bypass the outer loop while tuning the inner loop,
then make the outer response slower than the measured inner response. There is no
universal bandwidth ratio: delays, sampling, saturation, and the plant determine
what works. Validate limits at every stage, including the outer velocity command
and inner effort command. A kinematic target generator is not an inner torque loop.

## Feedforward and model-based effort

Identify whether the controller expects joint effort or motor-side effort and
whether compensation is already enabled. Check signs, coordinate ordering, gear,
friction convention, and payload before changing feedback. Validate gravity terms
at stationary poses, velocity/friction terms in both directions, then acceleration
terms on smooth trajectories. Compare with feedback-only behavior under identical
limits and quantify both error and effort; avoid counting compensation twice.

Route feedback and feedforward through a single owning effort/clamping pipeline.
Two writers to the same joint can overwrite or add commands unexpectedly. Probe
mass-matrix, Jacobian, and compensation support separately; one available tensor
does not establish a complete inverse-dynamics service. Do not substitute zeros
for unavailable model terms or estimate them in a skill-local helper.

## Impedance, admittance, and force control

Joint impedance can share a torque PD form, but its goal includes the measured
force–displacement response, not just trajectory tracking. Use compatible physical
units and distinguish an explicit effort controller from a solver-internal drive.
Test small perturbations around several equilibria before contact-rich tasks.

For Cartesian impedance, establish the task frame, pose-error convention, Jacobian
ordering, wrench reference point, and rotational/translational units. Tune task
axes conservatively, then coupled behavior and null-space action. Singularities,
joint/effort limits, contact stiffness, and sampled-data delay can invalidate a
scalar joint-inertia tuning rule. Require the controller's supported Jacobian and
model terms rather than assuming a generic joint gain setter controls task gains.

Admittance maps measured wrench into motion through a virtual dynamic model;
force control regulates a measured force. Verify sensor frame, bias, filtering,
latency, and contact sign before closing either loop. Start with bounded motion,
a compliant test contact, and conservative response. Test contact loss/re-entry
and force or motion saturation. Do not use commanded effort as a substitute for
measured contact wrench, or blindly apply joint PD frequency formulas to these loops.

## Mobile bases and nonlinear actuators

For differential, Ackermann, and holonomic controllers, validate wheel radius,
wheelbase/track or full wheel geometry, steering limits, command site, and frame
first. Then tune wheel velocity and steering position drives using their measured
responses. Validate chassis motion independently: wheel tracking can pass while
slip or incorrect geometry produces poor base tracking. Preserve physical geometry;
do not change wheel radius merely to compensate for a weak servo.

For motor curves, muscle/activation dynamics, integrated-velocity actuators, and
neural controllers, tune only parameters exposed by the owner. Keep transmission,
gear, torque-speed clipping, delay, normalization, and recurrent state intact.
A learned actuator model and an action-generating policy are different owners;
calibrating the former does not tune or retrain the latter. Use a supported fitting
workflow with held-out data when available; otherwise report the calibration
capability as unavailable. Do not overwrite native models with a linear servo to
make generic gain setters apply.
