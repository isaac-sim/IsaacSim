# A small asset panel for validating the workflow

Use a representative panel rather than applying one arm's gains to every robot.
The following asset paths come from release/6.3 examples/tests. They are candidate
validation cases, **not a claim that this skill has run or passed them**. Resolve
them against the installation's configured asset root, inspect the selected
Physics variant, and record the actual controller/DOF inventory before testing.
Do not infer the variant's contents from the asset name.

| Asset (path relative to asset root) | Coverage to exercise | First probe and acceptance focus |
|---|---|---|
| SimpleArticulation — `Isaac/Robots/IsaacSim/SimpleArticulation/simple_articulation.usd` | Small isolated DOF; implicit and explicit PD | Small step, units/readback, one-owner check, effort clamp, save/reload |
| Franka Panda — `Isaac/Robots_Multiphysics/FrankaRobotics/FrankaPanda/franka/franka.usda` | Revolute arm plus prismatic fingers; mixed ownership | Arm free-space steps/trajectory, fingers separately in linear units; payload/pose dependence and mimic constraints |
| UR10e — `Isaac/Robots_Multiphysics/UniversalRobots/ur10e/ur10e.usda` | Second arm with different inertia distribution | Same protocol, per-joint sizing; do not reuse Franka Kp/Kd or actuator paths |
| Jetbot — `Isaac/Robots_Multiphysics/NVIDIA/Jetbot/jetbot.usda` | Wheel velocity control, floating/mobile base | Signed velocity ramps/steps, speed error and saturation; position gain stays zero and base motion is expected |
| Ant — `Isaac/Robots_Multiphysics/IsaacSim/Ant/ant.usda` | Floating base, leg effort/position control and contacts | Isolated joint excitation first, then stance/contact rollout with its existing policy/controller; reject unintended added PD |

For a dexterous hand or contact fixture, extend the panel only after inspecting
tendon/mimic transmission and the selected solver's support. A hand preset does
not make unsupported tendons portable. Use the `dexterous_hand`/`contact_rich`
SysID recipes only when telemetry and residual capabilities match.

## Choose a few meaningful combinations

Start with SimpleArticulation on PhysX force DriveAPI and the intended Newton
MuJoCo path, then compare a bounded explicit PD controller on the same asset.
Test PhysX acceleration semantics separately; Newton parity requires evidence.
For Franka, exercise mixed arm/finger ownership. Use UR10e to check that path and
inertia assumptions generalize. Use Jetbot for velocity and Ant for effort and
contacts. These cover distinct failure modes without an indiscriminate Cartesian
product of every asset, controller and solver.

For additional stage solvers (XPBD/VBD/Kamino), first establish that the asset's
joint/drive/contact representation loads and the intended target/effort path
works. If it does not, record unsupported/unknown and the failing prerequisite;
do not silently change solver, controller, topology or collision representation.
For SysID, use its capability resolver separately from this stage-level panel.

## Reusable trial protocol

- Capture baseline: asset revision/variant, DOF paths and types, owner/mode,
  authored and live gains, drive type, armature, clamps, delays, payload, backend,
  solver/integrator, physics step/substeps and command period.
- Choose small targets inside joint limits with margin; hold untested DOFs using
  their original control law. Restore home pose, velocity, controller state and
  solver warm-start/reset state consistently before each trial.
- Position mode: step and sinusoidal/trajectory tracking, overshoot, settling,
  steady-state error. Velocity mode: speed tracking/reversal; no position-hold
  requirement. Effort mode: commanded vs realized motion/effort and finite state;
  no automatic PD gains. Contact trials follow a free-space baseline.
- Set acceptance thresholds before tuning in the correct angular/linear units.
  Measure effort saturation, limit violations, divergence and task-relevant
  contact/base behavior alongside tracking error. Smaller error produced by
  violating actuator limits is a failure.
- Repeat at the deployment timestep and a finer reference. Gain Tuner's
  `DiscretizationSweepTest` probes position-mode DOFs only; use mode-appropriate
  velocity/effort trajectories for the other cases. Keep physical delay and
  command rate fixed when comparing timesteps, or label their changes explicitly.
- Persist only accepted values, reload without session overrides, rebuild the
  intended controller, and repeat the acceptance test. Keep untouched joints
  and source/variant ownership intact.

## Report each result with evidence level

Use a row per asset/variant + solver + controller/mode, with baseline/tuned
tracking error, settling/overshoot or velocity metrics, saturation, finite-state
status, timing, reload result and artifact/log paths. Distinguish **source
inspection**, **load/readback passed**, and **trajectory validation passed**.
Report unrun or blocked cells explicitly. Cross-solver numerical equality is not
required; consistent controller intent and task acceptance are.

The owning examples are under `source/standalone_examples/api/`:
`isaacsim.core.experimental.actuators/newton_actuators_*_example.py`,
`isaacsim.asset.exporter.urdf/urdf_export.py`,
`isaacsim.robot_motion.controllers/differential_drive.py`, and
`isaacsim.core.cloner/clone_ants.py`. The actuator extension's
`python/tests/test_articulation_actuators.py` supplies SimpleArticulation and
Franka cases. Use these existing examples/test infrastructure; do not add a
parallel skill-owned test runner.

Extend each applicable solver cell with the selected
[controller family](controller-tuning.md). Add PI/PID saturation recovery and
state reset, payload/feedforward tests on an arm, compliant-contact tests for a
supported impedance/admittance controller, and wheel/steering plus chassis tests
on a mobile base with verified geometry. Mark external controller dependencies
and unsupported cells explicitly; these are proposed tests, not executed results.
