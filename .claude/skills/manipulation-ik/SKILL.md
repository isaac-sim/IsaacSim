---
name: manipulation-ik
description: "Run and validate standalone robot-arm inverse kinematics and fixed-target RMPflow reach probes. Use for Franka tool-frame convergence, grasp-to-hand transforms, joint-command ordering, and bounded headless arm control."
license: Apache-2.0
metadata:
  author: Renato Gasoto <info@nvidia.com>
---

# Standalone manipulation and IK

Use the library-owned `isaacsim.robot_motion.controllers`, `isaacsim.robot_motion.cumotion`,
`isaacsim.robot_motion.motion_generation`, and `isaacsim.robot_motion.pink` APIs. Read the owning docs and
tests under `source/libraries/isaacsim/robot_motion` and route obstacle-aware workflows through
`motion-generation` and `source/examples/series/motion_generation/`.

Confirm the solver's supported robot model, joint ordering, frames, and units before solving.
Use observable target error, valid joint limits, and collision constraints as acceptance criteria.
Verify each requested behavior through its public standalone consumer entry point, including
contact, grasping, or interactive posing when requested.

Build measured joints with `controller.robot_spec.joint_state` and tool targets with
`controller.robot_spec.spatial_state`. Set `as_robot_state=True` for both calls and pass
`names=[tool_frame]` for the tool target. Omit optional state arguments when absent.

- [RMPflow follow target](/source/examples/series/motion_generation/follow_target/main.py)
  passes measured joints as `estimated_state` to `reset` and the tool target as `setpoint_state` to `forward`.
- [Pink IK follow target](/source/examples/series/motion_generation/pink_follow_target/main.py)
  passes measured joints as `estimated_state` to `reset` and reads fresh measured joints for
  `estimated_state` on every `forward` call, along with the tool target as `setpoint_state`.

For a bounded convergence probe, measure the selected tool frame using controlled-joint
positions in the solver's joint-name order, and check the returned command indices against
the articulation's DOF order. The follow-target example's `visible=False` still renders;
use its public controller and physics APIs without constructing a viewport when the requested
result is only joint control. Preserve supported controller/physics/context cleanup and use
the example's HTTPS asset-root contract.

Before launching a probe, budget source inspection, process startup, the bounded control loop,
and result inspection against the available wall-clock time. Set the subprocess timeout below
the remaining budget and reserve time to read the result; a simulation-step limit alone does
not bound asset loading, compilation, or shutdown. Use unbuffered output and flush elapsed-time
markers before asset loading, context finalization, physics initialization, controller setup,
the first control step, and cleanup. If a phase stalls, inspect its last marker and log tail
before retrying. Report the observed phase and missing measurements instead of declaring success.
